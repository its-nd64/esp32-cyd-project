#pragma once
#include "Arduino.h"
#include "TFT_eSPI.h"
#include "types.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "hop.h"
#include "soc/soc.h"
#include "soc/dport_reg.h"
#include "soc/dport_access.h"
#include "soc/rtc.h"
#include "heap_memory_layout.h"
#include "nvs.h"

// "i think i let it write too many comments"

extern TFT_eSPI tft;
extern int menuIndex;
extern bool displayFlipped;
extern SemaphoreHandle_t drawSemaphore;
void tuneChannel(uint8_t ch);

// Raw 2.4GHz I/Q capture through an undocumented ESP32 WiFi-PHY debug "dump engine"
// that bypasses the fixed-function WiFi modem. This technique was publicly documented
// by the ESPARGOS project (Florian Euchner, Zoltan Doczi et al.), "ESP-SDR":
// https://github.com/ESPARGOS/esp-sdr (GPL-3.0-or-later) -- see their
// docs/how-it-works.md and ESP32 target for the register-level writeup. The register
// addresses and capture sequence below follow their documentation; the code itself is
// a separate implementation written for this project, not copied from theirs.
extern "C" {
	void set_chan_freq_sw_start(uint8_t chan_freq, int16_t freq_offset, uint8_t crystal_select);
	void phy_dis_hw_set_freq(void);
	void phy_en_hw_set_freq(void);
	void ram_disable_agc(void);
	void ram_enable_agc(void);
	void rom_pbus_workmode(void);
	void rom_pbus_xpd_tx_off(void);
	void rom_pbus_xpd_rx_on(int on);
	void rom_set_rxclk_en(int on);

	// Faster hop retune, carried over from the esp32-pll-fast-hop PLL-register
	// work: writes the LO PLL directly instead of going through
	// set_chan_freq_sw_start()'s channel-table path. Only the RX-tuning pieces
	// are declared here -- this project's spectrum view is receive-only, so the
	// TX-tone test functions from that same source aren't needed or used.
	void set_chanfreq(unsigned mhz, unsigned mode);
	void rom_set_rf_freq_offset(unsigned crystal, unsigned mhz, int offset);
	unsigned ram_chip_i2c_readReg(unsigned block, unsigned host, unsigned reg);
	void ram_chip_i2c_writeReg(unsigned block, unsigned host, unsigned reg, unsigned value);
	// rtc_clk_xtal_freq_get() comes from soc/rtc.h (included above), not declared here.
}

// Set SPEC_TUNE_DEBUG 1 to get the per-hop PLL printf below -- leave it 0 for
// real sweeps: at 5-12 hops/sweep * ~20Hz, a Serial.printf() on every single
// tune would burn far more time than the retune it's reporting on, and defeats
// the whole point of switching to this path for speed.
#define SPEC_TUNE_DEBUG 0
#define SPEC_WIFI_VIA_LO 0 /////////////////////////////////// TODO:
#define SPEC_LO_MIN_MHZ 1810 // = specTuneLo()'s own hardware floor
#define SPEC_LO_ALT_THRESH_MHZ 2210 // specLoDivider() switches its 5/6 ratio here -- conversion
                                     // gain steps hard at this exact frequency, so anything that
                                     // interpolates across it (e.g. specFloorGain()) must not blend
                                     // samples from the two sides

static bool specLoDivider(bool fiveSixths) {
	unsigned v = ram_chip_i2c_readReg(0x65, 4, 0);
	unsigned n = fiveSixths ? (v | 0x10u) : (v & ~0x10u);
	if (n != v) ram_chip_i2c_writeReg(0x65, 4, 0, n);
	return n != v;
}

// Direct LO PLL tune, replacing set_chan_freq_sw_start() as the per-hop retune
// in specRawCapture() below. Returns false if mhz is outside the PLL's range
// (SPEC_LO_MIN_MHZ-2800); specHopMhz values always fall well inside that given
// SPEC_RANGE_MIN_MHZ/SPEC_RANGE_MAX_MHZ above, so this should never trip in
// practice, but specRawCapture() still treats it as a failed capture if it does.
static bool specTuneLo(unsigned mhz) {
	if (mhz < SPEC_LO_MIN_MHZ || mhz > 2800) return false;
	bool alt = mhz < SPEC_LO_ALT_THRESH_MHZ;
	unsigned pllKhz = mhz * (alt ? 1200u : 1000u);
	unsigned pllMhz = pllKhz / 1000u;
	int offset = ((pllKhz % 1000u) * 1024 + 500) / 1000;

	specLoDivider(false);
	bool onChannel = (mhz >= 2412 && mhz <= 2472 && (mhz - 2412) % 5 == 0) || mhz == 2484;
	set_chanfreq(onChannel ? mhz : 2412, 0);
	if (!onChannel) {
		unsigned xtal = (unsigned)rtc_clk_xtal_freq_get();
		unsigned cap = ram_chip_i2c_readReg(0x62, 1, 0);
		ram_chip_i2c_writeReg(0x62, 1, 0, cap & ~0x80u);
		rom_set_rf_freq_offset(xtal == 26 ? 1 : xtal == 24 ? 2 : 0, pllMhz, offset);
	}
	specLoDivider(alt);
	delayMicroseconds(300);

#if SPEC_TUNE_DEBUG
	Serial.printf("lo=%u MHz pll=%u+%d/1024 MHz div56=%u reg65=0x%02x reg62=0x%02x\n",
	              mhz, pllMhz, offset, alt,
	              ram_chip_i2c_readReg(0x65, 4, 0), ram_chip_i2c_readReg(0x62, 1, 0));
#endif
	return true;
}

#define SPEC_PALETTE_TEST 0 // 0=off, 1=5 index-value gradient bands, 2=pure R/G/B primary bands (unambiguous channel diagnostic)

#define SPEC_PLOT_TOP 0
#define SPEC_PLOT_H 62
#define SPEC_SPRITE_W SPEC_BINS
#define SPEC_FRAME_US 50000 // 20Hz, matches typical SDR waterfall refresh
#define SPEC_LABEL_H 9  // channel number text band, sits above the tick marks
#define SPEC_CHTICK_H 3 // small tick line, sits between the labels and the separator
#define SPEC_BIG_H 9
#define SPEC_BIG_TOP (SPEC_PLOT_TOP + SPEC_PLOT_H + 3)
#define SPEC_LABEL_TOP (SPEC_BIG_TOP + SPEC_BIG_H)
#define SPEC_TICK_TOP (SPEC_LABEL_TOP + SPEC_LABEL_H)
#define SPEC_SEP_Y (SPEC_TICK_TOP + SPEC_CHTICK_H)
#define SPEC_BUF_H (SPEC_SEP_Y + 2)
#define SPEC_WF_TOP (SPEC_BUF_H)
#define SPEC_WF_ROWS (320 - SPEC_WF_TOP - 1) // -1 reserves a fixed 1-row black strip as BFA in VSCRDEF --
#define SPEC_RANGE_MIN_MHZ 1800
#define SPEC_RANGE_MAX_MHZ 2600
#define SPEC_SPAN_MIN_MHZ 10
#define SPEC_SPAN_MAX_MHZ 140
#define SPEC_BINS_MAX 240

uint16_t specStartMhz = 2402;              // adjusted by swipe on the spectrum screen
uint16_t specSpanMhz = 80;                 // (defaults match the old fixed range)
int specBins = SPEC_BINS_MAX;
#define SPEC_BINS specBins                 // transitional: lets the rest of this file's
                                            // existing "SPEC_BINS" references keep working

static const uint16_t specLteMarks10[] = {18050, 18425, 18800, 21100, 21400, 21700, 25000, 25500};

// Set by touch.h whenever it changes specStartMhz/specSpanMhz/the LO preset.
// The spectrum sweep task (init_spectrumTask() below) picks this up once per
// loop and does a lightweight reconfigure -- regenerate hops/tables, resize
// buffers, reset smoothing state -- without a full exit/re-entry (no radio
// off/on cycle, no screen flash). See init_spectrumTask()'s main loop.
volatile bool specRangeDirty = false;

static uint8_t *specBuf = nullptr;
static uint8_t *specChunkBuf = nullptr;
static bool specBufActive = false;

static uint16_t specScrollAddr = 0;
static bool specScrollInit = false;

inline void specSetupScrollArea() {
	uint16_t totalH = tft.height();
	uint16_t wfTop = SPEC_WF_TOP;
	uint16_t tfa = wfTop;
	uint16_t vsa = SPEC_WF_ROWS;
	uint16_t bfa = totalH - wfTop - SPEC_WF_ROWS;
	tft.writecommand(0x33);
	tft.writedata(tfa >> 8); tft.writedata(tfa & 0xFF);
	tft.writedata(vsa >> 8); tft.writedata(vsa & 0xFF);
	tft.writedata(bfa >> 8); tft.writedata(bfa & 0xFF);
	specScrollAddr = wfTop;
	tft.writecommand(0x37);
	tft.writedata(specScrollAddr >> 8); tft.writedata(specScrollAddr & 0xFF);
	specScrollInit = true;
}

#define SPEC_SCROLL_REVERSE 0 // toggle to test whether rotation(4)'s MADCTL inverts row-address direction
                               // relative to what pushImage()'s own coordinate layer assumes -- our raw
                               // VSCRDEF/VSCSAD writes bypass that layer entirely, so if MADCTL flips row
                               // order for this custom rotation, newest data lands at the bottom instead
                               // of the top, deterministically, every frame

inline int specScrollOneRow() {
	if (!specScrollInit) specSetupScrollArea();
	uint16_t wfTop = SPEC_WF_TOP;
#if SPEC_SCROLL_REVERSE
	specScrollAddr++;
	if (specScrollAddr >= wfTop + SPEC_WF_ROWS) specScrollAddr = wfTop;
#else
	specScrollAddr--;
	if (specScrollAddr < wfTop) specScrollAddr = wfTop + SPEC_WF_ROWS - 1;
#endif
	tft.writecommand(0x37);
	tft.writedata(specScrollAddr >> 8); tft.writedata(specScrollAddr & 0xFF);
	return specScrollAddr;
}

static uint16_t *specWaterfallPalette;
static bool specWaterfallPaletteInit = false;
int32_t spectrumPowerBuf[2][SPEC_BINS_MAX];
volatile int specActiveBuf = 0;

// ---- raw I/Q capture + FFT spectrum ------------------------------------------------
// The dump engine records the receiver's 80MS/s 10-bit I/Q into a fixed 64KiB SRAM aperture
// at 0x3ffe8000, one 32-bit word per sample. While it runs, the CPU cannot see that SRAM, so the
// whole range is permanently removed from the heap (SOC_RESERVE_MEMORY_REGION: costs 64KiB of
// heap). Each hop captures ~25us of samples; hops are 16MHz apart, each owns +/-8MHz around its
// centre, and the 5 hops together tile specStartMhz..SPEC_END_MHZ into the SPEC_BINS columns.
SOC_RESERVE_MEMORY_REGION(0x3ffe8000, 0x3fff8000, spec_rf_dump);

#define SPEC_FFT_MAX 1024
#define SPEC_RAW_SAMPLES 2048 // must be a multiple of the FFT size
#define SPEC_HOP_SPACING_MHZ 16 // hops are this far apart, each owns +/-8MHz around its centre
#define SPEC_HOP_MAX ((SPEC_SPAN_MAX_MHZ / SPEC_HOP_SPACING_MHZ) + 2) // generous headroom
#define SPEC_DC_MASK_BINS 2   // bins either side of the hop centre replaced by their neighbours (LO/DC spur)
#define SPEC_RAW_SCALE 4.0f   // amplitude -> display units (0..1023); tune on hardware
static float specTuneScale = 0.7f;
static bool specViaLo = false;
#define SPEC_IQ_SWAP 0        // set 1 if the spectrum is mirrored around each hop centre

static uint32_t *const specRawMem = (uint32_t *)0x3ffe8000;
static portMUX_TYPE specDumpMux = portMUX_INITIALIZER_UNLOCKED;

// Was a fixed {2408,2424,2440,2456,2472} covering the old fixed 2400-2480 range.
// Now (re)generated by specGenerateHops() -- called whenever spectrum mode is
// (re)entered -- to tile whatever [specStartMhz, specStartMhz+specSpanMhz) the
// user has set in Settings, still 16MHz apart / +-8MHz each, same as before.
static int16_t specHopMhz[SPEC_HOP_MAX];
static int specHopCount = 0;
#define SPEC_RAW_FS_MHZ 80.0f

static void specGenerateHops() {
	specHopCount = 0;
	int endMhz = specStartMhz + specSpanMhz;
	int centre = max(specStartMhz + SPEC_HOP_SPACING_MHZ / 2, SPEC_LO_MIN_MHZ);
	do {
		specHopMhz[specHopCount++] = (int16_t)centre;
		centre += SPEC_HOP_SPACING_MHZ;
	} while (centre - SPEC_HOP_SPACING_MHZ / 2 < endMhz && specHopCount < SPEC_HOP_MAX);
	// make sure the last hop's +/-8MHz actually reaches the end of the range
	if (specHopCount > 0 && specHopCount < SPEC_HOP_MAX &&
	    specHopMhz[specHopCount - 1] + SPEC_HOP_SPACING_MHZ / 2 < endMhz) {
		specHopMhz[specHopCount++] = (int16_t)(endMhz - SPEC_HOP_SPACING_MHZ / 2);
	}
}

static float *specRe;
static float *specIm;
static float *specWin;
static float *specCos;
static float *specSin;
static uint16_t *specRev;
static uint8_t *specOwner;
static int16_t *specColLo;
static int16_t *specColHi;
static int specFftN = 256;
static float specPowNorm;
static float specBinsPerMhz;
static float *specBest;

static void specRawBuildTables() {
	const float twoPi = 6.28318530717958647692f;
	float sw2 = 0.0f;
	specFftN = specSpanMhz <= 30 ? 1024 : specSpanMhz <= 60 ? 512 : 256;
	for (int j = 0; j < specFftN; j++) {
		specWin[j] = 0.5f - 0.5f * cosf(twoPi * j / specFftN);
		sw2 += specWin[j] * specWin[j];
	}
	specPowNorm = 1.0f / (specFftN * sw2);
	const float binMhz = SPEC_RAW_FS_MHZ / specFftN;
	specBinsPerMhz = 1.0f / binMhz;
	for (int k = 0; k < specFftN / 2; k++) {
		specCos[k] = cosf(twoPi * k / specFftN);
		specSin[k] = sinf(twoPi * k / specFftN);
	}
	int bits = 0;
	while ((1 << bits) < specFftN) bits++;
	for (int j = 0; j < specFftN; j++) {
		uint16_t r = 0;
		for (int b = 0; b < bits; b++)
			if (j & (1 << b)) r |= (uint16_t)(1 << (bits - 1 - b));
		specRev[j] = r;
	}
	const float colMhz = (float)specSpanMhz / SPEC_BINS;
	for (int i = 0; i < SPEC_BINS; i++) {
		float f = specStartMhz + (i + 0.5f) * colMhz;
		int best = 0;
		float bestDist = fabsf(f - specHopMhz[0]);
		for (int h = 1; h < specHopCount; h++) {
			float d = fabsf(f - specHopMhz[h]);
			if (d < bestDist) {
				bestDist = d;
				best = h;
			}
		}
		specOwner[i] = (uint8_t)best;
		float rel = f - specHopMhz[best];
		int k0 = (int)ceilf((rel - colMhz * 0.5f) * specBinsPerMhz);
		int k1 = (int)ceilf((rel + colMhz * 0.5f) * specBinsPerMhz);
		if (k1 <= k0) {
			k0 = (int)lroundf(rel * specBinsPerMhz);
			k1 = k0 + 1;
		}
		k0 = constrain(k0, -specFftN / 2, specFftN / 2 - 1);
		k1 = constrain(k1, k0 + 1, specFftN / 2);
		specColLo[i] = (int16_t)k0;
		specColHi[i] = (int16_t)k1;
	}
}

static void specRawFft() {
	for (int len = 2; len <= specFftN; len <<= 1) {
		int half = len >> 1;
		int step = specFftN / len;
		for (int i = 0; i < specFftN; i += len) {
			for (int j = 0, t = 0; j < half; j++, t += step) {
				float wr = specCos[t];
				float wi = -specSin[t];
				int a = i + j;
				int b = a + half;
				float tr = specRe[b] * wr - specIm[b] * wi;
				float ti = specRe[b] * wi + specIm[b] * wr;
				specRe[b] = specRe[a] - tr;
				specIm[b] = specIm[a] - ti;
				specRe[a] += tr;
				specIm[a] += ti;
			}
		}
	}
}

static inline void specRawSample(uint32_t w, int32_t &re, int32_t &im) {
	int32_t hi = (int32_t)(w << 12) >> 22;
	int32_t lo = (int32_t)(w << 22) >> 22;
#if SPEC_IQ_SWAP
	re = lo;
	im = hi;
#else
	re = hi;
	im = lo;
#endif
}

#define SPEC_SPUR_STEP_MHZ 40
#define SPEC_SPUR_REACH_MHZ 9
#define SPEC_SPUR_COHERENT 1

#if SPEC_SPUR_COHERENT
static bool specSpurFit(const uint32_t *w, int hop, float meanRe, float meanIm, float &re, float &im, float &omega) {
	int n = (specHopMhz[hop] + SPEC_SPUR_STEP_MHZ / 2) / SPEC_SPUR_STEP_MHZ;
	int rel = n * SPEC_SPUR_STEP_MHZ - specHopMhz[hop];
	re = im = omega = 0.0f;
	if (rel == 0 || abs(rel) > SPEC_SPUR_REACH_MHZ) return false;
	const float nominal = 6.28318530718f * rel / SPEC_RAW_FS_MHZ;
	const int block = 256;
	float prevRe = 0.0f, prevIm = 0.0f, accRe = 0.0f, accIm = 0.0f;
	for (int b = 0; b < SPEC_RAW_SAMPLES / block; b++) {
		const float dc = cosf(nominal), ds = sinf(nominal);
		float c = cosf(nominal * b * block), sn = sinf(nominal * b * block);
		float curRe = 0.0f, curIm = 0.0f;
		for (int j = b * block; j < (b + 1) * block; j++) {
			int32_t i, q;
			specRawSample(w[j], i, q);
			float xr = (float)i - meanRe;
			float xi = (float)q - meanIm;
			curRe += xr * c + xi * sn;
			curIm += xi * c - xr * sn;
			float next = c * dc - sn * ds;
			sn = sn * dc + c * ds;
			c = next;
		}
		if (b) {
			accRe += curRe * prevRe + curIm * prevIm;
			accIm += curIm * prevRe - curRe * prevIm;
		}
		prevRe = curRe;
		prevIm = curIm;
	}
	omega = nominal + atan2f(accIm, accRe) / block;
	const float dc = cosf(omega), ds = sinf(omega);
	const float wc = cosf(6.28318530718f / SPEC_RAW_SAMPLES);
	const float ws = sinf(6.28318530718f / SPEC_RAW_SAMPLES);
	float c = 1.0f, sn = 0.0f, hc = 1.0f, hs = 0.0f;
	for (int j = 0; j < SPEC_RAW_SAMPLES; j++) {
		int32_t i, q;
		specRawSample(w[j], i, q);
		float win = 0.5f - 0.5f * hc;
		float xr = ((float)i - meanRe) * win;
		float xi = ((float)q - meanIm) * win;
		re += xr * c + xi * sn;
		im += xi * c - xr * sn;
		float next = c * dc - sn * ds;
		sn = sn * dc + c * ds;
		c = next;
		next = hc * wc - hs * ws;
		hs = hs * wc + hc * ws;
		hc = next;
	}
	re /= SPEC_RAW_SAMPLES * 0.5f;
	im /= SPEC_RAW_SAMPLES * 0.5f;
	return true;
}
#endif

#define SPEC_FLOOR_MAX_MHZ 2250
#define SPEC_FLOOR_STEP_MHZ 8
#define SPEC_FLOOR_POINTS ((SPEC_FLOOR_MAX_MHZ - SPEC_LO_MIN_MHZ) / SPEC_FLOOR_STEP_MHZ + 1)
#define SPEC_FLOOR_CAPTURES 16
#define SPEC_FLOOR_SHAPE 17
static float specFloor[SPEC_FLOOR_POINTS];
static float specFloorShape[SPEC_FLOOR_SHAPE];
static float specFloorRef = 0.0f;
static bool specFloorDone = false;
static volatile bool specFloorCalRequested = false;
static volatile bool specFloorCalAbort = false;

static void specFloorSave() {
	nvs_handle_t h;
	if (nvs_open("floorcal", NVS_READWRITE, &h) != ESP_OK) {
		Serial.println("floor cal: save failed");
		return;
	}
	bool ok = nvs_set_blob(h, "floor", specFloor, sizeof(specFloor)) == ESP_OK &&
	          nvs_set_blob(h, "shape", specFloorShape, sizeof(specFloorShape)) == ESP_OK &&
	          nvs_set_blob(h, "ref", &specFloorRef, sizeof(specFloorRef)) == ESP_OK &&
	          nvs_commit(h) == ESP_OK;
	nvs_close(h);
	Serial.println(ok ? "floor cal saved" : "floor cal: save failed");
}

static void specFloorLoad() {
	nvs_handle_t h;
	if (nvs_open("floorcal", NVS_READONLY, &h) != ESP_OK) return;
	size_t a = sizeof(specFloor), b = sizeof(specFloorShape), c = sizeof(specFloorRef);
	specFloorDone = nvs_get_blob(h, "floor", specFloor, &a) == ESP_OK && a == sizeof(specFloor) &&
	                nvs_get_blob(h, "shape", specFloorShape, &b) == ESP_OK && b == sizeof(specFloorShape) &&
	                nvs_get_blob(h, "ref", &specFloorRef, &c) == ESP_OK && c == sizeof(specFloorRef);
	nvs_close(h);
}

void specFloorCalStart() {
	menuIndex = 4;
	specFloorCalRequested = true;
}

void specFloorCalClear() {
	specFloorCalRequested = false;
	specFloorCalAbort = true;
	specFloorDone = false;
	nvs_handle_t h;
	if (nvs_open("floorcal", NVS_READWRITE, &h) == ESP_OK) {
		nvs_erase_all(h);
		nvs_commit(h);
		nvs_close(h);
	}
	Serial.println("floor cal cleared");
}

static float specFloorGain(int hop, float mhz) {
	if (!specFloorDone || specHopMhz[hop] > SPEC_FLOOR_MAX_MHZ) return 1.0f;
	float pos = constrain((specHopMhz[hop] - SPEC_LO_MIN_MHZ) / (float)SPEC_FLOOR_STEP_MHZ, 0.0f, SPEC_FLOOR_POINTS - 1.0f);
	int i = min((int)pos, SPEC_FLOOR_POINTS - 2);
	// The sample at SPEC_LO_ALT_THRESH_MHZ is the first one captured in the other LO
	// divider mode, so [i, i+1] straddling it means i and i+1 come from different gain
	// regimes -- blending them would invent a level that was never actually measured.
	// Snap to whichever endpoint matches this hop's own regime instead.
	const int altIdx = (SPEC_LO_ALT_THRESH_MHZ - SPEC_LO_MIN_MHZ) / SPEC_FLOOR_STEP_MHZ;
	if (i + 1 == altIdx) pos = (specHopMhz[hop] < SPEC_LO_ALT_THRESH_MHZ) ? (float)i : (float)(i + 1);
	float level = specFloor[i] + (specFloor[i + 1] - specFloor[i]) * (pos - i);
	float o = constrain(mhz - specHopMhz[hop] + SPEC_FLOOR_SHAPE / 2, 0.0f, SPEC_FLOOR_SHAPE - 1.0f);
	int j = min((int)o, SPEC_FLOOR_SHAPE - 2);
	float shape = specFloorShape[j] + (specFloorShape[j + 1] - specFloorShape[j]) * (o - j);
	if (level <= 0.0f || shape <= 0.0f) return 1.0f;
	return constrain(sqrtf(specFloorRef / (level * shape)), 0.8f, 3.0f);
}

static void specRawProcess(const uint32_t *w, int hop, int32_t *out) {
	int64_t sumRe = 0, sumIm = 0;
	for (int j = 0; j < SPEC_RAW_SAMPLES; j++) {
		int32_t re, im;
		specRawSample(w[j], re, im);
		sumRe += re;
		sumIm += im;
	}
	const float meanRe = (float)sumRe / SPEC_RAW_SAMPLES;
	const float meanIm = (float)sumIm / SPEC_RAW_SAMPLES;
#if SPEC_SPUR_COHERENT
	float spurRe, spurIm, spurOmega;
	const bool spurOn = specSpurFit(w, hop, meanRe, meanIm, spurRe, spurIm, spurOmega);
	const float spurDc = cosf(spurOmega), spurDs = sinf(spurOmega);
#endif
	for (int i = 0; i < SPEC_BINS; i++) specBest[i] = 0.0f;
	for (int seg = 0; seg < SPEC_RAW_SAMPLES / specFftN; seg++) {
		const uint32_t *p = w + seg * specFftN;
#if SPEC_SPUR_COHERENT
		float spurC = cosf(spurOmega * (seg * specFftN)), spurS = sinf(spurOmega * (seg * specFftN));
#endif
		for (int j = 0; j < specFftN; j++) {
			int32_t re, im;
			specRawSample(p[j], re, im);
			int r = specRev[j];
			float xr = (float)re - meanRe;
			float xi = (float)im - meanIm;
#if SPEC_SPUR_COHERENT
			if (spurOn) {
				xr -= spurRe * spurC - spurIm * spurS;
				xi -= spurRe * spurS + spurIm * spurC;
				float next = spurC * spurDc - spurS * spurDs;
				spurS = spurS * spurDc + spurC * spurDs;
				spurC = next;
			}
#endif
			specRe[r] = xr * specWin[j];
			specIm[r] = xi * specWin[j];
		}
		specRawFft();
		{
			const int lo = specFftN - SPEC_DC_MASK_BINS - 1;
			const int hi = SPEC_DC_MASK_BINS + 1;
			float pl = specRe[lo] * specRe[lo] + specIm[lo] * specIm[lo];
			float pr = specRe[hi] * specRe[hi] + specIm[hi] * specIm[hi];
			float mag = sqrtf(0.5f * (pl + pr));
			for (int d = -SPEC_DC_MASK_BINS; d <= SPEC_DC_MASK_BINS; d++) {
				int k = d < 0 ? d + specFftN : d;
				specRe[k] = mag;
				specIm[k] = 0.0f;
			}
		}
		for (int i = 0; i < SPEC_BINS; i++) {
			if (specOwner[i] != hop) continue;
			float sum = 0.0f;
			for (int k = specColLo[i]; k < specColHi[i]; k++) {
				int b = k & (specFftN - 1);
				sum += specRe[b] * specRe[b] + specIm[b] * specIm[b];
			}
			float pw = sum / (specColHi[i] - specColLo[i]) * specPowNorm * specBinsPerMhz;
			if (pw > specBest[i]) specBest[i] = pw;
		}
	}
	for (int i = 0; i < SPEC_BINS; i++) {
		if (specOwner[i] != hop) continue;
		float v = sqrtf(specBest[i]) * SPEC_RAW_SCALE;
		v *= specFloorGain(hop, specStartMhz + (i + 0.5f) * specSpanMhz / SPEC_BINS);
		out[i] = v > 1023.0f ? 1023 : (int32_t)(v + 0.5f);
	}
}

// The dump engine overwrites 0x3ffe8000..0x3fff8000 and, while running, hides that whole range from
// the CPU, so it must lie outside everything the linker placed. SOC_RESERVE_MEMORY_REGION above only
// keeps the heap out; static data and IRAM have to be checked here since this build has no linker assert.
extern "C" int _bss_end, _data_end, _iram_end;
static bool specRawMemoryOk() {
	return (uintptr_t)&_bss_end <= 0x3ffe8000u && (uintptr_t)&_data_end <= 0x3ffe8000u &&
	       (uintptr_t)&_iram_end <= 0x400a8000u;
}

// Radio state for capture: RX path and RX clock forced on, TX powered down, fixed gain.
static void specRawRadioPrep() {
	rom_pbus_workmode();
	rom_pbus_xpd_tx_off();
	rom_pbus_xpd_rx_on(1);
	rom_set_rxclk_en(1);
	ram_disable_agc(); // pbus work-mode setup releases a forced gain, so (re)apply the fixed gain after it
}

static volatile uint32_t *const specLutRd = (volatile uint32_t *)0x3ff4e0c0;
static volatile uint32_t *const specLutCtrl = (volatile uint32_t *)0x3ff4e0c4;
static volatile uint32_t *const specLutWr = (volatile uint32_t *)0x3ff4e148;
static uint32_t specCap[16];
static int specCapMhz[16];

static uint32_t specLutRead(unsigned addr) {
	*specLutCtrl = (*specLutCtrl & ~0xffu) | addr;
	return *specLutRd;
}

static void specLutWrite(unsigned addr, uint32_t val) {
	*specLutCtrl = (*specLutCtrl & ~0xffu) | addr;
	*specLutWr = val;
	*specLutCtrl |= 0x200u;
	*specLutCtrl &= ~0x200u;
}

static bool specTuneCal(int mhz) {
	if (mhz < SPEC_LO_MIN_MHZ || mhz > 2800) return false;
	bool alt = mhz < SPEC_LO_ALT_THRESH_MHZ;
	if (specLoDivider(alt)) delayMicroseconds(300);
	if (mhz >= 2400 && mhz <= 2484) {
		set_chan_freq_sw_start((uint8_t)(mhz - 2400), 0, 0);
		return true;
	}
	unsigned idx = mhz < 2400 ? 0 : 84;
	unsigned slot = (mhz / 16) & 15;
	bool cached = specCapMhz[slot] == mhz;
	phy_dis_hw_set_freq();
	uint32_t w0 = specLutRead(idx * 3);
	uint32_t w1 = specLutRead(idx * 3 + 1);
	double pll = alt ? mhz * 1.2 : mhz;
	uint32_t word = (uint32_t)llround((pll / (0.75 * (int)rtc_clk_xtal_freq_get()) - 32.0) * 65536.0);
	specLutWrite(idx * 3 + 1, (w1 & 0xff000000u) | (word & 0x00ffffffu));
	if (cached) specLutWrite(idx * 3, specCap[slot]);
	for (int i = 0; i < (cached ? 1 : 12); i++) set_chan_freq_sw_start((uint8_t)idx, 0, 0);
	bool ok = !(ram_chip_i2c_readReg(0x62, 1, 7) & 0x30);
	phy_dis_hw_set_freq();
	specCap[slot] = specLutRead(idx * 3);
	specCapMhz[slot] = ok ? mhz : 0;
	specLutWrite(idx * 3, w0);
	specLutWrite(idx * 3 + 1, w1);
	return ok;
}

// Tune to a hop centre and record SPEC_RAW_SAMPLES words into specRawMem. Returns false if the
// engine didn't finish, reported the wrong word count, or didn't write the first/last word.
static IRAM_ATTR bool specRawCapture(int hopMhz) {
	if (!specTuneCal(hopMhz)) return false;
	specRawRadioPrep();
	ets_delay_us(20);

	specRawMem[0] = 0xa55aa55au;
	specRawMem[SPEC_RAW_SAMPLES - 1] = 0xa55aa55au;

	const uint32_t adcPrev = DPORT_REG_READ(0x3ff460a0u) & (BIT(9) | BIT(8));
	DPORT_REG_WRITE(0x3ff460a0u, DPORT_REG_READ(0x3ff460a0u) | (BIT(9) | BIT(8)));
	ets_delay_us(2);

	const uint32_t ctrl = SPEC_RAW_SAMPLES | BIT(31); // source 0 (I/Q), 80MS/s clock
	uint32_t result, status;
	portENTER_CRITICAL(&specDumpMux);
	const uint32_t owner = DPORT_REG_READ(DPORT_IRAM_DRAM_AHB_SEL_REG);
	const uint32_t bytes = REG_READ(0x60033dc4u);
	DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, (owner & ~DPORT_MAC_DUMP_MODE_M) | (3 << DPORT_MAC_DUMP_MODE_S));
	REG_WRITE(0x60033dc4u, 0x03020100);
	REG_WRITE(0x60033d90u, ctrl);
	REG_SET_BIT(0x60033d90u, BIT(19));
	REG_CLR_BIT(0x60033d90u, BIT(19));
	for (int t = 0; t < 2000 && !(REG_READ(0x60033d90u) & BIT(18)); t++) ets_delay_us(1);
	result = REG_READ(0x60033d90u);
	status = REG_READ(0x60033d94u);
	REG_WRITE(0x60033d90u, 0);
	ets_delay_us(10);
	DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, owner);
	REG_WRITE(0x60033dc4u, bytes);
	portEXIT_CRITICAL(&specDumpMux);

	DPORT_REG_WRITE(0x3ff460a0u, (DPORT_REG_READ(0x3ff460a0u) & ~(BIT(9) | BIT(8))) | adcPrev);

	return (result & BIT(18)) && (status & 0x7fff) == SPEC_RAW_SAMPLES &&
	       specRawMem[0] != 0xa55aa55au && specRawMem[SPEC_RAW_SAMPLES - 1] != 0xa55aa55au;
}

// Set once by init_spectrumTask()'s entry sequence (via specRawMemoryOk()); the
// memory layout check never changes at runtime so it only needs doing once ever,
// unlike the hop/bin tables below which are rebuilt on every entry since the
// user can change the freq range between sessions.
bool specMemOk = false;

static bool specHopBlank(int hop, const int32_t *out) {
	bool owns = false;
	for (int i = 0; i < SPEC_BINS; i++) {
		if (specOwner[i] != hop) continue;
		if (out[i] > 1) return false;
		owns = true;
	}
	return owns;
}

#define SPEC_PROFILE 1
static uint32_t specProfWaitUs, specProfCapUs, specProfProcUs, specProfSweepUs, specProfSweeps;
static volatile uint32_t specProfDrawUs, specProfDrawMaxUs, specProfDraws;

static void specProfReport() {
	static uint32_t last = 0;
	uint32_t now = micros();
	uint32_t span = now - last;
	if (span < 1000000 || !specProfSweeps) return;
	float n = specProfSweeps * 1000.0f;
	float d = specProfDraws ? specProfDraws * 1000.0f : 1.0f;
	Serial.printf("sweep %.1f/s %.2fms (wait %.2f cap %.2f fft %.2f) draw %.1f/s %.2fms max %.2fms\n",
	              specProfSweeps * 1e6f / span, specProfSweepUs / n, specProfWaitUs / n, specProfCapUs / n, specProfProcUs / n,
	              specProfDraws * 1e6f / span, specProfDrawUs / d, specProfDrawMaxUs / 1000.0f);
	specProfWaitUs = specProfCapUs = specProfProcUs = specProfSweepUs = specProfSweeps = 0;
	specProfDrawUs = specProfDrawMaxUs = specProfDraws = 0;
	last = now;
}

#define SPEC_MAX_HOLD 0
#if SPEC_MAX_HOLD
static int32_t specHold[SPEC_BINS_MAX];
static int32_t specFrame[SPEC_BINS_MAX];
static bool specHoldFresh = false;
static portMUX_TYPE specHoldMux = portMUX_INITIALIZER_UNLOCKED;
#endif

static void specHoldReset() {
#if SPEC_MAX_HOLD
	portENTER_CRITICAL(&specHoldMux);
	specHoldFresh = false;
	portEXIT_CRITICAL(&specHoldMux);
#endif
}

static bool specLineEmaInit = false;

static int specFloorCompare(const void *a, const void *b) {
	float x = *(const float *)a, y = *(const float *)b;
	return x < y ? -1 : x > y ? 1 : 0;
}

static void specRunFloorCal() {
	specFloorCalRequested = false;
	specFloorCalAbort = false;
	if (!specMemOk) return;
	float *acc = (float *)heap_caps_malloc(2 * SPEC_FFT_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!acc) return;
	float *sorted = acc + SPEC_FFT_MAX;
	float level[SPEC_FLOOR_POINTS];
	float shapeSum[SPEC_FLOOR_SHAPE] = {0};
	int shapeCount[SPEC_FLOOR_SHAPE] = {0};
	uint32_t start = millis();
	for (int p = 0; p < SPEC_FLOOR_POINTS; p++) {
		if (specFloorCalAbort || menuIndex != 4) {
			Serial.println("floor cal aborted");
			free(acc);
			return;
		}
		int mhz = SPEC_LO_MIN_MHZ + p * SPEC_FLOOR_STEP_MHZ;
		for (int k = 0; k < specFftN; k++) acc[k] = 0.0f;
		int blocks = 0;
		for (int r = 0; r < SPEC_FLOOR_CAPTURES; r++) {
			xSemaphoreTake(drawSemaphore, portMAX_DELAY);
			bool captured = specRawCapture(mhz);
			xSemaphoreGive(drawSemaphore);
			if (!captured) continue;
			int64_t sumRe = 0, sumIm = 0;
			for (int j = 0; j < SPEC_RAW_SAMPLES; j++) {
				int32_t re, im;
				specRawSample(specRawMem[j], re, im);
				sumRe += re;
				sumIm += im;
			}
			float meanRe = (float)sumRe / SPEC_RAW_SAMPLES;
			float meanIm = (float)sumIm / SPEC_RAW_SAMPLES;
			for (int seg = 0; seg < SPEC_RAW_SAMPLES / specFftN; seg++) {
				for (int j = 0; j < specFftN; j++) {
					int32_t re, im;
					specRawSample(specRawMem[seg * specFftN + j], re, im);
					specRe[specRev[j]] = ((float)re - meanRe) * specWin[j];
					specIm[specRev[j]] = ((float)im - meanIm) * specWin[j];
				}
				specRawFft();
				for (int k = 0; k < specFftN; k++) acc[k] += specRe[k] * specRe[k] + specIm[k] * specIm[k];
				blocks++;
			}
		}
		int count = 0;
		int reach = (int)(8.0f * specBinsPerMhz);
		for (int k = -reach; k <= reach; k++)
			if (abs(k) > SPEC_DC_MASK_BINS) sorted[count++] = acc[k & (specFftN - 1)];
		qsort(sorted, count, sizeof(float), specFloorCompare);
		float median = blocks && count ? sorted[count / 2] : 0.0f;
		level[p] = blocks ? median / blocks * specPowNorm * specBinsPerMhz : 0.0f;
		if (median > 0.0f && mhz >= 2178) {
			for (int k = -reach; k <= reach; k++) {
				float off = k / specBinsPerMhz;
				float spur = fabsf(remainderf(mhz + off, SPEC_SPUR_STEP_MHZ));
				if (abs(k) <= SPEC_DC_MASK_BINS || spur < 1.0f) continue;
				int o = constrain((int)lroundf(off) + SPEC_FLOOR_SHAPE / 2, 0, SPEC_FLOOR_SHAPE - 1);
				shapeSum[o] += acc[k & (specFftN - 1)] / median;
				shapeCount[o]++;
			}
		}
		delay(1);
	}
	free(acc);
	if (specFloorCalAbort) return;
	memcpy(specFloor, level, sizeof(specFloor));
	float total = 0.0f;
	for (int o = 0; o < SPEC_FLOOR_SHAPE; o++) specFloorShape[o] = shapeCount[o] ? shapeSum[o] / shapeCount[o] : 0.0f;
	const int mid = SPEC_FLOOR_SHAPE / 2;
	if (!shapeCount[mid]) specFloorShape[mid] = 0.5f * (specFloorShape[mid - 1] + specFloorShape[mid + 1]);
	for (int o = 0; o < SPEC_FLOOR_SHAPE; o++) total += specFloorShape[o];
	for (int o = 0; o < SPEC_FLOOR_SHAPE && total > 0.0f; o++) specFloorShape[o] *= SPEC_FLOOR_SHAPE / total;
	float top[5];
	for (int i = 0; i < 5; i++) top[i] = specFloor[SPEC_FLOOR_POINTS - 1 - i];
	qsort(top, 5, sizeof(float), specFloorCompare);
	specFloorRef = top[2];
	specFloorDone = specFloorRef > 0.0f;
	if (specFloorDone) specFloorSave();
	for (int p = 0; p < SPEC_FLOOR_POINTS; p++)
		Serial.printf("floor %d MHz: %.4f\n", SPEC_LO_MIN_MHZ + p * SPEC_FLOOR_STEP_MHZ, specFloor[p]);
	Serial.printf("floor cal %u ms, ref %.4f\n", (unsigned)(millis() - start), specFloorRef);
	specLineEmaInit = false;
	specHoldReset();
}

void spectrumSweepOnce() {
	uint32_t sweepStart = micros();
	int writeIdx = 1 - specActiveBuf;
	int32_t *out = spectrumPowerBuf[writeIdx];
	for (int h = 0; h < specHopCount; h++) {
		bool ok = false;
		for (int t = 0; specMemOk && !ok && t < 3; t++) {
			if (t) specRawRadioPrep();
			uint32_t t0 = micros();
			xSemaphoreTake(drawSemaphore, portMAX_DELAY);
			uint32_t t1 = micros();
			bool captured = specRawCapture(specHopMhz[h]);
			uint32_t t2 = micros();
			xSemaphoreGive(drawSemaphore);
			specProfWaitUs += t1 - t0;
			specProfCapUs += t2 - t1;
			if (!captured) continue;
			uint32_t t3 = micros();
			specRawProcess(specRawMem, h, out);
			specProfProcUs += micros() - t3;
			ok = !specHopBlank(h, out);
		}
		if (!ok) {
			// failed capture reads as zeros, which the entry sequence treats as "radio not up" and retries
			for (int i = 0; i < SPEC_BINS; i++)
				if (specOwner[i] == h) out[i] = specBufActive ? spectrumPowerBuf[specActiveBuf][i] : 0;
		}
	}
	specActiveBuf = writeIdx;
#if SPEC_MAX_HOLD
	portENTER_CRITICAL(&specHoldMux);
	for (int i = 0; i < SPEC_BINS; i++)
		if (!specHoldFresh || out[i] > specHold[i]) specHold[i] = out[i];
	specHoldFresh = true;
	portEXIT_CRITICAL(&specHoldMux);
#endif
	specProfSweepUs += micros() - sweepStart;
	specProfSweeps++;
#if SPEC_PROFILE
	specProfReport();
#endif
}

inline uint8_t specLerp8(int x, int x0, int y0, int x1, int y1) {
    if (x <= x0) return y0;
    if (x >= x1) return y1;
    return (uint8_t)(y0 + (int32_t)(y1 - y0) * (x - x0) / (x1 - x0));
}

// Multi-stop gradient control points (index -> RGB888), evaluated with specLerp8()
// per channel between whichever two stops bracket a given index. Replaces the old
// ad hoc per-channel breakpoints, which had a discontinuity at i=50 (blue jumped
// 130->106) and a long flat b=0 plateau across i=180..225 -- right where the red
// channel is already near-maxed (clamped at 255 from i>=190) and green is still
// climbing, which is exactly what reads as a long, ugly stretch of solid orange.
// Typical noise-floor readings land in that index range because of the floor/top
// gamma stretch below, so most of the waterfall ended up orange instead of a varied
// blue->green->yellow->white sweep. Tune colors here by editing the stops.
struct SpecColorStop { uint8_t idx, r, g, b; };
static const SpecColorStop SPEC_WATERFALL_STOPS[] = {
	{0,     0,   0,  20}, // near-black / faint navy noise floor
	{60,    0,  60, 140}, // deep blue
	{120,   0, 170, 120}, // teal/green
	{170, 230, 200,   0}, // yellow
	{215, 255,  90,   0}, // brief orange-red (short transition, not a long plateau)
	{255, 255, 255, 255}, // white, full-scale signal
};

void initSpecWaterfallPalette() {
    if (specWaterfallPaletteInit) return;
    specWaterfallPaletteInit = true;
    for (int i = 0; i < 256; i++) {
        int seg = 0;
        while (seg < 4 && i > SPEC_WATERFALL_STOPS[seg + 1].idx) seg++;
        const SpecColorStop &a = SPEC_WATERFALL_STOPS[seg];
        const SpecColorStop &c = SPEC_WATERFALL_STOPS[seg + 1];
        uint8_t r = specLerp8(i, a.idx, a.r, c.idx, c.r);
        uint8_t g = specLerp8(i, a.idx, a.g, c.idx, c.g);
        uint8_t b = specLerp8(i, a.idx, a.b, c.idx, c.b);
        uint16_t packed = tft.color565(r, g, b);
        specWaterfallPalette[i] = (packed >> 8) | (packed << 8);
    }
}

#define SPEC_SCALE_FLOOR 0.0f
#define SPEC_SCALE_CEIL 483.0f
#define SPEC_LOG_OFFSET 10.0f      // used by the LINE trace only now (spectrumScaleLine below) -- left
                                     // untouched so its already-tuned noise-floor feel doesn't shift
#define SPEC_COLOR_LOG_OFFSET 30.0f // waterfall-color-only offset, bigger than the line's. With offset=10,
                                     // raw=0->1 was already a disproportionately large step in log-space,
                                     // and the old base GAMMA=0.35 stage then amplified that single-unit
                                     // step into ~27% of full brightness -- i.e. the very first raw unit
                                     // above squelch already looked like a real signal, with no true
                                     // quiet/dark band at all. A bigger offset shrinks that first step.
#define SPEC_SCALE_TOP_START 0.6f  // fraction (post floor-stretch) above which the extra top-stretch applies
#define SPEC_SCALE_TOP_GAMMA 1.8f  // >1 spreads [TOP_START,1] apart
#define SPEC_SCALE_FLOOR_END 0.30f // fraction (of the plain log-normalized value) below which the
                                     // floor-stretch applies
#define SPEC_SCALE_FLOOR_GAMMA 0.5f // <1 spreads [0,FLOOR_END] apart so tiny noise-floor jitter (a few raw
                                     // units of difference between bins) still separates into visibly
                                     // different colors instead of bunching into one flat color -- but mild
                                     // (0.5, not the old 0.05). This now runs as the ONLY lift stage (the
                                     // separate base SPEC_SCALE_GAMMA=0.35 pre-stage was removed): the two
                                     // were compounding, and 0.05 applied on top of an already-gamma'd value
                                     // saturated almost instantly -- by raw=1 the output was already ~index
                                     // 88/255, i.e. everything except literal silence looked like a decent
                                     // signal. One milder stage spreads the quiet range out smoothly instead.
#define SPEC_SQUELCH 0             // raw power subtracted before scaling, floored at 0 -- suppresses
                                    // near-zero jitter that gamma<1 would blow up, while still letting
                                    // real variation above the threshold show through (not a hard clamp)
inline uint8_t spectrumScale(int32_t raw) {
    float v = max((float)raw - SPEC_SQUELCH, SPEC_SCALE_FLOOR);
    float log_min = log(SPEC_SCALE_FLOOR + SPEC_COLOR_LOG_OFFSET);
    float log_max = log(SPEC_SCALE_CEIL + SPEC_COLOR_LOG_OFFSET);
    float scaled = (log(v + SPEC_COLOR_LOG_OFFSET) - log_min) / (log_max - log_min);
    if (scaled < SPEC_SCALE_FLOOR_END) {
        float t = scaled / SPEC_SCALE_FLOOR_END;
        t = powf(t, SPEC_SCALE_FLOOR_GAMMA);
        scaled = t * SPEC_SCALE_FLOOR_END;
    } else if (scaled > SPEC_SCALE_TOP_START) {
        float t = (scaled - SPEC_SCALE_TOP_START) / (1.0f - SPEC_SCALE_TOP_START);
        t = powf(t, SPEC_SCALE_TOP_GAMMA);
        scaled = SPEC_SCALE_TOP_START + t * (1.0f - SPEC_SCALE_TOP_START);
    }
    return (uint8_t)constrain((int)(scaled * 255.0f + 0.5f), 0, 255);
}

// Separate scale for the EMA line trace -- decoupled from the waterfall color scale so
// tuning "how easily it paints white" (SPEC_SCALE_CEIL/TOP_GAMMA above) doesn't also
// determine how easily the line reaches the top of the plot. CEIL matched to measured
// close-range peak raw values (~450-483) so a genuine strong signal actually hits y=0;
// TOP_GAMMA kept mild since a high exponent collapses t toward 0 for all but near-1 inputs,
// flattening the line into a plateau well below the top instead of letting it climb smoothly.
#define SPEC_LINE_SCALE_CEIL 483.0f
#define SPEC_LINE_SCALE_TOP_START 0.6f
#define SPEC_LINE_SCALE_TOP_GAMMA 1.2f
// Line keeps its own gentle floor treatment too -- the color-scale floor constants above
// (GAMMA 0.45 / FLOOR_END 0.28 / FLOOR_GAMMA 0.1) are tuned to lift noise floor color out of
// near-black, but applying that same lift to the line's Y-position makes the noise floor
// visibly climb up the plot. These stay close to the original mild values so the line sits
// low and flat for true noise floor while the color still shows it.
#define SPEC_LINE_SCALE_GAMMA 0.75f
#define SPEC_LINE_SCALE_FLOOR_END 0.15f
#define SPEC_LINE_SCALE_FLOOR_GAMMA 0.2f

inline uint8_t spectrumScaleLine(int32_t raw) {
    float v = max((float)raw - SPEC_SQUELCH, SPEC_SCALE_FLOOR);
    float log_min = log(SPEC_SCALE_FLOOR + SPEC_LOG_OFFSET);
    float log_max = log(SPEC_LINE_SCALE_CEIL + SPEC_LOG_OFFSET);
    float scaled = (log(v + SPEC_LOG_OFFSET) - log_min) / (log_max - log_min);
    scaled = powf(scaled, SPEC_LINE_SCALE_GAMMA);
    if (scaled < SPEC_LINE_SCALE_FLOOR_END) {
        float t = scaled / SPEC_LINE_SCALE_FLOOR_END;
        t = powf(t, SPEC_LINE_SCALE_FLOOR_GAMMA);
        scaled = t * SPEC_LINE_SCALE_FLOOR_END;
    } else if (scaled > SPEC_LINE_SCALE_TOP_START) {
        float t = (scaled - SPEC_LINE_SCALE_TOP_START) / (1.0f - SPEC_LINE_SCALE_TOP_START);
        t = powf(t, SPEC_LINE_SCALE_TOP_GAMMA);
        scaled = SPEC_LINE_SCALE_TOP_START + t * (1.0f - SPEC_LINE_SCALE_TOP_START);
    }
    return (uint8_t)constrain((int)(scaled * 255.0f + 0.5f), 0, 255);
}

#ifdef SPEC_CHANNEL_DETECT
#define SPEC_DOMBOX_IDX 4
#endif
#define SPEC_40MHZ_IDX 8
#define SPEC_80MHZ_IDX 9
#define SPEC_40MHZ_COLOR 0xD29A
#define SPEC_80MHZ_COLOR 0xA1D4
// same color issue with the waterfall LOL, since there isnt a lot, imma adjust this by hand
static uint16_t specLinePalette[] = {
	(uint16_t)((TFT_BLACK >> 8) | (TFT_BLACK << 8)),
	(uint16_t)((TFT_WHITE >> 8) | (TFT_WHITE << 8)),
	(uint16_t)((TFT_DARKGREY >> 8) | (TFT_DARKGREY << 8)),
	(uint16_t)((TFT_YELLOW >> 8) | (TFT_YELLOW << 8)),
	(uint16_t)((TFT_GREEN >> 8) | (TFT_GREEN << 8)),
	(uint16_t)((TFT_RED >> 8) | (TFT_RED << 8)),
	(uint16_t)((TFT_GOLD >> 8) | (TFT_GOLD << 8)),
	(uint16_t)((TFT_CYAN >> 8) | (TFT_CYAN << 8)),
	(uint16_t)((SPEC_40MHZ_COLOR >> 8) | (SPEC_40MHZ_COLOR << 8)),
	(uint16_t)((SPEC_80MHZ_COLOR >> 8) | (SPEC_80MHZ_COLOR << 8)),
};

// Was a fixed table of 13 pixel positions, valid only for the old fixed
// 2400MHz-start/3px-per-MHz range. Each WiFi channel 1-13 sits at 2407+5*ch
// MHz regardless of range; this maps that to a pixel column for whatever
// range/zoom is currently active, returning -1 if the channel falls outside
// the currently-displayed span (callers skip drawing that tick).
static inline int specFreqX(int mhz10) {
	int d = mhz10 - (int)specStartMhz * 10;
	if (d < 0) return -1;
	int x = d * SPEC_BINS / ((int)specSpanMhz * 10);
	return x < SPEC_SPRITE_W ? x : -1;
}

static inline int specChannelTickX(int ch) {
	return specFreqX((2407 + 5 * ch) * 10);
}

static inline int specLteMarkX(int i) {
	return specFreqX(specLteMarks10[i]);
}

#define SPEC_EMA_ALPHA 0.25f
static float *specLineEma;
static int32_t *specLineSmoothed;

static void specAllocPsramBuffers() {
	if (specRe) return;
	specWaterfallPalette = (uint16_t*)heap_caps_malloc(256 * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specRe = (float*)heap_caps_malloc(SPEC_FFT_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specIm = (float*)heap_caps_malloc(SPEC_FFT_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specWin = (float*)heap_caps_malloc(SPEC_FFT_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specCos = (float*)heap_caps_malloc((SPEC_FFT_MAX / 2) * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specSin = (float*)heap_caps_malloc((SPEC_FFT_MAX / 2) * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specRev = (uint16_t*)heap_caps_malloc(SPEC_FFT_MAX * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specOwner = (uint8_t*)heap_caps_malloc(SPEC_BINS_MAX * sizeof(uint8_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specColLo = (int16_t*)heap_caps_malloc(SPEC_BINS_MAX * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specColHi = (int16_t*)heap_caps_malloc(SPEC_BINS_MAX * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specBest = (float*)heap_caps_malloc(SPEC_BINS_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specLineEma = (float*)heap_caps_malloc(SPEC_BINS_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specLineSmoothed = (int32_t*)heap_caps_malloc(SPEC_BINS_MAX * sizeof(int32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!specWaterfallPalette || !specRe || !specIm || !specWin || !specCos || !specSin || !specRev ||
	    !specOwner || !specColLo || !specColHi || !specBest || !specLineEma || !specLineSmoothed)
		DBG("spectrum: psram alloc for static buffers failed\n");
}

#ifdef SPEC_CHANNEL_DETECT
#define SPEC_NOISE_MARGIN 24     // bins must exceed (floor + this) to count as occupied
#define SPEC_MIN_SPAN_MHZ 10     // ignore spans narrower than this (noise spikes)
#define SPEC_HT40_MIN_MHZ 30     // spans this wide or more are classified HT40
#define SPEC_HT40_COHERENCE_TOL 30 // max power variation (max-min) allowed within a span to trust it as ONE HT40 signal

struct DominantChannelResult { int channel; bool ht40; bool valid; int spanLoMHz; int spanHiMHz; uint8_t strength; };

inline int specFreqToChannel(int freqMHz) {
	int ch = (int)roundf((freqMHz - 2407) / 5.0f);
	return constrain(ch, 1, 13);
}

#define SPEC_DOM_COMBINE_SWEEPS 3
static int32_t (*specDomHist)[SPEC_BINS_MAX];
static int specDomHistIdx = 0;
static int specDomHistCount = 0;
static int32_t *specDomCombined;

static void specAllocDomBuffers() {
	if (specDomHist) return;
	specDomHist = (int32_t(*)[SPEC_BINS_MAX])heap_caps_malloc(SPEC_DOM_COMBINE_SWEEPS * SPEC_BINS_MAX * sizeof(int32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	specDomCombined = (int32_t*)heap_caps_malloc(SPEC_BINS_MAX * sizeof(int32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!specDomHist || !specDomCombined) DBG("spectrum: psram alloc for dom-channel buffers failed\n");
}

inline void updateDomCombined(int32_t *smoothed) {
	for (int i = 0; i < (int)specSpanMhz; i++) specDomHist[specDomHistIdx][i] = smoothed[(2 * i + 1) * SPEC_BINS / (2 * (int)specSpanMhz)];
	specDomHistIdx = (specDomHistIdx + 1) % SPEC_DOM_COMBINE_SWEEPS;
	if (specDomHistCount < SPEC_DOM_COMBINE_SWEEPS) specDomHistCount++;
	for (int i = 0; i < (int)specSpanMhz; i++) {
		int32_t mx = specDomHist[0][i];
		for (int h = 1; h < specDomHistCount; h++) if (specDomHist[h][i] > mx) mx = specDomHist[h][i];
		specDomCombined[i] = mx;
	}
}

inline DominantChannelResult findDominantChannel(int32_t *smoothed) {
	DominantChannelResult r = {0, false, false, 0, 0, 0};

	int64_t total = 0;
	for (int b = 0; b < (int)specSpanMhz; b++) total += smoothed[b];
	int32_t mean = (int32_t)(total / (int)specSpanMhz);

	int bestStart = -1, bestLen = 0;
	int64_t bestEnergy = 0;
	int runStart = -1;
	for (int b = 0; b <= (int)specSpanMhz; b++) {
		bool occupied = (b < (int)specSpanMhz) && (smoothed[b] > mean + SPEC_NOISE_MARGIN);
		if (occupied) {
			if (runStart < 0) runStart = b;
		} else if (runStart >= 0) {
			int len = b - runStart;
			int64_t energy = 0;
			for (int k = runStart; k < b; k++) energy += smoothed[k];
			if (len > bestLen || (len == bestLen && energy > bestEnergy)) {
				bestStart = runStart;
				bestLen = len;
				bestEnergy = energy;
			}
			runStart = -1;
		}
	}

	if (bestStart < 0 || bestLen < SPEC_MIN_SPAN_MHZ) return r;

	int spanLoMHz = specStartMhz + bestStart;
	int spanHiMHz = specStartMhz + bestStart + bestLen;
	int widthMHz = spanHiMHz - spanLoMHz;
	bool wideEnough = widthMHz >= SPEC_HT40_MIN_MHZ;

	bool ht40 = false;
	int primaryCenterMHz;

	if (wideEnough) {
		int midMHz = (spanLoMHz + spanHiMHz) / 2;
		int loStart = bestStart, loEnd = midMHz - specStartMhz;
		int hiStart = midMHz - specStartMhz, hiEnd = bestStart + bestLen;

		auto halfCoherent = [&](int s, int e) {
			s = max(s, 0); e = min(e, (int)specSpanMhz);
			if (e <= s) return true;
			int32_t mn = smoothed[s], mx = smoothed[s];
			for (int k = s + 1; k < e; k++) {
				if (smoothed[k] < mn) mn = smoothed[k];
				if (smoothed[k] > mx) mx = smoothed[k];
			}
			return (mx - mn) <= SPEC_HT40_COHERENCE_TOL;
		};
		ht40 = halfCoherent(loStart, loEnd) && halfCoherent(hiStart, hiEnd);

		if (ht40) {
			int64_t loEnergy = 0, hiEnergy = 0;
			for (int k = loStart; k < loEnd && k < (int)specSpanMhz; k++) if (k >= 0) loEnergy += smoothed[k];
			for (int k = hiStart; k < hiEnd && k < (int)specSpanMhz; k++) if (k >= 0) hiEnergy += smoothed[k];
			if (loEnergy >= hiEnergy) {
				primaryCenterMHz = (spanLoMHz + midMHz) / 2;
			} else {
				primaryCenterMHz = (midMHz + spanHiMHz) / 2;
			}
		} else {
			int winLen = min(20, bestLen);
			int64_t bestWinEnergy = -1;
			int bestWinStart = bestStart;
			for (int s = bestStart; s <= bestStart + bestLen - winLen; s++) {
				int64_t e2 = 0;
				for (int k = s; k < s + winLen; k++) e2 += smoothed[k];
				if (e2 > bestWinEnergy) { bestWinEnergy = e2; bestWinStart = s; }
			}
			primaryCenterMHz = specStartMhz + bestWinStart + winLen / 2;
		}
	} else {
		primaryCenterMHz = (spanLoMHz + spanHiMHz) / 2;
	}

	int64_t scaledSum = 0;
	for (int k = bestStart; k < bestStart + bestLen; k++) scaledSum += spectrumScale(smoothed[k]);
	uint8_t strength = (uint8_t)(scaledSum / bestLen);

	r.channel = specFreqToChannel(primaryCenterMHz);
	r.ht40 = ht40;
	r.valid = true;
	r.spanLoMHz = spanLoMHz;
	r.spanHiMHz = spanHiMHz;
	r.strength = strength;
	return r;
}

#define SPEC_CHANNEL_HOLD_FRAMES 2   // frames of agreement before the channel number updates
#define SPEC_HT40_HOLD_FRAMES 40     // ~2s at 20Hz -- how long an HT40 sighting keeps the flag up
static DominantChannelResult specDomDisplayed = {0, false, false, 0, 0, 0};
static DominantChannelResult specDomCandidate = {0, false, false, 0, 0, 0};
static int specDomCandidateStreak = 0;
static int specHt40FramesSinceSeen = SPEC_HT40_HOLD_FRAMES;

inline DominantChannelResult stableDominantChannel(int32_t *smoothed) {
	updateDomCombined(smoothed);
	DominantChannelResult cur = findDominantChannel(specDomCombined);
	if (!cur.valid) {
		specDomCandidateStreak = 0;
		if (specHt40FramesSinceSeen < SPEC_HT40_HOLD_FRAMES) specHt40FramesSinceSeen++;
		else specDomDisplayed.ht40 = false;
		return specDomDisplayed;
	}

	if (cur.channel == specDomCandidate.channel) {
		specDomCandidateStreak++;
	} else {
		specDomCandidate = cur;
		specDomCandidateStreak = 1;
	}
	if (specDomCandidateStreak >= SPEC_CHANNEL_HOLD_FRAMES) {
		specDomDisplayed.channel = specDomCandidate.channel;
		specDomDisplayed.valid = true;
	}

	if (cur.ht40) {
		specDomDisplayed.ht40 = true;
		specHt40FramesSinceSeen = 0;
	} else if (specHt40FramesSinceSeen < SPEC_HT40_HOLD_FRAMES) {
		specHt40FramesSinceSeen++;
	} else {
		specDomDisplayed.ht40 = false;
	}

	specDomDisplayed.spanLoMHz = cur.spanLoMHz;
	specDomDisplayed.spanHiMHz = cur.spanHiMHz;
	specDomDisplayed.strength = cur.strength;
	return specDomDisplayed;
}
#endif

void drawSpectrum() {
	if (!specBuf || !specChunkBuf) return;
	uint32_t drawStart = micros();
	initSpecWaterfallPalette();

	memset(specBuf, 0, SPEC_SPRITE_W * SPEC_BUF_H);

#if SPEC_MAX_HOLD
	portENTER_CRITICAL(&specHoldMux);
	if (specHoldFresh) memcpy(specFrame, specHold, sizeof(specFrame));
	specHoldFresh = false;
	portEXIT_CRITICAL(&specHoldMux);
	int32_t *spectrumPower = specFrame;
#else
	int32_t *spectrumPower = spectrumPowerBuf[specActiveBuf];
#endif

	for (int i = 0; i < SPEC_BINS; i++) {
		if (!specLineEmaInit) specLineEma[i] = (float)spectrumPower[i];
		else specLineEma[i] += SPEC_EMA_ALPHA * ((float)spectrumPower[i] - specLineEma[i]);
		specLineSmoothed[i] = (int32_t)(specLineEma[i] + 0.5f);
	}
	specLineEmaInit = true;

#ifdef SPEC_CHANNEL_DETECT
	DominantChannelResult dom = stableDominantChannel(specLineSmoothed);
#endif

	int plotBottom = SPEC_PLOT_TOP + SPEC_PLOT_H;

	auto yFor = [&](int32_t v) { return plotBottom - (spectrumScaleLine(v) * SPEC_PLOT_H / 255); };

	auto plotPixel = [&](int x, int y) {
		if (x < 0 || x >= SPEC_SPRITE_W || y < SPEC_PLOT_TOP || y > plotBottom) return;
		specBuf[y * SPEC_SPRITE_W + x] = 1;
	};
	auto plotLine = [&](int x0, int y0, int x1, int y1) {
		int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
		int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
		int err = dx + dy;
		while (true) {
			plotPixel(x0, y0);
			if (x0 == x1 && y0 == y1) break;
			int e2 = 2 * err;
			if (e2 >= dy) { err += dy; x0 += sx; }
			if (e2 <= dx) { err += dx; y0 += sy; }
		}
	};

	int prevX = 0;
	int prevY = yFor(specLineSmoothed[0]);
	for (int i = 0; i < SPEC_BINS; i++) {
		int x = i;
		int y = yFor(specLineSmoothed[i]);
		plotLine(prevX, prevY, x, y);
		prevX = x;
		prevY = y;
	}

	for (int x = 0; x < SPEC_SPRITE_W; x++) specBuf[SPEC_SEP_Y * SPEC_SPRITE_W + x] = 1;

	int tickStep = specSpanMhz <= 20 ? 1 : specSpanMhz <= 40 ? 2 : specSpanMhz <= 80 ? 5 : 10;
	int majorStep = specSpanMhz <= 10 ? 2 : specSpanMhz <= 20 ? 5 : specSpanMhz <= 80 ? 10 : 20;
	for (int f = (specStartMhz + tickStep - 1) / tickStep * tickStep; f < specStartMhz + specSpanMhz; f += tickStep) {
		int x = specFreqX(f * 10);
		if (x < 0) continue;
		int len = f % majorStep ? 1 : 2;
		for (int y = SPEC_SEP_Y - len; y < SPEC_SEP_Y; y++) specBuf[y * SPEC_SPRITE_W + x] = 1;
	}
	for (int c = 1; c <= 13; c++) {
		int x = specChannelTickX(c);
		if (x < 0) continue;
		for (int y = SPEC_TICK_TOP; y < SPEC_SEP_Y; y++) specBuf[y * SPEC_SPRITE_W + x] = 1;
	}
	for (int i = 0; i < 8; i++) {
		int x = specLteMarkX(i);
		if (x < 0) continue;
		for (int y = SPEC_TICK_TOP; y < SPEC_SEP_Y; y++) specBuf[y * SPEC_SPRITE_W + x] = 1;
	}
	for (int f = ((int)specStartMhz + 39) / 40 * 40; f < specStartMhz + specSpanMhz; f += 40) {
		int x = specFreqX(f * 10);
		if (x < 0) continue;
		uint8_t markerColor = f % 80 == 0 ? SPEC_80MHZ_IDX : SPEC_40MHZ_IDX;
		for (int y = SPEC_TICK_TOP; y < SPEC_SEP_Y; y++) specBuf[y * SPEC_SPRITE_W + x] = markerColor;
	}

#ifdef SPEC_CHANNEL_DETECT
	#define SPEC_DOMBOX_Y (SPEC_LABEL_TOP + SPEC_LABEL_H)
	#define SPEC_DOMBOX_CAP_H 4
	if (dom.spanHiMHz > dom.spanLoMHz) {
		int xLo = (dom.spanLoMHz - specStartMhz) * SPEC_BINS / specSpanMhz;
		int xHi = (dom.spanHiMHz - specStartMhz) * SPEC_BINS / specSpanMhz;
		xLo = constrain(xLo, 0, SPEC_SPRITE_W - 1);
		xHi = constrain(xHi, 0, SPEC_SPRITE_W - 1);
		for (int x = xLo; x <= xHi; x++) specBuf[SPEC_DOMBOX_Y * SPEC_SPRITE_W + x] = SPEC_DOMBOX_IDX;
		for (int y = SPEC_DOMBOX_Y; y < SPEC_DOMBOX_Y + SPEC_DOMBOX_CAP_H; y++) {
			specBuf[y * SPEC_SPRITE_W + xLo] = SPEC_DOMBOX_IDX;
			specBuf[y * SPEC_SPRITE_W + xHi] = SPEC_DOMBOX_IDX;
		}
	}
#endif

	{
		const int barW = 100, barH = 8, barX = SPEC_SPRITE_W - barW;
		const int inner = barW - 4;
		const int total = SPEC_RANGE_MAX_MHZ - SPEC_RANGE_MIN_MHZ;
		auto fill = [&](int x0, int y0, int w, int h, uint8_t c) {
			for (int y = y0; y < y0 + h; y++)
				for (int x = x0; x < x0 + w; x++) specBuf[y * SPEC_SPRITE_W + barX + x] = c;
		};
		fill(0, 0, barW, barH, 0);
		for (int x = 0; x < inner; x++) {
			int f = SPEC_RANGE_MIN_MHZ + (2 * x + 1) * total / (2 * inner);
			fill(2 + x, 3, 1, 2, f <= 1880 ? 5 : (f >= 2110 && f <= 2170) ? 6 : (f >= 2400 && f <= 2483) ? 4 : f >= 2496 ? 7 : 2);
		}
		fill(0, 0, 2, barH, 1);
		fill(barW - 2, 0, 2, barH, 1);
		for (int y = 0; y < barH; y += barH - 2) {
			fill(2, y, 2, 2, 1);
			fill(barW - 4, y, 2, 2, 1);
		}
		int span = specSpanMhz;
		int travel = total - span;
		int curW = constrain((span * inner + total / 2) / total, 3, inner);
		int offset = constrain((int)specStartMhz - SPEC_RANGE_MIN_MHZ, 0, travel);
		int curX = (offset * (inner - curW) + travel / 2) / travel;
		fill(2 + curX, 1, curW, barH - 2, 1);
	}

	tft.pushImage(0, 0, SPEC_SPRITE_W, SPEC_BUF_H, specBuf, true, specLinePalette);

	tft.setCursor(0, 0);
	tft.setTextColor(TFT_WHITE, TFT_BLACK);
	int viewEnd = specStartMhz + specSpanMhz;
	const char *band = specStartMhz < 1880 ? "B3" : (specStartMhz < 2170 && viewEnd >= 2110) ? "B1" : (viewEnd > 2496 && specStartMhz + specSpanMhz / 2 > 2483) ? "B41" : (specStartMhz < 2483 && viewEnd > 2400) ? "WiFi" : "--";
	tft.printf("St:%u Sp:%u Bd:%s", specStartMhz, specSpanMhz, band);
#ifdef SPEC_CHANNEL_DETECT
	if (dom.valid) tft.printf(" Ch%d %s %d%%", dom.channel, dom.ht40 ? "HT40" : "HT20", (dom.strength * 100) / 255);
	else tft.print(" Ch-- --");
#endif

	tft.fillRect(0, SPEC_BIG_TOP, SPEC_SPRITE_W, SPEC_BIG_H + SPEC_LABEL_H, TFT_BLACK);
	static const uint16_t bandEdges10[] = {18050, 18800, 19200, 19800, 21100, 21700, 24000, 24835, 24960};
	tft.setTextColor(TFT_WHITE, TFT_BLACK);
	tft.setTextSize(1);
	tft.setTextDatum(TC_DATUM);
	bool used[SPEC_BINS_MAX] = {false};
	auto tryLabel = [&](int x, const char *label) {
		int w = tft.textWidth(label);
		int left = constrain(x - w / 2, 0, SPEC_SPRITE_W - w);
		for (int k = max(left - 2, 0); k < min(left + w + 2, SPEC_SPRITE_W); k++)
			if (used[k]) return;
		for (int k = left; k < left + w; k++) used[k] = true;
		tft.drawString(label, left + w / 2, SPEC_LABEL_TOP);
	};
	char label[8];
	for (int f = (specStartMhz + 99) / 100 * 100; f < specStartMhz + specSpanMhz; f += 100) {
		int x = specFreqX(f * 10);
		snprintf(label, sizeof(label), "%d", f / 100);
		int w = tft.textWidth(label);
		tft.drawString(label, constrain(x - w / 2, 0, SPEC_SPRITE_W - w) + w / 2, SPEC_BIG_TOP);
		if (f % 40 == 0) tft.setTextColor(f % 80 == 0 ? SPEC_80MHZ_COLOR : SPEC_40MHZ_COLOR, TFT_BLACK);
		tryLabel(x, "00");
		tft.setTextColor(TFT_WHITE, TFT_BLACK);
	}
	static const struct { uint16_t mhz10; const char *name; } bands[] = {{18425, "LTE B3 DL"}, {19500, "LTE B1 UL"}, {21400, "LTE B1 DL"}, {24420, "WiFi"}, {25500, "LTE B41 TDD"}};
	tft.setTextColor(TFT_GOLD, TFT_BLACK);
	for (auto &b : bands) {
		int x = specFreqX(b.mhz10);
		if (x < 0) continue;
		int w = tft.textWidth(b.name);
		tft.drawString(b.name, constrain(x - w / 2, 0, SPEC_SPRITE_W - w) + w / 2, SPEC_BIG_TOP);
	}
	// the multiples of 40mhz(esp 80mhz) have large harmonics(probally crystal and apb bus)
	for (int f = ((int)specStartMhz + 39) / 40 * 40; f < specStartMhz + specSpanMhz; f += 40) {
		if (f >= 2400 && f <= 2472) continue;
		int x = specFreqX(f * 10);
		if (x < 0) continue;
		tft.setTextColor(f % 80 == 0 ? SPEC_80MHZ_COLOR : SPEC_40MHZ_COLOR, TFT_BLACK);
		snprintf(label, sizeof(label), "%02d", f % 100);
		tryLabel(x, label);
	}
	tft.setTextColor(TFT_WHITE, TFT_BLACK);
	for (int c = 1; c <= 13; c++) {
		int x = specChannelTickX(c);
		if (x < 0) continue;
		snprintf(label, sizeof(label), "%d", c);
		tryLabel(x, label);
	}
	for (int f = (specStartMhz + majorStep - 1) / majorStep * majorStep; f < specStartMhz + specSpanMhz; f += majorStep) {
		int x = specFreqX(f * 10);
		if (x < 0) continue;
		snprintf(label, sizeof(label), "%02d", f % 100);
		tryLabel(x, label);
	}
	for (uint16_t edge : bandEdges10) {
		int x = specFreqX(edge);
		if (x >= 0) tft.drawFastVLine(x, SPEC_BIG_TOP, SPEC_SEP_Y - SPEC_BIG_TOP, TFT_RED);
	}
	tft.setTextDatum(TL_DATUM);

	int newRowY = specScrollOneRow();

#if SPEC_PALETTE_TEST == 1
	static int specTestBandCounter = 0;
	int band = (specTestBandCounter++ / (SPEC_WF_ROWS / 5)) % 5;
	static const uint8_t testVals[5] = {0, 64, 128, 192, 255};
	uint8_t v = testVals[band];
	for (int i = 0; i < SPEC_SPRITE_W; i++) specChunkBuf[i] = v;
#elif SPEC_PALETTE_TEST == 2
	static int specTestBandCounter2 = 0;
	int band = (specTestBandCounter2++ / (SPEC_WF_ROWS / 3)) % 3;
	for (int i = 0; i < SPEC_SPRITE_W; i++) specChunkBuf[i] = band;
#else
	for (int i = 0; i < SPEC_BINS; i++) specChunkBuf[i] = spectrumScale(spectrumPower[i]);
#endif

#if SPEC_PALETTE_TEST == 2
	static uint16_t specPrimaryTestPalette[3];
	{
		uint16_t w;
		w = tft.color565(255, 0, 0); specPrimaryTestPalette[0] = (w >> 8) | (w << 8);
		w = tft.color565(0, 255, 0); specPrimaryTestPalette[1] = (w >> 8) | (w << 8);
		w = tft.color565(0, 0, 255); specPrimaryTestPalette[2] = (w >> 8) | (w << 8);
	}
	tft.pushImage(0, newRowY, SPEC_SPRITE_W, 1, specChunkBuf, true, specPrimaryTestPalette);
#else
	tft.pushImage(0, newRowY, SPEC_SPRITE_W, 1, specChunkBuf, true, specWaterfallPalette);
#endif
	uint32_t drawUs = micros() - drawStart;
	specProfDrawUs += drawUs;
	if (drawUs > specProfDrawMaxUs) specProfDrawMaxUs = drawUs;
	specProfDraws++;
}

inline bool specSweepAllZero() {
	int32_t *buf = spectrumPowerBuf[specActiveBuf];
	for (int i = 0; i < SPEC_BINS; i++) if (buf[i] != 0) return false;
	return true;
}

// specBufActive is the single source of truth for "is the hardware (rotation +
// VSCRDEF/VSCSAD scroll window + specBuf/specChunkBuf) actually configured for
// spectrum mode right now" -- it is owned entirely by this task and only ever
// flips at the END of a fully-completed entry or exit sequence, never at the
// start of one. display_draw() (display.h) compares it against menuIndex itself
// wanting spectrum mode and skips drawing on any mismatch.
//
// This matters because entering/exiting spectrum mode used to be driven from two
// uncoordinated places: this task (which does the real rotation/scroll/radio
// work, and only notices menuIndex changed on its next loop iteration -- up to
// 100ms later while idle) and touch.h, which sets menuIndex and calls
// display_draw() SYNCHRONOUSLY, immediately, from the touch task. That direct
// call used to allocate/free specBuf and draw right away, using whatever
// rotation/scroll state happened to still be set from the PREVIOUS mode --
// producing a garbled frame or two on every open/close. Gating purely on
// specBufActive (rather than menuIndex) makes those stray display_draw() calls
// harmless: they just skip the frame until this task has actually finished the
// transition, however many of them land in the meantime.
inline void restoreNormalDisplayHardware() {
	xSemaphoreTake(drawSemaphore, portMAX_DELAY);
	// Rotation must switch BEFORE reading tft.height() here -- rotation 4
	// (spectrum mode) and rotation 1/3 (normal mode) are different physical
	// orientations with different heights on this panel. The old ordering
	// captured height while still at rotation 4, then reset the hardware
	// VSCRDEF scroll region to that (wrong) height only after switching to
	// 1/3 -- leaving a scroll window sized for the wrong orientation applied
	// on top of normal mode, which is what produced the "wrong size, doesn't
	// cover the full screen" corruption after leaving spectrum mode.
	tft.setRotation(displayFlipped ? 1 : 3);
	uint16_t fullH = tft.height();
	tft.writecommand(0x33);
	tft.writedata(0); tft.writedata(0);
	tft.writedata(fullH >> 8); tft.writedata(fullH & 0xFF);
	tft.writedata(0); tft.writedata(0);
	tft.writecommand(0x37);
	tft.writedata(0); tft.writedata(0);
	specScrollInit = false;
	specLoDivider(false);
	phy_en_hw_set_freq();
	if (specViaLo) ram_chip_i2c_writeReg(0x62, 1, 0, ram_chip_i2c_readReg(0x62, 1, 0) | 0x80u);

	tft.fillScreen(TFT_BLACK);
	xSemaphoreGive(drawSemaphore);
}

// Lightweight reconfigure for a range change made while already in spectrum
// mode (touch.h sets specRangeDirty when the user adjusts Start/Span/LO preset
// on-screen) -- unlike a full entry, this does NOT touch the radio, rotation,
// or vertical scroll window (those are unaffected by a freq-range change), so
// there's no screen flash or multi-second radio-settle retry loop, just a
// resize + rebuild of the range-dependent state.
static void specReconfigureRange() {
	specRangeDirty = false;
	specHoldReset();
	specSpanMhz = (uint16_t)constrain((int)specSpanMhz, SPEC_SPAN_MIN_MHZ, SPEC_SPAN_MAX_MHZ);
	specStartMhz = (uint16_t)constrain((int)specStartMhz, SPEC_RANGE_MIN_MHZ, SPEC_RANGE_MAX_MHZ - (int)specSpanMhz);

	// Don't let EMA/dominant-channel smoothing blend old-range data into the
	// first frames of the new range -- same reset entry does. These don't
	// affect SPEC_SPRITE_W/specBuf, so no need for them to be inside the lock
	// below.
	specLineEmaInit = false;
#ifdef SPEC_CHANNEL_DETECT
	specDomHistCount = 0;
	specDomHistIdx = 0;
	specDomCandidateStreak = 0;
	specHt40FramesSinceSeen = SPEC_HT40_HOLD_FRAMES;
	specDomDisplayed = {0, false, false, 0, 0, 0};
	specDomCandidate = {0, false, false, 0, 0, 0};
#endif

	xSemaphoreTake(drawSemaphore, portMAX_DELAY);
	int specScreenW = tft.width(); // already in rotation 4 here, unlike the entry path
	specBins = min(specScreenW, SPEC_BINS_MAX);

	specGenerateHops();
	specRawBuildTables();
	// tft.fillRect(0, SPEC_WF_TOP, SPEC_SPRITE_W, SPEC_WF_ROWS, TFT_BLACK);

	free(specBuf); specBuf = (uint8_t*)heap_caps_malloc(SPEC_SPRITE_W * SPEC_BUF_H * sizeof(uint8_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	free(specChunkBuf); specChunkBuf = (uint8_t*)heap_caps_malloc(SPEC_SPRITE_W * sizeof(uint8_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!specBuf || !specChunkBuf) {
		// Rarer path than the entry-time OOM case, and we're already mid-session
		// with the radio/rotation/scroll all correctly set up -- just log and
		// leave the buffers null. drawSpectrum() already guards on both being
		// non-null, so this only blanks the view until a future resize succeeds
		// (e.g. the user picks a smaller span), rather than crashing or forcing
		// a full bail back to normal mode.
		DBG("spectrum range reconfigure: buffer alloc failed, view blanked\n");
		free(specBuf); specBuf = nullptr;
		free(specChunkBuf); specChunkBuf = nullptr;
	}

	xSemaphoreGive(drawSemaphore);

	// A big jump (e.g. in/out of the LO preset, ~550MHz away) is a much bigger
	// retune than the usual between-hop jump specRawCapture() does every sweep,
	// so re-settle the radio the same way entry does, rather than risk a few
	// genuinely-zero (black) sweeps while it catches up. No retry loop here
	// though (unlike entry) -- this isn't the first-ever capture of the
	// session, so a transient zero sweep just blends into the EMA reset above
	// instead of needing to be caught and redone. These are radio-only calls,
	// kept outside drawSemaphore like the entry path keeps them.
	ram_disable_agc();
	specRawRadioPrep();
}

// Applies/un-applies the "4/5 LO (1800MHz spectrum)" preset, called from
// touch.h. Just a start/span jump -- specTuneLo() already auto-selects the alt
// LO divider for any hop below 2210MHz, so no tuning-logic change is needed.
void specToggleLoPreset() {
	static const uint16_t presets[][2] = {{1842, 80}, {2100, 60}, {2402, 80}, {2500, 100}};
	int centre = (int)specStartMhz + (int)specSpanMhz / 2;
	int i = 0;
	while (i < 4 && presets[i][0] + presets[i][1] / 2 <= centre) i++;
	i %= 4;
	specStartMhz = presets[i][0];
	specSpanMhz = presets[i][1];
	specRangeDirty = true;
}

static const uint16_t specZoomSpans[] = {10, 20, 30, 40, 60, 80, 100, 140};

void specPan(int dir) {
	int step = max(1, (int)specSpanMhz / 4);
	int half = (int)specSpanMhz / 2;
	int centre = (int)specStartMhz + half;
	int target = centre + dir * step;
	if (specSpanMhz >= 80) {
		if (abs(target - 2442) <= step / 2 || (centre - 2442) * (target - 2442) < 0) target = 2442;
	} else if (target >= 2410 && target <= 2475) {
		int snapped = 2407 + 5 * constrain((target - 2407 + 2) / 5, 1, 13);
		if (dir > 0 && snapped <= centre) snapped += 5;
		if (dir < 0 && snapped >= centre) snapped -= 5;
		target = snapped;
	}
	specStartMhz = (uint16_t)constrain(target - half, SPEC_RANGE_MIN_MHZ, SPEC_RANGE_MAX_MHZ - (int)specSpanMhz);
	specRangeDirty = true;
}

void specZoom(int dir) {
	int span = specSpanMhz;
	if (dir > 0) {
		for (int i = 7; i >= 0; i--)
			if (specZoomSpans[i] < specSpanMhz) { span = specZoomSpans[i]; break; }
	} else {
		for (int i = 0; i < 8; i++)
			if (specZoomSpans[i] > specSpanMhz) { span = specZoomSpans[i]; break; }
	}
	if (span == (int)specSpanMhz) return;
	static int centre = 0, lastStart = -1, lastSpan = -1;
	if ((int)specStartMhz != lastStart || (int)specSpanMhz != lastSpan) centre = (int)specStartMhz + (int)specSpanMhz / 2;
	specSpanMhz = (uint16_t)span;
	specStartMhz = (uint16_t)constrain(centre - span / 2, SPEC_RANGE_MIN_MHZ, SPEC_RANGE_MAX_MHZ - span);
	lastStart = specStartMhz;
	lastSpan = specSpanMhz;
	specRangeDirty = true;
}

void init_spectrumTask() {
	specFloorLoad();
	if (xTaskCreatePinnedToCore([](void *_) {
		bool wasActive = false;
		bool wasHopPaused = false;
		specAllocPsramBuffers();
#ifdef SPEC_CHANNEL_DETECT
		specAllocDomBuffers();
#endif
		while (1) {
			bool want = (menuIndex == 4);
			if (want != wasActive) {
				if (want) {
					wasHopPaused = hopPaused;
					hopPaused = true;
					specPauseTasks = true;

					// Freq range is user-adjustable (Settings screen) and can have changed
					// since the last spectrum session, so range-dependent state is rebuilt
					// here on every entry rather than once ever: clamp defensively (e.g. a
					// stale/out-of-range NVS value), regenerate the hop list + owner/bin
					// lookup tables for the current range, and recompute how many px/MHz
					// fit the screen (narrower spans draw zoomed-in, wider spans thinner).
					// All of this must happen before spectrumSweepOnce() is called for the
					// first time this session, a few lines down in the retry loop.
					specSpanMhz = (uint16_t)constrain((int)specSpanMhz, SPEC_SPAN_MIN_MHZ, SPEC_SPAN_MAX_MHZ);
					specStartMhz = (uint16_t)constrain((int)specStartMhz, SPEC_RANGE_MIN_MHZ, SPEC_RANGE_MAX_MHZ - (int)specSpanMhz);

					xSemaphoreTake(drawSemaphore, portMAX_DELAY);
					tft.setRotation(4); // need tft.width() in THIS rotation to size px/MHz
					int specScreenW = tft.width();
					xSemaphoreGive(drawSemaphore);
					specBins = min(specScreenW, SPEC_BINS_MAX);

					specGenerateHops();
					{
						static bool specMemChecked = false;
						if (!specMemChecked) {
							specMemOk = specRawMemoryOk();
							if (!specMemOk) DBG("spectrum: static data/IRAM overlaps RF dump SRAM (0x3ffe8000)\n");
							specMemChecked = true;
						}
					}
					specRawBuildTables();
					specHoldReset();

					// Occasionally every bin of the first sweeps reads 0 -- looks like the radio
					// state (promiscuous teardown / AGC disable) hasn't actually settled despite
					// the delay below. Rather than chase the exact race, detect the known-bad
					// all-zero pattern and just redo entry until a real sweep comes through.
					const int SPEC_MAX_ENTRY_RETRIES = 15;
					bool specRadioOk = false;
					for (int attempt = 0; attempt < SPEC_MAX_ENTRY_RETRIES; attempt++) {
						esp_wifi_set_promiscuous(false);
						ram_disable_agc();
						delay(20); // let promiscuous-mode teardown and AGC disable actually settle
						specRawRadioPrep();

						if (attempt == 5) {
							specStartMhz = 2402;
							specSpanMhz = 80;
							specGenerateHops();
							specRawBuildTables();
						}

						spectrumSweepOnce();
						if (!specSweepAllZero()) { specRadioOk = true; break; }
						// still all zero -- loop and retry the entry sequence from scratch
					}

					if (!specRadioOk) {
						xSemaphoreTake(drawSemaphore, portMAX_DELAY);
						tft.setRotation(4);
						tft.fillScreen(TFT_BLACK);
						tft.setTextColor(TFT_RED);
						tft.drawString("Unable to init radio hardware!", tft.width() / 2, tft.height() / 2);
						xSemaphoreGive(drawSemaphore);
						delay(2000);

						// Radio never came up -- bail back to normal mode instead of proceeding
						// into a spectrum view that will just show broken/all-zero data forever.
						// specBufActive was never set true below, so display_draw() was already
						// skipping frames this whole time -- but rotation was forced to 4 just
						// above to show the error text, and previously was never put back, so
						// menuIndex silently went to 0 while the panel stayed in spectrum
						// orientation, corrupting every normal-mode frame drawn after this.
						// Restore it here, same as the normal exit path.
						restoreNormalDisplayHardware();

						ram_enable_agc();
						tuneChannel(channels[channelIndex]);
						esp_wifi_set_promiscuous(true);
						esp_wifi_set_promiscuous_rx_cb(onPacket);
						hopPaused = wasHopPaused;
						specPauseTasks = false;
						menuIndex = 0;
						wasActive = false;
						continue;
					}

					// Fresh session: don't let EMA/dominant-channel smoothing state (and the HT40
					// hold timer) carry over stale values from whenever the last spectrum session
					// ended -- otherwise the first frames blend in old data, and a stale "HT40"
					// indicator can linger for up to SPEC_HT40_HOLD_FRAMES after re-entry.
					specLineEmaInit = false;
#ifdef SPEC_CHANNEL_DETECT
					specDomHistCount = 0;
					specDomHistIdx = 0;
					specDomCandidateStreak = 0;
					specHt40FramesSinceSeen = SPEC_HT40_HOLD_FRAMES;
					specDomDisplayed = {0, false, false, 0, 0, 0};
					specDomCandidate = {0, false, false, 0, 0, 0};
#endif

					// specBuf/specChunkBuf alloc moved here (owned by this task, done before
					// flipping specBufActive) -- previously display.h's display_draw() allocated
					// these itself, driven directly off menuIndex, which is exactly the race
					// described above: it could run before this entry sequence had set up
					// rotation/scroll, and draw into fresh buffers using stale hardware state.
					// Moved internal malloc() -> heap_caps_malloc(..., MALLOC_CAP_SPIRAM): both
					// buffers are only ever CPU-written here and read by tft.pushImage(), which on
					// this build is blocking SPI (not DMA), so PSRAM is fine and frees ~20.6KB of
					// internal heap while this mode is active.
					// Always free+realloc (not just "if null") -- SPEC_SPRITE_W depends on
					// specBins, which the range change above may just
					// have altered, so a buffer sized for a previous session's range would
					// otherwise be reused at the wrong size here.
					free(specBuf); specBuf = (uint8_t*)heap_caps_malloc(SPEC_SPRITE_W * SPEC_BUF_H * sizeof(uint8_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
					free(specChunkBuf); specChunkBuf = (uint8_t*)heap_caps_malloc(SPEC_SPRITE_W * sizeof(uint8_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
					if (!specBuf || !specChunkBuf) {
						// Previously this only logged and fell through to specBufActive = true
						// below -- drawSpectrum() guards on specBuf/specChunkBuf being non-null
						// so it wouldn't crash, but it would also never draw anything again,
						// leaving the user stuck on a frozen/blank spectrum screen with the radio
						// and display hardware already reconfigured for it, with no way out
						// short of a reset. Bail out the same way the "radio never came up" path
						// above does: free whatever half-succeeded, restore normal mode, and
						// drop back to menuIndex 0 instead of entering a broken session.
						DBG("spectrum buffer alloc failed, aborting spectrum entry\n");
						free(specBuf); specBuf = nullptr;
						free(specChunkBuf); specChunkBuf = nullptr;

						xSemaphoreTake(drawSemaphore, portMAX_DELAY);
						tft.setRotation(4);
						tft.fillScreen(TFT_BLACK);
						tft.setTextColor(TFT_RED);
						tft.drawString("Out of memory for spectrum view!", tft.width() / 2, tft.height() / 2);
						xSemaphoreGive(drawSemaphore);
						delay(2000);

						restoreNormalDisplayHardware();

						ram_enable_agc();
						tuneChannel(channels[channelIndex]);
						esp_wifi_set_promiscuous(true);
						esp_wifi_set_promiscuous_rx_cb(onPacket);
						hopPaused = wasHopPaused;
						specPauseTasks = false;
						menuIndex = 0;
						wasActive = false;
						continue;
					}

					xSemaphoreTake(drawSemaphore, portMAX_DELAY);
					tft.setRotation(4);
					tft.fillScreen(TFT_BLACK);

					specScrollInit = false;
					specSetupScrollArea();
					xSemaphoreGive(drawSemaphore);

					// Only now -- rotation set, scroll area programmed, buffers allocated --
					// is it safe for display_draw() to call drawSpectrum().
					specBufActive = true;
				} else {
					restoreNormalDisplayHardware();

					ram_enable_agc();
					tuneChannel(channels[channelIndex]);
					esp_wifi_set_promiscuous(true);
					esp_wifi_set_promiscuous_rx_cb(onPacket);
					hopPaused = wasHopPaused;
					specPauseTasks = false;

					free(specBuf); specBuf = nullptr;
					free(specChunkBuf); specChunkBuf = nullptr;
					// Only now -- hardware fully back in normal-mode rotation/scroll, buffers
					// freed -- does display_draw() see normal mode as ready to draw again.
					specBufActive = false;
				}
				wasActive = want;
			}
			if (want) {
				if (specRangeDirty) specReconfigureRange();
				if (specFloorCalRequested) specRunFloorCal();
				spectrumSweepOnce();
			}
			else delay(100);
		}
	}, "spectrum sweep", 4000, NULL, 2, NULL, 0) != pdPASS) DBG("failed to create spectrum sweep task\n");
}