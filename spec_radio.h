#pragma once

#include "Arduino.h"
#include "TFT_eSPI.h"
#include "types.h"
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

	void set_chanfreq(unsigned mhz, unsigned mode);
	void rom_set_rf_freq_offset(unsigned crystal, unsigned mhz, int offset);
	unsigned ram_chip_i2c_readReg(unsigned block, unsigned host, unsigned reg);
	void ram_chip_i2c_writeReg(unsigned block, unsigned host, unsigned reg, unsigned value);
}

// 1 = print PLL values on every specTuneLo() call. Slows sweeps.
#define SPEC_WIFI_VIA_LO 0
#define SPEC_LO_MIN_MHZ 1804
#define SPEC_LO_MAX_MHZ 2920

static bool specLoDivider(bool fiveSixths) {
	unsigned v = ram_chip_i2c_readReg(0x65, 4, 0);
	unsigned n = fiveSixths ? (v | 0x10u) : (v & ~0x10u);
	if (n != v) ram_chip_i2c_writeReg(0x65, 4, 0, n);
	return n != v;
}

static int specReg2Saved = -1;

static void specReg2Restore() {
	if (specReg2Saved < 0) return;
	ram_chip_i2c_writeReg(0x62, 1, 2, (unsigned)specReg2Saved);
	specReg2Saved = -1;
}

static volatile int specFiltCode = 100;
static int specFiltOrig[2] = {-1, -1};

static void specFilterRestore() {
	for (int i = 0; i < 2; i++) {
		if (specFiltOrig[i] < 0) continue;
		ram_chip_i2c_writeReg(0x67, 1, 1 + i, (unsigned)specFiltOrig[i]);
		specFiltOrig[i] = -1;
	}
}

static void specFilterApply() {
	const int code = specFiltCode;
	if (code < 0) {
		specFilterRestore();
		return;
	}
	for (int i = 0; i < 2; i++) {
		if (specFiltOrig[i] < 0) {
			specFiltOrig[i] = (int)ram_chip_i2c_readReg(0x67, 1, 1 + i);
			Serial.printf("filt reg %d was 0x%02x\n", 1 + i, specFiltOrig[i]);
		}
		ram_chip_i2c_writeReg(0x67, 1, 1 + i, 0x80u | (unsigned)code);
	}
}

static uint32_t specRawSeq = 0;

static void specRadioRelease() {
	specRawSeq++;
	specFilterRestore();
	specReg2Restore();
	specLoDivider(false);
	phy_en_hw_set_freq();
}

static bool specTuneLo(unsigned mhz) {
	if (mhz < SPEC_LO_MIN_MHZ || mhz > SPEC_LO_MAX_MHZ) return false;
	bool alt = mhz < 2210;
	unsigned pllKhz = mhz * (alt ? 1200u : 1000u);
	unsigned pllMhz = pllKhz / 1000u;
	int offset = ((pllKhz % 1000u) * 1024 + 500) / 1000;

	specReg2Restore();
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

	return true;
}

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
#define SPEC_WF_ROWS (320 - SPEC_WF_TOP - 1)   // -1 reserves a 1-row black strip as BFA in VSCRDEF
#define SPEC_SPAN_MIN_MHZ 10
#define SPEC_SPAN_MAX_MHZ 140
#define SPEC_BINS_MAX 240

uint16_t specStartMhz = 2402;              // adjusted by swipe on the spectrum screen
uint16_t specSpanMhz = 80;
int specBins = SPEC_BINS_MAX;
#define SPEC_BINS specBins

static const uint16_t specLteMarks10[] = {18050, 18425, 18800, 21100, 21400, 21700, 25000, 25500};
#define SPEC_LTE_MARK_COUNT (sizeof(specLteMarks10) / sizeof(specLteMarks10[0]))

// Set by touch.h on a range change; the sweep task reconfigures without a full re-entry.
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

#define SPEC_SCROLL_REVERSE 0   // flips waterfall scroll direction, in case MADCTL inverts row addressing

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

static uint16_t specWaterfallPalette[256];
static bool specWaterfallPaletteInit = false;
int32_t spectrumPowerBuf[2][SPEC_BINS_MAX];
volatile int specActiveBuf = 0;