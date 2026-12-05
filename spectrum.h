#pragma once
#include "Arduino.h"
#include "TFT_eSPI.h"
#include "types.h"
#include "esp_wifi.h"
#include "hop.h"

extern TFT_eSPI tft;
extern int menuIndex;
extern bool displayFlipped;
extern SemaphoreHandle_t drawSemaphore;
void tuneChannel(uint8_t ch);

extern "C" {
	void set_chan_freq_sw_start(uint8_t chan_freq, int16_t freq_offset, uint8_t crystal_select);
	void ram_iq_est_enable(bool enable, uint16_t smp_num);
	void ram_iq_est_disable();
	void ram_disable_agc(void);
	void ram_enable_agc(void);
	uint32_t esp_dport_access_reg_read(uint32_t reg);
}

#define SPEC_PALETTE_TEST 0 // 0=off, 1=5 index-value gradient bands, 2=pure R/G/B primary bands (unambiguous channel diagnostic)
#define SPEC_USE_IQ_MAGNITUDE 1 // 1=coherent sqrt(I^2+Q^2) from raw I_acc/Q_acc, 0=original incoherent power register (0x3FF460E4)

#define SPEC_PLOT_TOP 0
#define SPEC_PLOT_H 71
#define SPEC_PX_PER_MHZ 3 // SPEC_BINS * this must stay <= tft.width()
#define SPEC_SPRITE_W (SPEC_BINS * SPEC_PX_PER_MHZ)
#define SPEC_FRAME_US 50000 // 20Hz, matches typical SDR waterfall refresh
#define SPEC_LABEL_H 9  // channel number text band, sits above the tick marks
#define SPEC_CHTICK_H 3 // small tick line, sits between the labels and the separator
#define SPEC_LABEL_TOP (SPEC_PLOT_TOP + SPEC_PLOT_H + 3)
#define SPEC_TICK_TOP (SPEC_LABEL_TOP + SPEC_LABEL_H)
#define SPEC_SEP_Y (SPEC_TICK_TOP + SPEC_CHTICK_H)
#define SPEC_BUF_H (SPEC_SEP_Y + 2)
#define SPEC_WF_TOP (SPEC_BUF_H)
#define SPEC_WF_ROWS (320 - SPEC_WF_TOP - 1) // -1 reserves a fixed 1-row black strip as BFA in VSCRDEF --
                                              // without it, tfa+vsa consumes every addressable row with no
                                              // bottom fixed area, and the ST7789 overflows/wraps at the
                                              // scroll boundary, pinning a stray row to the bottom every frame
#define SPEC_START_MHZ 2400
#define SPEC_END_MHZ 2480
#define SPEC_BINS (SPEC_END_MHZ - SPEC_START_MHZ)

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

static uint16_t specWaterfallPalette[256];
static bool specWaterfallPaletteInit = false;
int32_t spectrumPowerBuf[2][SPEC_BINS];
volatile int specActiveBuf = 0;

#define SPEC_MEDIAN_SWEEPS 6 // number of fast sweeps combined per bin before display
static int32_t specMedianScratch[SPEC_MEDIAN_SWEEPS][SPEC_BINS];

inline int32_t specMax6(int32_t a, int32_t b, int32_t c, int32_t d, int32_t e, int32_t f) {
	// max-hold across the 6 sweeps, not median: median actively rejects exactly the small
	// bin-to-bin variance that IS the noise floor in a clean RF environment (a bin reading
	// slightly above its neighbors gets treated as an outlier and squelched toward the pack).
	// Max preserves that natural jitter so the floor looks textured/alive like an SDR
	// waterfall, and as a side effect also preserves real short signal bursts.
	int32_t m = a;
	if (b > m) m = b;
	if (c > m) m = c;
	if (d > m) m = d;
	if (e > m) m = e;
	if (f > m) m = f;
	return m;
}

void spectrumSweepOnce() {
	int writeIdx = 1 - specActiveBuf;
	for (int s = 0; s < SPEC_MEDIAN_SWEEPS; s++) {
		for (int i = 0; i < SPEC_BINS; i++) {
			set_chan_freq_sw_start((SPEC_START_MHZ - 2400) + i, 0, 0);
			ram_iq_est_enable(true, 1);
			ets_delay_us(5);
#if SPEC_USE_IQ_MAGNITUDE
			int32_t I = ((int32_t)esp_dport_access_reg_read(0x3ff460dc) >> 6) / 2;
			int32_t Q = ((int32_t)esp_dport_access_reg_read(0x3ff460e0) >> 6) / 2;
			specMedianScratch[s][i] = (int32_t)sqrtf((float)I * I + (float)Q * Q);
#else
			specMedianScratch[s][i] = ((int32_t)esp_dport_access_reg_read(0x3FF460E4) >> 7) / 1;
#endif
			ram_iq_est_disable();
		}
	}

	for (int i = 0; i < SPEC_BINS; i++) {
		spectrumPowerBuf[writeIdx][i] = specMax6(
			specMedianScratch[0][i], specMedianScratch[1][i], specMedianScratch[2][i],
			specMedianScratch[3][i], specMedianScratch[4][i], specMedianScratch[5][i]);
	}

	specActiveBuf = writeIdx;
}

inline uint8_t specLerp8(int x, int x0, int y0, int x1, int y1) {
    if (x <= x0) return y0;
    if (x >= x1) return y1;
    return (uint8_t)(y0 + (int32_t)(y1 - y0) * (x - x0) / (x1 - x0));
}

void initSpecWaterfallPalette() {
    if (specWaterfallPaletteInit) return;
    specWaterfallPaletteInit = true;
    for (int i = 0; i < 256; i++) {
        uint8_t r = specLerp8(i, 50, 0, 190, 255);
        uint8_t g = specLerp8(i, 110, 0, 250, 255);
        uint8_t b;
        if (i < 50) b = specLerp8(i, 0, 60, 50, 130);
        else if (i < 88) b = 106;
        else if (i < 180) b = specLerp8(i, 88, 106, 180, 0);
        else if (i < 225) b = 0;
        else b = specLerp8(i, 225, 0, 255, 255);
        uint16_t packed = tft.color565(r, g, b);
        specWaterfallPalette[i] = (packed >> 8) | (packed << 8);
    }
}

#define SPEC_SCALE_FLOOR 0.0f
#define SPEC_SCALE_CEIL 483.0f
#define SPEC_LOG_OFFSET 10.0f
#define SPEC_SCALE_GAMMA 0.35f     // <1 lifts quiet/mid signals; 0 and 255 stay fixed so highs don't clip --
                                     // lowered further from 0.45 to push noise floor even more pronounced
#define SPEC_SCALE_TOP_START 0.6f  // fraction (post floor-gamma) above which the extra top-stretch applies
#define SPEC_SCALE_TOP_GAMMA 1.8f  // >1 spreads [TOP_START,1] apart -- a single gamma can't both lift lows
#define SPEC_SCALE_FLOOR_END 0.35f // fraction (post base-gamma) below which the extra floor-stretch applies --
                                     // widened further from 0.28 so even more of the quiet range gets it
#define SPEC_SCALE_FLOOR_GAMMA 0.05f // <1 spreads [0,FLOOR_END] apart further, on top of the base gamma --
                                     // makes tiny noise-floor jitter (a few raw units of difference between
                                     // bins) visibly separate instead of bunching into one flat color
#define SPEC_SQUELCH 0             // raw power subtracted before scaling, floored at 0 -- suppresses
                                    // near-zero jitter that gamma<1 would blow up, while still letting
                                    // real variation above the threshold show through (not a hard clamp)
inline uint8_t spectrumScale(int32_t raw) {
    float v = max((float)raw - SPEC_SQUELCH, SPEC_SCALE_FLOOR);
    float log_min = log(SPEC_SCALE_FLOOR + SPEC_LOG_OFFSET);
    float log_max = log(SPEC_SCALE_CEIL + SPEC_LOG_OFFSET);
    float scaled = (log(v + SPEC_LOG_OFFSET) - log_min) / (log_max - log_min);
    scaled = powf(scaled, SPEC_SCALE_GAMMA);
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

#define SPEC_LINE_IDX 1
#define SPEC_SEP_IDX  1
#define SPEC_CHTICK_IDX 1
#define SPEC_DOMBOX_IDX 4
// same color issue with the waterfall LOL, since there isnt a lot, imma adjust this by hand
static uint16_t specLinePalette[] = {
	(uint16_t)((TFT_BLACK >> 8) | (TFT_BLACK << 8)),
	(uint16_t)((TFT_WHITE >> 8) | (TFT_WHITE << 8)),
	(uint16_t)((TFT_DARKGREY >> 8) | (TFT_DARKGREY << 8)),
	(uint16_t)((TFT_YELLOW >> 8) | (TFT_YELLOW << 8)),
	(uint16_t)((TFT_GREEN >> 8) | (TFT_GREEN << 8)),
};

static const int SPEC_CHTICK_X[13] = {36, 51, 66, 81, 96, 111, 126, 141, 156, 171, 186, 201, 216};

#define SPEC_EMA_ALPHA 0.25f
static float specLineEma[SPEC_BINS];
static bool specLineEmaInit = false;
static int32_t specLineSmoothed[SPEC_BINS];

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
static int32_t specDomHist[SPEC_DOM_COMBINE_SWEEPS][SPEC_BINS];
static int specDomHistIdx = 0;
static int specDomHistCount = 0;
static int32_t specDomCombined[SPEC_BINS];

inline void updateDomCombined(int32_t *smoothed) {
	for (int i = 0; i < SPEC_BINS; i++) specDomHist[specDomHistIdx][i] = smoothed[i];
	specDomHistIdx = (specDomHistIdx + 1) % SPEC_DOM_COMBINE_SWEEPS;
	if (specDomHistCount < SPEC_DOM_COMBINE_SWEEPS) specDomHistCount++;
	for (int i = 0; i < SPEC_BINS; i++) {
		int32_t mx = specDomHist[0][i];
		for (int h = 1; h < specDomHistCount; h++) if (specDomHist[h][i] > mx) mx = specDomHist[h][i];
		specDomCombined[i] = mx;
	}
}

inline DominantChannelResult findDominantChannel(int32_t *smoothed) {
	DominantChannelResult r = {0, false, false, 0, 0, 0};

	int64_t total = 0;
	for (int b = 0; b < SPEC_BINS; b++) total += smoothed[b];
	int32_t mean = (int32_t)(total / SPEC_BINS);

	int bestStart = -1, bestLen = 0;
	int64_t bestEnergy = 0;
	int runStart = -1;
	for (int b = 0; b <= SPEC_BINS; b++) {
		bool occupied = (b < SPEC_BINS) && (smoothed[b] > mean + SPEC_NOISE_MARGIN);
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

	int spanLoMHz = SPEC_START_MHZ + bestStart;
	int spanHiMHz = SPEC_START_MHZ + bestStart + bestLen;
	int widthMHz = spanHiMHz - spanLoMHz;
	bool wideEnough = widthMHz >= SPEC_HT40_MIN_MHZ;

	bool ht40 = false;
	int primaryCenterMHz;

	if (wideEnough) {
		int midMHz = (spanLoMHz + spanHiMHz) / 2;
		int loStart = bestStart, loEnd = midMHz - SPEC_START_MHZ;
		int hiStart = midMHz - SPEC_START_MHZ, hiEnd = bestStart + bestLen;

		auto halfCoherent = [&](int s, int e) {
			s = max(s, 0); e = min(e, SPEC_BINS);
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
			for (int k = loStart; k < loEnd && k < SPEC_BINS; k++) if (k >= 0) loEnergy += smoothed[k];
			for (int k = hiStart; k < hiEnd && k < SPEC_BINS; k++) if (k >= 0) hiEnergy += smoothed[k];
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
			primaryCenterMHz = SPEC_START_MHZ + bestWinStart + winLen / 2;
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

void drawSpectrum() {
	if (!specBuf || !specChunkBuf) return;
	initSpecWaterfallPalette();

	memset(specBuf, 0, SPEC_SPRITE_W * SPEC_BUF_H);

	int32_t *spectrumPower = spectrumPowerBuf[specActiveBuf];

	for (int i = 0; i < SPEC_BINS; i++) {
		if (!specLineEmaInit) specLineEma[i] = (float)spectrumPower[i];
		else specLineEma[i] += SPEC_EMA_ALPHA * ((float)spectrumPower[i] - specLineEma[i]);
		specLineSmoothed[i] = (int32_t)(specLineEma[i] + 0.5f);
	}
	specLineEmaInit = true;

	DominantChannelResult dom = stableDominantChannel(specLineSmoothed);

	int plotBottom = SPEC_PLOT_TOP + SPEC_PLOT_H;

	auto yFor = [&](int32_t v) { return plotBottom - (spectrumScaleLine(v) * SPEC_PLOT_H / 255); };

	auto plotPixel = [&](int x, int y) {
		if (x < 0 || x >= SPEC_SPRITE_W || y < SPEC_PLOT_TOP || y > plotBottom) return;
		specBuf[y * SPEC_SPRITE_W + x] = SPEC_LINE_IDX;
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
		int x = i * SPEC_PX_PER_MHZ;
		int y = yFor(specLineSmoothed[i]);
		plotLine(prevX, prevY, x, y);
		prevX = x;
		prevY = y;
	}

	for (int x = 0; x < SPEC_SPRITE_W; x++) specBuf[SPEC_SEP_Y * SPEC_SPRITE_W + x] = SPEC_SEP_IDX;

	for (int c = 0; c < 13; c++) {
		int x = SPEC_CHTICK_X[c];
		for (int y = SPEC_TICK_TOP; y < SPEC_SEP_Y; y++) {
			specBuf[y * SPEC_SPRITE_W + x] = SPEC_CHTICK_IDX;
		}
	}

	#define SPEC_DOMBOX_Y (SPEC_LABEL_TOP + SPEC_LABEL_H)
	#define SPEC_DOMBOX_CAP_H 4
	if (dom.spanHiMHz > dom.spanLoMHz) {
		int xLo = (dom.spanLoMHz - SPEC_START_MHZ) * SPEC_PX_PER_MHZ;
		int xHi = (dom.spanHiMHz - SPEC_START_MHZ) * SPEC_PX_PER_MHZ;
		xLo = constrain(xLo, 0, SPEC_SPRITE_W - 1);
		xHi = constrain(xHi, 0, SPEC_SPRITE_W - 1);
		for (int x = xLo; x <= xHi; x++) specBuf[SPEC_DOMBOX_Y * SPEC_SPRITE_W + x] = SPEC_DOMBOX_IDX;
		for (int y = SPEC_DOMBOX_Y; y < SPEC_DOMBOX_Y + SPEC_DOMBOX_CAP_H; y++) {
			specBuf[y * SPEC_SPRITE_W + xLo] = SPEC_DOMBOX_IDX;
			specBuf[y * SPEC_SPRITE_W + xHi] = SPEC_DOMBOX_IDX;
		}
	}

	tft.pushImage(0, 0, SPEC_SPRITE_W, SPEC_BUF_H, specBuf, true, specLinePalette);

	tft.setTextColor(TFT_WHITE, TFT_BLACK);
	tft.setCursor(0, 0);
	if (dom.valid) tft.printf("Ch %d (%s) %d%%", dom.channel, dom.ht40 ? "HT40" : "HT20", (dom.strength * 100) / 255);
	else tft.print("Ch -- (--)");

	tft.fillRect(0, SPEC_LABEL_TOP, SPEC_SPRITE_W, SPEC_LABEL_H, TFT_BLACK);
	tft.setTextColor(TFT_WHITE, TFT_BLACK);
	tft.setTextDatum(TC_DATUM);
	tft.setTextSize(1);
	for (int c = 0; c < 13; c++) tft.drawNumber(c + 1, SPEC_CHTICK_X[c], SPEC_LABEL_TOP);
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
	for (int i = 0; i < SPEC_BINS; i++) {
		int v0 = spectrumScale(spectrumPower[i]);
		int v1 = (i + 1 < SPEC_BINS) ? spectrumScale(spectrumPower[i + 1]) : v0;
		for (int px = 0; px < SPEC_PX_PER_MHZ; px++) {
			uint8_t vv = (uint8_t)(v0 + (v1 - v0) * px / SPEC_PX_PER_MHZ);
			specChunkBuf[i * SPEC_PX_PER_MHZ + px] = vv;
		}
	}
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
}

inline bool specSweepAllZero() {
	int32_t *buf = spectrumPowerBuf[specActiveBuf];
	for (int i = 0; i < SPEC_BINS; i++) if (buf[i] != 0) return false;
	return true;
}

void init_spectrumTask() {
	if (xTaskCreatePinnedToCore([](void *_) {
		bool wasActive = false;
		bool wasHopPaused = false;
		while (1) {
			bool want = (menuIndex == 4);
			if (want != wasActive) {
				if (want) {
					wasHopPaused = hopPaused;
					hopPaused = true;
					specPauseTasks = true;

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
						// Same restore sequence as the normal exit path below.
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
					specDomHistCount = 0;
					specDomHistIdx = 0;
					specDomCandidateStreak = 0;
					specHt40FramesSinceSeen = SPEC_HT40_HOLD_FRAMES;
					specDomDisplayed = {0, false, false, 0, 0, 0};
					specDomCandidate = {0, false, false, 0, 0, 0};

					xSemaphoreTake(drawSemaphore, portMAX_DELAY);
					tft.setRotation(4);
					tft.fillScreen(TFT_BLACK);

					specScrollInit = false;
					specSetupScrollArea();
					xSemaphoreGive(drawSemaphore);
				} else {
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

					tft.fillScreen(TFT_BLACK);
					xSemaphoreGive(drawSemaphore);

					ram_enable_agc();
					tuneChannel(channels[channelIndex]);
					esp_wifi_set_promiscuous(true);
					esp_wifi_set_promiscuous_rx_cb(onPacket);
					hopPaused = wasHopPaused;
					specPauseTasks = false;
				}
				wasActive = want;
			}
			if (want) {
				spectrumSweepOnce();
			}
			else delay(100);
		}
	}, "spectrum sweep", 4000, NULL, 2, NULL, 0) != pdPASS) DBG("failed to create spectrum sweep task\n");
}