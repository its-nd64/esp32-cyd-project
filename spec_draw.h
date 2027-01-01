#pragma once

inline uint8_t specLerp8(int x, int x0, int y0, int x1, int y1) {
    if (x <= x0) return y0;
    if (x >= x1) return y1;
    return (uint8_t)(y0 + (int32_t)(y1 - y0) * (x - x0) / (x1 - x0));
}

struct SpecColorStop { uint8_t idx, r, g, b; };
#define SPEC_PALETTE 7

#if SPEC_PALETTE == 0
static const SpecColorStop SPEC_WATERFALL_STOPS[] = {
	{0,     0,   0,  20},
	{60,    0,  60, 140},
	{120,   0, 170, 120},
	{170, 230, 200,   0},
	{215, 255,  90,   0},
	{255, 255, 255, 255},
};
#elif SPEC_PALETTE == 1
static const SpecColorStop SPEC_WATERFALL_STOPS[] = {
	{0, 0, 0, 32},
	{40, 0, 0, 48},
	{70, 0, 0, 80},
	{105, 0, 0, 145},
	{140, 30, 144, 255},
	{170, 255, 255, 255},
	{195, 255, 255, 0},
	{215, 254, 109, 22},
	{235, 255, 0, 0},
	{255, 159, 0, 0},
};
#elif SPEC_PALETTE == 2
static const SpecColorStop SPEC_WATERFALL_STOPS[] = {
	{0, 48, 18, 59},
	{18, 65, 69, 171},
	{36, 70, 117, 237},
	{55, 57, 162, 252},
	{73, 27, 207, 212},
	{91, 36, 236, 166},
	{109, 97, 252, 108},
	{128, 164, 252, 59},
	{146, 209, 232, 52},
	{164, 243, 198, 58},
	{182, 254, 155, 45},
	{200, 243, 99, 21},
	{219, 217, 56, 6},
	{237, 177, 25, 1},
	{255, 122, 4, 2},
};
#elif SPEC_PALETTE == 3
static const SpecColorStop SPEC_WATERFALL_STOPS[] = {
	{0, 0, 0, 4},
	{28, 27, 12, 65},
	{57, 74, 12, 107},
	{85, 120, 28, 109},
	{113, 165, 44, 96},
	{142, 207, 68, 70},
	{170, 237, 105, 37},
	{198, 251, 155, 6},
	{227, 247, 209, 61},
	{255, 252, 255, 164},
};
#elif SPEC_PALETTE == 4
static const SpecColorStop SPEC_WATERFALL_STOPS[] = {
	{0, 68, 1, 84},
	{28, 72, 40, 120},
	{57, 62, 73, 137},
	{85, 49, 104, 142},
	{113, 38, 130, 142},
	{142, 31, 158, 137},
	{170, 53, 183, 121},
	{198, 109, 205, 89},
	{227, 180, 222, 44},
	{255, 253, 231, 37},
};
#elif SPEC_PALETTE == 5
static const SpecColorStop SPEC_WATERFALL_STOPS[] = {
	{0, 0, 0, 0},
	{60, 0, 0, 90},
	{130, 0, 64, 192},
	{195, 0, 192, 255},
	{255, 255, 255, 255},
};
#elif SPEC_PALETTE == 6
static const SpecColorStop SPEC_WATERFALL_STOPS[] = {
	{0, 0, 0, 0},
	{255, 255, 255, 255},
};
#elif SPEC_PALETTE == 7
static const SpecColorStop SPEC_WATERFALL_STOPS[] = {
	{0,     0,   0,  32},
	{40,    0,   0,  48},
	{70,    0,   0,  80},
	{105,   0,   0, 145},
	{140,  30, 144, 255},
	{170, 255, 255, 255},
	{195, 255, 255,   0},
	{215, 255,  90,   0},
	{255, 255, 255, 255},
};
#else
#error "unknown SPEC_PALETTE"
#endif

#define SPEC_WATERFALL_STOP_COUNT (sizeof(SPEC_WATERFALL_STOPS) / sizeof(SPEC_WATERFALL_STOPS[0]))
void initSpecWaterfallPalette() {
    if (specWaterfallPaletteInit) return;
    specWaterfallPaletteInit = true;
    for (int i = 0; i < 256; i++) {
        int seg = 0;
        while (seg < (int)SPEC_WATERFALL_STOP_COUNT - 2 && i > SPEC_WATERFALL_STOPS[seg + 1].idx) seg++;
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
#define SPEC_LOG_OFFSET 10.0f
#define SPEC_COLOR_LOG_OFFSET 30.0f
#define SPEC_SCALE_TOP_START 0.6f
#define SPEC_SCALE_TOP_GAMMA 1.8f
#define SPEC_SCALE_FLOOR_END 0.30f
#define SPEC_SCALE_FLOOR_GAMMA 0.5f
#define SPEC_SQUELCH 0
static uint8_t specScaleCalc(int32_t raw) {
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

#define SPEC_LINE_SCALE_CEIL 483.0f
#define SPEC_LINE_SCALE_TOP_START 0.6f
#define SPEC_LINE_SCALE_TOP_GAMMA 1.2f
#define SPEC_LINE_SCALE_GAMMA 0.75f
#define SPEC_LINE_SCALE_FLOOR_END 0.15f
#define SPEC_LINE_SCALE_FLOOR_GAMMA 0.2f

static uint8_t specScaleLineCalc(int32_t raw) {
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

#define SPEC_SCALE_LUT 1024
static uint8_t *specScaleLut = nullptr;
static uint8_t *specScaleLineLut = nullptr;

static void specScaleInit() {
	if (specScaleLut) return;
	uint8_t *mem = (uint8_t *)heap_caps_malloc(2 * SPEC_SCALE_LUT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!mem) return;
	for (int i = 0; i < SPEC_SCALE_LUT; i++) {
		mem[i] = specScaleCalc(i);
		mem[SPEC_SCALE_LUT + i] = specScaleLineCalc(i);
	}
	specScaleLineLut = mem + SPEC_SCALE_LUT;
	specScaleLut = mem;
}

inline uint8_t spectrumScale(int32_t raw) {
	if (!specScaleLut) return specScaleCalc(raw);
	return specScaleLut[constrain(raw, (int32_t)0, (int32_t)(SPEC_SCALE_LUT - 1))];
}

inline uint8_t spectrumScaleLine(int32_t raw) {
	if (!specScaleLut) return specScaleLineCalc(raw);
	return specScaleLineLut[constrain(raw, (int32_t)0, (int32_t)(SPEC_SCALE_LUT - 1))];
}

#define SPEC_LINE_IDX 1
#define SPEC_SEP_IDX  1
#define SPEC_CHTICK_IDX 1
#define SPEC_40MHZ_IDX 8
#define SPEC_80MHZ_IDX 9
#define SPEC_40MHZ_COLOR 0xD29A
#define SPEC_80MHZ_COLOR 0xA1D4
// same color issue with the waterfall LOL, since there isnt a lot, imma adjust this by hand
static uint16_t specLinePalette[] = {
	TFT_BLACK,
	TFT_WHITE,
	TFT_DARKGREY,
	TFT_YELLOW,
	TFT_GREEN,
	TFT_RED,
	TFT_GOLD,
	TFT_CYAN,
	SPEC_40MHZ_COLOR,
	SPEC_80MHZ_COLOR,
};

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
static float specLineEma[SPEC_BINS_MAX];
static int32_t specLineSmoothed[SPEC_BINS_MAX];

#define SPEC_WF_ROW_MS 50
static int32_t *specWfHold = nullptr;
static uint32_t specWfLast = 0;


#define SPEC_MARKER_MS 10000
volatile bool specMarkerOn = false;
volatile int specMarkerMhz10 = 0;
volatile uint32_t specMarkerAt = 0;

void specMarkerTap(int col) {
	int bins = SPEC_BINS;
	col = constrain(col, 0, bins - 1);
	specMarkerMhz10 = (int)specStartMhz * 10 + (col * (int)specSpanMhz * 10 + bins - 1) / bins;
	specMarkerAt = millis();
	specMarkerOn = true;
}

#define SPEC_STRIP_ROWS 8
#define SPEC_HEADER_ROWS 18

static SemaphoreHandle_t specFrameMutex = nullptr;
static volatile bool specLabelsDirty = true;
static volatile bool specTaskView = false;

int specTaskBtnX = 0, specTaskBtnY = 0, specTaskBtnW = 0, specTaskBtnH = 0;

bool findSpecTaskButtonAt(int col, int row) {
	return specTaskBtnW > 0 && col >= specTaskBtnX - 4 && col < specTaskBtnX + specTaskBtnW + 4 &&
	       row >= specTaskBtnY - 4 && row < specTaskBtnY + specTaskBtnH + 6;
}

static void specTftLock() {
	uint32_t lockStart = micros();
	while (specCaptureWaiting) delay(1);
	xSemaphoreTake(drawSemaphore, portMAX_DELAY);
	specProfMark(PF_LOCK, lockStart);
}

static void specTftUnlock() {
	xSemaphoreGive(drawSemaphore);
}

#define SPEC_STRIDE ((SPEC_SPRITE_W + 1) / 2)

static inline void specPut(int x, int y, uint8_t c) {
	uint8_t &b = specBuf[y * SPEC_STRIDE + (x >> 1)];
	b = (x & 1) ? (b & 0xF0) | c : (b & 0x0F) | (c << 4);
}

static inline uint8_t specBandIdx(int f) {
	return f <= 1880 ? 5 : (f >= 2110 && f <= 2170) ? 6 : (f >= 2400 && f <= 2483) ? 4 : (f >= 2496 && f <= 2690) ? 7 : 2;
}

static void specPushRows(int y, int h) {
	uint32_t pushStart = micros();
	tft.pushImage(0, y, SPEC_SPRITE_W, h, specBuf + y * SPEC_STRIDE, false, specLinePalette);
	specProfMark(PF_PUSH, pushStart);
}

static void specDrawFrame() {
	if (!specBufActive || menuIndex != 4 || !specBuf || !specChunkBuf || specTaskView) return;
	if (!specWfHold) specWfHold = (int32_t *)heap_caps_calloc(SPEC_BINS_MAX, sizeof(int32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!specWfHold) return;
	uint32_t drawStart = micros();
	initSpecWaterfallPalette();
	specScaleInit();

	uint32_t mark = micros();
	memset(specBuf, 0, SPEC_STRIDE * SPEC_BUF_H);
	mark = specProfMark(PF_CLEAR, mark);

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
		if (!specLineEmaInit || spectrumPower[i] > specWfHold[i]) specWfHold[i] = spectrumPower[i];
	}
	specLineEmaInit = true;


	mark = specProfMark(PF_SMOOTH, mark);

	int plotBottom = SPEC_PLOT_TOP + SPEC_PLOT_H;

	auto yFor = [&](int32_t v) { return plotBottom - (spectrumScaleLine(v) * SPEC_PLOT_H / 255); };

	const int stride = SPEC_STRIDE;
	int prevY = yFor(specLineSmoothed[0]);
	for (int x = 0; x < SPEC_BINS; x++) {
		const int y = yFor(specLineSmoothed[x]);
		const int top = prevY < y ? prevY + 1 : y;
		const int bottom = prevY > y ? prevY - 1 : y;
		const uint8_t bits = (x & 1) ? SPEC_LINE_IDX : SPEC_LINE_IDX << 4;
		uint8_t *p = specBuf + top * stride + (x >> 1);
		for (int row = top; row <= bottom; row++, p += stride) *p |= bits;
		prevY = y;
	}

	mark = specProfMark(PF_PLOT, mark);

	int tickStep = specSpanMhz <= 20 ? 1 : specSpanMhz <= 40 ? 2 : specSpanMhz <= 80 ? 5 : 10;
	int majorStep = specSpanMhz <= 10 ? 2 : specSpanMhz <= 20 ? 5 : specSpanMhz <= 80 ? 10 : 20;
	static int lastStart = -1, lastSpan = -1, lastBins = -1;
	const bool relabel = specLabelsDirty || lastStart != (int)specStartMhz || lastSpan != (int)specSpanMhz || lastBins != SPEC_BINS;

	if (relabel) {
		for (int x = 0; x < SPEC_SPRITE_W; x++) {
			uint8_t c = specBandIdx(specStartMhz + (2 * x + 1) * (int)specSpanMhz / (2 * SPEC_SPRITE_W));
			for (int y = SPEC_SEP_Y; y < SPEC_BUF_H; y++) specPut(x, y, c);
		}

		for (int f = (specStartMhz + tickStep - 1) / tickStep * tickStep; f < specStartMhz + specSpanMhz; f += tickStep) {
			int x = specFreqX(f * 10);
			if (x < 0) continue;
			int len = f % majorStep ? 1 : 2;
			for (int y = SPEC_SEP_Y - len; y < SPEC_SEP_Y; y++) specPut(x, y, SPEC_CHTICK_IDX);
		}
		for (int c = 1; c <= 13; c++) {
			int x = specChannelTickX(c);
			if (x < 0) continue;
			for (int y = SPEC_TICK_TOP; y < SPEC_SEP_Y; y++) specPut(x, y, SPEC_CHTICK_IDX);
		}
		for (int i = 0; i < (int)SPEC_LTE_MARK_COUNT; i++) {
			int x = specLteMarkX(i);
			if (x < 0) continue;
			for (int y = SPEC_TICK_TOP; y < SPEC_SEP_Y; y++) specPut(x, y, SPEC_CHTICK_IDX);
		}
		for (int f = ((int)specStartMhz + 39) / 40 * 40; f < specStartMhz + specSpanMhz; f += 40) {
			int x = specFreqX(f * 10);
			if (x < 0) continue;
			uint8_t markerColor = f % 80 == 0 ? SPEC_80MHZ_IDX : SPEC_40MHZ_IDX;
			for (int y = SPEC_TICK_TOP; y < SPEC_SEP_Y; y++) specPut(x, y, markerColor);
		}
	}

	{
		const int barW = 100, barH = 8, barX = SPEC_SPRITE_W - barW;
		const int inner = barW - 4;
		const int total = SPEC_LO_MAX_MHZ - SPEC_LO_MIN_MHZ;
		auto fill = [&](int x0, int y0, int w, int h, uint8_t c) {
			for (int y = y0; y < y0 + h; y++)
				for (int x = x0; x < x0 + w; x++) specPut(barX + x, y, c);
		};
		fill(0, 0, barW, barH, 0);
		for (int x = 0; x < inner; x++) {
			int f = SPEC_LO_MIN_MHZ + (2 * x + 1) * total / (2 * inner);
			fill(2 + x, 3, 1, 2, specBandIdx(f));
		}
		fill(0, 0, 2, barH, SPEC_SEP_IDX);
		fill(barW - 2, 0, 2, barH, SPEC_SEP_IDX);
		for (int y = 0; y < barH; y += barH - 2) {
			fill(2, y, 2, 2, SPEC_SEP_IDX);
			fill(barW - 4, y, 2, 2, SPEC_SEP_IDX);
		}
		int span = specSpanMhz;
		int travel = total - span;
		int curW = constrain((span * inner + total / 2) / total, 3, inner);
		int offset = constrain((int)specStartMhz - SPEC_LO_MIN_MHZ, 0, travel);
		int curX = (offset * (inner - curW) + travel / 2) / travel;
		fill(2 + curX, 1, curW, barH - 2, SPEC_SEP_IDX);
	}

	if (specMarkerOn && millis() - specMarkerAt >= SPEC_MARKER_MS) specMarkerOn = false;
	int markerX = specMarkerOn ? specFreqX(specMarkerMhz10) : -1;
	if (markerX >= 0)
		for (int y = 18; y <= plotBottom; y += 3) specPut(markerX, y, SPEC_SEP_IDX);

	specProfMark(PF_DECOR, mark);

	static uint8_t *shown = nullptr;
	if (!shown) shown = (uint8_t *)heap_caps_malloc((SPEC_BINS_MAX + 1) / 2 * SPEC_BIG_TOP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	bool changed[SPEC_BIG_TOP];
	bool headerChanged = false;
	for (int y = 0; y < SPEC_BIG_TOP; y++) {
		const uint8_t *row = specBuf + y * SPEC_STRIDE;
		changed[y] = relabel || !shown || memcmp(row, shown + y * SPEC_STRIDE, SPEC_STRIDE);
		if (changed[y] && shown) memcpy(shown + y * SPEC_STRIDE, row, SPEC_STRIDE);
		if (changed[y] && y < SPEC_HEADER_ROWS) headerChanged = true;
	}

	mark = micros();
	int viewEnd = specStartMhz + specSpanMhz;
	const char *band = specStartMhz < 1880 ? "B3" : (specStartMhz < 2170 && viewEnd >= 2110) ? "B1" : (viewEnd > 2496 && specStartMhz + specSpanMhz / 2 > 2483) ? "B41" : (specStartMhz < 2483 && viewEnd > 2400) ? "WiFi" : "--";
	char title[32], status[24], reading[24] = "";
	snprintf(title, sizeof(title), "St:%u Sp:%u Bd:%s", specStartMhz, specSpanMhz, band);
#if SPEC_HW_AGC
	snprintf(status, sizeof(status), "g ? AGC %s ", specHopSpacing == SPEC_CLEAN_SPACING_MHZ ? "CLN" : "COV");
#else
	snprintf(status, sizeof(status), "g %d %s %s ", specShownGain, specManualGain >= 0 ? "MAN" : "AGC", specHopSpacing == SPEC_CLEAN_SPACING_MHZ ? "CLN" : "COV");
#endif
	if (specMarkerOn) {
		int m = specMarkerMhz10;
		if (markerX >= 0) snprintf(reading, sizeof(reading), "%d.%dMHz %.1fdB", m / 10, m % 10, 20.0f * log10f((float)max((int32_t)specLineSmoothed[markerX], (int32_t)1)));
		else snprintf(reading, sizeof(reading), "%d.%dMHz --", m / 10, m % 10);
	}
	static char lastHeader[80] = "";
	char header[80];
	snprintf(header, sizeof(header), "%s|%s|%s", title, status, reading);
	if (strcmp(header, lastHeader)) headerChanged = true;
	specProfMark(PF_TEXT, mark);

	if (headerChanged) {
		strlcpy(lastHeader, header, sizeof(lastHeader));
		specTftLock();
		specPushRows(0, SPEC_HEADER_ROWS);
		mark = micros();
		tft.setTextSize(1);
		tft.setTextDatum(TL_DATUM);
		tft.setCursor(0, 0);
		tft.setTextColor(TFT_WHITE, TFT_BLACK);
		tft.print(title);
		tft.setCursor(0, 9);
		tft.print(status);
		tft.setTextColor(TFT_YELLOW, TFT_BLACK);
		tft.setCursor(tft.width() - tft.textWidth(reading), 9);
		tft.print(reading);

		{
			const int bw = 14, bh = 8;
			const int bx = (tft.width() - bw) / 2, by = 9;
			tft.drawRect(bx, by, bw, bh, TFT_WHITE);
			const int cx = bx + bw / 2;
			tft.drawLine(bx + 2, by + bh - 2, cx, by + 1, TFT_GOLD);
			tft.drawLine(cx, by + 1, bx + bw - 2, by + bh - 2, TFT_GOLD);
			specTaskBtnX = bx; specTaskBtnY = by; specTaskBtnW = bw; specTaskBtnH = bh;
		}

		specProfMark(PF_TEXT, mark);
		specTftUnlock();
	}

	for (int y = SPEC_HEADER_ROWS; y < SPEC_BIG_TOP; ) {
		if (!changed[y]) {
			y++;
			continue;
		}
		int end = y + 1;
		for (int r = y + 1; r < min(y + SPEC_STRIP_ROWS, SPEC_BIG_TOP); r++)
			if (changed[r]) end = r + 1;
		specTftLock();
		specPushRows(y, end - y);
		specTftUnlock();
		y = end;
	}

	if (relabel) {
		specLabelsDirty = false;
		lastStart = specStartMhz;
		lastSpan = specSpanMhz;
		lastBins = SPEC_BINS;
		specTftLock();
		specPushRows(SPEC_BIG_TOP, SPEC_BUF_H - SPEC_BIG_TOP);
		mark = micros();
		tft.setTextColor(TFT_WHITE, TFT_BLACK);
		tft.setTextSize(1);
		tft.setTextDatum(TC_DATUM);
		bool used[SPEC_BINS_MAX] = {false};
		auto tryLabel = [&](int x, const char *label) {
			int w = tft.textWidth(label);
			if (w <= 0 || w > SPEC_SPRITE_W) return;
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
		static const struct { uint16_t mhz10; const char *name; } bands[] = {{18425, "LTE B3 DL"}, {19500, "LTE B1 UL"}, {21400, "LTE B1 DL"}, {24420, "WiFi"}, {25930, "LTE B41 TDD"}};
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
		tft.setTextDatum(TL_DATUM);
		specProfMark(PF_LABEL, mark);
		specTftUnlock();
	}

	if (millis() - specWfLast >= SPEC_WF_ROW_MS - 10) {
		specWfLast = millis();
		mark = micros();
		for (int i = 0; i < SPEC_BINS; i++) specChunkBuf[i] = spectrumScale(specWfHold[i]);
		memset(specWfHold, 0, SPEC_BINS_MAX * sizeof(int32_t));

		specProfMark(PF_WFCALC, mark);

		specTftLock();
		mark = micros();
		int newRowY = specScrollOneRow();

		tft.pushImage(0, newRowY, SPEC_SPRITE_W, 1, specChunkBuf, true, specWaterfallPalette);
		specProfMark(PF_WFPUSH, mark);
		specTftUnlock();
	}
	uint32_t drawUs = micros() - drawStart;
	specProfDrawUs += drawUs;
	if (drawUs > specProfDrawMaxUs) specProfDrawMaxUs = drawUs;
	specProfDraws++;
}

void drawSpectrum() {
	if (!specFrameMutex) return;
	xSemaphoreTake(specFrameMutex, portMAX_DELAY);
	specDrawFrame();
	xSemaphoreGive(specFrameMutex);
}
