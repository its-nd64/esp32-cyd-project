#pragma once

// Static data and IRAM must not overlap the dump window; there is no linker assert.
extern "C" int _bss_end, _data_end, _iram_end;
static bool specRawMemoryOk() {
	return (uintptr_t)&_bss_end <= 0x3ffe8000u && (uintptr_t)&_data_end <= 0x3ffe8000u &&
	       (uintptr_t)&_iram_end <= 0x400a8000u;
}

#define SPEC_SKIP_RETUNE 1
static int specTunedMhz = -1;

static auto specRxGainForce = (void (*)(int, int))0x4000351c;
static int specGainWant = SPEC_RX_GAIN;
static int specGainNow = -1;
static volatile int specManualGain = -1;
static int specShownGain = SPEC_RX_GAIN;

void specSetGain(int gain) {
	const int top = (int)((REG_READ(0x3ff5c02c) >> 8) & 0x7f);
	specManualGain = gain < 0 ? -1 : min(gain, top);
}

static void specRxAgcOn() {
	if (SPEC_RX_GAIN >= 0) specRxGainForce(0, 0);
	ram_enable_agc();
}

// RX path and RX clock on, TX off, fixed gain.
static void specRawRadioPrep() {
	specTunedMhz = -1;
	rom_pbus_workmode();
	rom_pbus_xpd_tx_off();
	rom_pbus_xpd_rx_on(1);
	rom_set_rxclk_en(1);
#if SPEC_HW_AGC
	ram_enable_agc();
#else
	ram_disable_agc(); // pbus work-mode setup releases a forced gain, so (re)apply the fixed gain after it
#endif
	if (SPEC_RX_GAIN >= 0) {
		specRxGainForce(1, SPEC_RX_GAIN);
		specGainNow = SPEC_RX_GAIN;
		static bool shown = false;
		if (!shown) {
			shown = true;
			Serial.printf("rx gain %d, max %u\n", SPEC_RX_GAIN, (unsigned)((REG_READ(0x3ff5c02c) >> 8) & 0x7f));
		}
	}
	specFilterApply();
}

void specSetFilter(int code) {
	specFiltCode = code < 0 ? -1 : min(code, 127);
	specTunedMhz = -1;
}

static volatile bool specCaptureWaiting = false;

static uint32_t specCap[16];
static int specCapMhz[16];

static uint32_t specLutRead(unsigned addr) {
	REG_WRITE(0x3ff4e0c4, (REG_READ(0x3ff4e0c4) & ~0xffu) | addr);
	return REG_READ(0x3ff4e0c0);
}

static void specLutWrite(unsigned addr, uint32_t val) {
	REG_WRITE(0x3ff4e0c4, (REG_READ(0x3ff4e0c4) & ~0xffu) | addr);
	REG_WRITE(0x3ff4e148, val);
	REG_SET_BIT(0x3ff4e0c4, 0x200u);
	REG_CLR_BIT(0x3ff4e0c4, 0x200u);
}

static bool specTuneCal(int mhz) {
	if (mhz < SPEC_LO_MIN_MHZ || mhz > SPEC_LO_MAX_MHZ) return false;
	bool alt = mhz < 2210;
	specReg2Restore();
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
	if (!ok && mhz < 1810) {
		specReg2Saved = (int)ram_chip_i2c_readReg(0x62, 1, 2);
		ram_chip_i2c_writeReg(0x62, 1, 2, 0x8fu);
		delayMicroseconds(300);
		ok = !(ram_chip_i2c_readReg(0x62, 1, 7) & 0x30);
	}
	phy_dis_hw_set_freq();
	specCap[slot] = specLutRead(idx * 3);
	specCapMhz[slot] = ok ? mhz : 0;
	specLutWrite(idx * 3, w0);
	specLutWrite(idx * 3 + 1, w1);
	return ok;
}

static IRAM_ATTR bool specDump(int samples, uint32_t rateBits, uint32_t *cycles) {
	specRawSeq++;
	specRawMem[0] = SPEC_DUMP_SENTINEL;
	specRawMem[samples - 1] = SPEC_DUMP_SENTINEL;

	const uint32_t adcPrev = DPORT_REG_READ(0x3ff460a0) & SPEC_ADC_FORCE;
	DPORT_REG_WRITE(0x3ff460a0, DPORT_REG_READ(0x3ff460a0) | SPEC_ADC_FORCE);
	ets_delay_us(2);

	const uint32_t ctrl = (uint32_t)samples | BIT(31) | rateBits;
	const uint32_t limit = ets_get_cpu_frequency() * 3000u;
	uint32_t result, status, t0, t1;
	portENTER_CRITICAL(&specDumpMux);
	const uint32_t owner = DPORT_REG_READ(DPORT_IRAM_DRAM_AHB_SEL_REG);
	const uint32_t bytes = REG_READ(0x60033dc4);
	DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, (owner & ~DPORT_MAC_DUMP_MODE_M) | (3 << DPORT_MAC_DUMP_MODE_S));
	REG_WRITE(0x60033dc4, 0x03020100);
	REG_WRITE(0x60033d90, ctrl);
	REG_SET_BIT(0x60033d90, BIT(19));
	t0 = xthal_get_ccount();
	REG_CLR_BIT(0x60033d90, BIT(19));
	do {
		t1 = xthal_get_ccount();
	} while (!(REG_READ(0x60033d90) & BIT(18)) && t1 - t0 < limit);
	result = REG_READ(0x60033d90);
	status = REG_READ(0x60033d94);
	REG_WRITE(0x60033d90, 0);
	ets_delay_us(10);
	DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, owner);
	REG_WRITE(0x60033dc4, bytes);
	portEXIT_CRITICAL(&specDumpMux);

	DPORT_REG_WRITE(0x3ff460a0, (DPORT_REG_READ(0x3ff460a0) & ~SPEC_ADC_FORCE) | adcPrev);

	if (cycles) *cycles = t1 - t0;
	return (result & BIT(18)) && (status & 0x7fff) == samples &&
	       specRawMem[0] != SPEC_DUMP_SENTINEL && specRawMem[samples - 1] != SPEC_DUMP_SENTINEL;
}

static IRAM_ATTR bool specRawCapture(int hopMhz) {
	if (!SPEC_SKIP_RETUNE || hopMhz != specTunedMhz) {
		uint32_t tuneStart = micros();
		specTunedMhz = -1;
		if (!specTuneCal(hopMhz)) return false;
		specRawRadioPrep();
		specTunedMhz = hopMhz;
		ets_delay_us(20);
		specProfMark(PF_TUNE, tuneStart);
	}
	if (SPEC_RX_GAIN >= 0 && specGainWant != specGainNow) {
		specRxGainForce(1, specGainWant);
		specGainNow = specGainWant;
		ets_delay_us(10);
	}
	return specDump(SPEC_RAW_SAMPLES, specRateBits, nullptr);
}

#define SPEC_TARGET_MSPS 16.0f

static void specProbeRate() {
	static bool probed = false;
	if (probed) return;
	for (uint32_t code = 0; code < 8; code++) {
		uint32_t cycles = 0;
		bool ok = specDump(8192, code << 15, &cycles);
		float msps = cycles ? 8192.0f * ets_get_cpu_frequency() / cycles : 0.0f;
		Serial.printf("rate code %u: %s %.1f MS/s\n", (unsigned)code, ok ? "ok" : "fail", msps);
		if (code == 0 && !ok) return;
		if (ok && fabsf(msps - SPEC_TARGET_MSPS) < SPEC_TARGET_MSPS * 0.1f) {
			specRateBits = code << 15;
			specFsMhz = SPEC_TARGET_MSPS;
			break;
		}
	}
	probed = true;
	Serial.printf("sample rate %.0f MS/s\n", specFsMhz);
}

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
static uint32_t specProfWaitUs, specProfCapUs, specProfProcUs, specProfSweepUs, specProfSweeps, specProfRecap;
static volatile uint32_t specProfDrawUs, specProfDrawMaxUs, specProfDraws;

static void specProfReport() {
	static uint32_t last = 0;
	uint32_t now = micros();
	uint32_t span = now - last;
	if (span < 1000000 || !specProfSweeps) return;
	float n = specProfSweeps * 1000.0f;
	float d = specProfDraws ? specProfDraws * 1000.0f : 1.0f;
	Serial.printf("St %u Sp %u hops %d N %d %s sweep %.1f/s %.2fms (wait %.2f cap %.2f fft %.2f) draw %.1f/s %.2fms max %.2fms\n",
	              specStartMhz, specSpanMhz, specHopCount, specFftN, specJobStart ? "dual" : "single",
	              specProfSweeps * 1e6f / span, specProfSweepUs / n, specProfWaitUs / n, specProfCapUs / n, specProfProcUs / n,
	              specProfDraws * 1e6f / span, specProfDrawUs / d, specProfDrawMaxUs / 1000.0f);
	auto sw = [&](int id) { return specProfStage[id] / n; };
	auto dr = [&](int id) { return specProfStage[id] / d; };
	Serial.printf(" sweep: tune %.2f dump %.2f scan %.2f copy %.2f fft0 %.2f join %.2f out %.2f | core1 work %.2f | ovl %d recap %u\n",
	              sw(PF_TUNE), specProfCapUs / n - sw(PF_TUNE), sw(PF_SCAN), sw(PF_COPY), sw(PF_FFT), sw(PF_JOIN), sw(PF_OUT), sw(PF_WORK),
	              specCanOverlap(), (unsigned)specProfRecap);
	specProfRecap = 0;
	Serial.printf(" draw: clear %.2f smooth %.2f plot %.2f decor %.2f lock %.2f push %.2f text %.2f label %.2f wfcalc %.2f wfpush %.2f\n",
	              dr(PF_CLEAR), dr(PF_SMOOTH), dr(PF_PLOT), dr(PF_DECOR), dr(PF_LOCK), dr(PF_PUSH), dr(PF_TEXT), dr(PF_LABEL), dr(PF_WFCALC), dr(PF_WFPUSH));
	Serial.printf(" heap: 8bit %u (big %u) 32bit %u\n",
	              (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
	              (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
	              (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_32BIT));
	for (int i = 0; i < PF_COUNT; i++) specProfStage[i] = 0;
	specProfWaitUs = specProfCapUs = specProfProcUs = specProfSweepUs = specProfSweeps = 0;
	specProfDrawUs = specProfDrawMaxUs = specProfDraws = 0;
	last = now;
}

#define SPEC_MAX_HOLD 1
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

#define SPEC_FLOOR_SPIKE 2.0f
#define SPEC_FLOOR_OUTLIER 1.5f
#define SPEC_FLOOR_WINDOW 10

static void specFloorReject(const float *in, float *out) {
	const int split = (2210 - SPEC_LO_MIN_MHZ + SPEC_FLOOR_STEP_MHZ - 1) / SPEC_FLOOR_STEP_MHZ;
	for (int p = 0; p < SPEC_FLOOR_POINTS; p++) {
		int first = p < split ? 0 : split;
		int last = p < split ? split : SPEC_FLOOR_POINTS;
		float win[2 * SPEC_FLOOR_WINDOW + 1];
		int n = 0;
		for (int q = max(first, p - SPEC_FLOOR_WINDOW); q < min(last, p + SPEC_FLOOR_WINDOW + 1); q++)
			if (in[q] > 0.0f) win[n++] = in[q];
		out[p] = in[p];
		if (!n) continue;
		qsort(win, n, sizeof(float), specFloorCompare);
		float mid = win[n / 2];
		if (in[p] > mid * SPEC_FLOOR_OUTLIER) {
			out[p] = mid;
			Serial.printf("floor cal: signal at %d MHz ignored\n", SPEC_LO_MIN_MHZ + p * SPEC_FLOOR_STEP_MHZ);
		}
	}
}

static void specRunFloorCal() {
	specFloorCalRequested = false;
	specFloorCalAbort = false;
	if (!specMemOk) return;
	float *acc = (float *)heap_caps_malloc((SPEC_FLOOR_CAPTURES + 2) * SPEC_FFT_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!acc) acc = (float *)heap_caps_malloc((SPEC_FLOOR_CAPTURES + 2) * SPEC_FFT_MAX * sizeof(float), MALLOC_CAP_8BIT);
	if (!acc) {
		Serial.println("floor cal: no memory");
		return;
	}
	float *sorted = acc + SPEC_FFT_MAX;
	float *shots = sorted + SPEC_FFT_MAX;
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
		int shotCount = 0;
		for (int r = 0; r < SPEC_FLOOR_CAPTURES; r++) {
			xSemaphoreTake(drawSemaphore, portMAX_DELAY);
			bool captured = specRawCapture(mhz);
			xSemaphoreGive(drawSemaphore);
			if (!captured) continue;
			int64_t sumRe = 0, sumIm = 0;
			for (int j = 0; j < SPEC_FLOOR_SAMPLES; j++) {
				int32_t re, im;
				specRawSample(specRawMem[j], re, im);
				sumRe += re;
				sumIm += im;
			}
			float meanRe = (float)sumRe / SPEC_FLOOR_SAMPLES;
			float meanIm = (float)sumIm / SPEC_FLOOR_SAMPLES;
			float *shot = shots + shotCount * SPEC_FFT_MAX;
			for (int k = 0; k < specFftN; k++) shot[k] = 0.0f;
			for (int seg = 0; seg < SPEC_FLOOR_SAMPLES / specFftN; seg++) {
				for (int j = 0; j < specFftN; j++) {
					int32_t re, im;
					specRawSample(specRawMem[seg * specFftN + j], re, im);
					specRe[specRev[j]] = ((float)re - meanRe) * specWin[j];
					specIm[specRev[j]] = ((float)im - meanIm) * specWin[j];
				}
				specRawFft(specRe, specIm);
				for (int k = 0; k < specFftN; k++) shot[k] += specRe[k] * specRe[k] + specIm[k] * specIm[k];
			}
			shotCount++;
		}
		const int keep = (shotCount + 1) / 2;
		for (int k = 0; k < specFftN; k++) {
			float v[SPEC_FLOOR_CAPTURES];
			for (int r = 0; r < shotCount; r++) v[r] = shots[r * SPEC_FFT_MAX + k];
			qsort(v, shotCount, sizeof(float), specFloorCompare);
			acc[k] = 0.0f;
			for (int r = 0; r < keep; r++) acc[k] += v[r];
		}
		const int blocks = keep * (SPEC_FLOOR_SAMPLES / specFftN);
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
				if (acc[k & (specFftN - 1)] > median * SPEC_FLOOR_SPIKE) continue;
				int o = constrain((int)lroundf(off) + SPEC_FLOOR_SHAPE / 2, 0, SPEC_FLOOR_SHAPE - 1);
				shapeSum[o] += acc[k & (specFftN - 1)] / median;
				shapeCount[o]++;
			}
		}
		delay(1);
	}
	free(acc);
	if (specFloorCalAbort) return;
	specFloorReject(level, specFloor);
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
	specFloorFs = specFsMhz;
	specFloorDone = specFloorRef > 0.0f;
	if (specFloorDone) specFloorSave();
	for (int p = 0; p < SPEC_FLOOR_POINTS; p++)
		Serial.printf("floor %d MHz: %.4f\n", SPEC_LO_MIN_MHZ + p * SPEC_FLOOR_STEP_MHZ, specFloor[p]);
	Serial.printf("floor cal %u ms, ref %.4f\n", (unsigned)(millis() - start), specFloorRef);
	specLineEmaInit = false;
	specHoldReset();
}

#define SPEC_PROBE_SHOTS 16
static volatile int specProbeMhz = 0;
static volatile int specProbeMsps = 0;
static volatile int specCompareMhz = 0;

void specProbeStart(int mhz, int msps) {
	specProbeMsps = msps;
	specProbeMhz = mhz;
	menuIndex = 4;
}

void specCompareStart(int mhz) {
	specCompareMhz = mhz;
	menuIndex = 4;
}

static int specProbeCode(int msps) {
	for (int c = 0; c < 8; c++) {
		uint32_t cycles = 0;
		if (!specDump(8192, (uint32_t)c << 15, &cycles) || !cycles) continue;
		float got = 8192.0f * ets_get_cpu_frequency() / cycles;
		if (fabsf(got - msps) < msps * 0.1f) return c;
	}
	return -1;
}

static int specProbeMeasure(int mhz, int msps, int code, float *acc, int *peak) {
	const float oldFs = specFsMhz;
	const uint32_t oldBits = specRateBits;
	specFsMhz = msps;
	specRateBits = (uint32_t)code << 15;
	specRawBuildTables();
	const int manual = specManualGain;
	specGainWant = manual >= 0 ? manual : SPEC_RX_GAIN;
	specTunedMhz = -1;
	for (int k = 0; k < SPEC_FFT_MAX; k++) acc[k] = 0.0f;
	int blocks = 0;
	*peak = 0;
	for (int r = 0; r < SPEC_PROBE_SHOTS; r++) {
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
			*peak = max(*peak, (int)max(abs(re), abs(im)));
		}
		const float meanRe = (float)sumRe / SPEC_RAW_SAMPLES;
		const float meanIm = (float)sumIm / SPEC_RAW_SAMPLES;
		for (int seg = 0; seg < SPEC_RAW_SAMPLES / specFftN; seg++) {
			for (int j = 0; j < specFftN; j++) {
				int32_t re, im;
				specRawSample(specRawMem[seg * specFftN + j], re, im);
				specRe[specRev[j]] = ((float)re - meanRe) * specWin[j];
				specIm[specRev[j]] = ((float)im - meanIm) * specWin[j];
			}
			specRawFft(specRe, specIm);
			for (int k = 0; k < specFftN; k++) acc[k] += specRe[k] * specRe[k] + specIm[k] * specIm[k];
			blocks++;
		}
		delay(1);
	}
	for (int k = 0; k < specFftN && blocks; k++) acc[k] *= specPowNorm / blocks;
	const int bins = blocks ? specFftN : 0;
	specFsMhz = oldFs;
	specRateBits = oldBits;
	specGainWant = SPEC_RX_GAIN;
	specTunedMhz = -1;
	return bins;
}

static void specProbeDone() {
	specRawBuildTables();
	specHoldReset();
}

static void specRunProbe() {
	const int mhz = specProbeMhz;
	const int msps = specProbeMsps;
	specProbeMhz = 0;
	if (!specMemOk) return;
	const int code = specProbeCode(msps);
	float *acc = (float *)heap_caps_malloc(SPEC_FFT_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (code < 0 || !acc) {
		Serial.printf("probe: failed, rate code %d\n", code);
		free(acc);
		return;
	}
	int peak;
	const int n = specProbeMeasure(mhz, msps, code, acc, &peak);
	if (n) {
		Serial.printf("probe,%d,%d,filt,%d,peak,%d\n", mhz, msps, specFiltCode, peak);
		for (int k = -n / 2; k < n / 2; k++)
			Serial.printf("%.4f,%.2f\n", k * (float)msps / n, 10.0f * log10f(acc[k & (n - 1)] + 1e-12f));
		Serial.println("probe,end");
	} else {
		Serial.println("probe: capture failed");
	}
	free(acc);
	specProbeDone();
}

#define SPEC_CMP_RATES 3
#define SPEC_CMP_FILTS 3
#define SPEC_CMP_RUNS (SPEC_CMP_RATES * SPEC_CMP_FILTS)
#define SPEC_CMP_HALF 40
#define SPEC_CMP_ROWS (2 * SPEC_CMP_HALF + 1)

static int specCmpEdge(const float *db, float limit, int side) {
	int edge = 0;
	for (int f = 1; f <= SPEC_CMP_HALF; f++) {
		const float v = db[SPEC_CMP_HALF + side * f];
		if (isnan(v) || v < limit) break;
		edge = f;
	}
	return side * edge;
}

static void specRunCompare() {
	const int mhz = specCompareMhz;
	specCompareMhz = 0;
	if (!specMemOk) return;
	static const int rates[SPEC_CMP_RATES] = {80, 40, 16};
	static const int filts[SPEC_CMP_FILTS] = {-1, 0, 127};
	float *acc = (float *)heap_caps_malloc((SPEC_FFT_MAX + SPEC_CMP_RUNS * SPEC_CMP_ROWS) * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!acc) {
		Serial.println("compare: no memory");
		return;
	}
	float *table = acc + SPEC_FFT_MAX;
	for (int i = 0; i < SPEC_CMP_RUNS * SPEC_CMP_ROWS; i++) table[i] = NAN;
	int peaks[SPEC_CMP_RUNS] = {0};
	const int oldFilt = specFiltCode;
	for (int a = 0; a < SPEC_CMP_RATES; a++) {
		const int code = specProbeCode(rates[a]);
		for (int b = 0; b < SPEC_CMP_FILTS && code >= 0; b++) {
			if (menuIndex != 4) break;
			const int run = a * SPEC_CMP_FILTS + b;
			Serial.printf("compare: run %d/%d\n", run + 1, SPEC_CMP_RUNS);
			specFiltCode = filts[b];
			const int n = specProbeMeasure(mhz, rates[a], code, acc, &peaks[run]);
			static float sum[SPEC_CMP_ROWS];
			static int count[SPEC_CMP_ROWS];
			memset(sum, 0, sizeof(sum));
			memset(count, 0, sizeof(count));
			for (int k = -n / 2; k < n / 2; k++) {
				const int row = (int)lroundf(k * (float)rates[a] / n) + SPEC_CMP_HALF;
				if (row < 0 || row >= SPEC_CMP_ROWS) continue;
				sum[row] += acc[k & (n - 1)];
				count[row]++;
			}
			for (int row = 0; row < SPEC_CMP_ROWS; row++)
				if (count[row]) table[run * SPEC_CMP_ROWS + row] = 10.0f * log10f(sum[row] / count[row] + 1e-12f);
		}
	}
	specFiltCode = oldFilt;
	specFilterApply();

	Serial.printf("compare,%d\nmhz", mhz);
	for (int run = 0; run < SPEC_CMP_RUNS; run++)
		Serial.printf(",r%d_f%d", rates[run / SPEC_CMP_FILTS], filts[run % SPEC_CMP_FILTS]);
	Serial.println();
	for (int row = 0; row < SPEC_CMP_ROWS; row++) {
		Serial.printf("%d", row - SPEC_CMP_HALF);
		for (int run = 0; run < SPEC_CMP_RUNS; run++) {
			const float v = table[run * SPEC_CMP_ROWS + row];
			if (isnan(v)) Serial.print(",");
			else Serial.printf(",%.2f", v);
		}
		Serial.println();
	}

	Serial.println("rate,filt,adc_peak,ref_db,m1_lo,m1_hi,m3_lo,m3_hi,m10_lo,m10_hi,max_mhz,max_db");
	for (int run = 0; run < SPEC_CMP_RUNS; run++) {
		const float *db = table + run * SPEC_CMP_ROWS;
		float near[8];
		int n = 0, best = -1;
		for (int f = 1; f <= 4; f++) {
			if (!isnan(db[SPEC_CMP_HALF - f])) near[n++] = db[SPEC_CMP_HALF - f];
			if (!isnan(db[SPEC_CMP_HALF + f])) near[n++] = db[SPEC_CMP_HALF + f];
		}
		if (!n) continue;
		qsort(near, n, sizeof(float), specFloorCompare);
		const float ref = near[n / 2];
		for (int row = 0; row < SPEC_CMP_ROWS; row++)
			if (abs(row - SPEC_CMP_HALF) > 0 && !isnan(db[row]) && (best < 0 || db[row] > db[best])) best = row;
		Serial.printf("%d,%d,%d,%.2f", rates[run / SPEC_CMP_FILTS], filts[run % SPEC_CMP_FILTS], peaks[run], ref);
		static const float drop[3] = {1.0f, 3.0f, 10.0f};
		for (int d = 0; d < 3; d++)
			Serial.printf(",%d,%d", specCmpEdge(db, ref - drop[d], -1), specCmpEdge(db, ref - drop[d], 1));
		Serial.printf(",%d,%.2f\n", best - SPEC_CMP_HALF, db[best]);
	}
	Serial.println("compare,end");
	free(acc);
	specProbeDone();
}

static int specClipCount(int &peak) {
	int n = 0;
	peak = 0;
	for (int i = 0; i < SPEC_RAW_SAMPLES; i += 4) {
		int32_t re, im;
		specRawSample(specRawMem[i], re, im);
		const int level = (int)max(abs(re), abs(im));
		if (level > peak) peak = level;
		if (level >= SPEC_CLIP_LEVEL) n++;
	}
	return n;
}

#define SPEC_GAIN_QUIET_PEAK 128
#define SPEC_GAIN_QUIET_SWEEPS 8
static int specHopKey[SPEC_HOP_MAX];
static int specHopStart[SPEC_HOP_MAX];
static uint8_t specHopQuiet[SPEC_HOP_MAX];

static bool specCaptureHop(int h) {
	bool captured;
	const int manual = specManualGain;
	const bool automatic = SPEC_AUTO_GAIN && manual < 0;
	if (specHopKey[h] != specHopMhz[h]) {
		specHopKey[h] = specHopMhz[h];
		specHopStart[h] = SPEC_RX_GAIN;
		specHopQuiet[h] = 0;
	}
	specGainWant = manual >= 0 ? manual : specHopStart[h];
	int peak = 0;
	while (1) {
		uint32_t t0 = micros();
		specCaptureWaiting = true;
		xSemaphoreTake(drawSemaphore, portMAX_DELAY);
		specCaptureWaiting = false;
		uint32_t t1 = micros();
		captured = specRawCapture(specHopMhz[h]);
		uint32_t t2 = micros();
		xSemaphoreGive(drawSemaphore);
		specProfWaitUs += t1 - t0;
		specProfCapUs += t2 - t1;
		if (!automatic || !captured) break;
		if (specClipCount(peak) <= SPEC_CLIP_MAX || specGainWant - SPEC_GAIN_STEP < SPEC_GAIN_MIN) break;
		specGainWant -= SPEC_GAIN_STEP;
		specProfRecap++;
	}
	if (automatic && captured) {
		specHopStart[h] = specGainWant;
		if (peak >= SPEC_GAIN_QUIET_PEAK || specGainWant >= SPEC_RX_GAIN) {
			specHopQuiet[h] = 0;
		} else if (++specHopQuiet[h] >= SPEC_GAIN_QUIET_SWEEPS) {
			specHopStart[h] = min(specGainWant + SPEC_GAIN_STEP, SPEC_RX_GAIN);
			specHopQuiet[h] = 0;
		}
	}
	specHopGain[h] = specGainWant;
	specGainWant = SPEC_RX_GAIN;
	return captured;
}

static void specCollect(int32_t *out, bool *done) {
	const int hop = specJob.hop;
	uint32_t t = micros();
	specProcessFinish(out);
	specProfProcUs += micros() - t;
	done[hop] = !specHopBlank(hop, out);
}

#define SPEC_CARRY_MAX_US 200000
static int specCarryMhz = -1;
static uint32_t specCarrySeq = 0;
static uint32_t specCarryUs = 0;
static uint32_t specYieldMs = 0;

void spectrumSweepOnce() {
	uint32_t sweepStart = micros();
	int writeIdx = 1 - specActiveBuf;
	int32_t *out = spectrumPowerBuf[writeIdx];
	bool done[SPEC_HOP_MAX] = {false};
	bool tried[SPEC_HOP_MAX] = {false};
	const bool carried = specCarryMhz == specHopMhz[0] && specCarrySeq == specRawSeq &&
	                     micros() - specCarryUs < SPEC_CARRY_MAX_US;
	specCarryMhz = -1;
	if (specMemOk && specCanOverlap()) {
		bool pending = false;
		for (int h = 0; h < specHopCount; h++) {
			bool captured = (h == 0 && carried) || specCaptureHop(h);
			tried[h] = true;
			if (pending) specCollect(out, done);
			pending = captured;
			if (!captured) continue;
			uint32_t t = micros();
			specPrepareHop(specRawMem, h);
			specStageHop();
			specProcessStart();
			specProfProcUs += micros() - t;
		}
		if (pending) {
			if (specCaptureHop(0)) {
				specCarryMhz = specHopMhz[0];
				specCarrySeq = specRawSeq;
				specCarryUs = micros();
			}
			specCollect(out, done);
		}
	}
	for (int h = 0; h < specHopCount; h++) {
		for (int t = 0; specMemOk && !done[h] && t < 3; t++) {
			if (t || tried[h]) specRawRadioPrep();
			if (!specCaptureHop(h)) continue;
			uint32_t t3 = micros();
			specPrepareHop(specRawMem, h);
			specProcessStart();
			specProcessFinish(out);
			specProfProcUs += micros() - t3;
			done[h] = !specHopBlank(h, out);
		}
		if (!done[h]) {
			// failed capture reads as zeros, which the entry sequence treats as "radio not up" and retries
			for (int i = 0; i < SPEC_BINS; i++)
				if (specOwner[i] == h) out[i] = specBufActive ? spectrumPowerBuf[specActiveBuf][i] : 0;
		}
	}
	specActiveBuf = writeIdx;
	int lowest = specHopGain[0];
	for (int h = 1; h < specHopCount; h++) lowest = min(lowest, specHopGain[h]);
	specShownGain = lowest;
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
	if (millis() - specYieldMs >= 1000) {
		specYieldMs = millis();
		vTaskDelay(1);
	}
}