#pragma once

SOC_RESERVE_MEMORY_REGION(0x3ffe8000, 0x3fff8000, spec_rf_dump);

#define SPEC_FFT_MAX 1024
#define SPEC_RAW_SAMPLES 16384
#define SPEC_FLOOR_SAMPLES 2048
#define SPEC_FFT_BUDGET 2048
#define SPEC_BLOCKS_MIN 8
#define SPEC_BLOCKS_MAX 32
#define SPEC_BLOCKS_EVEN 4
#define SPEC_BLOCK_SLOTS (SPEC_RAW_SAMPLES / 64)
#define SPEC_OVERLAP 1
#define SPEC_HW_AGC 0
#define SPEC_AUTO_GAIN 1
#if SPEC_AUTO_GAIN && !SPEC_HW_AGC
#define SPEC_RX_GAIN 50
#else
#define SPEC_RX_GAIN -1
#endif
#define SPEC_GAIN_STEP 10
#define SPEC_GAIN_MIN 20
#define SPEC_CLIP_LEVEL 508
#define SPEC_CLIP_MAX 8
#define SPEC_STAGE_WORDS 2048
#define SPEC_HOP_SPACING_MHZ 16
#define SPEC_CLEAN_SPACING_MHZ 12
#define SPEC_HOP_MAX ((SPEC_SPAN_MAX_MHZ / SPEC_CLEAN_SPACING_MHZ) + 2)
static volatile int specHopSpacing = SPEC_HOP_SPACING_MHZ;

void specSetClean(bool on) {
	specHopSpacing = on ? SPEC_CLEAN_SPACING_MHZ : SPEC_HOP_SPACING_MHZ;
	specRangeDirty = true;
}
#define SPEC_RX_LO_MAX_MHZ 2910
#define SPEC_DC_MASK_BINS 2
#define SPEC_ADC_FORCE (BIT(9) | BIT(8))
#define SPEC_DUMP_SENTINEL 0xa55aa55au
#define SPEC_RAW_SCALE 4.0f
static float specTuneScale = 0.7f;
static bool specViaLo = false;
#define SPEC_IQ_SWAP 0

static uint32_t *const specRawMem = (uint32_t *)0x3ffe8000;
static portMUX_TYPE specDumpMux = portMUX_INITIALIZER_UNLOCKED;

static int16_t specHopMhz[SPEC_HOP_MAX];
static int specHopCount = 0;
static float specFsMhz = 80.0f;
static uint32_t specRateBits = 0;

static void specGenerateHops() {
	specHopCount = 0;
	const int spacing = specHopSpacing;
	int endMhz = specStartMhz + specSpanMhz;
	int centre = max(specStartMhz + spacing / 2, SPEC_LO_MIN_MHZ);
	do {
		int lo = min(centre, SPEC_RX_LO_MAX_MHZ);
		specHopMhz[specHopCount++] = (int16_t)lo;
		if (lo == SPEC_RX_LO_MAX_MHZ) break;
		centre += spacing;
	} while (centre - spacing / 2 < endMhz && specHopCount < SPEC_HOP_MAX);
	int last = specHopMhz[specHopCount - 1];
	int extra = min(endMhz - spacing / 2, SPEC_RX_LO_MAX_MHZ);
	if (specHopCount < SPEC_HOP_MAX && last + spacing / 2 < endMhz && extra > last)
		specHopMhz[specHopCount++] = (int16_t)extra;
}

#define SPEC_FFT_PSRAM 1
static float *specRe = nullptr;
static float *specIm = nullptr;
static float *specWin = nullptr;
static float *specCos = nullptr;
static float *specSin = nullptr;
static uint16_t *specRev = nullptr;
static uint8_t specOwner[SPEC_BINS_MAX];
static int16_t specColLo[SPEC_BINS_MAX];
static int16_t specColHi[SPEC_BINS_MAX];
static int specFftN = 256;
static float specPowNorm;
static float specBinsPerMhz;
static float specBest[SPEC_BINS_MAX];
static float specBest2[SPEC_BINS_MAX];
static float *specRe2 = nullptr;
static float *specIm2 = nullptr;
static float specNoiseRef = 0.0f;
static int16_t specHopColFirst[SPEC_HOP_MAX];
static int16_t specHopColEnd[SPEC_HOP_MAX];
static float specColGain[SPEC_BINS_MAX];
static void specBuildColGain();

static void specRawBuildTables() {
	const float twoPi = 6.28318530717958647692f;
	float sw2 = 0.0f;
	specNoiseRef = 0.0f;
	specFftN = specSpanMhz <= 30 ? 1024 : specSpanMhz <= 60 ? 512 : 256;
	if (specFsMhz < 30.0f) specFftN /= 4;
	else if (specFsMhz < 60.0f) specFftN /= 2;
	for (int j = 0; j < specFftN; j++) {
		specWin[j] = 0.5f - 0.5f * cosf(twoPi * j / specFftN);
		sw2 += specWin[j] * specWin[j];
	}
	specPowNorm = 1.0f / (specFftN * sw2);
	const float binMhz = specFsMhz / specFftN;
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
	for (int h = 0; h < SPEC_HOP_MAX; h++) specHopColFirst[h] = specHopColEnd[h] = 0;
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
		if (specHopColEnd[best] == 0) specHopColFirst[best] = (int16_t)i;
		specHopColEnd[best] = (int16_t)(i + 1);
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
	specBuildColGain();
}

#pragma GCC push_options
#pragma GCC optimize("O3")

#include "spec_fft.h"

static void specRawFft(float *re, float *im) {
	specFftRun(re, im, specFftN, specCos, specSin);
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
#define SPEC_SPUR_REACH_MHZ 10

#define SPEC_FLOOR_MAX_MHZ 2250
#define SPEC_FLOOR_STEP_MHZ 8
#define SPEC_FLOOR_POINTS ((SPEC_FLOOR_MAX_MHZ - SPEC_LO_MIN_MHZ) / SPEC_FLOOR_STEP_MHZ + 1)
#define SPEC_FLOOR_CAPTURES 16
#define SPEC_FLOOR_SHAPE 17
static float specFloor[SPEC_FLOOR_POINTS];
static float specFloorShape[SPEC_FLOOR_SHAPE];
static float specFloorRef = 0.0f;
static float specFloorFs = 0.0f;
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
	          nvs_set_blob(h, "fs", &specFloorFs, sizeof(specFloorFs)) == ESP_OK &&
	          nvs_commit(h) == ESP_OK;
	nvs_close(h);
	Serial.println(ok ? "floor cal saved" : "floor cal: save failed");
}

static void specFloorLoad() {
	nvs_handle_t h;
	if (nvs_open("floorcal", NVS_READONLY, &h) != ESP_OK) return;
	size_t a = sizeof(specFloor), b = sizeof(specFloorShape), c = sizeof(specFloorRef), d = sizeof(specFloorFs);
	specFloorDone = nvs_get_blob(h, "floor", specFloor, &a) == ESP_OK && a == sizeof(specFloor) &&
	                nvs_get_blob(h, "shape", specFloorShape, &b) == ESP_OK && b == sizeof(specFloorShape) &&
	                nvs_get_blob(h, "ref", &specFloorRef, &c) == ESP_OK && c == sizeof(specFloorRef) &&
	                nvs_get_blob(h, "fs", &specFloorFs, &d) == ESP_OK && d == sizeof(specFloorFs);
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
	specBuildColGain();
	nvs_handle_t h;
	if (nvs_open("floorcal", NVS_READWRITE, &h) == ESP_OK) {
		nvs_erase_all(h);
		nvs_commit(h);
		nvs_close(h);
	}
	Serial.println("floor cal cleared");
}

static float specFloorGain(int hop, float mhz) {
	if (!specFloorDone || specFloorFs != specFsMhz) return 1.0f;
	float o = constrain(mhz - specHopMhz[hop] + SPEC_FLOOR_SHAPE / 2, 0.0f, SPEC_FLOOR_SHAPE - 1.0f);
	int j = min((int)o, SPEC_FLOOR_SHAPE - 2);
	float shape = specFloorShape[j] + (specFloorShape[j + 1] - specFloorShape[j]) * (o - j);
	if (shape <= 0.0f) return 1.0f;
	if (specHopMhz[hop] > SPEC_FLOOR_MAX_MHZ) return constrain(sqrtf(1.0f / shape), 0.8f, 3.0f);
	float pos = constrain((specHopMhz[hop] - SPEC_LO_MIN_MHZ) / (float)SPEC_FLOOR_STEP_MHZ, 0.0f, SPEC_FLOOR_POINTS - 1.0f);
	const float edge = (2210 - SPEC_LO_MIN_MHZ) / (float)SPEC_FLOOR_STEP_MHZ - 1.0f;
	if (specHopMhz[hop] < 2210 && pos > edge) pos = edge;
	int i = min((int)pos, SPEC_FLOOR_POINTS - 2);
	float level = specFloor[i] + (specFloor[i + 1] - specFloor[i]) * (pos - i);
	if (level <= 0.0f) return 1.0f;
	return constrain(sqrtf(specFloorRef / (level * shape)), 0.8f, 3.0f);
}

static void specBuildColGain() {
	for (int i = 0; i < SPEC_BINS; i++)
		specColGain[i] = specFloorGain(specOwner[i], specStartMhz + (i + 0.5f) * specSpanMhz / SPEC_BINS);
}

struct SpecJob {
	const uint32_t *w;
	int hop;
	int gain;
	float meanRe, meanIm;
	int count;
	bool scan, staged;
	int64_t sumRe, sumIm;
};

static SpecJob specJob;
static uint16_t specBlocks[SPEC_BLOCKS_MAX];
static int32_t specEnergy[SPEC_BLOCK_SLOTS];
static SemaphoreHandle_t specJobStart = nullptr;
static SemaphoreHandle_t specJobDone = nullptr;
static uint32_t *specStage = nullptr;
static int specHopGain[SPEC_HOP_MAX];
static int specJobNext = 0;

static void specBorrowBins(float *fr, float *fi, int centre) {
	const int m = specFftN - 1;
	for (int d = -SPEC_DC_MASK_BINS; d <= SPEC_DC_MASK_BINS; d++) {
		int src = d <= 0 ? d - SPEC_DC_MASK_BINS - 1 : d + SPEC_DC_MASK_BINS + 1;
		int k = (centre + d) & m;
		src = (centre + src) & m;
		fr[k] = fr[src];
		fi[k] = fi[src];
	}
}

static void specSegments(const SpecJob &job, float *fr, float *fi, float *best) {
	const uint32_t *w = job.w;
	const int hop = job.hop;
	const float meanRe = job.meanRe, meanIm = job.meanIm;
	const int n = (specHopMhz[hop] + SPEC_SPUR_STEP_MHZ / 2) / SPEC_SPUR_STEP_MHZ;
	const int rel = n * SPEC_SPUR_STEP_MHZ - specHopMhz[hop];
	const bool spur = rel != 0 && abs(rel) <= SPEC_SPUR_REACH_MHZ && abs(rel) <= specFsMhz / 2;
	const int spurBin = (int)lroundf(rel * specBinsPerMhz);
	for (int i = 0; i < SPEC_BINS; i++) best[i] = 0.0f;
	const int colFirst = specHopColFirst[hop], colEnd = specHopColEnd[hop];
	for (int s; (s = __atomic_fetch_add(&specJobNext, 1, __ATOMIC_RELAXED)) < job.count;) {
		const uint32_t *p = w + (job.staged ? s : specBlocks[s]) * specFftN;
		for (int j = 0; j < specFftN; j++) {
			int32_t re, im;
			specRawSample(p[j], re, im);
			int r = specRev[j];
			fr[r] = ((float)re - meanRe) * specWin[j];
			fi[r] = ((float)im - meanIm) * specWin[j];
		}
		specRawFft(fr, fi);
		specBorrowBins(fr, fi, 0);
		if (spur) specBorrowBins(fr, fi, spurBin);
		for (int i = colFirst; i < colEnd; i++) {
			float sum = 0.0f;
			for (int k = specColLo[i]; k < specColHi[i]; k++) {
				int b = k & (specFftN - 1);
				sum += fr[b] * fr[b] + fi[b] * fi[b];
			}
			float pw = sum / (specColHi[i] - specColLo[i]) * specPowNorm * specBinsPerMhz;
			if (specColHi[i] - specColLo[i] == 2) pw *= 1.07f;
			if (pw > best[i]) best[i] = pw;
		}
	}
}

enum { PF_TUNE, PF_SCAN, PF_COPY, PF_FFT, PF_JOIN, PF_OUT, PF_WORK,
	PF_CLEAR, PF_SMOOTH, PF_PLOT, PF_DECOR, PF_LOCK, PF_PUSH, PF_TEXT, PF_LABEL, PF_WFCALC, PF_WFPUSH, PF_COUNT };
static volatile uint32_t specProfStage[PF_COUNT];

static inline uint32_t specProfMark(int id, uint32_t since) {
	uint32_t now = micros();
	specProfStage[id] += now - since;
	return now;
}

static void specScanBlocks(const uint32_t *w, int first, int last, int64_t &sumRe, int64_t &sumIm) {
	const int shift = __builtin_ctz(specFftN);
	int64_t totalRe = 0, totalIm = 0;
	for (int b = first; b < last; b++) {
		const uint32_t *p = w + b * specFftN;
		int32_t re0 = 0, im0 = 0;
		uint32_t sq = 0;
		for (int j = 0; j < specFftN; j++) {
			int32_t re, im;
			specRawSample(p[j], re, im);
			re0 += re;
			im0 += im;
			sq += (uint32_t)(re * re + im * im);
		}
		totalRe += re0;
		totalIm += im0;
		specEnergy[b] = (int32_t)(sq - (uint32_t)(((int64_t)re0 * re0 + (int64_t)im0 * im0) >> shift));
	}
	sumRe = totalRe;
	sumIm = totalIm;
}

static void specWorkerStart() {
#if SPEC_OVERLAP
	specStage = (uint32_t *)heap_caps_malloc(SPEC_STAGE_WORDS * sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_32BIT);
	Serial.printf("stage %p\n", specStage);
#endif
	specJobStart = xSemaphoreCreateBinary();
	specJobDone = xSemaphoreCreateBinary();
	if (specJobStart && specJobDone && xTaskCreatePinnedToCore([](void *_) {
		while (1) {
			xSemaphoreTake(specJobStart, portMAX_DELAY);
			uint32_t workStart = micros();
			if (specJob.scan) {
				const int total = SPEC_RAW_SAMPLES / specFftN;
				specScanBlocks(specJob.w, total / 2, total, specJob.sumRe, specJob.sumIm);
			} else {
				specSegments(specJob, specRe2, specIm2, specBest2);
			}
			specProfMark(PF_WORK, workStart);
			xSemaphoreGive(specJobDone);
		}
	}, "spec fft", 3000, NULL, 3, NULL, 1) == pdPASS) return;
	if (specJobStart) vSemaphoreDelete(specJobStart);
	specJobStart = nullptr;
}

static int specPickBlocks(const uint32_t *w, float &meanRe, float &meanIm) {
	uint32_t scanStart = micros();
	const int total = SPEC_RAW_SAMPLES / specFftN;
	const bool dual = specJobStart != nullptr;
	if (dual) {
		specJob.scan = true;
		xSemaphoreGive(specJobStart);
	}
	int64_t sumRe, sumIm;
	specScanBlocks(w, 0, dual ? total / 2 : total, sumRe, sumIm);
	if (dual) {
		xSemaphoreTake(specJobDone, portMAX_DELAY);
		sumRe += specJob.sumRe;
		sumIm += specJob.sumIm;
	}
	meanRe = (float)sumRe / SPEC_RAW_SAMPLES;
	meanIm = (float)sumIm / SPEC_RAW_SAMPLES;

	int count = min(constrain(SPEC_FFT_BUDGET / specFftN, SPEC_BLOCKS_MIN, SPEC_BLOCKS_MAX), total);
	int n = 0;
	for (int i = 0; i < SPEC_BLOCKS_EVEN && n < count; i++) {
		int b = (2 * i + 1) * total / (2 * SPEC_BLOCKS_EVEN);
		specBlocks[n++] = (uint16_t)b;
		specEnergy[b] = -1;
	}
	while (n < count) {
		int top = 0;
		for (int b = 1; b < total; b++)
			if (specEnergy[b] > specEnergy[top]) top = b;
		specBlocks[n++] = (uint16_t)top;
		specEnergy[top] = -1;
	}
	specProfMark(PF_SCAN, scanStart);
	return n;
}

static void specPrepareHop(const uint32_t *w, int hop) {
	specJob.hop = hop;
	specJob.gain = specHopGain[hop];
	specJob.w = w;
	specJob.count = specPickBlocks(w, specJob.meanRe, specJob.meanIm);
	specJob.staged = false;
}

static bool specCanOverlap() {
	const int count = min(constrain(SPEC_FFT_BUDGET / specFftN, SPEC_BLOCKS_MIN, SPEC_BLOCKS_MAX), SPEC_RAW_SAMPLES / specFftN);
	return specStage && specJobStart && count * specFftN <= SPEC_STAGE_WORDS;
}

static void specStageHop() {
	uint32_t copyStart = micros();
	for (int s = 0; s < specJob.count; s++) {
		volatile uint32_t *dst = specStage + s * specFftN;
		const uint32_t *src = specJob.w + specBlocks[s] * specFftN;
		for (int j = 0; j < specFftN; j++) dst[j] = src[j];
	}
	specJob.w = specStage;
	specJob.staged = true;
	specProfMark(PF_COPY, copyStart);
}

static void specProcessStart() {
	specJobNext = 0;
	if (specJobStart) {
		specJob.scan = false;
		xSemaphoreGive(specJobStart);
	}
}

static float specHopQuartile(int hop) {
	static float *v = nullptr;
	if (!v) v = (float *)heap_caps_malloc(SPEC_BINS_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!v) return 0.0f;
	int n = 0;
	for (int i = specHopColFirst[hop]; i < specHopColEnd[hop]; i++) {
		float x = sqrtf(specBest[i]) * SPEC_RAW_SCALE;
		int j = n++;
		for (; j > 0 && v[j - 1] > x; j--) v[j] = v[j - 1];
		v[j] = x;
	}
	return n ? v[n / 4] : 0.0f;
}

static void specProcessFinish(int32_t *out) {
	const int hop = specJob.hop;
	const float gainComp = SPEC_RX_GAIN >= 0 ? powf(10.0f, (SPEC_RX_GAIN - specJob.gain) / 20.0f) : 1.0f;
	uint32_t mark = micros();
	specSegments(specJob, specRe, specIm, specBest);
	mark = specProfMark(PF_FFT, mark);
	if (specJobStart) {
		xSemaphoreTake(specJobDone, portMAX_DELAY);
		mark = specProfMark(PF_JOIN, mark);
		for (int i = 0; i < SPEC_BINS; i++)
			if (specBest2[i] > specBest[i]) specBest[i] = specBest2[i];
	}
	const float quart = specHopQuartile(hop);
	if (gainComp <= 1.0f && quart > 0.0f) {
		if (specNoiseRef <= 0.0f || quart < specNoiseRef) specNoiseRef = quart;
		else specNoiseRef *= 1.002f;
	}
	const float noise = specNoiseRef > 0.0f ? min(quart, specNoiseRef) : 0.0f;
	for (int i = specHopColFirst[hop]; i < specHopColEnd[hop]; i++) {
		float v = sqrtf(specBest[i]) * SPEC_RAW_SCALE * gainComp;
		if (gainComp > 1.0f && noise > 0.0f) {
			const float low = min(v, noise);
			v = sqrtf(max(v * v - (gainComp * gainComp - 1.0f) * noise * noise, low * low));
		}
		v *= specColGain[i];
		out[i] = v > 1023.0f ? 1023 : (int32_t)(v + 0.5f);
	}
	specProfMark(PF_OUT, mark);
}
#pragma GCC pop_options