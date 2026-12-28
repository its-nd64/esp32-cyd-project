#pragma once
#include "spec_radio.h"
#include "spec_dsp.h"
#include "spec_capture.h"
#include "spec_draw.h"

inline bool specSweepAllZero() {
	int32_t *buf = spectrumPowerBuf[specActiveBuf];
	for (int i = 0; i < SPEC_BINS; i++) if (buf[i] != 0) return false;
	return true;
}

// specBufActive: rotation, scroll window and buffers are ready. Only this task changes it,
// and only after an entry or exit has fully completed.
inline void restoreNormalDisplayHardware() {
	xSemaphoreTake(drawSemaphore, portMAX_DELAY);
	// Set rotation before reading height(): it differs between rotations.
	tft.setRotation(displayFlipped ? 1 : 3);
	uint16_t fullH = tft.height();
	tft.writecommand(0x33);
	tft.writedata(0); tft.writedata(0);
	tft.writedata(fullH >> 8); tft.writedata(fullH & 0xFF);
	tft.writedata(0); tft.writedata(0);
	tft.writecommand(0x37);
	tft.writedata(0); tft.writedata(0);
	specScrollInit = false;
	specRadioRelease();
	if (specViaLo) ram_chip_i2c_writeReg(0x62, 1, 0, ram_chip_i2c_readReg(0x62, 1, 0) | 0x80u);

	tft.fillScreen(TFT_BLACK);
	xSemaphoreGive(drawSemaphore);
}

// Range change only: no radio, rotation or scroll changes.
static void specReconfigureRange() {
	xSemaphoreTake(specFrameMutex, portMAX_DELAY);
	specRangeDirty = false;
	specHoldReset();
	specSpanMhz = (uint16_t)constrain((int)specSpanMhz, SPEC_SPAN_MIN_MHZ, SPEC_SPAN_MAX_MHZ);
	specStartMhz = (uint16_t)constrain((int)specStartMhz, SPEC_LO_MIN_MHZ, SPEC_LO_MAX_MHZ - (int)specSpanMhz);

	specLineEmaInit = false;

	xSemaphoreTake(drawSemaphore, portMAX_DELAY);
	int specScreenW = tft.width();
	specBins = min(specScreenW, SPEC_BINS_MAX);

	specGenerateHops();
	specRawBuildTables();
	// tft.fillRect(0, SPEC_WF_TOP, SPEC_SPRITE_W, SPEC_WF_ROWS, TFT_BLACK);

	free(specBuf); specBuf = (uint8_t*)heap_caps_malloc((SPEC_SPRITE_W + 1) / 2 * SPEC_BUF_H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	free(specChunkBuf); specChunkBuf = (uint8_t*)heap_caps_malloc(SPEC_SPRITE_W * sizeof(uint8_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!specBuf || !specChunkBuf) {
		// Leave buffers null: drawSpectrum() skips until a later resize succeeds.
		DBG("spectrum range reconfigure: buffer alloc failed, view blanked\n");
		free(specBuf); specBuf = nullptr;
		free(specChunkBuf); specChunkBuf = nullptr;
	}

	xSemaphoreGive(drawSemaphore);
	specLabelsDirty = true;
	xSemaphoreGive(specFrameMutex);

	// Re-settle the radio after a large retune.
	ram_disable_agc();
	specRawRadioPrep();
}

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
#define SPEC_ZOOM_COUNT ((int)(sizeof(specZoomSpans) / sizeof(specZoomSpans[0])))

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
	specStartMhz = (uint16_t)constrain(target - half, SPEC_LO_MIN_MHZ, SPEC_LO_MAX_MHZ - (int)specSpanMhz);
	specRangeDirty = true;
}

void specZoom(int dir) {
	int span = specSpanMhz;
	if (dir > 0) {
		for (int i = SPEC_ZOOM_COUNT - 1; i >= 0; i--)
			if (specZoomSpans[i] < specSpanMhz) { span = specZoomSpans[i]; break; }
	} else {
		for (int i = 0; i < SPEC_ZOOM_COUNT; i++)
			if (specZoomSpans[i] > specSpanMhz) { span = specZoomSpans[i]; break; }
	}
	if (span == (int)specSpanMhz) return;
	static int centre = 0, lastStart = -1, lastSpan = -1;
	if ((int)specStartMhz != lastStart || (int)specSpanMhz != lastSpan) centre = (int)specStartMhz + (int)specSpanMhz / 2;
	specSpanMhz = (uint16_t)span;
	specStartMhz = (uint16_t)constrain(centre - span / 2, SPEC_LO_MIN_MHZ, SPEC_LO_MAX_MHZ - span);
	lastStart = specStartMhz;
	lastSpan = specSpanMhz;
	specRangeDirty = true;
}

static bool specAllocFft() {
	const uint32_t caps = (SPEC_FFT_PSRAM ? MALLOC_CAP_SPIRAM : MALLOC_CAP_INTERNAL) | MALLOC_CAP_8BIT;
	specRe = (float *)heap_caps_malloc(SPEC_FFT_MAX * sizeof(float), caps);
	specIm = (float *)heap_caps_malloc(SPEC_FFT_MAX * sizeof(float), caps);
	specWin = (float *)heap_caps_malloc(SPEC_FFT_MAX * sizeof(float), caps);
	specCos = (float *)heap_caps_malloc(SPEC_FFT_MAX / 2 * sizeof(float), caps);
	specSin = (float *)heap_caps_malloc(SPEC_FFT_MAX / 2 * sizeof(float), caps);
	specRev = (uint16_t *)heap_caps_malloc(SPEC_FFT_MAX * sizeof(uint16_t), caps);
	specRe2 = (float *)heap_caps_malloc(SPEC_FFT_MAX * sizeof(float), caps);
	specIm2 = (float *)heap_caps_malloc(SPEC_FFT_MAX * sizeof(float), caps);
	return specRe && specIm && specWin && specCos && specSin && specRev && specRe2 && specIm2;
}

volatile bool specSleeping = false;
volatile bool specReinit = false;

void init_spectrumTask() {
	if (!specAllocFft()) {
		DBG("spectrum: FFT buffer alloc failed\n");
		return;
	}
	specFrameMutex = xSemaphoreCreateMutex();
	specFloorLoad();
	specWorkerStart();
	if (xTaskCreatePinnedToCore([](void *_) {
		bool wasActive = false;
		bool wasHopPaused = false;
		while (1) {
			if (specSleeping) {
				delay(50);
				continue;
			}
			if (specReinit && wasActive) {
				xSemaphoreTake(drawSemaphore, portMAX_DELAY);
				specBufActive = false;
				xSemaphoreGive(drawSemaphore);
			} else {
				specReinit = false;
			}
			bool want = (menuIndex == 4) && !specReinit;
			if (want != wasActive) {
				if (want) {
					wasHopPaused = hopPaused;
					hopPaused = true;
					specPauseTasks = true;

					specSpanMhz = (uint16_t)constrain((int)specSpanMhz, SPEC_SPAN_MIN_MHZ, SPEC_SPAN_MAX_MHZ);
					specStartMhz = (uint16_t)constrain((int)specStartMhz, SPEC_LO_MIN_MHZ, SPEC_LO_MAX_MHZ - (int)specSpanMhz);

					xSemaphoreTake(drawSemaphore, portMAX_DELAY);
					tft.setRotation(4);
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
					if (specMemOk) {
						esp_wifi_set_promiscuous(false);
						ram_disable_agc();
						delay(20);
						specRawRadioPrep();
						specProbeRate();
					}
					specRawBuildTables();
					specHoldReset();

					// First sweeps sometimes read all zero: retry the whole entry until one does not.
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
					}

					if (!specRadioOk) {
						xSemaphoreTake(drawSemaphore, portMAX_DELAY);
						tft.setRotation(4);
						tft.fillScreen(TFT_BLACK);
						tft.setTextColor(TFT_RED);
						tft.drawString("Unable to init radio hardware!", tft.width() / 2, tft.height() / 2);
						xSemaphoreGive(drawSemaphore);
						delay(2000);

						// Restore rotation before bailing, or normal mode draws in the wrong orientation.
						restoreNormalDisplayHardware();

						specRxAgcOn();
						tuneChannel(channels[channelIndex]);
						esp_wifi_set_promiscuous(true);
						esp_wifi_set_promiscuous_rx_cb(onPacket);
						hopPaused = wasHopPaused;
						specPauseTasks = false;
						menuIndex = 0;
						wasActive = false;
						continue;
					}

					// Fresh session: drop old smoothing state.
					specLineEmaInit = false;

					// Always reallocate: SPEC_SPRITE_W depends on specBins. PSRAM is fine, pushImage() is not DMA.
					free(specBuf); specBuf = (uint8_t*)heap_caps_malloc((SPEC_SPRITE_W + 1) / 2 * SPEC_BUF_H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
					free(specChunkBuf); specChunkBuf = (uint8_t*)heap_caps_malloc(SPEC_SPRITE_W * sizeof(uint8_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
					if (!specBuf || !specChunkBuf) {
						// Without buffers the screen would freeze with no way out, so bail to normal mode.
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

						specRxAgcOn();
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

					specLabelsDirty = true;
					specBufActive = true;
				} else {
					xSemaphoreTake(specFrameMutex, portMAX_DELAY);
					restoreNormalDisplayHardware();

					specRxAgcOn();
					tuneChannel(channels[channelIndex]);
					esp_wifi_set_promiscuous(true);
					esp_wifi_set_promiscuous_rx_cb(onPacket);
					hopPaused = wasHopPaused;
					specPauseTasks = false;

					free(specBuf); specBuf = nullptr;
					free(specChunkBuf); specChunkBuf = nullptr;
					specBufActive = false;
					xSemaphoreGive(specFrameMutex);
				}
				wasActive = want;
			}
			if (want) {
				if (specRangeDirty) specReconfigureRange();
				if (specFloorCalRequested) specRunFloorCal();
				if (specProbeMhz || specCompareMhz) {
					xSemaphoreTake(specFrameMutex, portMAX_DELAY);
					Serial.printf("heap before %d\n", heap_caps_check_integrity_all(true));
					if (specProbeMhz) specRunProbe();
					if (specCompareMhz) specRunCompare();
					Serial.printf("heap after %d\n", heap_caps_check_integrity_all(true));
					xSemaphoreGive(specFrameMutex);
				}
				spectrumSweepOnce();
			}
			else delay(100);
		}
	}, "spectrum sweep", 3000, NULL, 2, NULL, 0) != pdPASS) DBG("failed to create spectrum sweep task\n");
}