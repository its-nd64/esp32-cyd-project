#pragma once
#include "Arduino.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "types.h"

#define TFT_BL_PIN 21
#define BL_CHANNEL 0
#define BL_FREQ 5000
#define BL_RES 8

uint8_t lcdBrightness = 200;
uint8_t ledBrightness = 200;

bool passiveMode = false;
bool hideStatbar = false;
bool ht40Enabled = false;
bool captureEnabled = false;
bool displayFlipped = false;
bool sdDisabled = false;
bool flashCaptureDisabled = false;
void applyHt40() {
	esp_wifi_set_bandwidth(WIFI_IF_STA, ht40Enabled ? WIFI_BW_HT40 : WIFI_BW_HT20);
};
void toggleCapture();
void applyRotation();
void applySdDisabled();
void applyFlashCaptureDisabled();
int settingsIndex = 0;
#define SETTINGS_ROW_COUNT 9

inline void applyBrightness() {
	ledcWrite(BL_CHANNEL, lcdBrightness);
}

inline void saveSettings() {
	nvs_handle_t h;
	if (nvs_open("settings", NVS_READWRITE, &h) != ESP_OK) return;
	nvs_set_u8(h, "bright", lcdBrightness);
	nvs_set_u8(h, "dbgLog2", debugToLog2 ? 1 : 0);
	nvs_set_u8(h, "passive", passiveMode ? 1 : 0);
	nvs_set_u8(h, "hideBar", hideStatbar ? 1 : 0);
	nvs_set_u8(h, "ht40", ht40Enabled ? 1 : 0);
	nvs_set_u8(h, "rotFlip", displayFlipped ? 1 : 0);
	nvs_set_u8(h, "sdDis", sdDisabled ? 1 : 0);
	nvs_set_u8(h, "flashCapDis", flashCaptureDisabled ? 1 : 0);
	nvs_commit(h);
	nvs_close(h);
}

inline void loadSettings() {
	nvs_handle_t h;
	if (nvs_open("settings", NVS_READONLY, &h) != ESP_OK) return;
	uint8_t v;
	if (nvs_get_u8(h, "bright", &v) == ESP_OK) lcdBrightness = v;
	if (nvs_get_u8(h, "dbgLog2", &v) == ESP_OK) debugToLog2 = v;
	if (nvs_get_u8(h, "passive", &v) == ESP_OK) passiveMode = v;
	if (nvs_get_u8(h, "hideBar", &v) == ESP_OK) hideStatbar = v;
	if (nvs_get_u8(h, "ht40", &v) == ESP_OK) ht40Enabled = v;
	if (nvs_get_u8(h, "rotFlip", &v) == ESP_OK) displayFlipped = v;
	if (nvs_get_u8(h, "sdDis", &v) == ESP_OK) sdDisabled = v;
	if (nvs_get_u8(h, "flashCapDis", &v) == ESP_OK) flashCaptureDisabled = v;
	nvs_close(h);
}

void loadLoopConfig();

void init_settings() {
	ledcSetup(BL_CHANNEL, BL_FREQ, BL_RES);
	ledcAttachPin(TFT_BL_PIN, BL_CHANNEL);
	loadSettings();
	loadLoopConfig();
	applyBrightness();
}

void togglePcapCapture() {
	captureEnabled = !captureEnabled;
	toggleCapture();
}

#define SETTINGS_SAVE_DELAY_MS 3000

volatile bool settingsDirty = false;
unsigned long settingsChangedAt = 0;

void loopCfgFlushTick();

void settingsFlushTick(bool inSettings) {
	loopCfgFlushTick();
	if (!settingsDirty) return;
	if (inSettings && millis() - settingsChangedAt < SETTINGS_SAVE_DELAY_MS) return;
	settingsDirty = false;
	saveSettings();
}

void settingsAdjust(int dir) {
	if (settingsIndex == 0) {
		int v = (int)lcdBrightness + dir * 25;
		lcdBrightness = (uint8_t)constrain(v, 5, 255);
		applyBrightness();
	} else if (settingsIndex == 1) {
		debugToLog2 = !debugToLog2;
	} else if (settingsIndex == 2) {
		passiveMode = !passiveMode;
	} else if (settingsIndex == 3) {
		hideStatbar = !hideStatbar;
	} else if (settingsIndex == 5) {
		ht40Enabled = !ht40Enabled;
		applyHt40();
	} else if (settingsIndex == 6) {
		displayFlipped = !displayFlipped;
		applyRotation();
	} else if (settingsIndex == 7) {
		sdDisabled = !sdDisabled;
		applySdDisabled();
	} else if (settingsIndex == 8) {
		flashCaptureDisabled = !flashCaptureDisabled;
		applyFlashCaptureDisabled();
	}
	settingsChangedAt = millis();
	settingsDirty = true;
}
