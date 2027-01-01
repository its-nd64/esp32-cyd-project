#pragma once
#include "TFT_eSPI.h"
#include "types.h"
#include "log.h"
#include "settings.h"
#include "esp_wifi.h"
#include "spectrum.h"
#include "LittleFS.h"
#include "algorithm"
#include "vector"

extern "C" uint16_t ram_phy_get_vdd33(void);

extern float cpuUsage0, cpuUsage1;
extern volatile bool haveSD;
extern unsigned long handshakesSaved, pmkidsSaved;

#define STAT_BAR_COLOR TFT_GOLD

#define STATBAR_SHOW_BAR

TFT_eSPI tft = TFT_eSPI(240, 320);
TFT_eSprite sprite = TFT_eSprite(&tft);

int menuIndex = 0;
SemaphoreHandle_t drawSemaphore;

bool apSelected = false;
Mac selectedApMac;

int apScroll = 0, apTotalLines = 0, apVisibleLines = 1;

enum ApSort { SORT_NONE, SORT_RSSI, SORT_CLIENTS, SORT_SCORE, SORT_COUNT };
int apSortMode = SORT_NONE;
int statsLineTop = -100;

bool statsBarVisible = false;
int statsBarTop = 0, statsBarBottom = 0;

bool findStatsBarAt(int x, int y) {
	return statsBarVisible && y >= statsBarTop && y < statsBarBottom;
}

volatile bool showTaskOverlay = false;
volatile bool showExtrasOverlay = false;

inline uint16_t colorizeRSSI(int rssi) {
	return rssi > -60 ? TFT_GREENYELLOW : rssi > -70 ? TFT_YELLOW : rssi > -85 ? TFT_ORANGE : TFT_RED;
}

inline uint16_t colorizeScore(float score) {
	return score > 70 ? TFT_GREENYELLOW : score > 45 ? TFT_YELLOW : score > 20 ? TFT_ORANGE : TFT_RED;
}

inline uint16_t colorizeGradientRelative(float score, float maxScore) {
	float v = maxScore > 0 ? score / maxScore : 0;
	v = constrain(v, 0.0f, 1.0f);
	return v >= 0.8f ? TFT_GREENYELLOW : v >= 0.55f ? TFT_YELLOW : v >= 0.3f ? TFT_ORANGE : TFT_RED;
}

inline uint16_t fadeToBlack(uint16_t color, float frac) {
	return frac >= 0.5f ? TFT_DARKGREY : color;
}

inline uint16_t contrastColor(uint16_t bg) {
	bool darkBg = (bg == TFT_BLACK || bg == TFT_DARKGREY || bg == TFT_RED);
	return darkBg ? TFT_WHITE : TFT_BLACK;
}

inline float sarToVdd(uint16_t sar) { // my own calculated params, use sarToVdd(ram_phy_get_vdd33()))
    return (-0.0000630f * sar * sar + 1.2490f * sar - 103.3f) * 0.001f;
}

void init_display() {
	tft.init();
	tft.setRotation(displayFlipped ? 1 : 3);
	tft.fillScreen(TFT_BLACK);
	tft.setTextWrap(false);
	sprite.setColorDepth(8);
	sprite.createSprite(tft.width(), tft.height());
	sprite.setTextWrap(false);
	sprite.fillSprite(TFT_BLACK);

	drawSemaphore = xSemaphoreCreateBinary();
	xSemaphoreGive(drawSemaphore);
}

void drawStatsbar() {
    sprite.setTextColor(STAT_BAR_COLOR);
	sprite.printf("CPU: %.1f/%.1f%% RAM: %.1f%%/%.1f%% %sHS: %lu+%lu %ds\n",
		 			cpuUsage0, cpuUsage1,
					(1.0f - (float)ESP.getFreeHeap() / ESP.getHeapSize()) * 100.0f,
					(1.0f - (float)ESP.getFreePsram() / ESP.getPsramSize()) * 100.0f,
					haveSD ? "SD " : "", handshakesSaved, pmkidsSaved, (int)(millis() / 1000));
}

void drawScrollbar(int top, int height, int total, int visible, int offset) {
	if (total <= visible || height <= 0) return;
	const int x = sprite.width() - 4;
	const int thumbH = min(height, max(8, height * visible / total));
	const int thumbY = top + (height - thumbH) * constrain(offset, 0, total - visible) / (total - visible);
	sprite.fillRect(x - 1, top, 4, height, TFT_BLACK);
	sprite.drawFastVLine(x, top, height, TFT_DARKGREY);
	sprite.fillRect(x - 1, thumbY, 3, thumbH, TFT_ORANGE);
}

struct UiRect { int x, y, w, h; };

bool uiHit(const UiRect &r, int x, int y) {
	return r.w > 0 && x >= r.x && x < r.x + r.w && y >= r.y && y < r.y + r.h;
}
