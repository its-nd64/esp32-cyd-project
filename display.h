#pragma once
#include "TFT_eSPI.h"
#include "types.h"
#include "log.h"
#include "settings.h"
#include "esp_wifi.h"
#include "spectrum.h"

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


#define AP_ROW_MAX 40
Mac apRowMac[AP_ROW_MAX];
int apRowTop[AP_ROW_MAX], apRowBottom[AP_ROW_MAX];
int apRowCount = 0;

bool apSelected = false;
Mac selectedApMac;

bool findApRowAt(int y, Mac &outMac) {
	for (int i = 0; i < apRowCount; i++) {
		if (y >= apRowTop[i] && y < apRowBottom[i]) { outMac = apRowMac[i]; return true; }
	}
	return false;
}

int tableHitTop = 0, tableHitBottom = 0;
int tableColX[13], tableColW[13];
int tableColCount = 0;

bool findTableColAt(int x, int y, int &outChIdx) {
	if (y < tableHitTop || y >= tableHitBottom) return false;
	for (int j = 0; j < tableColCount; j++) {
		if (x >= tableColX[j] && x < tableColX[j] + tableColW[j]) { outChIdx = j; return true; }
	}
	return false;
}

int settingsBoxX = 0, settingsBoxW = 0;
int settingsRowTop[SETTINGS_ROW_COUNT], settingsRowBottom[SETTINGS_ROW_COUNT];

bool findSettingsRowAt(int x, int y, int &outIdx) {
	if (x < settingsBoxX || x >= settingsBoxX + settingsBoxW) return false;
	for (int i = 0; i < SETTINGS_ROW_COUNT; i++) {
		if (y >= settingsRowTop[i] && y < settingsRowBottom[i]) { outIdx = i; return true; }
	}
	return false;
}

#define PCAP_BTN_MARGIN 3
#define PCAP_BTN_H 14
int pcapBtnX = 0, pcapBtnY = 0, pcapBtnW = 0;

bool findPcapButtonAt(int x, int y) {
	return x >= pcapBtnX && x < pcapBtnX + pcapBtnW && y >= pcapBtnY && y < pcapBtnY + PCAP_BTN_H;
}

int specBtnX = 0, specBtnY = 0, specBtnW = 0;

bool findSpectrumButtonAt(int x, int y) {
	return x >= specBtnX && x < specBtnX + specBtnW && y >= specBtnY && y < specBtnY + PCAP_BTN_H;
}

int sleepBtnX = 0, sleepBtnY = 0, sleepBtnW = 0;

bool findSleepButtonAt(int x, int y) {
	return x >= sleepBtnX && x < sleepBtnX + sleepBtnW && y >= sleepBtnY && y < sleepBtnY + PCAP_BTN_H;
}

int sleepNowBtnX = 0, sleepNowBtnY = 0, sleepNowBtnW = 0;

bool findSleepNowButtonAt(int x, int y) {
	return x >= sleepNowBtnX && x < sleepNowBtnX + sleepNowBtnW && y >= sleepNowBtnY && y < sleepNowBtnY + PCAP_BTN_H;
}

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

inline uint16_t colorizeAP(Encryption e) {
	switch (e) {
		case ENC_OPEN: return TFT_CYAN;
		case ENC_WPA2: return COLOR_BLUEGREY;
		case ENC_MIXED: return COLOR_OLIVE;
		case ENC_WPA3_ONLY: return TFT_YELLOW;
		default: return TFT_WHITE;
	}
}

inline float sarToVdd(uint16_t sar) { // my own calculated params, use sarToVdd(ram_phy_get_vdd33()))
    return (-0.0000630f * sar * sar + 1.2490f * sar - 103.3f) * 0.001f;
}

void init_display() {
	tft.init();
	tft.setRotation(displayFlipped ? 1 : 3);
	tft.fillScreen(TFT_BLACK);
	tft.setTextWrap(false);
	tft.setAttribute(PSRAM_ENABLE, false);
	sprite.setColorDepth(8);
	sprite.setAttribute(PSRAM_ENABLE, true);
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

void drawChannelTable(size_t startIdx, size_t count, int yOffset, int rowH) {
	// apCount/staCount/ignoredCount/bestRssi/ignoredFrac/scoreColor/rssiColor below
	// are all fixed 13-element stack arrays, but only the tableColX/tableColW fill
	// loop actually bounds its index against 13 -- every other loop in this
	// function iterates `count` directly. The only call site today always passes
	// count == channels.size() == 13, so this has never actually overflowed, but
	// that makes it a silent stack-buffer-overflow landmine for the next caller
	// or the next time channels.size() changes. Clamping here costs nothing for
	// the current call site and makes every loop below safe unconditionally.
	// (count == 0 is guarded too: usableW / count below would otherwise divide by zero.)
	if (count > 13) count = 13;
	if (count == 0) return;

	int labelW = 28;
	int usableW = tft.width() - labelW;
	int colW = usableW / count;
	int extra = usableW - colW * count;
	int tableW = tft.width();
	int tableH = rowH * 5;

	auto colX = [&](size_t j) { return labelW + (int)j * colW + (int)min(j, (size_t)extra); };
	auto colWidth = [&](size_t j) { return colW + ((int)j < extra ? 1 : 0); };

	tableHitTop = yOffset;
	tableHitBottom = yOffset + tableH;
	tableColCount = (int)count;
	for (size_t j = 0; j < count && j < 13; j++) {
		tableColX[j] = colX(j);
		tableColW[j] = colWidth(j);
	}

	int apCount[13] = {0}, staCount[13] = {0}, ignoredCount[13] = {0}, bestRssi[13];
	float ignoredFrac[13];
	for (size_t j = 0; j < count; j++) bestRssi[j] = -100;
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	for (auto &ap : APs) {
		if (ap.channel < 1 || ap.channel > 13) continue;
		size_t ci = (size_t)ap.channel - 1;
		if (ci < startIdx || ci >= startIdx + count) continue;
		size_t j = ci - startIdx;
		apCount[j]++;
		if (ap.ignore) ignoredCount[j]++;
		staCount[j] += ap.STAs.size();
		if (ap.rssi > bestRssi[j]) bestRssi[j] = ap.rssi;
	}
	xSemaphoreGive(apsMutex);
	for (size_t j = 0; j < count; j++) ignoredFrac[j] = apCount[j] ? (float)ignoredCount[j] / apCount[j] : 0.0f;

	float maxScore = -1.0f;
	for (size_t j = 0; j < count; j++) {
		size_t i = startIdx + j;
		float score = channelGrades[i] - (float)channelBoredom[i];
		if (score > maxScore) maxScore = score;
	}

	uint16_t scoreColor[13], rssiColor[13];
	for (size_t j = 0; j < count; j++) {
		size_t i = startIdx + j;
		float score = channelGrades[i] - (float)channelBoredom[i];
		scoreColor[j] = fadeToBlack(colorizeGradientRelative(score, maxScore), ignoredFrac[j]);
		rssiColor[j] = bestRssi[j] == -100 ? TFT_BLACK : colorizeRSSI(bestRssi[j]);
		sprite.fillRect(colX(j), yOffset, colWidth(j), 4 * rowH, scoreColor[j]);
		sprite.fillRect(colX(j), yOffset + 4 * rowH, colWidth(j), rowH, rssiColor[j]);
	}

	for (size_t j = 0; j < count; j++) sprite.fillRect(colX(j), yOffset, 2, tableH, TFT_WHITE);
	for (int r = 1; r < 5; r++) sprite.fillRect(0, yOffset + r * rowH, tableW, 2, TFT_WHITE);
	if (channelIndex >= startIdx && channelIndex < startIdx + count) {
		size_t selJ = channelIndex - startIdx;
		int selX = colX(selJ);
		int selW = colWidth(selJ);
		sprite.fillRect(selX, yOffset, 2, tableH, TFT_WHITE);
		sprite.fillRect(selX + selW, yOffset, 2, tableH, TFT_WHITE);
		sprite.fillRect(selX, yOffset, selW + 2, 2, TFT_WHITE);
		sprite.fillRect(selX, yOffset + tableH - 2, selW + 2, 2, TFT_WHITE);
	}

	sprite.setTextSize(1);
	sprite.setTextDatum(MC_DATUM);
	const char* labels[5] = {"Ch", "AP", "STA", "Sc", "RSSI"};
	char buf[8];
	for (int r = 0; r < 5; r++) {
		int textY = yOffset + r * rowH + rowH / 2 + 1;
		sprite.setTextColor(TFT_WHITE);
		sprite.drawString(labels[r], labelW / 2, textY);
		for (size_t j = 0; j < count; j++) {
			size_t i = startIdx + j;
			uint16_t cellBg = (r == 4) ? rssiColor[j] : scoreColor[j];
			uint16_t color = contrastColor(cellBg);
			if (r == 0) snprintf(buf, sizeof(buf), "%d", channels[i]);
			else if (r == 1) snprintf(buf, sizeof(buf), "%d", apCount[j]);
			else if (r == 2) snprintf(buf, sizeof(buf), "%d", staCount[j]);
			else if (r == 3) snprintf(buf, sizeof(buf), "%.0f", channelGrades[i] - channelBoredom[i]);
			else if (bestRssi[j] == -100) snprintf(buf, sizeof(buf), "?");
			else snprintf(buf, sizeof(buf), "%d", abs(bestRssi[j]));
			sprite.setTextColor(color);
			sprite.drawString(buf, colX(j) + colWidth(j) / 2, textY);
		}
	}
}

void display_draw() {
	if (!xSemaphoreTake(drawSemaphore, 5000)) return;

	// specBuf/specChunkBuf alloc+free and the rotation/scroll hardware switch are
	// now entirely owned by the "spectrum sweep" task in spectrum.h (see
	// restoreNormalDisplayHardware() and specBufActive's comment there). This
	// function used to drive that alloc/free itself off menuIndex directly, which
	// raced with that task: display_draw() can be called synchronously the moment
	// menuIndex changes (touch.h calls it right after flipping menuIndex, both
	// entering and leaving spectrum mode), up to ~100ms before the sweep task has
	// actually switched rotation and reprogrammed the hardware scroll window. That
	// produced garbled frames on basically every open/close. Gating on
	// specBufActive instead of menuIndex means a premature call here just skips a
	// frame -- harmless -- until the sweep task finishes the transition and flips it.
	bool wantSpectrum = (menuIndex == 4);
	if (wantSpectrum != specBufActive) {
		xSemaphoreGive(drawSemaphore);
		return;
	}

	if (menuIndex == 4) {
		drawSpectrum();
		xSemaphoreGive(drawSemaphore);
		return;
	}

	sprite.fillSprite(TFT_BLACK);
	sprite.setCursor(0, 0);
	sprite.setTextSize(1);
	sprite.setTextDatum(TL_DATUM);

	if (menuIndex != 3 && !hideStatbar) drawStatsbar();

	if (menuIndex == 0) {
		int rowH = 12;
		int tableH = rowH * 5;
		int tableY = hideStatbar ? 0 : 7;
		drawChannelTable(0, channels.size(), tableY, rowH);

		sprite.setTextDatum(TL_DATUM);
		sprite.setTextSize(1);
		sprite.setCursor(0, tableY + tableH + 2);

		sprite.setTextColor(TFT_WHITE);
		sprite.printf("Ch:%-2d|", channels[channelIndex]);
		sprite.setTextColor(TFT_LIGHTGREY);
		sprite.printf("Pkt:%-4lu|", packetCounts::dispPacketCount);
		sprite.setTextColor(COLOR_LABEL_BE);
		sprite.printf("Be:%-2lu|", packetCounts::dispBeaconCount);
		sprite.setTextColor(COLOR_LABEL_BA);
#ifdef STATBAR_SHOW_BAR
		sprite.printf("Ba:%-2lu|", packetCounts::dispbaCount);
#else
		sprite.printf("De:%-2lu|", packetCounts::dispDeauthCount);
#endif
		sprite.setTextColor(TFT_CYAN);
		sprite.printf("Pb:%-2lu|", packetCounts::dispProbeCount);
		sprite.setTextColor(TFT_GREENYELLOW);
		sprite.printf("Da:%-3lu|", packetCounts::dispDataCount);
		sprite.setTextColor(TFT_YELLOW);
		sprite.printf("EP:%-2lu|", packetCounts::dispEapolCount);
		sprite.setTextColor(colorizeRSSI(packetCounts::dispRssi));
		sprite.printf("%-2d\n", packetCounts::dispRssi);

		xSemaphoreTake(apsMutex, portMAX_DELAY);
		apRowCount = 0;
		for (auto &ap : APs) if (ap.channel == channels[channelIndex]) {
			int rowTop = sprite.getCursorY();
			sprite.setTextColor(ap.ignore ? TFT_DARKGREY : colorizeAP(ap.enc));
			const char* name = ap.ssid[0] ? ap.ssid : "<hidden>";
			sprite.printf("%s", name);
			sprite.setTextColor(TFT_WHITE);
			sprite.printf("|%d STA|", ap.STAs.size());
			sprite.setTextColor(colorizeScore(ap.score));
			sprite.printf("Sc %d|", (int)ap.score);
			sprite.setTextColor(colorizeRSSI(ap.rssi));
			sprite.printf("%-2d\n", ap.rssi);
			int rowBottom = sprite.getCursorY();
			if (apSelected && selectedApMac == ap.bssid) {
				sprite.drawRect(0, rowTop, tft.width(), rowBottom - rowTop, TFT_WHITE);
			}
			sprite.setTextColor(TFT_WHITE);
				for (auto &sta : ap.STAs) {
					sprite.printf(" %s ", formatMac(sta.mac));
					sprite.setTextColor(colorizeRSSI(sta.rssi));
					sprite.printf("%-2d", sta.rssi);
					sprite.setTextColor(TFT_WHITE);
					sprite.printf(" %d\n", sta.dispPacketCount);
				}
			int hitBottom = sprite.getCursorY();
			if (apRowCount < AP_ROW_MAX) {
				apRowMac[apRowCount] = ap.bssid;
				apRowTop[apRowCount] = rowTop;
				apRowBottom[apRowCount] = hitBottom;
				apRowCount++;
			}
		}
		xSemaphoreGive(apsMutex);
		} else if (menuIndex == 1) {
			xSemaphoreTake(log2Mutex, portMAX_DELAY);
			for (int i = 0; i < logRingSize(log2RingState); i++) {
				sprite.setTextColor(logRingColor(log2RingState, i));
				sprite.println(logRingMessage(log2RingState, i));
			}
			xSemaphoreGive(log2Mutex);
		} else if (menuIndex == 2) {
			xSemaphoreTake(logMutex, portMAX_DELAY);
			for (int i = 0; i < logRingSize(logRingState); i++) {
				sprite.setTextColor(logRingColor(logRingState, i));
				sprite.println(logRingMessage(logRingState, i));
			}
			xSemaphoreGive(logMutex);
		} else if (menuIndex == 3) {
			int boxX = 10, boxW = tft.width() - 20, sliderBoxH = 28, toggleBoxH = 16, gapY = 4;
			int y = 14;
			settingsBoxX = boxX;
			settingsBoxW = boxW;

			auto drawToggleRow = [&](int idx, const char *label, bool value) {
				uint16_t boxColor = settingsIndex == idx ? TFT_WHITE : TFT_DARKGREY;
				sprite.drawRect(boxX, y, boxW, toggleBoxH, boxColor);
				sprite.setTextColor(TFT_WHITE);
				sprite.setCursor(boxX + 8, y + 4);
				sprite.printf("%s: ", label);
				sprite.setTextColor(value ? TFT_GREENYELLOW : TFT_DARKGREY);
				sprite.print(value ? "ON" : "OFF");
				settingsRowTop[idx] = y;
				settingsRowBottom[idx] = y + toggleBoxH;
				y += toggleBoxH + gapY;
			};

			sprite.setTextDatum(TL_DATUM);
			sprite.setTextColor(TFT_WHITE);
			sprite.setCursor(boxX, y);
			sprite.println("Settings");
			y += 14;

			pcapBtnW = 50;
			pcapBtnX = tft.width() - pcapBtnW - PCAP_BTN_MARGIN;
			pcapBtnY = PCAP_BTN_MARGIN;
			uint16_t pcapColor = captureEnabled ? TFT_RED : TFT_DARKGREY;
			sprite.fillRect(pcapBtnX, pcapBtnY, pcapBtnW, PCAP_BTN_H, pcapColor);
			sprite.drawRect(pcapBtnX, pcapBtnY, pcapBtnW, PCAP_BTN_H, TFT_WHITE);
			sprite.setTextDatum(MC_DATUM);
			sprite.setTextColor(contrastColor(pcapColor));
			sprite.drawString(captureEnabled ? "Stop" : "Start", pcapBtnX + pcapBtnW / 2, pcapBtnY + PCAP_BTN_H / 2 + 1);
			sprite.setTextDatum(TL_DATUM);

			specBtnW = 60;
			specBtnX = pcapBtnX - specBtnW - PCAP_BTN_MARGIN;
			specBtnY = PCAP_BTN_MARGIN;
			sprite.fillRect(specBtnX, specBtnY, specBtnW, PCAP_BTN_H, TFT_DARKGREY);
			sprite.drawRect(specBtnX, specBtnY, specBtnW, PCAP_BTN_H, TFT_WHITE);
			sprite.setTextDatum(MC_DATUM);
			sprite.setTextColor(TFT_WHITE);
			sprite.drawString("Spectrum", specBtnX + specBtnW / 2, specBtnY + PCAP_BTN_H / 2 + 1);
			sprite.setTextDatum(TL_DATUM);

			sleepBtnW = 60;
			sleepBtnX = specBtnX - sleepBtnW - PCAP_BTN_MARGIN;
			sleepBtnY = PCAP_BTN_MARGIN;
			uint16_t sleepColor = sleepDisabledThisSession ? TFT_RED : TFT_DARKGREY;
			sprite.fillRect(sleepBtnX, sleepBtnY, sleepBtnW, PCAP_BTN_H, sleepColor);
			sprite.drawRect(sleepBtnX, sleepBtnY, sleepBtnW, PCAP_BTN_H, TFT_WHITE);
			sprite.setTextDatum(MC_DATUM);
			sprite.setTextColor(contrastColor(sleepColor));
			sprite.drawString(sleepDisabledThisSession ? "No Sleep" : "Sleep OK", sleepBtnX + sleepBtnW / 2, sleepBtnY + PCAP_BTN_H / 2 + 1);
			sprite.setTextDatum(TL_DATUM);

			sleepNowBtnW = 60;
			sleepNowBtnX = sleepBtnX - sleepNowBtnW - PCAP_BTN_MARGIN;
			sleepNowBtnY = PCAP_BTN_MARGIN;
			sprite.fillRect(sleepNowBtnX, sleepNowBtnY, sleepNowBtnW, PCAP_BTN_H, TFT_DARKGREY);
			sprite.drawRect(sleepNowBtnX, sleepNowBtnY, sleepNowBtnW, PCAP_BTN_H, TFT_WHITE);
			sprite.setTextDatum(MC_DATUM);
			sprite.setTextColor(TFT_WHITE);
			sprite.drawString("Sleep Now", sleepNowBtnX + sleepNowBtnW / 2, sleepNowBtnY + PCAP_BTN_H / 2 + 1);
			sprite.setTextDatum(TL_DATUM);

			uint16_t boxColor = settingsIndex == 0 ? TFT_WHITE : TFT_DARKGREY;
			sprite.drawRect(boxX, y, boxW, sliderBoxH, boxColor);
			sprite.drawRect(boxX + 1, y + 1, boxW - 2, sliderBoxH - 2, boxColor);
			sprite.setTextColor(TFT_WHITE);
			sprite.setCursor(boxX + 8, y + 4);
			sprite.printf("Brightness: %d", lcdBrightness);
			int barX = boxX + 8, barY = y + sliderBoxH - 12, barW = boxW - 16, barH = 7;
			sprite.drawRect(barX, barY, barW, barH, TFT_WHITE);
			sprite.fillRect(barX + 1, barY + 1, (barW - 2) * lcdBrightness / 255, barH - 2, TFT_YELLOW);
			settingsRowTop[0] = y;
			settingsRowBottom[0] = y + sliderBoxH;
			y += sliderBoxH + gapY;

			drawToggleRow(1, "Debug in Log2", debugToLog2);
			drawToggleRow(2, "Passive Mode", passiveMode);
			drawToggleRow(3, "Hide Statbar", hideStatbar);

			boxColor = settingsIndex == 4 ? TFT_WHITE : TFT_DARKGREY;
			sprite.drawRect(boxX, y, boxW, sliderBoxH, boxColor);
			sprite.drawRect(boxX + 1, y + 1, boxW - 2, sliderBoxH - 2, boxColor);
			sprite.setTextColor(TFT_WHITE);
			sprite.setCursor(boxX + 8, y + 4);
			sprite.printf("LED Brightness: %d", ledBrightness);
			int ledBarX = boxX + 8, ledBarY = y + sliderBoxH - 12, ledBarW = boxW - 16, ledBarH = 7;
			sprite.drawRect(ledBarX, ledBarY, ledBarW, ledBarH, TFT_WHITE);
			sprite.fillRect(ledBarX + 1, ledBarY + 1, (ledBarW - 2) * ledBrightness / 255, ledBarH - 2, TFT_YELLOW);
			settingsRowTop[4] = y;
			settingsRowBottom[4] = y + sliderBoxH;
			y += sliderBoxH + gapY;

			drawToggleRow(5, "HT40(experimental)", ht40Enabled);
			drawToggleRow(6, "Flip Screen", displayFlipped);
			drawToggleRow(7, "Disable SD", sdDisabled);
		}

	if (hopPaused && menuIndex != 4) {
		int w = sprite.width(), h = sprite.height();
		uint16_t c = TFT_RED;
		sprite.fillRect(0, 0, w, 1, c);
		sprite.fillRect(0, h - 1, w, 1, c);
		sprite.fillRect(0, 0, 1, h, c);
		sprite.fillRect(w - 1, 0, 1, h, c);
	}

	sprite.pushSprite(0, 0);
	xSemaphoreGive(drawSemaphore);
}