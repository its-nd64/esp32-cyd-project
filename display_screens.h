#pragma once
#include "display_core.h"

#define AP_ROW_MAX 40
Mac apRowMac[AP_ROW_MAX];
int apRowTop[AP_ROW_MAX], apRowBottom[AP_ROW_MAX];
int apRowCount = 0;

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

void drawChannelTable(size_t startIdx, size_t count, int yOffset, int rowH) {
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

void drawApList(int top) {
	sprite.setTextDatum(TL_DATUM);
	sprite.setTextSize(1);
	sprite.setCursor(0, top);
	statsLineTop = sprite.getCursorY();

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
	sprite.printf("%-2d", packetCounts::dispRssi);
	if (apSortMode != SORT_NONE) {
		sprite.setTextColor(TFT_ORANGE);
		sprite.printf("|%c", "-RCS"[apSortMode]);
	}
	sprite.println();

	static int lastListChannel = -1;
	if (lastListChannel != channels[channelIndex]) {
		lastListChannel = channels[channelIndex];
		apScroll = 0;
	}
	const int lineH = 8, listTop = sprite.getCursorY();
	apVisibleLines = max(1, (sprite.height() - listTop) / lineH);
	apScroll = constrain(apScroll, 0, max(0, apTotalLines - apVisibleLines));
	int line = 0;
	auto showLine = [&]() {
		const int row = line++ - apScroll;
		if (row < 0 || row >= apVisibleLines) return false;
		sprite.setCursor(0, listTop + row * lineH);
		return true;
	};

	xSemaphoreTake(apsMutex, portMAX_DELAY);
	apRowCount = 0;
	static std::vector<decltype(&*APs.begin())> order;
	order.clear();
	for (auto &ap : APs) if (ap.channel == channels[channelIndex]) order.push_back(&ap);
	if (apSortMode != SORT_NONE) std::sort(order.begin(), order.end(), [](decltype(&*APs.begin()) a, decltype(&*APs.begin()) b) {
		if (apSortMode == SORT_RSSI && a->rssi != b->rssi) return a->rssi > b->rssi;
		if (apSortMode == SORT_CLIENTS && a->STAs.size() != b->STAs.size()) return a->STAs.size() > b->STAs.size();
		if (apSortMode == SORT_SCORE && a->score != b->score) return a->score > b->score;
		return a < b;
	});
	for (auto *entry : order) {
		auto &ap = *entry;
		const int firstLine = line;
		if (showLine()) {
			const int rowTop = sprite.getCursorY();
			sprite.setTextColor(ap.ignore ? TFT_DARKGREY : colorizeAP(ap.enc));
			sprite.printf("%s", ap.ssid[0] ? ap.ssid : "<hidden>");
			sprite.setTextColor(TFT_WHITE);
			sprite.printf("|%d STA|", ap.STAs.size());
			sprite.setTextColor(colorizeScore(ap.score));
			sprite.printf("Sc %d|", (int)ap.score);
			sprite.setTextColor(colorizeRSSI(ap.rssi));
			sprite.printf("%-2d", ap.rssi);
			if (apSelected && selectedApMac == ap.bssid) sprite.drawRect(0, rowTop, tft.width(), lineH, TFT_WHITE);
		}
		for (auto &sta : ap.STAs) {
			if (!showLine()) continue;
			sprite.setTextColor(TFT_WHITE);
			sprite.printf(" %s ", formatMac(sta.mac));
			sprite.setTextColor(colorizeRSSI(sta.rssi));
			sprite.printf("%-2d", sta.rssi);
			sprite.setTextColor(TFT_WHITE);
			sprite.printf(" %d", sta.dispPacketCount);
		}
		const int from = max(firstLine - apScroll, 0), to = min(line - apScroll, apVisibleLines);
		if (to > from && apRowCount < AP_ROW_MAX) {
			apRowMac[apRowCount] = ap.bssid;
			apRowTop[apRowCount] = listTop + from * lineH;
			apRowBottom[apRowCount] = listTop + to * lineH;
			apRowCount++;
		}
	}
	apTotalLines = line;
	xSemaphoreGive(apsMutex);
	drawScrollbar(listTop, apVisibleLines * lineH, apTotalLines, apVisibleLines, apScroll);
}

extern SemaphoreHandle_t monMutex;
extern TaskStatus_t* taskStatusArray;
extern float* taskCpuPercent;
extern volatile UBaseType_t validTaskCount;

#define TASK_BTN_SIZE 16
int taskBtnX = 0, taskBtnY = 0, taskBtnW = 0;

bool findTaskButtonAt(int x, int y) {
	return x >= taskBtnX && x < taskBtnX + taskBtnW && y >= taskBtnY && y < taskBtnY + TASK_BTN_SIZE;
}

#define EXTRAS_BTN_H TASK_BTN_SIZE
int extrasBtnX = 0, extrasBtnY = 0, extrasBtnW = 0;

bool findExtrasButtonAt(int x, int y) {
	return extrasBtnW > 0 && x >= extrasBtnX && x < extrasBtnX + extrasBtnW && y >= extrasBtnY && y < extrasBtnY + EXTRAS_BTN_H;
}

#define TASK_OVERLAY_MAX 32
#define TASK_EXIT_W 40

struct TaskOverlayRow {
	char name[configMAX_TASK_NAME_LEN];
	float cpu;
	uint32_t stack;
	uint8_t prio;
	int8_t core;
};

enum { TASKSORT_CPU, TASKSORT_NAME, TASKSORT_STACK };
volatile int taskSortCol = TASKSORT_CPU;
volatile bool taskSortAsc = false;
#define TASK_HEADER_TOP 44
#define TASK_HEADER_BOTTOM 64

bool taskSortTap(int x, int y) {
	if (y < TASK_HEADER_TOP || y >= TASK_HEADER_BOTTOM) return false;
	int col = x < 92 ? TASKSORT_NAME : x < 134 ? TASKSORT_CPU : x < 176 ? TASKSORT_STACK : -1;
	if (col < 0) return false;
	if (col == taskSortCol) taskSortAsc = !taskSortAsc;
	else {
		taskSortCol = col;
		taskSortAsc = col != TASKSORT_CPU;
	}
	return true;
}

inline bool taskRowBefore(const TaskOverlayRow &a, const TaskOverlayRow &b) {
	const bool asc = taskSortAsc;
	switch (taskSortCol) {
		case TASKSORT_NAME: { int c = strcmp(a.name, b.name); return asc ? c < 0 : c > 0; }
		case TASKSORT_STACK: return asc ? a.stack < b.stack : a.stack > b.stack;
		default: return asc ? a.cpu < b.cpu : a.cpu > b.cpu;
	}
}

inline void drawTaskOverlay() {
	static TaskOverlayRow rows[TASK_OVERLAY_MAX];
	static int count = 0;

	if (xSemaphoreTake(monMutex, pdMS_TO_TICKS(20))) {
		count = 0;
		if (taskStatusArray && taskCpuPercent) {
			for (UBaseType_t i = 0; i < validTaskCount && count < TASK_OVERLAY_MAX; i++) {
				TaskOverlayRow r;
				strlcpy(r.name, taskStatusArray[i].pcTaskName, sizeof(r.name));
				r.cpu = taskCpuPercent[i];
				r.stack = taskStatusArray[i].usStackHighWaterMark;
				r.prio = taskStatusArray[i].uxCurrentPriority;
				r.core = taskStatusArray[i].xCoreID == tskNO_AFFINITY ? -1 : (int8_t)taskStatusArray[i].xCoreID;
				int j = count++;
				while (j > 0 && taskRowBefore(r, rows[j - 1])) {
					rows[j] = rows[j - 1];
					j--;
				}
				rows[j] = r;
			}
		}
		xSemaphoreGive(monMutex);
	}

	const int w = sprite.width(), rowH = 8, rowsTop = 56;
	const int maxRows = (sprite.height() - rowsTop) / rowH;
	int shown = count, hidden = 0;
	if (shown > maxRows) {
		shown = maxRows - 1;
		hidden = count - shown;
	}

	const uint32_t heapFree = ESP.getFreeHeap(), heapSize = ESP.getHeapSize(), heapLargest = ESP.getMaxAllocHeap();
	const uint32_t psramFree = ESP.getFreePsram(), psramSize = ESP.getPsramSize(), psramLargest = ESP.getMaxAllocPsram();

	sprite.fillSprite(TFT_BLACK);
	sprite.setTextSize(1);
	sprite.setTextDatum(TL_DATUM);

	sprite.setTextColor(TFT_GOLD);
	sprite.setCursor(0, 2);
	sprite.printf("RAM:%.1f%%(Frag:%.1f%%) Free:%.1fKB/%.1fKB\n",
		(1.0f - (float)heapFree / heapSize) * 100.0f,
		100.0f * (1.0f - (float)heapLargest / heapFree),
		heapFree / 1024.0f,
		heapSize / 1024.0f);
	sprite.printf("PSRAM:%.1f%%(Frag:%.1f%%) Free:%.1fKB/%.1fKB\n",
		psramSize ? (1.0f - (float)psramFree / psramSize) * 100.0f : 0.0f,
		psramFree ? 100.0f * (1.0f - (float)psramLargest / psramFree) : 0.0f,
		psramFree / 1024.0f,
		psramSize / 1024.0f);

	static multi_heap_info_t memInfo[2];
	static unsigned long memAt = 0;
	static const uint32_t memCaps[2] = {MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT, MALLOC_CAP_SPIRAM};
	static const char *const memNames[2] = {"INT", "PSRAM"};
	if (!memAt || millis() - memAt >= 1000) {
		memAt = millis();
		for (int i = 0; i < 2; i++) heap_caps_get_info(&memInfo[i], memCaps[i]);
	}

	sprite.setTextColor(TFT_WHITE);
	sprite.setCursor(0, 20);
	sprite.println("Heap KB Free    Min    Big Frag Blk used/free");
	sprite.setTextColor(0xC7DE);
	for (int i = 0; i < 2; i++) {
		const multi_heap_info_t &m = memInfo[i];
		sprite.setCursor(0, 28 + i * rowH);
		sprite.printf("%-5s %6.1f %6.1f %6.1f %3.0f%% %u/%u",
			memNames[i],
			m.total_free_bytes / 1024.0f,
			m.minimum_free_bytes / 1024.0f,
			m.largest_free_block / 1024.0f,
			m.total_free_bytes ? 100.0f * (1.0f - (float)m.largest_free_block / m.total_free_bytes) : 0.0f,
			(unsigned)m.allocated_blocks,
			(unsigned)m.free_blocks);
	}

	{
		const int hy = rowsTop - rowH;
		const int colX[3] = {96, 0, 138};
		const char *colLabel[3] = {"CPU", "Name", "Stack"};
		for (int c = 0; c < 3; c++) {
			const bool active = taskSortCol == c;
			sprite.setTextColor(active ? TFT_ORANGE : TFT_WHITE);
			sprite.setCursor(colX[c], hy);
			sprite.print(colLabel[c]);
			if (active) sprite.print(taskSortAsc ? "^" : "v");
		}
		sprite.setTextColor(TFT_WHITE);
		sprite.setCursor(180, hy);
		sprite.print("Prio #");
	}

	for (int i = 0; i < shown; i++) {
		const TaskOverlayRow &r = rows[i];
		const float cpu = r.cpu;
		const bool isIdle = strncmp(r.name, "IDLE", 4) == 0;

		sprite.setTextColor(isIdle ? 0xC7DE : (cpu > 80.0f ? TFT_RED : cpu > 40.0f ? TFT_GOLD : (uint16_t)0xC7DE));
		sprite.setCursor(0, rowsTop + i * rowH);
		sprite.printf("%-14.14s  %4.4s%%  %-5u  %-2u   %d",
			r.name,
			(cpu > 99.9) ? " 100" : (cpu < 10.0) ? String(cpu, 2).c_str() : String(cpu, 1).c_str(),
			(unsigned)r.stack,
			r.prio,
			r.core < 0 ? 1 : r.core);
	}

	if (hidden) {
		sprite.setTextColor(TFT_DARKGREY);
		sprite.setCursor(0, rowsTop + shown * rowH);
		sprite.printf("+%d more", hidden);
	}

	const int exitX = w - TASK_EXIT_W;
	sprite.fillRect(exitX, 0, TASK_EXIT_W, sprite.height(), TFT_BLACK);
	sprite.drawFastVLine(exitX, 0, sprite.height(), TFT_DARKGREY);
}

void drawSpectrumOrTasks() {
	static unsigned long lastDraw = 0;
	const uint8_t normalRotation = displayFlipped ? 1 : 3;

	if (!showTaskOverlay && !specTaskView) {
		drawSpectrum();
		return;
	}
	if (!specFrameMutex) return;
	xSemaphoreTake(specFrameMutex, portMAX_DELAY);
	xSemaphoreTake(drawSemaphore, portMAX_DELAY);
	if (specBufActive && menuIndex == 4) {
		if (showTaskOverlay) {
			const bool opening = !specTaskView;
			if (opening) {
				specTaskView = true;
				tft.setRotation(normalRotation);
				const uint16_t fullH = tft.height() > tft.width() ? tft.height() : tft.width();
				tft.writecommand(0x33);
				tft.writedata(0); tft.writedata(0);
				tft.writedata(fullH >> 8); tft.writedata(fullH & 0xFF);
				tft.writedata(0); tft.writedata(0);
				tft.writecommand(0x37);
				tft.writedata(0); tft.writedata(0);
			}
			if (opening || millis() - lastDraw >= 500) {
				lastDraw = millis();
				drawTaskOverlay();
				sprite.pushSprite(0, 0);
			}
		} else if (specTaskView) {
			specTaskView = false;
			tft.setRotation(4);
			tft.fillScreen(TFT_BLACK);
			specScrollInit = false;
			specSetupScrollArea();
			specLabelsDirty = true;
		}
	}
	xSemaphoreGive(drawSemaphore);
	xSemaphoreGive(specFrameMutex);
}

void drawTaskButton() {
	taskBtnW = TASK_BTN_SIZE;
	taskBtnX = tft.width() - TASK_BTN_SIZE;
	taskBtnY = tft.height() - TASK_BTN_SIZE;
	sprite.drawRoundRect(taskBtnX, taskBtnY, taskBtnW, TASK_BTN_SIZE, 3, TFT_WHITE);

	const int cx = taskBtnX + taskBtnW / 2;
	const int top = taskBtnY + 4, bot = taskBtnY + TASK_BTN_SIZE - 4;
	const int left = taskBtnX + 4, right = taskBtnX + taskBtnW - 4;
	for (int i = 0; i < 2; i++) {
		sprite.drawLine(left, bot - i, cx, top - i, TFT_GOLD);
		sprite.drawLine(cx, top - i, right, bot - i, TFT_GOLD);
	}
}

void drawExtrasButton() {
	const char *label = "Extras";
	sprite.setTextSize(1);
	sprite.setTextDatum(TL_DATUM);
	extrasBtnW = sprite.textWidth(label) + 12;
	extrasBtnX = tft.width() - extrasBtnW;
	extrasBtnY = tft.height() - EXTRAS_BTN_H;
	sprite.drawRoundRect(extrasBtnX, extrasBtnY, extrasBtnW, EXTRAS_BTN_H, 3, TFT_WHITE);
	sprite.setTextDatum(MC_DATUM);
	sprite.setTextColor(TFT_GOLD);
	sprite.drawString(label, extrasBtnX + extrasBtnW / 2, extrasBtnY + EXTRAS_BTN_H / 2 + 1);
	sprite.setTextDatum(TL_DATUM);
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

int filesBtnX = 0, filesBtnY = 0, filesBtnW = 0;

bool findFilesButtonAt(int x, int y) {
	return x >= filesBtnX && x < filesBtnX + filesBtnW && y >= filesBtnY && y < filesBtnY + PCAP_BTN_H;
}

bool settingsButtonsExpanded = false;
int expandBtnX = 0, expandBtnY = 0, expandBtnW = 0;

bool findExpandButtonAt(int x, int y) {
	return x >= expandBtnX - PCAP_BTN_MARGIN && y < expandBtnY + PCAP_BTN_H + 8;
}

void toggleSettingsButtonsExpanded() {
	settingsButtonsExpanded = !settingsButtonsExpanded;
}

void drawSettingsScreen() {
	const uint16_t ACCENT = TFT_ORANGE;
	const uint16_t TRACK_OFF = TFT_DARKGREY;
	int boxX = 10, boxW = tft.width() - 20, sliderBoxH = 26, toggleBoxH = 15, gapY = 3, rad = 4;
	int y = 12;
	settingsBoxX = boxX;
	settingsBoxW = boxW;

	auto drawSectionLabel = [&](const char *label) {
		sprite.setTextColor(COLOR_BLUEGREY);
		sprite.setCursor(boxX, y);
		sprite.print(label);
		y += 9;
	};

	auto drawToggleRow = [&](int idx, const char *label, bool value) {
		bool sel = settingsIndex == idx;
		sprite.drawRoundRect(boxX, y, boxW, toggleBoxH, rad, sel ? ACCENT : TRACK_OFF);
		sprite.setTextColor(TFT_WHITE);
		sprite.setCursor(boxX + 8, y + 4);
		sprite.print(label);
		int pillW = 28, pillH = 13, pillX = boxX + boxW - 8 - pillW, pillY = y + (toggleBoxH - pillH) / 2;
		sprite.fillRoundRect(pillX, pillY, pillW, pillH, pillH / 2, value ? ACCENT : TRACK_OFF);
		int knobSize = pillH - 4, knobX = value ? pillX + pillW - knobSize - 2 : pillX + 2, knobY = pillY + 2;
		sprite.fillRoundRect(knobX, knobY, knobSize, knobSize, knobSize / 2, TFT_WHITE);
		settingsRowTop[idx] = y;
		settingsRowBottom[idx] = y + toggleBoxH;
		y += toggleBoxH + gapY;
	};

	auto drawSliderRow = [&](int idx, const char *label, uint8_t value) {
		bool sel = settingsIndex == idx;
		sprite.drawRoundRect(boxX, y, boxW, sliderBoxH, rad, sel ? ACCENT : TRACK_OFF);
		sprite.setTextColor(TFT_WHITE);
		sprite.setCursor(boxX + 8, y + 4);
		sprite.printf("%s: %d", label, value);
		int barX = boxX + 8, barY = y + sliderBoxH - 11, barW = boxW - 16, barH = 6;
		sprite.fillRoundRect(barX, barY, barW, barH, barH / 2, TRACK_OFF);
		int fillW = (barW - 2) * value / 255;
		if (fillW > 0) sprite.fillRoundRect(barX + 1, barY + 1, max(fillW, barH - 2), barH - 2, (barH - 2) / 2, ACCENT);
		settingsRowTop[idx] = y;
		settingsRowBottom[idx] = y + sliderBoxH;
		y += sliderBoxH + gapY;
	};

	auto drawTopButton = [&](int &xOut, int &yOut, int &wOut, int rightEdge, int w, uint16_t textColor, const char *label) {
		xOut = rightEdge - w;
		yOut = PCAP_BTN_MARGIN;
		wOut = w;
		sprite.drawRoundRect(xOut, yOut, w, PCAP_BTN_H, 3, TFT_WHITE);
		sprite.setTextDatum(MC_DATUM);
		sprite.setTextColor(textColor);
		sprite.drawString(label, xOut + w / 2, yOut + PCAP_BTN_H / 2 + 1);
		sprite.setTextDatum(TL_DATUM);
		return xOut - PCAP_BTN_MARGIN;
	};

	sprite.setTextDatum(TL_DATUM);
	sprite.setTextColor(ACCENT);
	sprite.setCursor(boxX, y);
	sprite.println("Settings");
	y += 9;
	sprite.fillRect(boxX, y, boxW, 1, TRACK_OFF);
	y += 7;

	int rightEdge = tft.width() - PCAP_BTN_MARGIN;
	rightEdge = drawTopButton(expandBtnX, expandBtnY, expandBtnW, rightEdge, 40,
		settingsButtonsExpanded ? ACCENT : TFT_WHITE, "More");

	if (settingsButtonsExpanded) {
		specBtnW = 0;
		rightEdge = drawTopButton(filesBtnX, filesBtnY, filesBtnW, rightEdge, 45, TFT_WHITE, "Files");
		rightEdge = drawTopButton(sleepBtnX, sleepBtnY, sleepBtnW, rightEdge, 60,
			sleepDisabledThisSession ? TFT_RED : TFT_WHITE, sleepDisabledThisSession ? "No Sleep" : "Sleep OK");
		drawTopButton(pcapBtnX, pcapBtnY, pcapBtnW, rightEdge, 50,
			captureEnabled ? TFT_RED : TFT_WHITE, captureEnabled ? "Stop" : "Start");
	} else {
		pcapBtnW = sleepBtnW = filesBtnW = 0;
		drawTopButton(specBtnX, specBtnY, specBtnW, rightEdge, 60, TFT_WHITE, "Spectrum");
	}

	drawSectionLabel("DISPLAY");
	drawSliderRow(0, "Brightness", lcdBrightness);
	drawToggleRow(6, "Flip Screen", displayFlipped);
	drawToggleRow(3, "Hide Statbar", hideStatbar);

	y += 2;
	drawSectionLabel("CAPTURE");
	drawToggleRow(7, "Disable SD", sdDisabled);
	drawToggleRow(8, "Disable Flash Captures", flashCaptureDisabled);
	drawToggleRow(5, "HT40 (experimental)", ht40Enabled);
	drawToggleRow(2, "Passive Mode", passiveMode);
	drawToggleRow(1, "Debug in Log2", debugToLog2);
}

int fsScroll = 0, fsVisibleRows = 1;

#define FS_ENTRY_MAX 24
#define FS_PATH_MAX 160
char fsPath[FS_PATH_MAX] = "/";
struct FsEntry { char name[48]; bool isDir; size_t size; };
FsEntry *fsEntries = nullptr;
int fsEntryCount = 0;
int *fsRowTop = nullptr, *fsRowBottom = nullptr;
int fsBoxX = 0, fsBoxW = 0;
int fsUpRowTop = -1, fsUpRowBottom = -1;
bool fsUpRowVisible = false;
int *fsDelBtnX = nullptr, *fsDelBtnY = nullptr, *fsDelBtnW = nullptr, *fsDelBtnH = nullptr;

static bool fsEnsureArrays() {
	if (fsEntries) return true;
	uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
	FsEntry *e = (FsEntry*)heap_caps_calloc(FS_ENTRY_MAX, sizeof(FsEntry), caps);
	int *a = (int*)heap_caps_calloc(FS_ENTRY_MAX * 6, sizeof(int), caps);
	if (!e || !a) {
		if (!e) e = (FsEntry*)heap_caps_calloc(FS_ENTRY_MAX, sizeof(FsEntry), MALLOC_CAP_8BIT);
		if (!a) a = (int*)heap_caps_calloc(FS_ENTRY_MAX * 6, sizeof(int), MALLOC_CAP_8BIT);
	}
	if (!e || !a) { free(e); free(a); DBG("fs: array alloc failed\n"); return false; }
	fsEntries = e;
	fsRowTop = a;
	fsRowBottom = a + FS_ENTRY_MAX;
	fsDelBtnX = a + FS_ENTRY_MAX * 2;
	fsDelBtnY = a + FS_ENTRY_MAX * 3;
	fsDelBtnW = a + FS_ENTRY_MAX * 4;
	fsDelBtnH = a + FS_ENTRY_MAX * 5;
	return true;
}

bool findFsDelButtonAt(int x, int y, int &outIdx) {
	for (int i = 0; i < fsEntryCount; i++) {
		if (fsEntries[i].isDir || fsDelBtnW[i] <= 0) continue;
		if (x >= fsDelBtnX[i] && x < fsDelBtnX[i] + fsDelBtnW[i] && y >= fsDelBtnY[i] && y < fsDelBtnY[i] + fsDelBtnH[i]) {
			outIdx = i;
			return true;
		}
	}
	return false;
}

bool findFsRowAt(int x, int y, int &outIdx) {
	if (x < fsBoxX || x >= fsBoxX + fsBoxW) return false;
	for (int i = 0; i < fsEntryCount; i++) {
		if (y >= fsRowTop[i] && y < fsRowBottom[i]) { outIdx = i; return true; }
	}
	return false;
}

bool findFsUpRowAt(int x, int y) {
	if (!fsUpRowVisible) return false;
	return x >= fsBoxX && x < fsBoxX + fsBoxW && y >= fsUpRowTop && y < fsUpRowBottom;
}

void refreshFsListing() {
	fsEntryCount = 0;
	for (int i = 0; i < FS_ENTRY_MAX; i++) fsDelBtnW[i] = 0;
	File dir = LittleFS.open(fsPath);
	if (!dir || !dir.isDirectory()) return;
	File f = dir.openNextFile();
	while (f && fsEntryCount < FS_ENTRY_MAX) {
		const char *full = f.name();
		const char *base = strrchr(full, '/');
		base = base ? base + 1 : full;
		strncpy(fsEntries[fsEntryCount].name, base, sizeof(fsEntries[fsEntryCount].name) - 1);
		fsEntries[fsEntryCount].name[sizeof(fsEntries[fsEntryCount].name) - 1] = 0;
		fsEntries[fsEntryCount].isDir = f.isDirectory();
		fsEntries[fsEntryCount].size = f.size();
		fsEntryCount++;
		f = dir.openNextFile();
	}
}

void fsOpenRoot() {
	if (!fsEnsureArrays()) return;
	fsScroll = 0;
	strcpy(fsPath, "/");
	refreshFsListing();
}

void fsGoUp() {
	if (strcmp(fsPath, "/") == 0) return;
	fsScroll = 0;
	char *slash = strrchr(fsPath, '/');
	if (slash == fsPath) fsPath[1] = 0;
	else if (slash) *slash = 0;
	refreshFsListing();
}

void fsEnter(int idx) {
	if (idx < 0 || idx >= fsEntryCount || !fsEntries[idx].isDir) return;
	fsScroll = 0;
	size_t len = strlen(fsPath);
	bool rootSlash = (len > 0 && fsPath[len - 1] == '/');
	if (len + (rootSlash ? 0 : 1) + strlen(fsEntries[idx].name) < FS_PATH_MAX - 1) {
		if (!rootSlash) strcat(fsPath, "/");
		strcat(fsPath, fsEntries[idx].name);
	}
	refreshFsListing();
}

bool fsEntryProtected(int idx) {
	return idx >= 0 && idx < fsEntryCount && !fsEntries[idx].isDir && strcmp(fsEntries[idx].name, "oui.bin") == 0;
}

void fsDeleteEntry(int idx) {
	if (idx < 0 || idx >= fsEntryCount || fsEntries[idx].isDir) return;
	if (fsEntryProtected(idx)) return;
	char full[FS_PATH_MAX + 48];
	bool rootSlash = (strcmp(fsPath, "/") == 0);
	snprintf(full, sizeof(full), "%s%s%s", fsPath, rootSlash ? "" : "/", fsEntries[idx].name);
	LittleFS.remove(full);
	refreshFsListing();
}

void drawFilesScreen() {
	if (!fsEnsureArrays()) return;
	const uint16_t ACCENT = TFT_ORANGE;
	const uint16_t TRACK_OFF = TFT_DARKGREY;
	int boxX = 10, boxW = tft.width() - 20, rowH = 15, gapY = 3, rad = 4;
	int y = 12;
	fsBoxX = boxX; fsBoxW = boxW;

	sprite.setTextDatum(TL_DATUM);
	sprite.setTextColor(ACCENT);
	sprite.setCursor(boxX, y);
	sprite.print("Files ");
	sprite.setTextColor(TFT_WHITE);
	sprite.print("/littlefs");
	if (strcmp(fsPath, "/") != 0) sprite.print(fsPath);
	y += 9;
	sprite.fillRect(boxX, y, boxW, 1, TRACK_OFF);
	y += 6;

	fsUpRowVisible = strcmp(fsPath, "/") != 0;
	if (fsUpRowVisible) {
		fsUpRowTop = y; fsUpRowBottom = y + rowH;
		sprite.drawRoundRect(boxX, y, boxW, rowH, rad, TRACK_OFF);
		sprite.setTextColor(TFT_CYAN);
		sprite.setCursor(boxX + 8, y + 4);
		sprite.print("..");
		y += rowH + gapY;
	}

	int delBtnW = 24, delBtnMargin = 2;
	for (int i = 0; i < FS_ENTRY_MAX; i++) fsRowTop[i] = fsRowBottom[i] = fsDelBtnW[i] = 0;
	fsVisibleRows = max(1, (tft.height() - rowH - y) / (rowH + gapY) + 1);
	fsScroll = constrain(fsScroll, 0, max(0, fsEntryCount - fsVisibleRows));
	drawScrollbar(y, fsVisibleRows * (rowH + gapY) - gapY, fsEntryCount, fsVisibleRows, fsScroll);
	for (int i = fsScroll; i < fsEntryCount; i++) {
		fsRowTop[i] = y;
		fsRowBottom[i] = y + rowH;
		bool isDir = fsEntries[i].isDir;
		sprite.drawRoundRect(boxX, y, boxW, rowH, rad, TRACK_OFF);
		sprite.setTextColor(isDir ? TFT_YELLOW : TFT_WHITE);
		sprite.setCursor(boxX + 8, y + 4);
		sprite.print(fsEntries[i].name);
		if (isDir) sprite.print("/");

		if (isDir) {
			sprite.setTextDatum(MR_DATUM);
			sprite.setTextColor(TFT_YELLOW);
			sprite.drawString(">", boxX + boxW - 8, y + rowH / 2 + 1);
			sprite.setTextDatum(TL_DATUM);
			fsDelBtnW[i] = 0;
		} else {
			char szbuf[16];
			if (fsEntries[i].size >= 1024) snprintf(szbuf, sizeof(szbuf), "%uK", (unsigned)(fsEntries[i].size / 1024));
			else snprintf(szbuf, sizeof(szbuf), "%uB", (unsigned)fsEntries[i].size);

			if (fsEntryProtected(i)) {
				fsDelBtnW[i] = 0;
				int badgeX = boxX + boxW - delBtnW - delBtnMargin;
				sprite.setTextDatum(MR_DATUM);
				sprite.setTextColor(TFT_LIGHTGREY);
				sprite.drawString(szbuf, badgeX - 6, y + rowH / 2 + 1);
				sprite.setTextColor(TFT_DARKGREY);
				sprite.drawString("lock", boxX + boxW - 8, y + rowH / 2 + 1);
				sprite.setTextDatum(TL_DATUM);
			} else {
				fsDelBtnW[i] = delBtnW;
				fsDelBtnH[i] = rowH - 2 * delBtnMargin;
				fsDelBtnX[i] = boxX + boxW - delBtnW - delBtnMargin;
				fsDelBtnY[i] = y + delBtnMargin;

				sprite.setTextDatum(MR_DATUM);
				sprite.setTextColor(TFT_LIGHTGREY);
				sprite.drawString(szbuf, fsDelBtnX[i] - 6, y + rowH / 2 + 1);
				sprite.setTextDatum(TL_DATUM);

				sprite.drawRoundRect(fsDelBtnX[i], fsDelBtnY[i], fsDelBtnW[i], fsDelBtnH[i], 3, TFT_RED);
				sprite.setTextDatum(MC_DATUM);
				sprite.setTextColor(TFT_RED);
				sprite.drawString("X", fsDelBtnX[i] + fsDelBtnW[i] / 2, fsDelBtnY[i] + fsDelBtnH[i] / 2 + 1);
				sprite.setTextDatum(TL_DATUM);
			}
		}

		y += rowH + gapY;
		if (y > tft.height() - rowH) break;
	}
	if (fsEntryCount == 0) {
		sprite.setTextColor(TFT_DARKGREY);
		sprite.setCursor(boxX + 8, y + 4);
		sprite.print("(empty)");
	}
}
