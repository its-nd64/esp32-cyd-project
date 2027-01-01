#pragma once
#include "display_core.h"
#include "display_screens.h"
#include "display_extras.h"

void display_draw() {
	if (extrasKeyboardOpen) {
		if (!xSemaphoreTake(drawSemaphore, 5000)) return;
		sprite.fillSprite(TFT_BLACK);
		drawExtrasKeyboard();
		sprite.pushSprite(0, 0);
		xSemaphoreGive(drawSemaphore);
		return;
	}

	if (showExtrasOverlay) {
		if (!xSemaphoreTake(drawSemaphore, 5000)) return;
		sprite.fillSprite(TFT_BLACK);
		drawExtrasConnectUI();
		drawExtrasButton();
		sprite.pushSprite(0, 0);
		xSemaphoreGive(drawSemaphore);
		return;
	}

	if (menuIndex == 4) {
		if (specBufActive) drawSpectrumOrTasks();
		return;
	}

	if (!xSemaphoreTake(drawSemaphore, 5000)) return;

	if (specBufActive) {
		xSemaphoreGive(drawSemaphore);
		return;
	}

	sprite.fillSprite(TFT_BLACK);
	sprite.setCursor(0, 0);
	sprite.setTextSize(1);
	sprite.setTextDatum(TL_DATUM);

	statsBarVisible = (menuIndex != 3 && menuIndex != 5 && !hideStatbar);
	statsBarTop = 0;
	if (statsBarVisible) drawStatsbar();
	statsBarBottom = sprite.getCursorY();

	if (menuIndex == 0) {
		int rowH = 12;
		int tableH = rowH * 5;
		int tableY = hideStatbar ? 0 : 7;
		drawChannelTable(0, channels.size(), tableY, rowH);
		drawApList(tableY + tableH + 2);
	} else if (menuIndex == 1) {
		xSemaphoreTake(log2Mutex, portMAX_DELAY);
		LogRingState &r = logRingSecond();
		for (int i = 0; i < logRingSize(r); i++) {
			sprite.setTextColor(logRingColor(r, i));
			sprite.println(logRingMessage(r, i));
		}
		xSemaphoreGive(log2Mutex);
	} else if (menuIndex == 2) {
		xSemaphoreTake(logMutex, portMAX_DELAY);
		LogRingState &r = logRingMain();
		for (int i = 0; i < logRingSize(r); i++) {
			sprite.setTextColor(logRingColor(r, i));
			sprite.println(logRingMessage(r, i));
		}
		xSemaphoreGive(logMutex);
	} else if (menuIndex == 3) {
		drawSettingsScreen();
	} else if (menuIndex == 5) {
		drawFilesScreen();
	}

	const bool locked = hopPaused && menuIndex != 4;
	if (locked || captureEnabled) {
		const int w = sprite.width(), h = sprite.height();
		const uint16_t topLeft = locked ? TFT_RED : TFT_GOLD;
		const uint16_t bottomRight = captureEnabled ? TFT_GOLD : TFT_RED;
		sprite.fillRect(0, 0, w, 1, topLeft);
		sprite.fillRect(0, 0, 1, h, topLeft);
		sprite.fillRect(0, h - 1, w, 1, bottomRight);
		sprite.fillRect(w - 1, 0, 1, h, bottomRight);
	}

	if (showTaskOverlay) drawTaskOverlay();
	else if (menuIndex == 0 || menuIndex == 1 || menuIndex == 2) drawExtrasButton();
	else if (!statsBarVisible && menuIndex != 3) drawTaskButton();

	sprite.pushSprite(0, 0);
	xSemaphoreGive(drawSemaphore);
}
