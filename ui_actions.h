#pragma once
#include "display.h"
#include "settings.h"

void doTap() {
	if (menuIndex == 4) {
		return;
	}
	if (menuIndex == 3) {
		if (touchGesture::expandBtnHit) { toggleSettingsButtonsExpanded(); display_draw(); return; }
		if (touchGesture::pcapBtnHit) { togglePcapCapture(); display_draw(); return; }
		if (touchGesture::specBtnHit) { menuIndex = 4; display_draw(); return; }
		if (touchGesture::sleepBtnHit) { sleepDisabledThisSession = !sleepDisabledThisSession; display_draw(); return; }
		if (touchGesture::filesBtnHit) { menuIndex = 5; fsOpenRoot(); display_draw(); return; }
		if (touchGesture::settingsHit) { settingsIndex = touchGesture::settingsHitIdx; display_draw(); }
		return;
	}
	if (menuIndex == 0 && extrasConnState != EXTRAS_CONN_IDLE) return;
	if (menuIndex == 0) { apSelected = false; hopPaused = !hopPaused; ledcWrite(1, hopPaused ? 255 - ledBrightness : 255); }
	else menuIndex = (menuIndex == 1) ? 2 : 1;
	display_draw();
}

void doScroll(int dir) {
	if (menuIndex == 0) {
		apSelected = false;
		apScroll = constrain(apScroll + dir * max(1, apVisibleLines - 1), 0, max(0, apTotalLines - apVisibleLines));
	} else if (menuIndex == 5) {
		fsScroll = constrain(fsScroll + dir * max(1, fsVisibleRows - 1), 0, max(0, fsEntryCount - fsVisibleRows));
	}
	display_draw();
}

void doSwipe(int dir) {
	if (menuIndex == 5) { menuIndex = 3; display_draw(); return; }
	if (menuIndex == 3) { settingsAdjust(dir); display_draw(); return; }
	apSelected = false;
	if (menuIndex == 0) menuIndex = (dir < 0) ? 2 : 1;
	else menuIndex = 0;
	display_draw();
}

#define SPEC_PAN_DIR 1
#define SPEC_ZOOM_DIR 1

void doSpecSwipe(int dx, int dy) {
	int s = displayFlipped ? 1 : -1;
	int ux = -s * dy;
	int uy = s * dx;
	if (abs(ux) > abs(uy)) specPan((ux < 0 ? 1 : -1) * SPEC_PAN_DIR);
	else specZoom((uy < 0 ? 1 : -1) * SPEC_ZOOM_DIR);
	display_draw();
}

#define SPEC_BAR_W 100
#define SPEC_BAR_TOUCH_H 24
#define SPEC_BAR_TOUCH_SLACK 8

bool specBarTap(int col, int row) {
	const int barX = SPEC_SPRITE_W - SPEC_BAR_W;
	const int inner = SPEC_BAR_W - 4;
	if (row >= SPEC_BAR_TOUCH_H || col < barX - SPEC_BAR_TOUCH_SLACK) return false;
	const int total = SPEC_LO_MAX_MHZ - SPEC_LO_MIN_MHZ;
	int x = constrain(col - barX - 2, 0, inner - 1);
	int mhz = SPEC_LO_MIN_MHZ + (2 * x + 1) * total / (2 * inner);
	specStartMhz = (uint16_t)constrain(mhz - (int)specSpanMhz / 2, SPEC_LO_MIN_MHZ, SPEC_LO_MAX_MHZ - (int)specSpanMhz);
	specRangeDirty = true;
	display_draw();
	return true;
}

void doHold() {
	if (menuIndex == 4) { menuIndex = 0; display_draw(); return; }
	if (menuIndex == 5) { menuIndex = 3; display_draw(); return; }
	menuIndex = (menuIndex == 3) ? 0 : 3;
	display_draw();
}

void doTableTap(int chIdx) {
	if (extrasConnState != EXTRAS_CONN_IDLE) return;
	channelIndex = chIdx;
	tuneChannel(channels[channelIndex]);
	hopPaused = true;
	ledcWrite(1, 255 - ledBrightness);
	display_draw();
}
