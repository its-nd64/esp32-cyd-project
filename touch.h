#pragma once
#include "touch_cal.h"

namespace touchGesture {
	const unsigned long RELEASE_GRACE_MS = 80;
	const unsigned long KB_RELEASE_GRACE_MS = 30;
	const int SWIPE_MIN_DIST = 40;
	const int SWIPE_MAX_VERT = 60;
	const unsigned long HOLD_MS = 600;
	const unsigned long AP_HOLD_MS = 600;
	const int HOLD_MAX_DRIFT = 25;
	unsigned long touchStartTime = 0;
	unsigned long touchDownTime = 0;
	unsigned long releaseStartTime = 0;
	bool releasePending = false;
	bool downConfirmed = false;
	bool wasTouched = false;
	bool holdFired = false;
	bool holdEligible = true;
	bool apRowHit = false;
	bool tableHit = false;
	bool sortHit = false;
	int tableHitChIdx = 0;
	bool settingsHit = false;
	int settingsHitIdx = 0;
	bool pcapBtnHit = false;
	bool specBtnHit = false;
	bool sleepBtnHit = false;
	bool filesBtnHit = false;
	bool expandBtnHit = false;
	bool fsRowHit = false;
	bool fsUpHit = false;
	bool fsDelHit = false;
	bool taskBtnHit = false;
	bool extrasBtnHit = false;
	int fsRowHitIdx = 0;
	int fsDelHitIdx = 0;
	int16_t downX = 0, downY = 0;
}

#include "extras.h"
#include "ui_actions.h"

bool touchInputEnabled = true;

void touchGestureTick() {
	if (!touchInputEnabled) return;

	int16_t rx, ry;
	bool rawTouched = getCalibratedTouch(rx, ry);
	unsigned long now = millis();

	static bool kbTouch = false;
	bool touched;
	static int16_t lastX = 0, lastY = 0;
	if (rawTouched) {
		lastX = rx; lastY = ry;
		touchGesture::releasePending = false;
		touched = true;
	} else if (touchGesture::wasTouched) {
		if (!touchGesture::releasePending) {
			touchGesture::releasePending = true;
			touchGesture::releaseStartTime = now;
		}
		touched = (now - touchGesture::releaseStartTime < (kbTouch ? touchGesture::KB_RELEASE_GRACE_MS : touchGesture::RELEASE_GRACE_MS));
	} else {
		touched = false;
	}
	int16_t x = lastX, y = lastY;

	if (handleExtrasKbTouch(touched, x, y, now, kbTouch)) {
		touchGesture::downConfirmed = false;
		touchGesture::wasTouched = touched;
		return;
	}

	if (handleExtrasOverlayTouch(touched, x, y, now)) {
		touchGesture::downConfirmed = false;
		touchGesture::wasTouched = touched;
		return;
	}

	static bool overlayTouch = false, onExitStrip = false;
	static int16_t ovDownX = 0, ovDownY = 0;
	if (showTaskOverlay || overlayTouch) {
		if (touched) {
			if (!touchGesture::wasTouched) {
				lastActivityTime = now;
				onExitStrip = x >= sprite.width() - TASK_EXIT_W;
				ovDownX = x; ovDownY = y;
			}
			overlayTouch = true;
		} else if (overlayTouch) {
			overlayTouch = false;
			if (onExitStrip) {
				showTaskOverlay = false;
				display_draw();
			} else if (abs(x - ovDownX) < 25 && abs(y - ovDownY) < 25 && taskSortTap(ovDownX, ovDownY)) {
				display_draw();
			}
			onExitStrip = false;
		}
		touchGesture::downConfirmed = false;
		touchGesture::wasTouched = touched;
		return;
	}

	if (touched && !touchGesture::wasTouched) {
		lastActivityTime = now; // touch counts as activity too, not just GPIO0
		touchGesture::touchStartTime = now;
		touchGesture::downConfirmed = true;
		touchGesture::touchDownTime = now;
		touchGesture::downX = x;
		touchGesture::downY = y;
		touchGesture::holdFired = false;
		touchGesture::holdEligible = true;
		touchGesture::apRowHit = false;
		touchGesture::tableHit = false;
		touchGesture::sortHit = false;
		touchGesture::settingsHit = false;
		touchGesture::pcapBtnHit = false;
		touchGesture::specBtnHit = false;
		touchGesture::sleepBtnHit = false;
		touchGesture::filesBtnHit = false;
		touchGesture::expandBtnHit = false;
		touchGesture::fsRowHit = false;
		touchGesture::fsUpHit = false;
		touchGesture::fsDelHit = false;
		touchGesture::taskBtnHit = false;
		touchGesture::extrasBtnHit = false;

		if (!showTaskOverlay && menuIndex != 4 && statsBarVisible && findStatsBarAt(x, y)) {
			touchGesture::taskBtnHit = true;
		} else if (!showTaskOverlay && menuIndex != 3 && menuIndex != 4 && !statsBarVisible && findTaskButtonAt(x, y)) {
			touchGesture::taskBtnHit = true;
		} else if (!showTaskOverlay && (menuIndex == 0 || menuIndex == 1 || menuIndex == 2) && findExtrasButtonAt(x, y)) {
			touchGesture::extrasBtnHit = true;
		} else if (menuIndex == 0) {
			int chIdx;
			if (findTableColAt(x, y, chIdx)) {
				touchGesture::tableHit = true;
				touchGesture::tableHitChIdx = chIdx;
			} else if (y >= statsLineTop - 2 && y < statsLineTop + 8) {
				touchGesture::sortHit = true;
			} else if (hopPaused) {
				Mac hitMac;
				if (findApRowAt(y, hitMac)) {
					touchGesture::apRowHit = true;
					selectedApMac = hitMac;
					apSelected = true;
				} else if (apSelected) {
					apSelected = false;
				}
				display_draw();
			}
		} else if (menuIndex == 5) {
			int fsIdx;
			if (findFsDelButtonAt(x, y, fsIdx)) { touchGesture::fsDelHit = true; touchGesture::fsRowHitIdx = fsIdx; }
			else if (findFsUpRowAt(x, y)) touchGesture::fsUpHit = true;
			else if (findFsRowAt(x, y, fsIdx)) { touchGesture::fsRowHit = true; touchGesture::fsRowHitIdx = fsIdx; }
		} else if (menuIndex == 3) {
			if (findExpandButtonAt(x, y)) {
				touchGesture::expandBtnHit = true;
			} else if (findPcapButtonAt(x, y)) {
				touchGesture::pcapBtnHit = true;
			} else if (findSpectrumButtonAt(x, y)) {
				touchGesture::specBtnHit = true;
			} else if (findSleepButtonAt(x, y)) {
				touchGesture::sleepBtnHit = true;
			} else if (findFilesButtonAt(x, y)) {
				touchGesture::filesBtnHit = true;
			} else {
				int idx;
				if (findSettingsRowAt(x, y, idx)) {
					touchGesture::settingsHit = true;
					touchGesture::settingsHitIdx = idx;
				}
			}
		}
	}

	if (touched && touchGesture::downConfirmed && touchGesture::holdEligible && !touchGesture::holdFired) {
		int dx = x - touchGesture::downX;
		int dy = y - touchGesture::downY;
		if (abs(dx) > touchGesture::HOLD_MAX_DRIFT || abs(dy) > touchGesture::HOLD_MAX_DRIFT) {
			touchGesture::holdEligible = false;
		} else if (touchGesture::apRowHit) {
			if (now - touchGesture::touchDownTime >= touchGesture::AP_HOLD_MS) {
				whitelistToggle(selectedApMac);
				apSelected = false;
				touchGesture::holdFired = true;
				display_draw();
			}
		} else if (now - touchGesture::touchDownTime >= touchGesture::HOLD_MS) {
			doHold();
			touchGesture::holdFired = true;
		}
	}

	if (!touched && touchGesture::wasTouched && touchGesture::downConfirmed && !touchGesture::holdFired) {
		int dx = x - touchGesture::downX;
		int dy = y - touchGesture::downY;
		bool scrollSwipe = (menuIndex == 0 || menuIndex == 5) && abs(dy) >= touchGesture::SWIPE_MIN_DIST && abs(dy) > abs(dx);
		if (touchGesture::extrasBtnHit) {
			showExtrasOverlay = true;
			display_draw();
		}
		else if (touchGesture::taskBtnHit) {
			showTaskOverlay = true;
			display_draw();
		}
		else if (scrollSwipe) doScroll(dy < 0 ? 1 : -1);
		else if (touchGesture::apRowHit) {
			if (apSelected) { apSelected = false; display_draw(); }
		} else {
			if (menuIndex == 4) {
				int dist = max(abs(dx), abs(dy));
				if (dist >= 25) doSpecSwipe(dx, dy);
				else {
					int col = displayFlipped ? 239 - touchGesture::downY : touchGesture::downY;
					int row = displayFlipped ? touchGesture::downX : 319 - touchGesture::downX;
					if (findSpecTaskButtonAt(col, row)) { showTaskOverlay = true; display_draw(); }
					else if (!specBarTap(col, row)) specMarkerTap(col);
				}
			}
			else if (abs(dx) >= touchGesture::SWIPE_MIN_DIST && abs(dy) <= touchGesture::SWIPE_MAX_VERT) doSwipe(dx > 0 ? 1 : -1);
			else if (touchGesture::tableHit) doTableTap(touchGesture::tableHitChIdx);
			else if (touchGesture::sortHit) {
				apSortMode = (apSortMode + 1) % SORT_COUNT;
				apScroll = 0;
				display_draw();
			}
			else if (menuIndex == 5) {
				if (touchGesture::fsDelHit) fsDeleteEntry(touchGesture::fsRowHitIdx);
				else if (touchGesture::fsUpHit) fsGoUp();
				else if (touchGesture::fsRowHit && fsEntries[touchGesture::fsRowHitIdx].isDir) fsEnter(touchGesture::fsRowHitIdx);
			}
			else doTap();
		}
	}

	if (!touched) touchGesture::downConfirmed = false;
	touchGesture::wasTouched = touched;
}
