#pragma once
#include "SPI.h"
#include "XPT2046_Touchscreen.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_wifi.h"
#include "display.h"
#include "settings.h"
#include "whitelist.h"

SPIClass tsSPI = SPIClass(VSPI);
XPT2046_Touchscreen ts(33, 36);

void enterLightSleepCycle();

float calA, calB, calC, calD, calE, calF;
bool touchCalibrated = false;

inline void saveTouchCal() {
	nvs_handle_t h;
	if (nvs_open("touchcal", NVS_READWRITE, &h) != ESP_OK) return;
	float coeff[6] = { calA, calB, calC, calD, calE, calF };
	nvs_set_blob(h, "coeff", coeff, sizeof(coeff));
	nvs_commit(h);
	nvs_close(h);
}

inline bool loadTouchCal() {
	nvs_handle_t h;
	if (nvs_open("touchcal", NVS_READONLY, &h) != ESP_OK) return false;
	float coeff[6];
	size_t len = sizeof(coeff);
	esp_err_t err = nvs_get_blob(h, "coeff", coeff, &len);
	nvs_close(h);
	if (err != ESP_OK || len != sizeof(coeff)) return false;
	calA = coeff[0]; calB = coeff[1]; calC = coeff[2];
	calD = coeff[3]; calE = coeff[4]; calF = coeff[5];
	return true;
}

void drawTarget(int x, int y, uint16_t color) {
	if (!xSemaphoreTake(drawSemaphore, portMAX_DELAY)) return;
	sprite.fillRect(x - 10, y - 1, 20, 2, color);
	sprite.fillRect(x - 1, y - 10, 2, 20, color);
	sprite.pushSprite(0, 0);
	xSemaphoreGive(drawSemaphore);
}

#define TOUCH_MIN_PRESSURE 300

bool readRawTouch(int16_t &x, int16_t &y) {
	if (!ts.touched()) return false;
	const int samples = 4;
	long sx = 0, sy = 0;
	int got = 0;
	for (int i = 0; i < samples; i++) {
		if (!ts.touched()) break;
		TS_Point p = ts.getPoint();
		if (p.z < TOUCH_MIN_PRESSURE) { delay(3); continue; }
		sx += p.x; sy += p.y;
		got++;
		delay(3);
	}
	if (got < samples / 2) return false;
	x = (int16_t)(sx / got);
	y = (int16_t)(sy / got);
	return true;
}

void waitForRelease() {
	while (ts.touched()) delay(10);
	delay(150);
}

bool sampleCalPoint(int screenX, int screenY, int16_t &rawX, int16_t &rawY) {
	drawTarget(screenX, screenY, TFT_WHITE);
	while (!ts.touched()) delay(10);
	delay(50);
	if (!readRawTouch(rawX, rawY)) return false;
	waitForRelease();
	drawTarget(screenX, screenY, TFT_BLACK);
	return true;
}

float det3x3(float a, float b, float c, float d, float e, float f, float g, float h, float i) {
	return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
}

bool solveAffine(float x[3], float y[3], float X[3], float Y[3]) {
    float det = det3x3(x[0], y[0], 1, x[1], y[1], 1, x[2], y[2], 1);
    if (fabsf(det) < 1e-6f) {
        DBG("touch calibration: degenerate points (det=%.6f), aborting\n", det);
        return false;
    }
    calA = det3x3(X[0], y[0], 1, X[1], y[1], 1, X[2], y[2], 1) / det;
    calB = det3x3(x[0], X[0], 1, x[1], X[1], 1, x[2], X[2], 1) / det;
    calC = det3x3(x[0], y[0], X[0], x[1], y[1], X[1], x[2], y[2], X[2]) / det;
    calD = det3x3(Y[0], y[0], 1, Y[1], y[1], 1, Y[2], y[2], 1) / det;
    calE = det3x3(x[0], Y[0], 1, x[1], Y[1], 1, x[2], Y[2], 1) / det;
    calF = det3x3(x[0], y[0], Y[0], x[1], y[1], Y[1], x[2], y[2], Y[2]) / det;
    return true;
}

void calibrateTouch() {
	int w = sprite.width(), h = sprite.height();
	float screenX[3] = { 30.0f, (float)(w - 30), (float)(w / 2) };
	float screenY[3] = { 30.0f, (float)(h / 2), (float)(h - 30) };
	float rawX[3], rawY[3];

	xSemaphoreTake(drawSemaphore, portMAX_DELAY);
	sprite.fillSprite(TFT_BLACK);
	sprite.pushSprite(0, 0);
	xSemaphoreGive(drawSemaphore);

	for (int i = 0; i < 3; i++) {
		int16_t rx, ry;
		while (!sampleCalPoint((int)screenX[i], (int)screenY[i], rx, ry)) {}
		rawX[i] = rx; rawY[i] = ry;
	}

	if (!solveAffine(rawX, rawY, screenX, screenY)) {
		xSemaphoreTake(drawSemaphore, portMAX_DELAY);
		sprite.fillSprite(TFT_BLACK);
		sprite.setCursor(10, 10);
		sprite.setTextColor(TFT_RED);
		sprite.println("Calibration failed");
		sprite.println("(points too close/collinear)");
		sprite.pushSprite(0, 0);
		xSemaphoreGive(drawSemaphore);
		delay(1000);
		return;
	}
	touchCalibrated = true;
	saveTouchCal();

	xSemaphoreTake(drawSemaphore, portMAX_DELAY);
	sprite.fillSprite(TFT_BLACK);
	sprite.setCursor(10, 10);
	sprite.println("Calibration saved");
	sprite.pushSprite(0, 0);
	xSemaphoreGive(drawSemaphore);
	delay(500);
}

bool getCalibratedTouch(int16_t &x, int16_t &y) {
	if (!touchCalibrated) return false;
	int16_t rx, ry;
	if (!readRawTouch(rx, ry)) return false;
	x = (int16_t)(calA * rx + calB * ry + calC);
	y = (int16_t)(calD * rx + calE * ry + calF);
	return true;
}

namespace touchGesture {
	const unsigned long RELEASE_GRACE_MS = 80;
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
	int tableHitChIdx = 0;
	bool settingsHit = false;
	int settingsHitIdx = 0;
	bool pcapBtnHit = false;
	bool specBtnHit = false;
	bool sleepBtnHit = false;
	bool sleepNowBtnHit = false;
	int16_t downX = 0, downY = 0;
}

bool touchInputEnabled = true;

void doTap() {
	if (menuIndex == 4) {
		return;
	}
	if (menuIndex == 3) {
		if (touchGesture::pcapBtnHit) { togglePcapCapture(); display_draw(); return; }
		if (touchGesture::specBtnHit) { menuIndex = 4; display_draw(); return; }
		if (touchGesture::sleepBtnHit) { sleepDisabledThisSession = !sleepDisabledThisSession; display_draw(); return; }
		if (touchGesture::sleepNowBtnHit) { enterLightSleepCycle(); display_draw(); return; }
		if (touchGesture::settingsHit) { settingsIndex = touchGesture::settingsHitIdx; display_draw(); }
		return;
	}
	if (menuIndex == 0) { apSelected = false; hopPaused = !hopPaused; ledcWrite(1, hopPaused ? 255 - ledBrightness : 255); }
	else menuIndex = (menuIndex == 1) ? 2 : 1;
	display_draw();
}

void doSwipe(int dir) {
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
	menuIndex = (menuIndex == 3) ? 0 : 3;
	display_draw();
}

void doTableTap(int chIdx) {
	channelIndex = chIdx;
	tuneChannel(channels[channelIndex]);
	hopPaused = true;
	ledcWrite(1, 255 - ledBrightness);
	display_draw();
}

void touchGestureTick() {
	if (!touchInputEnabled) return;

	int16_t rx, ry;
	bool rawTouched = getCalibratedTouch(rx, ry);
	unsigned long now = millis();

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
		touched = (now - touchGesture::releaseStartTime < touchGesture::RELEASE_GRACE_MS);
	} else {
		touched = false;
	}
	int16_t x = lastX, y = lastY;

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
		touchGesture::settingsHit = false;
		touchGesture::pcapBtnHit = false;
		touchGesture::specBtnHit = false;
		touchGesture::sleepBtnHit = false;
		touchGesture::sleepNowBtnHit = false;

		if (menuIndex == 0) {
			int chIdx;
			if (findTableColAt(x, y, chIdx)) {
				touchGesture::tableHit = true;
				touchGesture::tableHitChIdx = chIdx;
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
		} else if (menuIndex == 3) {
			if (findPcapButtonAt(x, y)) {
				touchGesture::pcapBtnHit = true;
			} else if (findSpectrumButtonAt(x, y)) {
				touchGesture::specBtnHit = true;
			} else if (findSleepButtonAt(x, y)) {
				touchGesture::sleepBtnHit = true;
			} else if (findSleepNowButtonAt(x, y)) {
				touchGesture::sleepNowBtnHit = true;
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
		if (touchGesture::apRowHit) {
			if (apSelected) { apSelected = false; display_draw(); }
		} else {
			int dx = x - touchGesture::downX;
			int dy = y - touchGesture::downY;
			if (menuIndex == 4) {
				int dist = max(abs(dx), abs(dy));
				if (dist >= 25) doSpecSwipe(dx, dy);
				else {
					int col = displayFlipped ? 239 - touchGesture::downY : touchGesture::downY;
					int row = displayFlipped ? touchGesture::downX : 319 - touchGesture::downX;
					if (!specBarTap(col, row)) specMarkerTap(col);
				}
			}
			else if (abs(dx) >= touchGesture::SWIPE_MIN_DIST && abs(dy) <= touchGesture::SWIPE_MAX_VERT) doSwipe(dx > 0 ? 1 : -1);
			else if (touchGesture::tableHit) doTableTap(touchGesture::tableHitChIdx);
			else doTap();
		}
	}

	if (!touched) touchGesture::downConfirmed = false;
	touchGesture::wasTouched = touched;
}

bool gpio0HeldForRecal() {
	pinMode(0, INPUT_PULLUP);
	unsigned long start = millis();
	bool low = false;
	while (millis() - start < 200) {
		if (digitalRead(0) == LOW) low = true;
		delay(5);
	}
	return low;
}

int io0LastState = HIGH;
unsigned long io0LastChangeTime = 0;

// The GPIO0 press that wakes from light sleep must not toggle touch input: swallow one edge.
volatile bool skipNextIo0Toggle = false;

void io0Tick() {
	int state = digitalRead(0);
	unsigned long now = millis();

	static int rawState = HIGH;
	if (state != rawState) {
		rawState = state;
		io0LastChangeTime = now;
	}

	if (state != io0LastState && now - io0LastChangeTime >= 30) {
		io0LastState = state;
		lastActivityTime = now; // any GPIO0 edge resets the sleep-cycle idle timer
		if (state == LOW) {
			if (skipNextIo0Toggle) skipNextIo0Toggle = false;
			else if (menuIndex == 4) {
				specToggleLoPreset();
				display_draw();
			}
			else touchInputEnabled = !touchInputEnabled;
		}
	}
}

void applyRotation() {
	// setRotation() needs drawSemaphore: the display task shares that SPI bus.
	xSemaphoreTake(drawSemaphore, portMAX_DELAY);
	tft.setRotation(displayFlipped ? 1 : 3);
	xSemaphoreGive(drawSemaphore);
	// ts is on its own SPI bus and only used by this task.
	ts.setRotation(displayFlipped ? 3 : 1);
}

void init_touch() {
	tsSPI.begin(25, 39, 32, 33);
	ts.begin(tsSPI);
	ts.setRotation(displayFlipped ? 3 : 1);

	nvs_flash_init();
	bool forceRecal = gpio0HeldForRecal();
	io0LastState = digitalRead(0);
	if (forceRecal || !loadTouchCal()) calibrateTouch();
	else touchCalibrated = true;
}