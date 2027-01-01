#pragma once
#include "SPI.h"
#include "XPT2046_Touchscreen.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "display.h"
#include "settings.h"

void enterLightSleepCycle();

extern bool touchInputEnabled;

SPIClass tsSPI = SPIClass(VSPI);
XPT2046_Touchscreen ts(33, 36);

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

bool readRawTouch(int16_t &x, int16_t &y, int samples = 4) {
	if (!ts.touched()) return false;
	long sx = 0, sy = 0;
	int got = 0;
	for (int i = 0; i < samples; i++) {
		if (!ts.touched()) break;
		TS_Point p = ts.getPoint();
		if (p.z < TOUCH_MIN_PRESSURE) { delay(3); continue; }
		sx += p.x; sy += p.y;
		got++;
		if (i < samples - 1) delay(3);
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
	if (!readRawTouch(rx, ry, extrasKeyboardOpen ? 2 : 4)) return false;
	x = (int16_t)(calA * rx + calB * ry + calC);
	y = (int16_t)(calD * rx + calE * ry + calF);
	return true;
}

void applyRotation() {
	xSemaphoreTake(drawSemaphore, portMAX_DELAY);
	tft.setRotation(displayFlipped ? 1 : 3);
	xSemaphoreGive(drawSemaphore);
	ts.setRotation(displayFlipped ? 3 : 1);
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
		lastActivityTime = now;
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
