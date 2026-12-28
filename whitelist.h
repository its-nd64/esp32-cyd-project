#pragma once
#include "Arduino.h"
#include "LittleFS.h"
#include "types.h"
#include "log.h"

#define WHITELIST_MAX 32
Mac whitelist[WHITELIST_MAX];
uint8_t whitelistCount = 0;
// Mutex is created here because packets can call isWhitelisted() before init_whitelist().
SemaphoreHandle_t whitelistMutex = xSemaphoreCreateMutex();

void saveWhitelist() {
	File f = LittleFS.open("/whitelist.bin", "w");
	if (!f) { DBG("whitelist save failed\n"); return; }
	f.write(&whitelistCount, 1);
	f.write((uint8_t*)whitelist, whitelistCount * sizeof(Mac));
	f.close();
}

void loadWhitelist() {
	whitelistCount = 0;
	File f = LittleFS.open("/whitelist.bin", "r");
	if (!f) return;
	uint8_t count = 0;
	// Treat a short read as no whitelist loaded.
	if (f.read(&count, 1) != 1) { f.close(); return; }
	if (count > WHITELIST_MAX) count = WHITELIST_MAX;
	size_t expected = count * sizeof(Mac);
	size_t got = f.read((uint8_t*)whitelist, expected);
	f.close();
	if (got != expected) {
		DBG("whitelist: short read (%u/%u bytes), ignoring file\n", (unsigned)got, (unsigned)expected);
		return;
	}
	whitelistCount = count;
	log1(TFT_GREEN, "Loaded %d whitelist entries", (int)whitelistCount);
}

bool isWhitelisted(const Mac &mac) {
	xSemaphoreTake(whitelistMutex, portMAX_DELAY);
	bool hit = false;
	for (uint8_t i = 0; i < whitelistCount; i++) if (whitelist[i] == mac) { hit = true; break; }
	xSemaphoreGive(whitelistMutex);
	return hit;
}

void whitelistAdd(const Mac &mac) {
	if (isWhitelisted(mac)) return;
	xSemaphoreTake(whitelistMutex, portMAX_DELAY);
	if (whitelistCount >= WHITELIST_MAX) { xSemaphoreGive(whitelistMutex); DBG("whitelist full (%d)\n", WHITELIST_MAX); return; }
	whitelist[whitelistCount++] = mac;
	xSemaphoreGive(whitelistMutex);
	saveWhitelist();
	logBoth(TFT_GREENYELLOW, "Whitelisted: %s", formatMac(mac));
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	AP_Info *ap = findAP(mac);
	if (ap) ap->ignore = true;
	xSemaphoreGive(apsMutex);
}

void whitelistRemoveByIndex(int idx) {
	xSemaphoreTake(whitelistMutex, portMAX_DELAY);
	if (idx < 0 || idx >= whitelistCount) { xSemaphoreGive(whitelistMutex); DBG("bad whitelist index: %d\n", idx); return; }
	Mac removed = whitelist[idx];
	for (int i = idx; i < whitelistCount - 1; i++) whitelist[i] = whitelist[i + 1];
	whitelistCount--;
	xSemaphoreGive(whitelistMutex);
	saveWhitelist();
	logBoth(TFT_ORANGE, "Un-whitelisted: %s", formatMac(removed));
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	AP_Info *ap = findAP(removed);
	if (ap) ap->ignore = false;
	xSemaphoreGive(apsMutex);
}

void whitelistRemoveByMac(const Mac &mac) {
	xSemaphoreTake(whitelistMutex, portMAX_DELAY);
	int foundIdx = -1;
	for (uint8_t i = 0; i < whitelistCount; i++) if (whitelist[i] == mac) { foundIdx = i; break; }
	xSemaphoreGive(whitelistMutex);
	// released before calling whitelistRemoveByIndex(), which takes the same mutex itself --
	// nesting the take here would deadlock
	if (foundIdx >= 0) whitelistRemoveByIndex(foundIdx);
}

void whitelistToggle(const Mac &mac) {
	if (isWhitelisted(mac)) whitelistRemoveByMac(mac);
	else whitelistAdd(mac);
}

void whitelistPrint() {
	xSemaphoreTake(whitelistMutex, portMAX_DELAY);
	printf("--- whitelist (%d) ---\n", whitelistCount);
	for (uint8_t i = 0; i < whitelistCount; i++) printf("%d: %s\n", i, formatMac(whitelist[i]));
	xSemaphoreGive(whitelistMutex);
}

void init_whitelist() {
	if (!ouiReady && !LittleFS.begin(false)) { DBG("whitelist: LittleFS mount failed\n"); return; }
	loadWhitelist();
}
