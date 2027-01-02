#pragma once
#include "Arduino.h"

#define LAN_CLIENT_MAX 64

struct LanClient { uint8_t ip[4]; uint8_t mac[6]; char hostname[24]; uint32_t lastSeenMs; bool connected; uint32_t leftMs; };

#define LAN_CLIENT_TIMEOUT_MS 300000
#define LAN_SCAN_WINDOW_MS 5000
LanClient lanClients[LAN_CLIENT_MAX];
int lanClientCount = 0;
uint32_t lanClientDropCount = 0;
SemaphoreHandle_t lanMutex = NULL;
volatile bool lanScanning = false;
uint32_t lanScanStartMs = 0;
uint8_t lanSelfIp[4] = {0, 0, 0, 0};
uint8_t lanSelfMac[6] = {0, 0, 0, 0, 0, 0};
bool lanSelfKnown = false;
uint8_t lanGatewayIp[4] = {0, 0, 0, 0};
bool lanGatewayKnown = false;

inline void clientsUpsert(const uint8_t *ip, const uint8_t mac[6], const char *hostname) {
	if (!mac[0] && !mac[1] && !mac[2] && !mac[3] && !mac[4] && !mac[5]) return;
	if (!lanMutex) lanMutex = xSemaphoreCreateMutex();
	xSemaphoreTake(lanMutex, portMAX_DELAY);
	int idx = -1;
	for (int i = 0; i < lanClientCount; i++) {
		if (!memcmp(lanClients[i].mac, mac, 6)) { idx = i; break; }
	}
	if (idx < 0) {
		if (lanClientCount < LAN_CLIENT_MAX) {
			idx = lanClientCount++;
			memset(&lanClients[idx], 0, sizeof(LanClient));
			memcpy(lanClients[idx].mac, mac, 6);
			lanClients[idx].connected = true;
		} else {
			lanClientDropCount++;
		}
	}
	if (idx >= 0) {
		if (ip) memcpy(lanClients[idx].ip, ip, 4);
		if (hostname && hostname[0]) {
			strncpy(lanClients[idx].hostname, hostname, sizeof(lanClients[idx].hostname) - 1);
			lanClients[idx].hostname[sizeof(lanClients[idx].hostname) - 1] = 0;
		}
		lanClients[idx].lastSeenMs = millis();
		if (!lanClients[idx].connected) { lanClients[idx].connected = true; lanClients[idx].leftMs = 0; }
	}
	xSemaphoreGive(lanMutex);
}

inline void clientsUpdateHostnameByIp(const uint8_t ip[4], const char *hostname) {
	if (!hostname || !hostname[0]) return;
	if (!lanMutex) return;
	xSemaphoreTake(lanMutex, portMAX_DELAY);
	for (int i = 0; i < lanClientCount; i++) {
		if (!memcmp(lanClients[i].ip, ip, 4)) {
			strncpy(lanClients[i].hostname, hostname, sizeof(lanClients[i].hostname) - 1);
			lanClients[i].hostname[sizeof(lanClients[i].hostname) - 1] = 0;
			lanClients[i].lastSeenMs = millis();
			break;
		}
	}
	xSemaphoreGive(lanMutex);
}

inline void lanClientMarkLeft(int idx) {
	if (!lanClients[idx].connected) return;
	lanClients[idx].connected = false;
	lanClients[idx].leftMs = millis();
}

inline bool lanClientMarkLeftByMac(const uint8_t mac[6]) {
	if (!lanMutex) return false;
	xSemaphoreTake(lanMutex, portMAX_DELAY);
	bool found = false;
	for (int i = 0; i < lanClientCount; i++) {
		if (!memcmp(lanClients[i].mac, mac, 6)) { lanClientMarkLeft(i); found = true; break; }
	}
	xSemaphoreGive(lanMutex);
	return found;
}

inline void lanClientsAgeOut() {
	if (!lanMutex) return;
	uint32_t now = millis();
	xSemaphoreTake(lanMutex, portMAX_DELAY);
	for (int i = 0; i < lanClientCount; i++) {
		if (lanClients[i].connected && now - lanClients[i].lastSeenMs > LAN_CLIENT_TIMEOUT_MS) lanClientMarkLeft(i);
	}
	xSemaphoreGive(lanMutex);
}

inline void lanScanStart() {
	lanScanning = true;
	lanScanStartMs = millis();
}

inline void lanScanTick() {
	if (!lanScanning) return;
	if (millis() - lanScanStartMs >= LAN_SCAN_WINDOW_MS) {
		lanScanning = false;
		lanClientsAgeOut();
	}
}

inline void clientsReset() {
	if (!lanMutex) lanMutex = xSemaphoreCreateMutex();
	xSemaphoreTake(lanMutex, portMAX_DELAY);
	lanClientCount = 0;
	lanClientDropCount = 0;
	xSemaphoreGive(lanMutex);
	lanSelfKnown = false;
	lanGatewayKnown = false;
}
