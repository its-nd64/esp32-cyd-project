#pragma once
#include "Arduino.h"
#include "esp_heap_caps.h"

enum OsGuess : uint8_t { OS_UNKNOWN = 0, OS_APPLE, OS_ANDROID, OS_WINDOWS, OS_FIREFOX, OS_LINUX };

struct OsDomainRule { const char *suffix; OsGuess os; };

static const OsDomainRule kOsRules[] = {
	{ "captive.apple.com", OS_APPLE },
	{ "connectivitycheck.gstatic.com", OS_ANDROID },
	{ "connectivitycheck.android.com", OS_ANDROID },
	{ "clients3.google.com", OS_ANDROID },
	{ "msftconnecttest.com", OS_WINDOWS },
	{ "msftncsi.com", OS_WINDOWS },
	{ "detectportal.firefox.com", OS_FIREFOX },
	{ "nmcheck.gnome.org", OS_LINUX },
};

inline char osLowerChar(char c) {
	return (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c;
}

inline bool osEndsWithCi(const char *s, size_t ls, const char *suf) {
	size_t lf = strlen(suf);
	if (lf > ls) return false;
	for (size_t i = 0; i < lf; i++) {
		if (osLowerChar(s[ls - lf + i]) != osLowerChar(suf[i])) return false;
	}
	return lf == ls || s[ls - lf - 1] == '.';
}

inline int dnsExtractQname(const uint8_t *dns, int len, char *out, int outMax) {
	if (len < 13) return -1;
	const uint8_t *p = dns + 12;
	const uint8_t *end = dns + len;
	int pos = 0;
	while (p < end && *p != 0) {
		uint8_t llen = *p++;
		if (llen > 63 || p + llen > end) return -1;
		if (pos + llen + 1 >= outMax) return -1;
		if (pos > 0) out[pos++] = '.';
		memcpy(out + pos, p, llen);
		pos += llen;
		p += llen;
	}
	if (p >= end || pos == 0) return -1;
	out[pos] = 0;
	return pos;
}

inline OsGuess osClassifyQname(const char *qname, size_t len) {
	for (size_t i = 0; i < sizeof(kOsRules) / sizeof(kOsRules[0]); i++) {
		if (osEndsWithCi(qname, len, kOsRules[i].suffix)) return kOsRules[i].os;
	}
	return OS_UNKNOWN;
}

inline OsGuess osClassifyDns(const uint8_t *dns, int len) {
	if (len < 13) return OS_UNKNOWN;
	if (dns[2] & 0x80) return OS_UNKNOWN;
	if (((dns[4] << 8) | dns[5]) < 1) return OS_UNKNOWN;
	char qname[64];
	int n = dnsExtractQname(dns, len, qname, sizeof(qname));
	if (n < 0) return OS_UNKNOWN;
	return osClassifyQname(qname, (size_t)n);
}

inline const char *osGuessName(uint8_t os) {
	switch (os) {
		case OS_APPLE: return "Apple";
		case OS_ANDROID: return "Android";
		case OS_WINDOWS: return "Windows";
		case OS_FIREFOX: return "Firefox";
		case OS_LINUX: return "Linux";
		default: return "?";
	}
}

#define LAN_CLIENT_MAX 64

struct LanClient { uint8_t ip[4]; uint8_t mac[6]; char hostname[24]; uint32_t lastSeenMs; bool connected; uint32_t leftMs; uint8_t os; };

#define LAN_CLIENT_TIMEOUT_MS 300000
#define LAN_SCAN_WINDOW_MS 5000
LanClient *lanClients = nullptr;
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
	if (!lanClients) lanClients = (LanClient *)heap_caps_calloc(LAN_CLIENT_MAX, sizeof(LanClient), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!lanClients) { xSemaphoreGive(lanMutex); return; }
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

inline bool clientsSetOs(const uint8_t *ip, const uint8_t mac[6], uint8_t os) {
	if (os == OS_UNKNOWN) return false;
	clientsUpsert(ip, mac, nullptr);
	if (!lanMutex) return false;
	bool changed = false;
	xSemaphoreTake(lanMutex, portMAX_DELAY);
	for (int i = 0; i < lanClientCount; i++) {
		if (!memcmp(lanClients[i].mac, mac, 6)) {
			uint8_t cur = lanClients[i].os;
			if (cur == OS_UNKNOWN || (cur == OS_FIREFOX && os != OS_FIREFOX)) {
				lanClients[i].os = os;
				changed = true;
			}
			break;
		}
	}
	xSemaphoreGive(lanMutex);
	return changed;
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