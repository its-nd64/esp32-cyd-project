#pragma once
#include "Arduino.h"
#include "vector"
#include "unordered_map"
#include "memory"
#include "LittleFS.h"
#include "palette.h"
#include "log.h"

using namespace std;
using Mac = array<uint8_t, 6>;

bool debugMode = true;
bool debugToLog2 = false;
bool ledGreenOn = false;


// Timestamp of last user input (GPIO0 button), used to drive the light-sleep
// / deep-sleep escalation cycle in main.cpp.
unsigned long lastActivityTime = 0;

// Session-only opt-out for the sleep cycle (settings menu button). Not
// persisted -- intentionally resets to false on every boot so a forgotten
// "don't sleep" session doesn't silently disable the safety net forever.
bool sleepDisabledThisSession = false;
#define DBG(fmt, ...) do { if (debugMode) { printf(fmt, ##__VA_ARGS__); if (debugToLog2) log2(PAL_DARKGREY, fmt, ##__VA_ARGS__); } } while (0)

struct extras;

enum Encryption { ENC_UNKNOWN, ENC_OPEN, ENC_WPA2, ENC_MIXED, ENC_WPA3_ONLY };

constexpr uint64_t SAE_SESSION_KEY = UINT64_MAX;

enum SessionState {
	ST_AUTH_REQ,
	ST_AUTH_RESP,
	ST_ASSOC_REQ,
	ST_ASSOC_RESP,
	ST_M1,
	ST_M2,
	ST_M3,
	ST_SAE_DONE,
	ST_DONE,
};

struct HandshakeSession {
	SessionState state = ST_AUTH_REQ;
	uint64_t replayCounter = 0;
	bool sae = false;
	vector<uint8_t> authReq, authResp, assocReq, assocResp;
	vector<uint8_t> A1, A2, A3, A4;
	vector<uint8_t> M1, M2, M3;
	unsigned long lastMsgTime = 0;
	uint64_t t_authReq = 0, t_authResp = 0, t_assocReq = 0, t_assocResp = 0;
	uint64_t t_A1 = 0, t_A2 = 0, t_A3 = 0, t_A4 = 0;
	uint64_t t_M1 = 0, t_M2 = 0, t_M3 = 0;
};

struct HandshakeDump {
	char apName[33] = {0};
	Mac apMac;
	Mac staMac;
	char pairLabel[8] = {0};
	vector<uint8_t> beacon, authReq, authResp, assocReq, assocResp, a1, a2, a3, a4, m1, m2, m3;
	uint64_t t_beacon = 0;
	uint64_t t_authReq = 0, t_authResp = 0, t_assocReq = 0, t_assocResp = 0;
	uint64_t t_a1 = 0, t_a2 = 0, t_a3 = 0, t_a4 = 0;
	uint64_t t_m1 = 0, t_m2 = 0, t_m3 = 0;
};
QueueHandle_t sdDumpQueue;

struct PmkidDump {
	char apName[33] = {0};
	Mac apMac;
	Mac staMac;
	vector<uint8_t> beacon;
	uint8_t pmkid[16];
};
QueueHandle_t sdPmkidQueue;

void queuePmkidForSave(const char *apName, const Mac &apMac, const Mac &staMac, const vector<uint8_t> &beacon, const uint8_t pmkid[16]) {
	PmkidDump *dump = new PmkidDump();
	snprintf(dump->apName, sizeof(dump->apName), "%s", apName);
	dump->apMac = apMac;
	dump->staMac = staMac;
	dump->beacon = beacon;
	memcpy(dump->pmkid, pmkid, 16);
	if (sdPmkidQueue && xQueueSend(sdPmkidQueue, &dump, 0) == pdTRUE) {
		DBG("queued pmkid for %s, depth:%d\n", apName, (int)uxQueueMessagesWaiting(sdPmkidQueue));
	} else {
		DBG("sdPmkidQueue full or missing, pmkid dropped for %s\n", apName);
		delete dump;
	}
}

bool sessionSaveable(const HandshakeSession &session) {
	if (session.sae) return !session.authReq.empty() && !session.A1.empty() && !session.M1.empty() && !session.M2.empty();
	return !session.authReq.empty() && !session.authResp.empty() && !session.M1.empty() && !session.M2.empty();
}

void queueSessionForSave(const char *apName, const Mac &apMac, const Mac &staMac, const vector<uint8_t> &beacon, uint64_t beacon_ts_us, HandshakeSession &session) {
	if (!sessionSaveable(session)) { DBG("session dropped, not saveable: %s\n", apName); return; }
	HandshakeDump *dump = new HandshakeDump();
	snprintf(dump->apName, sizeof(dump->apName), "%s", apName);
	dump->apMac = apMac;
	dump->staMac = staMac;
	dump->beacon = beacon;
	dump->t_beacon = beacon_ts_us;
	dump->authReq = session.authReq;
	dump->authResp = session.authResp;
	dump->assocReq = session.assocReq;
	dump->assocResp = session.assocResp;
	dump->a1 = session.A1;
	dump->a2 = session.A2;
	dump->a3 = session.A3;
	dump->a4 = session.A4;
	dump->m1 = session.M1;
	dump->m2 = session.M2;
	dump->m3 = session.M3;
	dump->t_authReq = session.t_authReq;
	dump->t_authResp = session.t_authResp;
	dump->t_assocReq = session.t_assocReq;
	dump->t_assocResp = session.t_assocResp;
	dump->t_a1 = session.t_A1;
	dump->t_a2 = session.t_A2;
	dump->t_a3 = session.t_A3;
	dump->t_a4 = session.t_A4;
	dump->t_m1 = session.t_M1;
	dump->t_m2 = session.t_M2;
	dump->t_m3 = session.t_M3;
	char label[16];
	if (session.sae) {
		strcpy(label, "S");
		int p = 1;
		if (!session.M1.empty() && p < 15) label[p++] = '1';
		if (!session.M2.empty() && p < 15) label[p++] = '2';
		if (!session.M3.empty() && p < 15) label[p++] = '3';
		label[p] = 0;
	} else {
		strcpy(label, "M12");
		int p = 3;
		if (!session.M3.empty() && p < 15) label[p++] = '3';
		label[p] = 0;
	}
	snprintf(dump->pairLabel, sizeof(dump->pairLabel), "%s", label);
	if (sdDumpQueue && xQueueSend(sdDumpQueue, &dump, 0) == pdTRUE) {
		DBG("queued handshake dump for %s (%s), depth:%d\n", apName, label, (int)uxQueueMessagesWaiting(sdDumpQueue));
	} else {
		DBG("sdDumpQueue full or missing, dump dropped for %s (%s)\n", apName, label);
		delete dump;
	}
}

struct STA_Info {
	Mac mac;
	int rssi = 0, rssiTmp = 0, rssiSamples = 0;
	int packetCount = 0;
	int dispPacketCount = 0;
	float score = 0;
	float scActivity = 0, scRssi = 0;
	unsigned long lastScoreUpdate = 0;
	int staleVisits = 0;
	unordered_map<uint64_t, HandshakeSession> sessions;
	unique_ptr<HandshakeSession> pending;
	bool pendingValid = false;
};

struct AP_Info {
	Mac bssid;
	char ssid[33] = {0};
	Encryption enc = ENC_UNKNOWN;
	uint8_t channel = 0;
	int rssi = 0, rssiTmp = 0, rssiSamples = 0;
	int packetCount = 0;
	int beaconCount = 0;
	int dataCount = 0;
	float score = 0;
	float scActivity = 0, scData = 0, scRssi = 0, scEnc = 0;
	bool ignore = false;
	bool probeTargeted = false;
	int staleVisits = 0;
	unsigned long lastScoreUpdate = 0;
	unsigned long lastProbed = 0;
	unsigned long lastHotVisit = 0;
	int fakeHotCount = 0;
	uint8_t ht40Direction = 0;
	vector<uint8_t> beaconRaw; // raw beacon/probe-resp frame kept in RAM for pcap/hc22000
	                           // dumps; flash-backed beacon store removed (cost 35-42% CPU)
	uint64_t beacon_ts_us = 0;
	vector<STA_Info> STAs;
	extras* extrasPtr = nullptr;
};

vector<uint8_t> channels = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13};
size_t channelIndex = 0;
vector<float> channelGrades(channels.size(), 0.0f);
vector<int> channelBoredom(channels.size(), 0);
unsigned long channelLastSeen[13] = {0};

namespace packetCounts {
	unsigned long packetCount, beaconCount, deauthCount, probeCount, dataCount, eapolCount, baCount;
	int rssiTmp, rssi;
	unsigned long droppedPackets;
	unsigned long dispPacketCount, dispBeaconCount, dispDeauthCount, dispProbeCount, dispDataCount, dispEapolCount, dispbaCount;
	int dispRssi;
}

volatile uint32_t quickPeekCounter = 0;

vector<AP_Info> APs;
SemaphoreHandle_t apsMutex;
float channelGrade = 0;
bool hopPaused = false;

// Cooperative pause for spectrum mode: tasks check this themselves at a safe
// point (loop top, before taking a mutex / mid write) instead of being hard
// vTaskSuspend()'d, which could freeze them mid-operation (e.g. holding
// apsMutex/sdMutex or partway through an SD write) and stall anything
// waiting on that mutex/file for the whole spectrum session.
volatile bool specPauseTasks = false;

inline bool isBroadcast(const Mac mac) {
	const Mac broadcastMac = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
	return mac == broadcastMac;
}
inline bool macInvalid(const Mac mac) {
	const Mac zeroMac = {0, 0, 0, 0, 0, 0};
	return mac == zeroMac || isBroadcast(mac) || mac[0] & 0x01;
}

#pragma pack(push, 1)
struct OuiRecord {
	uint32_t oui;
	char vendor[13];
};
#pragma pack(pop)

size_t ouiRecordCount = 0;
bool ouiReady = false;

#define OUI_CACHE_SIZE 24
struct OuiCacheEntry { uint32_t oui; char vendor[13]; bool valid, found; };
OuiCacheEntry ouiCache[OUI_CACHE_SIZE];
int ouiCachePos = 0;

File ouiFile;
SemaphoreHandle_t ouiMutex;
// Separate from ouiMutex (which only guards the on-disk oui.bin file access inside
// ouiLookupOnDisk()) so lookupVendor() can hold this one across its own cache-array
// touches without nesting a second take on ouiMutex and deadlocking against itself.
SemaphoreHandle_t ouiCacheMutex;

void init_oui() {
	ouiMutex = xSemaphoreCreateMutex();
	ouiCacheMutex = xSemaphoreCreateMutex();
	if (!LittleFS.begin(false)) {
		printf("init_oui: LittleFS mount failed, vendor lookup disabled\n");
		return;
	}
	ouiFile = LittleFS.open("/oui.bin", "r");
	if (!ouiFile) {
		printf("init_oui: oui.bin not found, vendor lookup disabled\n");
		return;
	}
	size_t size = ouiFile.size();
	if (size == 0 || size % sizeof(OuiRecord) != 0) {
		printf("init_oui: oui.bin malformed, vendor lookup disabled\n");
		ouiFile.close();
		return;
	}
	ouiRecordCount = size / sizeof(OuiRecord);
	ouiReady = true;
	printf("init_oui: %u entries on flash, no RAM table\n", (unsigned)ouiRecordCount);
}

bool ouiLookupOnDisk(uint32_t target, char *outVendor) {
	xSemaphoreTake(ouiMutex, portMAX_DELAY);
	size_t lo = 0, hi = ouiRecordCount;
	OuiRecord rec;
	bool found = false;
	while (lo < hi) {
		size_t mid = lo + (hi - lo) / 2;
		ouiFile.seek(mid * sizeof(OuiRecord));
		ouiFile.read((uint8_t*)&rec, sizeof(rec));
		if (rec.oui < target) lo = mid + 1;
		else if (rec.oui > target) hi = mid;
		else { memcpy(outVendor, rec.vendor, sizeof(rec.vendor)); found = true; break; }
	}
	xSemaphoreGive(ouiMutex);
	return found;
}

const char* lookupVendor(const Mac &mac) {
	if (!ouiReady) return nullptr;
	if (mac[0] & 0x02) return nullptr;

	uint32_t target = ((uint32_t)mac[0] << 16) | ((uint32_t)mac[1] << 8) | mac[2];
	static thread_local char out[13];

	xSemaphoreTake(ouiCacheMutex, portMAX_DELAY);
	for (int i = 0; i < OUI_CACHE_SIZE; i++) {
		if (ouiCache[i].valid && ouiCache[i].oui == target) {
			bool found = ouiCache[i].found;
			if (found) memcpy(out, ouiCache[i].vendor, sizeof(out)); // copy while still locked
			xSemaphoreGive(ouiCacheMutex);
			return found ? out : nullptr;
		}
	}
	xSemaphoreGive(ouiCacheMutex);

	// Not cached -- do the disk lookup (its own ouiMutex, unrelated to ouiCacheMutex)
	// into a local buffer, then take ouiCacheMutex again just to commit the result.
	char vendorBuf[13];
	bool found = ouiLookupOnDisk(target, vendorBuf);

	xSemaphoreTake(ouiCacheMutex, portMAX_DELAY);
	OuiCacheEntry &slot = ouiCache[ouiCachePos];
	slot.oui = target;
	slot.valid = true;
	slot.found = found;
	if (found) memcpy(slot.vendor, vendorBuf, sizeof(slot.vendor));
	ouiCachePos = (ouiCachePos + 1) % OUI_CACHE_SIZE;
	xSemaphoreGive(ouiCacheMutex);

	if (!found) return nullptr;
	memcpy(out, vendorBuf, sizeof(out));
	return out;
}

const char* formatMac(const Mac &m) {
	const char* vendor = lookupVendor(m);
	static thread_local char buf[32];
	if (vendor) snprintf(buf, sizeof(buf), "%s:%02X:%02X:%02X", vendor, m[3], m[4], m[5]);
	else snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
	return buf;
}

AP_Info* findAP(const Mac &bssid) {
	for (auto &ap : APs) if (memcmp(ap.bssid.data(), bssid.data(), 6) == 0) return &ap;
	return nullptr;
}

STA_Info* findSTA(AP_Info &ap, const Mac &mac) {
	for (auto &sta : ap.STAs) if (memcmp(sta.mac.data(), mac.data(), 6) == 0) return &sta;
	return nullptr;
}

const char* BSSID2NAME(const Mac& mac) {
	thread_local char buf[128];
	auto it = find_if(APs.begin(), APs.end(), [&](const AP_Info& ap){ return ap.bssid == mac; });
	if (it != APs.end()) {
		size_t len = strlen(it->ssid);
		if (len >= sizeof(buf)) len = sizeof(buf) - 1;
		memcpy(buf, it->ssid, len);
		buf[len] = 0;
		return buf;
	}
	return formatMac(mac);
}


typedef struct {
    char name[configMAX_TASK_NAME_LEN];
    float cpuPercentTotal;
    float cpuPercentCurrent;
    UBaseType_t stackHighWaterMark;
    UBaseType_t priority;
    BaseType_t coreId;
} task_snapshot_t;

typedef struct {
    uint32_t heap;
	uint32_t heap_size;
    uint32_t largest_free;
    uint32_t millis;
    UBaseType_t taskCount;
    task_snapshot_t tasks[20];
} crash_snapshot_t;

RTC_NOINIT_ATTR struct crash_info_t {
    uint32_t magic;
    volatile uint8_t active;
    crash_snapshot_t buffer[2];

    char reason[64];
    char assertMsg[160];
    uint32_t pc;
    uint32_t excvaddr;
} crashInfo;

typedef void (*panic_info_dump_fn_t)(const void *frame);
typedef enum {
	PANIC_EXCEPTION_DEBUG,
	PANIC_EXCEPTION_IWDT,
	PANIC_EXCEPTION_TWDT,
	PANIC_EXCEPTION_ABORT,
	PANIC_EXCEPTION_FAULT,
} panic_exception_t;
typedef struct {
	int core;
	panic_exception_t exception;
	const char *reason;
	const char *description;
	panic_info_dump_fn_t details;
	panic_info_dump_fn_t state;
	const void *addr;
	const void *frame;
	bool pseudo_excause;
} panic_info_t;

extern "C" bool g_panic_abort;

extern "C" void __real___assert_func(const char *file, int line, const char *func, const char *expr) __attribute__((noreturn));
extern "C" void __wrap___assert_func(const char *file, int line, const char *func, const char *expr) {
	snprintf(crashInfo.assertMsg, sizeof(crashInfo.assertMsg), "assert failed: %s %s:%d (%s)", func ? func : "", file, line, expr);
	__real___assert_func(file, line, func, expr);
}

extern "C" void __real_esp_panic_handler(panic_info_t *info);
extern "C" void __wrap_esp_panic_handler(panic_info_t *info) {
	ets_printf("looks like someone(me) messed up...\n");
	crashInfo.magic = 0xBADFFFF;

	if (info->reason) strlcpy(crashInfo.reason, info->reason, sizeof(crashInfo.reason));
	else crashInfo.reason[0] = 0;
	if (info->description) {
		if (crashInfo.reason[0]) strlcat(crashInfo.reason, ". ", sizeof(crashInfo.reason));
		strlcat(crashInfo.reason, info->description, sizeof(crashInfo.reason));
	}

	TaskHandle_t cur = xTaskGetCurrentTaskHandle();
	const char *taskName = cur ? pcTaskGetName(cur) : "?";
	snprintf(crashInfo.assertMsg, sizeof(crashInfo.assertMsg), "Faulting task: %s", taskName);

	crashInfo.pc = (uint32_t)info->addr;
	crashInfo.excvaddr = info->frame ? ((XtExcFrame *)info->frame)->excvaddr : 0;

	if (g_panic_abort && crashInfo.assertMsg[0] == 0) strlcpy(crashInfo.assertMsg, "abort()", sizeof(crashInfo.assertMsg));

	__real_esp_panic_handler(info);
}
