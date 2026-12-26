#pragma once
#include "Arduino.h"
#include "vector"
#include "unordered_map"
#include "memory"
#include "new"
#include "utility"
#include "LittleFS.h"
#include "TFT_eSPI.h"
#include "log.h"

using namespace std;
using Mac = array<uint8_t, 6>;

// Custom colors with no standard TFT_eSPI equivalent (previously in palette.h,
// alongside the removed PAL_* aliases for TFT_eSPI's own named colors).
constexpr uint16_t COLOR_OLIVE     = 0x87E0;
constexpr uint16_t COLOR_BLUEGREY  = 0xCF7B;
constexpr uint16_t COLOR_LABEL_BE  = 0xA7FF;
constexpr uint16_t COLOR_LABEL_BA  = 0xF410;

bool debugMode = true;
bool debugToLog2 = false;


// Timestamp of last user input (GPIO0 button), used to drive the light-sleep
// / deep-sleep escalation cycle in main.cpp.
unsigned long lastActivityTime = 0;

// Session-only opt-out for the sleep cycle (settings menu button). Not
// persisted -- intentionally resets to false on every boot so a forgotten
// "don't sleep" session doesn't silently disable the safety net forever.
bool sleepDisabledThisSession = false;
#define DBG(fmt, ...) do { if (debugMode) { printf(fmt, ##__VA_ARGS__); if (debugToLog2) log2(TFT_DARKGREY, fmt, ##__VA_ARGS__); } } while (0)

struct extras;

template <typename T>
struct PsramAllocator {
	using value_type = T;
	PsramAllocator() noexcept = default;
	template <typename U> PsramAllocator(const PsramAllocator<U>&) noexcept {}
	T* allocate(size_t n) {
		T* p = (T*)heap_caps_malloc(n * sizeof(T), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
		if (!p) throw std::bad_alloc();
		return p;
	}
	void deallocate(T* p, size_t) noexcept { free(p); }
};
template <typename T, typename U>
bool operator==(const PsramAllocator<T>&, const PsramAllocator<U>&) noexcept { return true; }
template <typename T, typename U>
bool operator!=(const PsramAllocator<T>&, const PsramAllocator<U>&) noexcept { return false; }

using PsramBytes = vector<uint8_t, PsramAllocator<uint8_t>>;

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
	PsramBytes authReq, authResp, assocReq, assocResp;
	PsramBytes A1, A2, A3, A4;
	PsramBytes M1, M2, M3;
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
	PsramBytes beacon, authReq, authResp, assocReq, assocResp, a1, a2, a3, a4, m1, m2, m3;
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
	PsramBytes beacon;
	uint8_t pmkid[16];
};
QueueHandle_t sdPmkidQueue;

void queuePmkidForSave(const char *apName, const Mac &apMac, const Mac &staMac, const PsramBytes &beacon, const uint8_t pmkid[16]) {
	PmkidDump *dump = new(std::nothrow) PmkidDump();
	if (!dump) { DBG("PmkidDump alloc failed, pmkid dropped for %s\n", apName); return; }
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

void queueSessionForSave(const char *apName, const Mac &apMac, const Mac &staMac, const PsramBytes &beacon, uint64_t beacon_ts_us, HandshakeSession &session) {
	if (!sessionSaveable(session)) { DBG("session dropped, not saveable: %s\n", apName); return; }
	HandshakeDump *dump = new(std::nothrow) HandshakeDump();
	if (!dump) { DBG("HandshakeDump alloc failed, session dropped: %s\n", apName); return; }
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
	PsramBytes beaconRaw; // raw beacon/probe-resp frame kept in RAM for pcap/hc22000
	                      // dumps; flash-backed beacon store removed (cost 35-42% CPU)
	uint64_t beacon_ts_us = 0;
	vector<STA_Info> STAs;
	// was: extras* extrasPtr = nullptr;
	// Raw pointer here was never deleted anywhere -- leaked on every AP
	// eviction in updateScores()'s APs.erase(remove_if(...)). unique_ptr
	// frees it automatically and moves correctly when the APs vector
	// reallocates (see tech.h's extras destructor + allocation site for
	// the matching half of this fix).
	unique_ptr<extras> extrasPtr;
};

vector<uint8_t> channels = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13};
size_t channelIndex = 0;
vector<float> channelGrades(channels.size(), 0.0f);
vector<int> channelBoredom(channels.size(), 0);
unsigned long channelLastSeen[13] = {0};

namespace packetCounts {
	unsigned long packetCount, beaconCount, deauthCount, probeCount, dataCount, eapolCount, baCount;
	volatile unsigned long offeredPacketCount, processedPacketCount;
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

inline bool heapHasMargin(size_t bytes) {
	return heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) >= bytes;
}

#pragma pack(push, 1)
struct OuiRecord {
	uint32_t oui;
	char vendor[13];
};
#pragma pack(pop)

size_t ouiRecordCount = 0;
bool ouiReady = false;

OuiRecord *ouiTable = nullptr;

void init_oui() {
	if (!LittleFS.begin(false)) {
		printf("init_oui: LittleFS mount failed, vendor lookup disabled\n");
		return;
	}
	File f = LittleFS.open("/oui.bin", "r");
	if (!f) {
		printf("init_oui: oui.bin not found, vendor lookup disabled\n");
		return;
	}
	size_t size = f.size();
	if (size == 0 || size % sizeof(OuiRecord) != 0) {
		printf("init_oui: oui.bin malformed, vendor lookup disabled\n");
		f.close();
		return;
	}
	printf("init_oui: free psram before alloc: %u bytes\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
	ouiTable = (OuiRecord*)heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!ouiTable) {
		printf("init_oui: heap_caps_malloc(%u, SPIRAM) failed, vendor lookup disabled\n", (unsigned)size);
		f.close();
		return;
	}
	size_t bytesRead = f.read((uint8_t*)ouiTable, size);
	f.close();
	if (bytesRead != size) {
		// Previously unchecked: a short read left the unread tail of ouiTable as
		// uninitialized heap_caps_malloc() garbage (never zeroed), but ouiReady
		// still got set true -- ouiLookupInRam()'s binary search would then run
		// over partly-garbage records and could silently report a wrong vendor
		// name (not a crash, just wrong data presented as real). Treat a short
		// read the same as a failed one.
		printf("init_oui: short read (%u/%u bytes), vendor lookup disabled\n", (unsigned)bytesRead, (unsigned)size);
		free(ouiTable);
		ouiTable = nullptr;
		return;
	}
	ouiRecordCount = size / sizeof(OuiRecord);
	ouiReady = true;
	printf("init_oui: %u entries loaded to RAM (%u bytes)\n", (unsigned)ouiRecordCount, (unsigned)size);
}

void runLittleFsBenchmark() {
	bool previousSpecPause = specPauseTasks;
	bool previousHopPause = hopPaused;
	specPauseTasks = true;
	hopPaused = true;
	delay(100);

	if (!ouiReady && !LittleFS.begin(false)) {
		printf("littlefs bench: mount failed\n");
		specPauseTasks = previousSpecPause;
		hopPaused = previousHopPause;
		return;
	}

	size_t totalBytes = LittleFS.totalBytes();
	size_t usedBytes = LittleFS.usedBytes();
	size_t freeBytes = totalBytes > usedBytes ? totalBytes - usedBytes : 0;
	const size_t margin = 16 * 1024;
	size_t totalSize = 256 * 1024;
	if (freeBytes < margin) {
		printf("littlefs bench: only %u bytes free of %u, skipping\n", (unsigned)freeBytes, (unsigned)totalBytes);
		specPauseTasks = previousSpecPause;
		hopPaused = previousHopPause;
		return;
	}
	if (totalSize > freeBytes - margin) totalSize = freeBytes - margin;

	const size_t chunkSize = 4096;
	uint8_t *chunk = (uint8_t*)heap_caps_malloc(chunkSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!chunk) {
		printf("littlefs bench: chunk alloc failed\n");
		specPauseTasks = previousSpecPause;
		hopPaused = previousHopPause;
		return;
	}
	memset(chunk, 0x5A, chunkSize);

	File f = LittleFS.open("/bench.tmp", "w");
	if (!f) {
		printf("littlefs bench: open failed, %u/%u bytes free\n", (unsigned)freeBytes, (unsigned)totalBytes);
		free(chunk);
		specPauseTasks = previousSpecPause;
		hopPaused = previousHopPause;
		return;
	}
	uint32_t start = millis();
	size_t written = 0;
	while (written < totalSize) {
		size_t n = f.write(chunk, chunkSize);
		if (n != chunkSize) {
			printf("littlefs bench: short write %u/%u\n", (unsigned)n, (unsigned)chunkSize);
			break;
		}
		written += n;
	}
	f.close();
	uint32_t writeElapsed = millis() - start;

	File rf = LittleFS.open("/bench.tmp", "r");
	size_t bytesRead = 0;
	start = millis();
	if (rf) {
		while (bytesRead < written) {
			int n = rf.read(chunk, chunkSize);
			if (n <= 0) break;
			bytesRead += n;
		}
		rf.close();
	}
	uint32_t readElapsed = millis() - start;

	LittleFS.remove("/bench.tmp");
	free(chunk);
	specPauseTasks = previousSpecPause;
	hopPaused = previousHopPause;

	float writeMbps = writeElapsed ? ((float)written / 1048576.0f) / ((float)writeElapsed / 1000.0f) : 0;
	float readMbps = readElapsed ? ((float)bytesRead / 1048576.0f) / ((float)readElapsed / 1000.0f) : 0;
	printf("littlefs bench: write %u bytes in %ums (%.2f MB/s), read %u bytes in %ums (%.2f MB/s)\n",
		(unsigned)written, writeElapsed, writeMbps, (unsigned)bytesRead, readElapsed, readMbps);
}

bool ouiLookupInRam(uint32_t target, char *outVendor) {
	size_t lo = 0, hi = ouiRecordCount;
	while (lo < hi) {
		size_t mid = lo + (hi - lo) / 2;
		const OuiRecord &rec = ouiTable[mid];
		if (rec.oui < target) lo = mid + 1;
		else if (rec.oui > target) hi = mid;
		else { memcpy(outVendor, rec.vendor, sizeof(rec.vendor)); return true; }
	}
	return false;
}

const char* lookupVendor(const Mac &mac) {
	if (!ouiReady) return nullptr;
	if (mac[0] & 0x02) return nullptr;

	uint32_t target = ((uint32_t)mac[0] << 16) | ((uint32_t)mac[1] << 8) | mac[2];
	// +1 over OuiRecord::vendor's 13 bytes: ouiLookupInRam() memcpy's all 13
	// vendor bytes verbatim, and oui.bin is not guaranteed to reserve a null
	// terminator in a full-length (13-char) vendor name. Without this extra
	// byte, formatMac()'s "%s" on a non-terminated vendor would read past
	// the end of this thread_local buffer until it happened to hit a zero
	// byte elsewhere in thread-local storage.
	static thread_local char out[14];

	if (!ouiLookupInRam(target, out)) return nullptr;
	out[13] = 0; // force-terminate regardless of what oui.bin actually contains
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
    uint32_t psram_free;
    uint32_t psram_size;
    uint32_t psram_largest_free;
    uint32_t millis;
    UBaseType_t taskCount;
    task_snapshot_t tasks[20];
} crash_snapshot_t;

#define CRASH_MAGIC 0xBADF0003

RTC_NOINIT_ATTR struct crash_info_t {
    uint32_t magic;
    volatile uint8_t active;
    crash_snapshot_t buffer[2];

    char reason[128];
    char assertMsg[256];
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

bool assertMsgFromAssert = false;

extern "C" void __real___assert_func(const char *file, int line, const char *func, const char *expr) __attribute__((noreturn));
extern "C" void __wrap___assert_func(const char *file, int line, const char *func, const char *expr) {
	snprintf(crashInfo.assertMsg, sizeof(crashInfo.assertMsg), "assert failed: %s %s:%d (%s)", func ? func : "", file, line, expr);
	assertMsgFromAssert = true;
	__real___assert_func(file, line, func, expr);
}

extern "C" void __real_esp_panic_handler(panic_info_t *info);
extern "C" void __wrap_esp_panic_handler(panic_info_t *info) {
	ets_printf("looks like someone(me) messed up...\n");
	crashInfo.magic = CRASH_MAGIC;

	if (info->reason) strlcpy(crashInfo.reason, info->reason, sizeof(crashInfo.reason));
	else crashInfo.reason[0] = 0;
	if (info->description) {
		if (crashInfo.reason[0]) strlcat(crashInfo.reason, ". ", sizeof(crashInfo.reason));
		strlcat(crashInfo.reason, info->description, sizeof(crashInfo.reason));
	}

	if (!assertMsgFromAssert) crashInfo.assertMsg[0] = 0;
	assertMsgFromAssert = false;

	if (g_panic_abort && crashInfo.assertMsg[0] == 0) strlcpy(crashInfo.assertMsg, "abort()", sizeof(crashInfo.assertMsg));

	TaskHandle_t cur = xTaskGetCurrentTaskHandle();
	const char *taskName = cur ? pcTaskGetName(cur) : "?";
	if (crashInfo.assertMsg[0]) strlcat(crashInfo.assertMsg, " | ", sizeof(crashInfo.assertMsg));
	char taskMsg[48];
	snprintf(taskMsg, sizeof(taskMsg), "Faulting task: %s", taskName);
	strlcat(crashInfo.assertMsg, taskMsg, sizeof(crashInfo.assertMsg));

	crashInfo.pc = (uint32_t)info->addr;
	crashInfo.excvaddr = info->frame ? ((XtExcFrame *)info->frame)->excvaddr : 0;

	__real_esp_panic_handler(info);
}