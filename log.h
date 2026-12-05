#pragma once
#include "Arduino.h"


#define LOG_RING_SIZE 30
#define LOG_BUF_BYTES 1920   // was 30*64=1920B raw message storage; this covers
                            // ~20-25 typical entries at once, worst case still
                            // holds several max-length (63-char) messages.
#define LOG_MSG_MAX 63      // same effective per-message cap as before (63+null)

struct LogSlot { uint16_t offset; uint16_t len; uint16_t color; };

struct LogRingState {
	char buf[LOG_BUF_BYTES];
	uint16_t writePos = 0;
	LogSlot slots[LOG_RING_SIZE];
	int head = 0, size = 0;
};

LogRingState logRingState;
SemaphoreHandle_t logMutex = xSemaphoreCreateMutex();

LogRingState log2RingState;
SemaphoreHandle_t log2Mutex = xSemaphoreCreateMutex();

// Caller must hold the matching mutex (logMutex/log2Mutex) around a write.
static void logRingWriteLocked(LogRingState &r, uint16_t color, const char *msg) {
	uint16_t len = (uint16_t)strlen(msg) + 1; // include null terminator
	if (len > LOG_BUF_BYTES) len = LOG_BUF_BYTES;

	// Never split a message across the buffer's physical end -- wrap to
	// start instead. Keeps reads simple (always a contiguous C string).
	if (r.writePos + len > LOG_BUF_BYTES) r.writePos = 0;

	uint16_t start = r.writePos;
	uint16_t end = start + len;

	// Evict every currently-held slot whose byte range overlaps the region we're
	// about to overwrite. Can't stop at the first non-overlapping slot: writes
	// wrap, so a slot written just before a wrap has a high byte offset but is
	// OLDER (in ring order) than a slot written just after the wrap, which has a
	// low offset -- byte-offset order doesn't always match age order across a
	// wrap boundary. Scan every held slot and evict up through the last one (in
	// ring order) that overlaps; a circular queue can only shrink from the
	// front, so that also evicts any older, non-overlapping slots ahead of it --
	// a harmless early drop, unlike leaving a slot's bytes silently corrupted by
	// the memcpy below while its LogSlot is still reported as valid.
	int evictThrough = -1;
	for (int i = 0; i < r.size; i++) {
		int idx = (r.head + i) % LOG_RING_SIZE;
		uint16_t oldStart = r.slots[idx].offset;
		uint16_t oldEnd = r.slots[idx].offset + r.slots[idx].len + 1; // +1 for null term
		bool overlap = !(oldEnd <= start || oldStart >= end);
		if (overlap) evictThrough = i;
	}
	if (evictThrough >= 0) {
		r.head = (r.head + evictThrough + 1) % LOG_RING_SIZE;
		r.size -= (evictThrough + 1);
	}

	memcpy(r.buf + start, msg, len);
	r.writePos = end;

	int slotIdx = (r.head + r.size) % LOG_RING_SIZE;
	r.slots[slotIdx].offset = start;
	r.slots[slotIdx].len = len - 1; // exclude null term from reported len
	r.slots[slotIdx].color = color;

	if (r.size < LOG_RING_SIZE) r.size++;
	else r.head = (r.head + 1) % LOG_RING_SIZE; // evict oldest for entry-count overflow
}

// Read accessors. Caller must hold the matching mutex for the duration of use.
inline int logRingSize(LogRingState &r) { return r.size; }
inline const char* logRingMessage(LogRingState &r, int i) {
	int idx = (r.head + i) % LOG_RING_SIZE;
	return r.buf + r.slots[idx].offset;
}
inline uint16_t logRingColor(LogRingState &r, int i) {
	int idx = (r.head + i) % LOG_RING_SIZE;
	return r.slots[idx].color;
}

void log1(uint16_t color, const char *fmt, ...) {
	char msg[LOG_MSG_MAX + 1];
	va_list args;
	va_start(args, fmt);
	vsnprintf(msg, sizeof(msg), fmt, args);
	va_end(args);

	int len = strlen(msg);
	if (len > 0 && msg[len - 1] == '\n') msg[len - 1] = '\0';

	xSemaphoreTake(logMutex, portMAX_DELAY);
	logRingWriteLocked(logRingState, color, msg);
	xSemaphoreGive(logMutex);
}

void log2(uint16_t color, const char *fmt, ...) {
	char msg[LOG_MSG_MAX + 1];
	va_list args;
	va_start(args, fmt);
	vsnprintf(msg, sizeof(msg), fmt, args);
	va_end(args);

	int len = strlen(msg);
	if (len > 0 && msg[len - 1] == '\n') msg[len - 1] = '\0';

	xSemaphoreTake(log2Mutex, portMAX_DELAY);
	logRingWriteLocked(log2RingState, color, msg);
	xSemaphoreGive(log2Mutex);
}

#define logBoth(color, fmt, ...) do { log1(color, fmt, ##__VA_ARGS__); log2(color, fmt, ##__VA_ARGS__); } while (0)
