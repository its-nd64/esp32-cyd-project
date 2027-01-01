#pragma once
#include "Arduino.h"
#include "esp_heap_caps.h"


#define LOG_RING_SIZE 30
#define LOG_BUF_BYTES 1920
#define LOG_MSG_MAX 63

struct LogSlot { uint16_t offset; uint16_t len; uint16_t color; };

struct LogRingState {
	char buf[LOG_BUF_BYTES];
	uint16_t writePos = 0;
	LogSlot slots[LOG_RING_SIZE];
	int head = 0, size = 0;
};

LogRingState *logRingPtr = nullptr;
LogRingState *log2RingPtr = nullptr;
SemaphoreHandle_t logMutex = xSemaphoreCreateMutex();
SemaphoreHandle_t log2Mutex = xSemaphoreCreateMutex();

static LogRingState &logRingAlloc(LogRingState *&p) {
	if (!p) {
		p = (LogRingState*)heap_caps_calloc(1, sizeof(LogRingState), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
		if (!p) p = (LogRingState*)heap_caps_calloc(1, sizeof(LogRingState), MALLOC_CAP_8BIT);
	}
	return *p;
}

inline LogRingState &logRingMain() { return logRingAlloc(logRingPtr); }
inline LogRingState &logRingSecond() { return logRingAlloc(log2RingPtr); }

static void logRingWriteLocked(LogRingState &r, uint16_t color, const char *msg) {
	uint16_t len = (uint16_t)strlen(msg) + 1;
	if (len > LOG_BUF_BYTES) len = LOG_BUF_BYTES;

	if (r.writePos + len > LOG_BUF_BYTES) r.writePos = 0;

	uint16_t start = r.writePos;
	uint16_t end = start + len;

	int evictThrough = -1;
	for (int i = 0; i < r.size; i++) {
		int idx = (r.head + i) % LOG_RING_SIZE;
		uint16_t oldStart = r.slots[idx].offset;
		uint16_t oldEnd = r.slots[idx].offset + r.slots[idx].len + 1;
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
	r.slots[slotIdx].len = len - 1;
	r.slots[slotIdx].color = color;

	if (r.size < LOG_RING_SIZE) r.size++;
	else r.head = (r.head + 1) % LOG_RING_SIZE;
}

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
	logRingWriteLocked(logRingMain(), color, msg);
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
	logRingWriteLocked(logRingSecond(), color, msg);
	xSemaphoreGive(log2Mutex);
}

#define logBoth(color, fmt, ...) do { log1(color, fmt, ##__VA_ARGS__); log2(color, fmt, ##__VA_ARGS__); } while (0)
