#pragma once
#include "packet_proc.h"

enum SyntheticPacketProfile { SYN_ACK, SYN_BA, SYN_BEACON_SMALL, SYN_BEACON_LARGE, SYN_DATA, SYN_MAX, SYN_FUZZ };

volatile bool syntheticWorkloadRunning = false;
volatile bool syntheticCaptureSuppress = false;
constexpr uint8_t SYNTHETIC_PRODUCER_COUNT = 1;
constexpr uint32_t SYNTHETIC_RATE_LIMIT = 0;
constexpr size_t SYNTHETIC_RANDOM_STRIP_SIZE = 8192;
constexpr size_t SYNTHETIC_RANDOM_VARIANTS = 4;
portMUX_TYPE syntheticRateMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t syntheticRateWindow = 0;
uint16_t syntheticRateUsed = 0;

struct SyntheticWorkloadRequest {
	SyntheticPacketProfile profile;
	uint32_t durationMs;
	volatile uint8_t producersRemaining;
	uint8_t *randomStrip;
};

const char* syntheticProfileName(SyntheticPacketProfile profile) {
	switch (profile) {
		case SYN_ACK: return "ack";
		case SYN_BA: return "ba";
		case SYN_BEACON_SMALL: return "beacon-small";
		case SYN_BEACON_LARGE: return "beacon-large";
		case SYN_DATA: return "data";
		case SYN_MAX: return "max";
		case SYN_FUZZ: return "fuzz";
	}
	return "?";
}

void fillSyntheticRandom(uint8_t *payload, size_t length, uint32_t &seed) {
	while (length >= sizeof(seed)) {
		seed ^= seed << 13;
		seed ^= seed >> 17;
		seed ^= seed << 5;
		memcpy(payload, &seed, sizeof(seed));
		payload += sizeof(seed);
		length -= sizeof(seed);
	}
	if (length) {
		seed ^= seed << 13;
		seed ^= seed >> 17;
		seed ^= seed << 5;
		memcpy(payload, &seed, length);
	}
}

size_t buildSyntheticPacket(PacketSlot *slot, SyntheticWorkloadRequest *request, uint32_t &seed) {
	SyntheticPacketProfile profile = request->profile;
	size_t sigLen = 10;
	uint8_t frameControl = 0xD4;
	if (profile == SYN_BA) { sigLen = 24; frameControl = 0x94; }
	else if (profile == SYN_BEACON_SMALL) { sigLen = 40; frameControl = 0x80; }
	else if (profile == SYN_BEACON_LARGE) { sigLen = 512; frameControl = 0x80; }
	else if (profile == SYN_DATA) { sigLen = 1536; frameControl = 0x08; }
	else if (profile == SYN_MAX) { sigLen = 4000; frameControl = 0x08; }
	else if (profile == SYN_FUZZ) {
		sigLen = 4 + (seed % 4092);
		seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5;
		uint8_t subtype = (uint8_t)(seed & 0xF0);
		seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5;
		switch (seed % 3) {
			case 0: frameControl = subtype; break;
			case 1: frameControl = 0x04 | subtype; break;
			default: frameControl = 0x08 | subtype; break;
		}
	}

	wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t*)slot->bytes;
	pkt->rx_ctrl.sig_len = sigLen;
	pkt->rx_ctrl.rssi = -40;
	if (profile == SYN_FUZZ) {
		// Reuse a random strip: vary source position and XOR mask per frame
		// instead of regenerating the whole body with the PRNG every time.
		uint32_t randomValue = seed;
		randomValue ^= randomValue << 13; randomValue ^= randomValue >> 17; randomValue ^= randomValue << 5;
		size_t sourceIndex = randomValue % (SYNTHETIC_RANDOM_STRIP_SIZE - sigLen + 1);
		randomValue ^= randomValue << 13; randomValue ^= randomValue >> 17; randomValue ^= randomValue << 5;
		size_t variant = randomValue % SYNTHETIC_RANDOM_VARIANTS;
		memcpy(pkt->payload,
			request->randomStrip + variant * SYNTHETIC_RANDOM_STRIP_SIZE + sourceIndex,
			sigLen);
		for (int i = 0; i < 8; i++) {
			randomValue ^= randomValue << 13; randomValue ^= randomValue >> 17; randomValue ^= randomValue << 5;
			size_t mutateIndex = randomValue % sigLen;
			randomValue ^= randomValue << 13; randomValue ^= randomValue >> 17; randomValue ^= randomValue << 5;
			pkt->payload[mutateIndex] ^= (uint8_t)randomValue;
		}
		seed = randomValue;
	}
	pkt->payload[0] = frameControl;
	if (sigLen >= 10) {
		for (int j = 0; j < 6; j++) {
			pkt->payload[4 + j] = (uint8_t)(0x10 + j);
			pkt->payload[10 + j] = (uint8_t)(0x20 + j);
		}
	}
	if (sigLen >= 22) {
		for (int j = 0; j < 6; j++) pkt->payload[16 + j] = (uint8_t)(0x20 + j);
	}
	return sigLen;
}

bool claimSyntheticRateToken() {
	bool granted = false;
	uint32_t now = millis();
	portENTER_CRITICAL(&syntheticRateMux);
	if ((uint32_t)(now - syntheticRateWindow) >= 10) {
		syntheticRateWindow = now;
		syntheticRateUsed = 0;
	}
	if (syntheticRateUsed < SYNTHETIC_RATE_LIMIT / 100) {
		syntheticRateUsed++;
		granted = true;
	}
	portEXIT_CRITICAL(&syntheticRateMux);
	return granted;
}

void runSyntheticPacketWorkload(SyntheticWorkloadRequest *request) {
	unsigned long endAt = millis() + request->durationMs;
	uint32_t seed = 0x9E3779B9u;
	while ((long)(millis() - endAt) < 0) {
		packetCounts::offeredPacketCount++;
		PacketSlot *slot;
		bool fromFast = xQueueReceive(pktFreeQueueFast, &slot, 0) == pdTRUE;
		if (!fromFast && xQueueReceive(pktFreeQueueSlow, &slot, 0) != pdTRUE) {
			packetCounts::droppedPackets++;
			continue;
		}
		slot->fromFastPool = fromFast;
		buildSyntheticPacket(slot, request, seed);
		if (xQueueSend(pktQueue, &slot, 0) != pdTRUE) {
			xQueueSend(fromFast ? pktFreeQueueFast : pktFreeQueueSlow, &slot, 0);
			packetCounts::droppedPackets++;
		}
	}
}

bool startSyntheticPacketWorkload(SyntheticPacketProfile profile, uint32_t durationMs) {
	if (syntheticWorkloadRunning) return false;
	SyntheticWorkloadRequest *request = new(std::nothrow) SyntheticWorkloadRequest{profile, durationMs, SYNTHETIC_PRODUCER_COUNT, nullptr};
	if (!request) return false;
	request->randomStrip = (uint8_t*)heap_caps_malloc(SYNTHETIC_RANDOM_VARIANTS * SYNTHETIC_RANDOM_STRIP_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	if (!request->randomStrip) { delete request; return false; }
	uint32_t stripSeed = 0x9E3779B9u;
	for (size_t variant = 0; variant < SYNTHETIC_RANDOM_VARIANTS; variant++) {
		uint8_t *strip = request->randomStrip + variant * SYNTHETIC_RANDOM_STRIP_SIZE;
		fillSyntheticRandom(strip, SYNTHETIC_RANDOM_STRIP_SIZE, stripSeed);
		uint8_t mask = (uint8_t)(0x31u + variant * 0x47u);
		for (size_t i = 0; i < SYNTHETIC_RANDOM_STRIP_SIZE; i++) strip[i] ^= mask;
	}
	syntheticWorkloadRunning = true;
	syntheticCaptureSuppress = true;
	uint8_t created = 0;
	for (uint8_t i = 0; i < SYNTHETIC_PRODUCER_COUNT; i++) {
		BaseType_t result = xTaskCreatePinnedToCore([](void *arg) {
			SyntheticWorkloadRequest *request = (SyntheticWorkloadRequest*)arg;
			runSyntheticPacketWorkload(request);
			portENTER_CRITICAL(&syntheticRateMux);
			request->producersRemaining--;
			bool last = request->producersRemaining == 0;
			portEXIT_CRITICAL(&syntheticRateMux);
			if (last) {
				printf("synthetic %s complete\n", syntheticProfileName(request->profile));
				free(request->randomStrip);
				delete request;
				syntheticWorkloadRunning = false;
				syntheticCaptureSuppress = false;
			}
			vTaskDelete(NULL);
		}, "pkt inject", 2048, request, 2, NULL, 1);
		if (result != pdPASS) {
			portENTER_CRITICAL(&syntheticRateMux);
			request->producersRemaining--;
			portEXIT_CRITICAL(&syntheticRateMux);
		} else created++;
	}
	if (created == 0) {
		syntheticWorkloadRunning = false;
		syntheticCaptureSuppress = false;
		free(request->randomStrip);
		delete request;
		return false;
	}
	return true;
}

void runSyntheticAllWorkloads(uint32_t durationMs) {
	const SyntheticPacketProfile profiles[] = {
		SYN_ACK, SYN_BA, SYN_BEACON_SMALL, SYN_BEACON_LARGE, SYN_DATA, SYN_MAX, SYN_FUZZ
	};
	struct Summary { const char *name; uint32_t offeredRate; uint32_t processedRate; uint32_t drops; uint16_t peakQueue; };
	Summary summaries[sizeof(profiles) / sizeof(profiles[0])] = {};

	for (size_t i = 0; i < sizeof(profiles) / sizeof(profiles[0]); i++) {
		uint32_t offeredBefore = packetCounts::offeredPacketCount;
		uint32_t processedBefore = packetCounts::processedPacketCount;
		uint32_t dropsBefore = packetCounts::droppedPackets;
		uint16_t peakQueue = 0;
		if (!startSyntheticPacketWorkload(profiles[i], durationMs)) {
			printf("synthetic %s failed to start\n", syntheticProfileName(profiles[i]));
			continue;
		}
		while (syntheticWorkloadRunning) {
			uint16_t depth = uxQueueMessagesWaiting(pktQueue);
			if (depth > peakQueue) peakQueue = depth;
			delay(10);
		}
		uint32_t drainStart = millis();
		while (uxQueueMessagesWaiting(pktQueue) != 0 && millis() - drainStart < 10000) {
			uint16_t depth = uxQueueMessagesWaiting(pktQueue);
			if (depth > peakQueue) peakQueue = depth;
			delay(10);
		}
		summaries[i] = {
			syntheticProfileName(profiles[i]),
			(uint32_t)(((uint64_t)(packetCounts::offeredPacketCount - offeredBefore) * 1000) / durationMs),
			(uint32_t)(((uint64_t)(packetCounts::processedPacketCount - processedBefore) * 1000) / durationMs),
			packetCounts::droppedPackets - dropsBefore,
			peakQueue
		};
		printf("load %-12s offered=%lu processed=%lu drops=%lu peakQ=%u\n",
			summaries[i].name, (unsigned long)summaries[i].offeredRate,
			(unsigned long)summaries[i].processedRate,
			(unsigned long)summaries[i].drops, (unsigned)summaries[i].peakQueue);
	}

	printf("--- synthetic summary ---\n");
	for (const Summary &summary : summaries) {
		if (!summary.name) continue;
		printf("%-12s %lu pkt/s offered, %lu processed, %lu drops, peakQ=%u\n",
			summary.name, (unsigned long)summary.offeredRate,
			(unsigned long)summary.processedRate, (unsigned long)summary.drops,
			(unsigned)summary.peakQueue);
	}
}
