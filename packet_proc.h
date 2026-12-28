#pragma once
#include "Arduino.h"
#include "esp_wifi.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "types.h"
#include "log.h"
#include "tech.h"
#include "hccapx.h"
#include "whitelist.h"

QueueHandle_t pktQueue;
QueueHandle_t pktFreeQueueFast;
QueueHandle_t pktFreeQueueSlow;
void queueRawCapture(const uint8_t *payload, uint32_t len, uint64_t ts_us);

// Fixed two-tier pool: small internal-DRAM tier for the ISR, PSRAM overflow.
// A full pool drops packets. The fast tier stays small: 8-bit internal RAM is scarce.
constexpr size_t PACKET_SLOT_FAST_COUNT = 2; // internal DRAM, ~8.2KB
constexpr size_t PACKET_SLOT_COUNT = 256; // PSRAM overflow, 1MiB btw
constexpr size_t PACKET_SLOT_SIZE = sizeof(wifi_pkt_rx_ctrl_t) + 4096;
struct alignas(4) PacketSlot { uint8_t bytes[PACKET_SLOT_SIZE]; bool fromFastPool; };

// PS-Poll also reveals a client. Disable with -DSTA_DETECT_EXTENDED=0.
#ifndef STA_DETECT_EXTENDED
#define STA_DETECT_EXTENDED 1
#endif

// 24 is safe: findEapolOffset() checks len, and Null/QoS-Null frames still count for presence.
#if STA_DETECT_EXTENDED
#define DATA_FRAME_MIN_LEN 24
#else
#define DATA_FRAME_MIN_LEN 28
#endif

#include "packet_parse.h"
#include "packet_sessions.h"

void handlePacket(wifi_promiscuous_pkt_t *pkt) {
	uint8_t *buf = pkt->payload;
	// Check before reading buf[0]: payload is exactly sig_len bytes and len would underflow.
	if (pkt->rx_ctrl.sig_len < 4) return;
	int len = pkt->rx_ctrl.sig_len - 4;
	uint8_t type = buf[0] & 0x0C, pktSubtype = buf[0] & 0xF0;

	int rssi = pkt->rx_ctrl.rssi;
	// Spinlock: updateScores() resets these counters concurrently.
	portENTER_CRITICAL(&packetCountsMux);
	packetCounts::packetCount++;
	packetCounts::processedPacketCount++;
	packetCounts::rssiTmp += rssi;
	portEXIT_CRITICAL(&packetCountsMux);
	if (len > 0) queueRawCapture(buf, len, micros());

	if (type == 0x04) {
		if (pktSubtype == 0x90 && len >= 20) {
			Mac ra, ta;
			memcpy(ra.data(), buf + 4, 6);
			memcpy(ta.data(), buf + 10, 6);

			xSemaphoreTake(apsMutex, portMAX_DELAY);
			packetCounts::baCount++;
			AP_Info *ap = findAP(ra);
#if STA_DETECT_EXTENDED
			Mac staMac = ta;
			if (!ap) { ap = findAP(ta); staMac = ra; }
#else
			if (!ap) ap = findAP(ta);
#endif
			if (ap) {
				ap->dataCount++;
#if STA_DETECT_EXTENDED
				if (!macInvalid(staMac)) findOrCreateSTA(*ap, staMac, " (ba)");
#endif
			}
			xSemaphoreGive(apsMutex);
		}
#if STA_DETECT_EXTENDED
		else if (pktSubtype == 0xA0 && len >= 16) {
			Mac apBssid, staMac;
			memcpy(apBssid.data(), buf + 4, 6);
			memcpy(staMac.data(), buf + 10, 6);

			xSemaphoreTake(apsMutex, portMAX_DELAY);
			AP_Info *ap = findAP(apBssid);
			if (ap && !macInvalid(staMac)) findOrCreateSTA(*ap, staMac, " (ps-poll)");
			xSemaphoreGive(apsMutex);
		}
#endif
		return;
	}

	if (len < 24) return;

	Mac macTo, macFrom;
	memcpy(macTo.data(), buf + 4, 6);
	memcpy(macFrom.data(), buf + 10, 6);

	xSemaphoreTake(apsMutex, portMAX_DELAY);

	if (type == 0x00) {
		if (pktSubtype == 0xC0) {
			packetCounts::deauthCount++;
			if (isBroadcast(macTo)) {
				char fromBuf[40];
				snprintf(fromBuf, sizeof(fromBuf), "%s", BSSID2NAME(macFrom));
				log1(TFT_RED, "Deauth Broadcast: %s", fromBuf);
			} else {
				MacNamePair names = resolveMacNames(macFrom, macTo);
				log1(TFT_RED, "Deauth: %s -> %s", names.from, names.to);
			}

			uint16_t reason = (len >= 26) ? (buf[24] | (buf[25] << 8)) : 0;
			if (reason == 15 || reason == 2) {
				AP_Info *apFrom = findAP(macFrom);
				bool fromAP = apFrom != nullptr;
				Mac staMac = fromAP ? macTo : macFrom;
				AP_Info *ap = fromAP ? apFrom : findAP(macTo);
				STA_Info *sta = (ap && !macInvalid(staMac)) ? findSTA(*ap, staMac) : nullptr;
				if (ap && sta) {
					bool waitingOnM3 = false;
					for (auto &kv : sta->sessions) {
						if (kv.second.state == ST_M2) { waitingOnM3 = true; break; }
					}
					if (waitingOnM3) {
						logBoth(TFT_RED, "Wrong password (deauth reason %d): %s", reason, ap->ssid[0] ? ap->ssid : formatMac(ap->bssid));
					}
				}
			}
		}
		else if (pktSubtype == 0x80) {
			if (len < 36) {
				xSemaphoreGive(apsMutex);
				return;
			}
			AP_Info *ap = findAP(macFrom);
			if (!ap) {
				if (APs.size() >= 40) { xSemaphoreGive(apsMutex); return; }
				if (!heapHasMargin(sizeof(AP_Info) * 4)) {
					DBG("APs.push_back skipped, heap too low, largest:%u\n", (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
					xSemaphoreGive(apsMutex);
					return;
				}
				try {
					APs.push_back(AP_Info());
				} catch (...) {
					DBG("APs.push_back failed, heap:%u largest:%u\n", (unsigned)ESP.getFreeHeap(), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
					xSemaphoreGive(apsMutex);
					return;
				}
				ap = &APs.back();
				ap->bssid = macFrom;
				ap->channel = parseChannel(buf, len, channels[channelIndex]);
				parseSSID(buf, len, 36, ap->ssid);
				ap->enc = parseBeaconEnc(buf, len);
				ap->ht40Direction = decideHt40Direction(ap->channel);
				ap->lastScoreUpdate = millis();
				channelBoredom[channelIndex] = 0;
				log1(TFT_GREENYELLOW, "+ %s Ch:%d", ap->ssid[0] ? ap->ssid : formatMac(ap->bssid), ap->channel);
				if (isWhitelisted(ap->bssid)) ap->ignore = true;
			}
			if (ap->beaconRaw.empty()) { ap->beaconRaw.assign(buf, buf + len); ap->beacon_ts_us = micros(); }
			procBeacon(*ap, pkt, len);
			ap->packetCount++;
			ap->beaconCount++;
			ap->rssiTmp += rssi; ap->rssiSamples++;
			packetCounts::beaconCount++;
		}
		if (pktSubtype == 0x40) {
			packetCounts::probeCount++;
			if (isBroadcast(macTo)) log1(TFT_CYAN, "Probe  Broadcast: %s", formatMac(macFrom));
			else {
				MacNamePair names = resolveMacNames(macFrom, macTo);
				log1(TFT_CYAN, "Probe: %s -> %s", names.from, names.to);
			}
		}
		else if (pktSubtype == 0x50) {
			packetCounts::probeCount++;
			{
				MacNamePair names = resolveMacNames(macFrom, macTo);
				log1(TFT_SKYBLUE, "Probe: %s -> %s", names.from, names.to);
			}

			AP_Info *ap = findAP(macFrom);
			if (!ap) {
				if (APs.size() < 40 && heapHasMargin(sizeof(AP_Info) * 4)) {
					bool pushed = true;
					try {
						APs.push_back(AP_Info());
					} catch (...) {
						DBG("APs.push_back failed, heap:%u largest:%u\n", (unsigned)ESP.getFreeHeap(), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
						pushed = false;
					}
					if (pushed) {
						ap = &APs.back();
						ap->bssid = macFrom;
						ap->channel = parseChannel(buf, len, channels[channelIndex]);
						parseSSID(buf, len, 36, ap->ssid);
						ap->enc = parseBeaconEnc(buf, len);
						ap->ht40Direction = decideHt40Direction(ap->channel);
						ap->lastScoreUpdate = millis();
						channelBoredom[channelIndex] = 0;
						log1(TFT_GREENYELLOW, "+ %s Ch:%d (probe resp)", ap->ssid[0] ? ap->ssid : formatMac(ap->bssid), ap->channel);
						if (isWhitelisted(ap->bssid)) ap->ignore = true;
					}
				}
			} else if (!ap->ssid[0]) {
				char revealed[33];
				parseSSID(buf, len, 36, revealed);
				if (revealed[0]) {
					snprintf(ap->ssid, sizeof(ap->ssid), "%s", revealed);
					log1(TFT_GREENYELLOW, "SSID revealed: %s", ap->ssid);
				}
			}
			if (ap) {
				if (ap->beaconRaw.empty()) { ap->beaconRaw.assign(buf, buf + len); ap->beacon_ts_us = micros(); }
				ap->packetCount++;
				ap->rssiTmp += rssi; ap->rssiSamples++;
			}
		}
		else if (pktSubtype == 0xB0) {
			bool isSae = len >= 26 && buf[24] == 0x03 && buf[25] == 0x00;
			uint16_t authSeq = len >= 28 ? (buf[26] | (buf[27] << 8)) : 0xFFFF;
			{
				MacNamePair names = resolveMacNames(macFrom, macTo);
				log1(TFT_ORANGE, "%s Auth: %s -> %s", isSae ? "S" : "O", names.from, names.to);
			}
			AP_Info *apFrom = findAP(macFrom);
			bool fromAP = apFrom != nullptr;
			Mac staMac = fromAP ? macTo : macFrom;
			AP_Info *ap = fromAP ? apFrom : findAP(macTo);
			if (ap && !macInvalid(staMac)) {
				STA_Info *sta = findOrCreateSTA(*ap, staMac);
				if (sta) {
					if (!fromAP && authSeq == 1) {
						startAuthSession(*ap, *sta, buf, len, isSae);
						if (isSae) trackSaeMessage(*ap, *sta, buf, len, fromAP);
					}
					else if (fromAP && !isSae && authSeq == 2) trackPendingEvent(*sta, EV_AUTH_RESPONSE, buf, len);
					else if (isSae) trackSaeMessage(*ap, *sta, buf, len, fromAP);
				}
			}
		}
		else if (pktSubtype == 0x00 || pktSubtype == 0x20) {
			{
				MacNamePair names = resolveMacNames(macFrom, macTo);
				log1(TFT_ORANGE, "Assoc: %s -> %s", names.from, names.to);
			}
			AP_Info *ap = findAP(macTo);
			if (ap && !macInvalid(macFrom)) {
#if STA_DETECT_EXTENDED
				STA_Info *sta = findOrCreateSTA(*ap, macFrom, " (assoc)");
#else
				STA_Info *sta = findSTA(*ap, macFrom);
#endif
				if (sta) {
					if (!trackPendingEvent(*sta, EV_ASSOC_REQUEST, buf, len)) {
						auto it = sta->sessions.find(SAE_SESSION_KEY);
						if (it != sta->sessions.end() && it->second.assocReq.empty()) { it->second.assocReq.assign(buf, buf + len); it->second.t_assocReq = micros(); }
					}
				}
			}
		}
		else if (pktSubtype == 0x10 || pktSubtype == 0x30) {
			{
				MacNamePair names = resolveMacNames(macFrom, macTo);
				log1(TFT_ORANGE, "Assoc: %s -> %s", names.from, names.to);
			}
			AP_Info *ap = findAP(macFrom);
			if (ap && !macInvalid(macTo)) {
#if STA_DETECT_EXTENDED
				STA_Info *sta = findOrCreateSTA(*ap, macTo, " (assoc)");
#else
				STA_Info *sta = findSTA(*ap, macTo);
#endif
				if (sta) {
					if (!trackPendingEvent(*sta, EV_ASSOC_RESPONSE, buf, len)) {
						auto it = sta->sessions.find(SAE_SESSION_KEY);
						if (it != sta->sessions.end() && it->second.assocResp.empty()) { it->second.assocResp.assign(buf, buf + len); it->second.t_assocResp = micros(); }
					}
				}
			}
		}
	}
	else if (type == 0x08 && len >= DATA_FRAME_MIN_LEN) {
		uint8_t pktSubtypeData = buf[0] & 0xF0;
		int eapolOffset = findEapolOffset(buf, len, pktSubtypeData);
		if (eapolOffset != -1) {
			packetCounts::eapolCount++;

			bool fromDS = buf[1] & 0x02;
			Mac apBssid = fromDS ? macFrom : macTo;
			Mac staMac  = fromDS ? macTo   : macFrom;
			AP_Info *ap = findAP(apBssid);
			if (ap && !macInvalid(staMac)) {
				STA_Info *sta = findOrCreateSTA(*ap, staMac);
				if (sta) {
					EapolKeyInfo info = parseEapolKeyInfo(buf + eapolOffset, len - eapolOffset);
					if (info.valid) {
						MacNamePair names = resolveMacNames(macFrom, macTo);
						logBoth(TFT_GOLD, "%s: %s -> %s", eapolMsgName(info), names.to, names.from);
					}
					trackEapolMessage(*ap, *sta, buf, len, buf + eapolOffset, len - eapolOffset);
				}
			}
			xSemaphoreGive(apsMutex);
			return;
		}

		bool toDS = buf[1] & 0x01, fromDS = buf[1] & 0x02;
		Mac apBssid, staMac;
		if (toDS && !fromDS) { apBssid = macTo; staMac = macFrom; }
		else if (!toDS && fromDS) { apBssid = macFrom; staMac = macTo; }
		else {
			xSemaphoreGive(apsMutex);
			return;
		}

		AP_Info *ap = findAP(apBssid);
		if (ap && !macInvalid(staMac)) {
			ap->packetCount++;
			// Null frames carry no payload, so they do not count toward dataCount.
			if (!(pktSubtypeData & 0x40)) {
				ap->dataCount++;
				packetCounts::dataCount++;
			}

			STA_Info *sta = findOrCreateSTA(*ap, staMac);
			if (sta) {
				sta->packetCount++;
				sta->rssiTmp += rssi; sta->rssiSamples++;
			}
		}
	}
	xSemaphoreGive(apsMutex);
}

void IRAM_ATTR onPacket(void *buf, wifi_promiscuous_pkt_type_t type) {
	wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t*)buf;
	if (pkt->rx_ctrl.rx_state != 0) return;
	// A corrupt sig_len would overrun the heap.
	if (pkt->rx_ctrl.sig_len < 4 || pkt->rx_ctrl.sig_len > 4096) return;
	quickPeekCounter++;
	packetCounts::offeredPacketCount++;
	PacketSlot *slot;
	bool fromFast = xQueueReceiveFromISR(pktFreeQueueFast, &slot, NULL) == pdTRUE;
	if (!fromFast && xQueueReceiveFromISR(pktFreeQueueSlow, &slot, NULL) != pdTRUE) {
		packetCounts::droppedPackets++;
		return;
	}
	slot->fromFastPool = fromFast;
	int size = sizeof(wifi_pkt_rx_ctrl_t) + pkt->rx_ctrl.sig_len;
	memcpy(slot->bytes, pkt, size);
	if (!xQueueSendFromISR(pktQueue, &slot, NULL)) {
		xQueueSendFromISR(fromFast ? pktFreeQueueFast : pktFreeQueueSlow, &slot, NULL);
		packetCounts::droppedPackets++;
	}
}

void init_packet_processor() {
	apsMutex = xSemaphoreCreateMutex();
	pktQueue = xQueueCreate(PACKET_SLOT_FAST_COUNT + PACKET_SLOT_COUNT, sizeof(PacketSlot*));
	pktFreeQueueFast = xQueueCreate(PACKET_SLOT_FAST_COUNT, sizeof(PacketSlot*));
	pktFreeQueueSlow = xQueueCreate(PACKET_SLOT_COUNT, sizeof(PacketSlot*));
	if (!pktQueue || !pktFreeQueueFast || !pktFreeQueueSlow) return;
	for (size_t i = 0; i < PACKET_SLOT_FAST_COUNT; i++) {
		PacketSlot *slot = (PacketSlot*)heap_caps_malloc(sizeof(PacketSlot), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
		if (!slot || xQueueSend(pktFreeQueueFast, &slot, 0) != pdTRUE) {
			if (slot) free(slot);
			break;
		}
	}
	for (size_t i = 0; i < PACKET_SLOT_COUNT; i++) {
		PacketSlot *slot = (PacketSlot*)heap_caps_malloc(sizeof(PacketSlot), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
		if (!slot || xQueueSend(pktFreeQueueSlow, &slot, 0) != pdTRUE) {
			if (slot) free(slot);
			break;
		}
	}

	if (xTaskCreatePinnedToCore([](void *_) {
		PacketSlot *slot;
		while (1) {
			while (xQueueReceive(pktQueue, &slot, 0) == pdTRUE) {
				handlePacket((wifi_promiscuous_pkt_t*)slot->bytes);
				xQueueSend(slot->fromFastPool ? pktFreeQueueFast : pktFreeQueueSlow, &slot, portMAX_DELAY);
			}
			delay(1);
		}
	}, "pkt proc", 3600, NULL, 2, NULL, 0) != pdPASS) DBG("failed to create pkt proc task\n");
}
