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
#include "lan_clients.h"

QueueHandle_t pktQueue;
QueueHandle_t pktFreeQueueFast;
QueueHandle_t pktFreeQueueSlow;
void queueRawCapture(const uint8_t *payload, uint32_t len, uint64_t ts_us);
void procExtPacket(wifi_promiscuous_pkt_t *pkt, int pktlen);

extern uint8_t self_mac_v6[16];
extern uint8_t gateway_ipv6[16];
extern uint8_t gateway_mac[6];
extern uint16_t gateway_lifetime;
extern bool got_gateway;

constexpr size_t PACKET_SLOT_FAST_COUNT = 1;
constexpr size_t PACKET_SLOT_COUNT = 256; // PSRAM overflow, 1MiB btw
constexpr size_t PACKET_SLOT_SIZE = sizeof(wifi_pkt_rx_ctrl_t) + 4096;
struct alignas(4) PacketSlot { uint8_t bytes[PACKET_SLOT_SIZE]; bool fromFastPool; };

#ifndef STA_DETECT_EXTENDED
#define STA_DETECT_EXTENDED 1
#endif

#if STA_DETECT_EXTENDED
#define DATA_FRAME_MIN_LEN 24
#else
#define DATA_FRAME_MIN_LEN 28
#endif

#include "packet_parse.h"
#include "packet_sessions.h"
#include "wpa3.h"

extern volatile bool loopActive;
extern char extrasConnIp[16];

#define DHCP_SEEN_MAX 48
struct DhcpSeenEntry { Mac mac; bool used; };
DhcpSeenEntry dhcpSeenList[DHCP_SEEN_MAX];

inline void markStaLeft(STA_Info &sta) {
	if (!sta.connected) return;
	sta.connected = false;
	sta.leftMs = millis();
}

inline void markStaSeen(STA_Info &sta) {
	sta.lastSeenMs = millis();
	if (!sta.connected) { sta.connected = true; sta.leftMs = 0; }
}

inline bool dhcpAlreadySeen(const Mac &mac) {
	for (int i = 0; i < DHCP_SEEN_MAX; i++) if (dhcpSeenList[i].used && dhcpSeenList[i].mac == mac) return true;
	return false;
}

inline void dhcpMarkSeen(const Mac &mac) {
	for (int i = 0; i < DHCP_SEEN_MAX; i++) if (!dhcpSeenList[i].used) { dhcpSeenList[i].mac = mac; dhcpSeenList[i].used = true; return; }
	dhcpSeenList[0].mac = mac;
}

inline void check_device_dhcp(const uint8_t *dhcp, const uint8_t *dhcpEnd, const uint8_t *srcMac) {
	const uint8_t *clientMacRaw = dhcp + 28;
	Mac clientMac;
	memcpy(clientMac.data(), clientMacRaw, 6);

	const uint8_t *opt = dhcp + 240;
	uint8_t msgType = 0;
	const uint8_t *hostnameOpt = nullptr;
	uint8_t hostnameLen = 0;
	// Bound every read against the real end of the captured frame -- the
	// previous version trusted a 0xFF terminator that an attacker-crafted
	// frame is never obligated to include, causing an out-of-bounds read
	// (and a possible adjacent-memory leak via the hostname log below).
	while (opt < dhcpEnd && *opt != 255) {
		if (opt + 2 > dhcpEnd) break;
		uint8_t type = *opt++;
		uint8_t len = *opt++;
		if (opt + len > dhcpEnd) break;
		if (type == 53 && len >= 1) msgType = opt[0];
		else if (type == 12 && len > 0) { hostnameOpt = opt; hostnameLen = len; }
		opt += len;
	}

	if (msgType == 7) {
		lanClientMarkLeftByMac(clientMacRaw);
		return;
	}

	if (dhcpAlreadySeen(clientMac)) return;
	if (hostnameOpt) {
		dhcpMarkSeen(clientMac);
		log1(TFT_SKYBLUE, "DHCP %02X:%02X:%02X:%02X:%02X:%02X host:%.*s",
			clientMacRaw[0], clientMacRaw[1], clientMacRaw[2], clientMacRaw[3], clientMacRaw[4], clientMacRaw[5],
			(int)hostnameLen, hostnameOpt);
	}
}

void procExtPacket(wifi_promiscuous_pkt_t *pkt, int pktlen) {
	procExtPacket2(pkt, pktlen);
	uint8_t *p = pkt->payload;
	if (pktlen < 24) return;

	uint16_t fc = p[0] | (p[1] << 8);
	if (((fc >> 2) & 3) != 2) return;
	// NOTE: the FC "Protected Frame" bit (0x4000) reflects the original
	// over-the-air encryption state, NOT whether pkt->payload is still
	// encrypted. For frames to/from the AP we're STA-associated with, the
	// radio hardware decrypts them before delivering to the promiscuous
	// callback, even though this bit stays set. So we do NOT gate on it here
	// -- doing so discards legitimate already-decrypted frames (confirmed:
	// this was wrongly added and broke capture on the connected AP).
	if (fc & 0x0040) return; // Null/QoS-Null

	bool to_ds = fc & 0x0100;
	bool from_ds = fc & 0x0200;
	bool qos = fc & 0x0080;

	int addr_hdr_len = 24;
	if (to_ds && from_ds) addr_hdr_len += 6;

	int hdr_len = addr_hdr_len;
	bool amsdu = false;
	if (qos) {
		if (pktlen < addr_hdr_len + 2) return;
		amsdu = p[addr_hdr_len] & 0x80; // A-MSDU Present bit, QoS Control byte 0
		hdr_len += 2;
		if (fc & 0x8000) hdr_len += 4; // +HTC (HT Control field present)
	}
	if (pktlen < hdr_len + (fc & 0x4000 ? 8 : 0) + 8) return;

	uint8_t *src_mac;
	if (!to_ds && !from_ds) src_mac = p + 10;
	else if (!to_ds && from_ds) src_mac = p + 16;
	else if (to_ds && !from_ds) src_mac = p + 10;
	else src_mac = p + 24;
	if (memcmp(src_mac, self_mac, 6) == 0) return;

	int payload_off = hdr_len;

	// When the frame was originally Protected (fc & 0x4000), the radio
	// hardware decrypts it in place (confirmed via hex dump: AA AA 03...
	// shows up as cleartext), but leaves the original 8-byte CCMP/TKIP
	// header (PN/IV fields) sitting at the front of the payload instead of
	// stripping it. Skip it so we land on the real SNAP/LLC header.
	if (fc & 0x4000) {
		if (pktlen < payload_off + 8) return;
		payload_off += 8;
	}

	// An A-MSDU wraps the real payload in a subframe header: DA(6) + SA(6) +
	// Length(2) = 14 bytes, THEN the SNAP/LLC header -- it doesn't sit
	// directly after the MAC header like a normal (non-aggregated) frame.
	// We only look at the first subframe; later subframes in the same
	// A-MSDU are ignored here.
	if (amsdu) {
		if (pktlen < payload_off + 14 + 8) return;
		payload_off += 14;
	}

	uint8_t *snap = p + payload_off;
	if (snap[0] != 0xAA || snap[1] != 0xAA || snap[2] != 0x03 ||
	    snap[3] != 0x00 || snap[4] != 0x00 || snap[5] != 0x00) {
		return;
	}

	uint16_t ethertype = (snap[6] << 8) | snap[7];
	uint8_t *l3 = snap + 8;
	int l3len = pktlen - payload_off - 8;

	if (ethertype == 0x0806) {
		if (l3len < 28) return;
		if (((l3[0] << 8) | l3[1]) != 0x0001) return;
		if (((l3[6] << 8) | l3[7]) != 0x0001) return;

		uint16_t op = (l3[2] << 8) | l3[3];
		uint8_t *sha = l3 + 8;
		uint8_t *spa = l3 + 14;
		uint8_t *tpa = l3 + 24;
		bool gratuitous = !memcmp(spa, tpa, 4);

		if (memcmp(sha, self_mac, 6) != 0) {
			clientsUpsert(spa, sha, nullptr);
			if (gratuitous) {
				log1(TFT_CYAN, "Gratuitous ARP %s: %02X:%02X:%02X:%02X:%02X:%02X %d.%d.%d.%d",
					op == 0x0002 ? "reply" : "request",
					sha[0], sha[1], sha[2], sha[3], sha[4], sha[5],
					spa[0], spa[1], spa[2], spa[3]);
			}
		}

		return;
	}

	if (ethertype == 0x0800) {
		if (l3len < 20) return;
		if ((l3[0] >> 4) != 4) return;
		if (l3[9] != 17) return;

		uint8_t ihl = (l3[0] & 0x0F) * 4;
		if (ihl < 20 || l3len < ihl + 8) return;

		uint8_t *udp = l3 + ihl;
		uint16_t sp = (udp[0] << 8) | udp[1];
		uint16_t dp = (udp[2] << 8) | udp[3];
		if (dp == 53 && sp != 53 && to_ds && !from_ds) {
			OsGuess g = osClassifyDns(udp + 8, l3len - ihl - 8);
			if (g != OS_UNKNOWN && clientsSetOs(l3 + 12, src_mac, g)) {
				log1(TFT_CYAN, "OS %02X:%02X:%02X:%02X:%02X:%02X %s",
					src_mac[0], src_mac[1], src_mac[2], src_mac[3], src_mac[4], src_mac[5], osGuessName(g));
			}
			return;
		}
		if (!((sp == 68 && dp == 67) || (sp == 67 && dp == 68))) return;

		if (l3len < ihl + 8 + 240) return;
		uint8_t *dhcp = udp + 8;
		if (dhcp[236] != 0x63 || dhcp[237] != 0x82 || dhcp[238] != 0x53 || dhcp[239] != 0x63) return;

		const uint8_t *dhcpEnd = dhcp + (l3len - ihl - 8);
		check_device_dhcp(dhcp, dhcpEnd, src_mac);
		return;
	}

	if (ethertype == 0x86DD) {
		if (l3len < 48) return;
		if ((l3[0] >> 4) != 6) return;
		if (l3[6] != 58) return;

		uint8_t *src_ip = l3 + 8;
		if (memcmp(src_ip, self_mac_v6, 16) == 0) return;

		uint8_t *icmp6 = l3 + 40;
		uint8_t type = icmp6[0];

		if (type == 134 && !got_gateway) {
			if (src_ip[0] != 0xFE || (src_ip[1] & 0xC0) != 0x80) return;
			uint16_t life = (icmp6[6] << 8) | icmp6[7];
			if (life == 0) return;

			got_gateway = true;
			gateway_lifetime = life;
			memcpy(gateway_ipv6, src_ip, 16);
			memcpy(gateway_mac, src_mac, 6);
		}
	}
}

void handlePacket(wifi_promiscuous_pkt_t *pkt) {
	uint8_t *buf = pkt->payload;
	if (pkt->rx_ctrl.sig_len < 4) return;
	int len = pkt->rx_ctrl.sig_len - 4;
	uint8_t type = buf[0] & 0x0C, pktSubtype = buf[0] & 0xF0;

	int rssi = pkt->rx_ctrl.rssi;
	portENTER_CRITICAL(&packetCountsMux);
	packetCounts::packetCount++;
	packetCounts::processedPacketCount++;
	packetCounts::rssiTmp += rssi;
	portEXIT_CRITICAL(&packetCountsMux);
	if (len > 0) queueRawCapture(buf, len, micros());
	procExtPacket(pkt, len);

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
				if (!macInvalid(staMac)) {
					STA_Info *staBa = findOrCreateSTA(*ap, staMac, " (ba)");
					if (staBa) markStaSeen(*staBa);
				}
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
		if (pktSubtype == 0xC0 || pktSubtype == 0xA0) {
			bool isDeauth = pktSubtype == 0xC0;
			if (isDeauth) packetCounts::deauthCount++;
			if (isBroadcast(macTo)) {
				char fromBuf[40];
				snprintf(fromBuf, sizeof(fromBuf), "%s", BSSID2NAME(macFrom));
				log1(TFT_RED, "%s Broadcast: %s", isDeauth ? "Deauth" : "Disassoc", fromBuf);
			} else {
				MacNamePair names = resolveMacNames(macFrom, macTo);
				log1(TFT_RED, "%s: %s -> %s", isDeauth ? "Deauth" : "Disassoc", names.from, names.to);
			}

			uint16_t reason = (len >= 26) ? (buf[24] | (buf[25] << 8)) : 0;
			AP_Info *apFrom = findAP(macFrom);
			bool fromAP = apFrom != nullptr;
			Mac staMac = fromAP ? macTo : macFrom;
			AP_Info *ap = fromAP ? apFrom : findAP(macTo);
			STA_Info *sta = (ap && !macInvalid(staMac)) ? findSTA(*ap, staMac) : nullptr;
			if (ap && sta) {
				if (isDeauth && (reason == 15 || reason == 2)) {
					bool waitingOnM3 = false;
					for (auto &kv : sta->sessions) {
						if (kv.second.state == ST_M2) { waitingOnM3 = true; break; }
					}
					if (waitingOnM3) {
						logBoth(TFT_RED, "Wrong password (deauth reason %d): %s", reason, ap->ssid[0] ? ap->ssid : formatMac(ap->bssid));
					}
				}
				markStaLeft(*sta);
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
			if (!(pktSubtypeData & 0x40)) {
				ap->dataCount++;
				packetCounts::dataCount++;
			}

			STA_Info *sta = findOrCreateSTA(*ap, staMac);
			if (sta) {
				sta->packetCount++;
				sta->rssiTmp += rssi; sta->rssiSamples++;
				markStaSeen(*sta);
			}
		}

	}
	xSemaphoreGive(apsMutex);
}

void IRAM_ATTR onPacket(void *buf, wifi_promiscuous_pkt_type_t type) {
	wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t*)buf;
	if (pkt->rx_ctrl.rx_state != 0) return;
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
		static unsigned long lastRs = 0;
		static unsigned long lastLanAgeOut = 0;
		while (1) {
			while (xQueueReceive(pktQueue, &slot, 0) == pdTRUE) {
				handlePacket((wifi_promiscuous_pkt_t*)slot->bytes);
				xQueueSend(slot->fromFastPool ? pktFreeQueueFast : pktFreeQueueSlow, &slot, portMAX_DELAY);
			}
			if (extrasConnIp[0] && !got_gateway && millis() - lastRs >= 500) {
				lastRs = millis();
				send_rs();
			}
			if (millis() - lastLanAgeOut >= 5000) {
				lastLanAgeOut = millis();
				lanClientsAgeOut();
			}
			delay(1);
		}
	}, "pkt proc", 3500, NULL, 2, NULL, 0) != pdPASS) DBG("failed to create pkt proc task\n");
}