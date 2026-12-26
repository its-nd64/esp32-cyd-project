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

// Keep burst buffering bounded and out of the general-purpose heap. A full
// pool drops a packet instead of fragmenting memory or allowing backlog growth.
//
// Two tiers: a small internal-DRAM pool the ISR reaches for first (no PSRAM
// access on the hot path for ordinary traffic), and the original PSRAM pool
// as overflow once the fast tier is exhausted. PSRAM has plenty of headroom
// for the overflow tier's size; internal DRAM doesn't, hence the fast tier
// staying small.
// Cut from 8 -> 2. Confirmed root cause of the boot-time "failed to create
// task" errors: ESP32 internal RAM is split between 8-bit-capable DRAM and an
// IRAM-leftover region that's internal but NOT 8-bit addressable, so
// MALLOC_CAP_INTERNAL "free"/"largest" numbers overstate what's actually
// usable -- task stacks need MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT specifically,
// same as this fast pool's allocation below. Diagnostic logging in main.cpp
// measured only ~17.4KB of real 8-bit-capable headroom left before the
// touch/display/update/cmd-handler tasks (~20.5KB combined stacks), so the
// last (smallest) one was failing by about 2KB. Dropping this pool to 2 slots
// frees another ~8.2KB directly out of that same scarce pool -- comfortable
// margin. The ISR still has the PSRAM overflow pool as fallback once these 2
// are in use, so this only costs a little latency on burst traffic, not
// correctness.
constexpr size_t PACKET_SLOT_FAST_COUNT = 1; // internal DRAM FIXME: we ran out of 8 bit iram
constexpr size_t PACKET_SLOT_COUNT = 256; // PSRAM overflow, 1MiB btw
constexpr size_t PACKET_SLOT_SIZE = sizeof(wifi_pkt_rx_ctrl_t) + 4096;
struct alignas(4) PacketSlot { uint8_t bytes[PACKET_SLOT_SIZE]; bool fromFastPool; };

#define MAX_SESSIONS_PER_STA 4

// Extra passive STA-discovery source beyond auth/EAPOL/data frames: a PS-Poll
// (associated client waking from power-save) reveals a client's presence
// without it ever completing a handshake we'd otherwise catch it on. Override
// at build time (-DSTA_DETECT_EXTENDED=0) to disable.
#ifndef STA_DETECT_EXTENDED
#define STA_DETECT_EXTENDED 1
#endif

// findEapolOffset() self-guards on len, so 24 is safe for the generic data-frame
// path too -- it just admits Null/QoS-Null frames (24/26 bytes, no payload) into
// the toDS/fromDS STA-presence check below, which only needs macFrom/macTo/buf[1]
// (already guaranteed by handlePacket's own len>=24 gate). 28 was really just the
// old min for "has an actual data payload", not a safety requirement.
#if STA_DETECT_EXTENDED
#define DATA_FRAME_MIN_LEN 24
#else
#define DATA_FRAME_MIN_LEN 28
#endif

void capStaSessions(STA_Info &sta) {
	while (sta.sessions.size() >= MAX_SESSIONS_PER_STA) {
		auto oldest = sta.sessions.begin();
		for (auto it = sta.sessions.begin(); it != sta.sessions.end(); ++it) {
			if (it->second.lastMsgTime < oldest->second.lastMsgTime) oldest = it;
		}
		sta.sessions.erase(oldest);
	}
}

Encryption parseBeaconEnc(uint8_t *buf, int len) {
	if (len < 36) return ENC_UNKNOWN;
	uint16_t capField = buf[34] | (buf[35] << 8);
	if (!(capField & 0x0010)) return ENC_OPEN;

	bool hasWPA2 = false, hasWPA3 = false;
	int pos = 36;
	while (pos + 2 <= len) {
		uint8_t id = buf[pos], l = buf[pos + 1];
		if (pos + 2 + l > len) break;
		if (id == 0x30 && l >= 16) {
			uint8_t akmCount = buf[pos + 2 + 12];
			int akmPos = pos + 2 + 14;
			for (int i = 0; i < akmCount && akmPos + 4 <= pos + 2 + l; i++, akmPos += 4) {
				if (buf[akmPos] == 0x00 && buf[akmPos+1] == 0x0F && buf[akmPos+2] == 0xAC) {
					if (buf[akmPos+3] == 0x08 || buf[akmPos+3] == 0x12) hasWPA3 = true;
					else hasWPA2 = true;
				}
			}
		}
		pos += 2 + l;
	}
	if (hasWPA3 && hasWPA2) return ENC_MIXED;
	if (hasWPA3) return ENC_WPA3_ONLY;
	return ENC_WPA2;
}

uint8_t parseChannel(uint8_t *buf, int len, uint8_t fallback) {
	int pos = 36;
	while (pos + 2 <= len) {
		uint8_t id = buf[pos], l = buf[pos + 1];
		if (pos + 2 + l > len) break;
		if (id == 0x03 && l >= 1) return buf[pos + 2];
		pos += 2 + l;
	}
	log1(TFT_CYAN, "Beacon missing channel info, using fallback %d", fallback);
	return fallback;
}

uint8_t decideHt40Direction(uint8_t channel) {
	bool aboveValid = channel <= 9;
	bool belowValid = channel >= 5;
	if (!aboveValid && !belowValid) return 0;

	int aboveStas = 0, belowStas = 0;
	for (auto &ap : APs) {
		if (aboveValid && ap.channel == channel + 4) aboveStas += ap.STAs.size();
		if (belowValid && ap.channel == channel - 4) belowStas += ap.STAs.size();
	}
	if (aboveValid && belowValid) return (aboveStas >= belowStas) ? 1 : 2;
	return aboveValid ? 1 : 2;
}

void parseSSID(uint8_t *buf, int len, int startOffset, char *out) {
	out[0] = 0;
	if (len < startOffset + 2) return;
	if (buf[startOffset] != 0x00) return;
	uint8_t ssidLen = buf[startOffset + 1];
	if (ssidLen > 32 || startOffset + 2 + ssidLen > len) return;
	memcpy(out, buf + startOffset + 2, ssidLen);
	out[ssidLen] = 0;
}

int findEapolOffset(uint8_t *buf, int len, uint8_t pktSubtype) {
	int llcOffset = (pktSubtype & 0x80) ? 26 : 24;
	if (len < llcOffset + 8) return -1;
	if (buf[llcOffset + 6] != 0x88 || buf[llcOffset + 7] != 0x8E) return -1;
	return llcOffset + 8;
}

// BSSID2NAME()/formatMac() both return a pointer into a single shared thread_local
// buffer, so two calls back to back alias -- whichever runs second silently overwrites
// what the first call's pointer pointed at. This resolves both names into their own
// buffers, and is only called at the handful of log sites that actually display a
// from/to pair, instead of unconditionally for every packet: BSSID2NAME() itself is an
// O(APs.size()) scan, and on a miss falls through to formatMac()->lookupVendor(), which
// on an OUI-cache miss does a real LittleFS binary-search file read -- not something to
// pay for every beacon/data frame when the vast majority never use these names at all.
struct MacNamePair { char from[40], to[40]; };
inline MacNamePair resolveMacNames(const Mac &from, const Mac &to) {
	MacNamePair r;
	snprintf(r.from, sizeof(r.from), "%s", BSSID2NAME(from));
	snprintf(r.to, sizeof(r.to), "%s", BSSID2NAME(to));
	return r;
}

struct EapolKeyInfo {
	bool valid = false;
	bool pairwise = false, install = false, ack = false, mic = false, secure = false;
	uint64_t replayCounter = 0;
};

EapolKeyInfo parseEapolKeyInfo(uint8_t *eapol, int eapolLen) {
	EapolKeyInfo info;
	if (eapolLen < 4 + 8 + 8) return info;
	if (eapol[1] != 0x03) return info;

	uint16_t keyInfo = (eapol[5] << 8) | eapol[6];
	info.pairwise = keyInfo & 0x0008;
	info.install  = keyInfo & 0x0040;
	info.ack      = keyInfo & 0x0080;
	info.mic      = keyInfo & 0x0100;
	info.secure   = keyInfo & 0x0200;
	if (!info.pairwise) return info;

	info.replayCounter = 0;
	for (int i = 0; i < 8; i++) info.replayCounter = (info.replayCounter << 8) | eapol[9 + i];
	info.valid = true;
	return info;
}

const char* eapolMsgName(const EapolKeyInfo &info) {
	if (info.ack && !info.mic) return "M1";
	if (!info.ack && info.mic && !info.install && !info.secure) return "M2";
	if (info.ack && info.mic && info.install) return "M3";
	if (!info.ack && info.mic && info.secure) return "M4";
	return "?";
}

enum SessionEvent { EV_AUTH_RESPONSE, EV_ASSOC_REQUEST, EV_ASSOC_RESPONSE, EV_M1, EV_M2, EV_M3, EV_M4 };

bool advanceSession(HandshakeSession &session, SessionEvent ev, uint8_t *rawFrame, int rawLen, unsigned long now) {
	switch (session.state) {
		case ST_AUTH_REQ:
			if (ev != EV_AUTH_RESPONSE) return false;
			session.authResp.assign(rawFrame, rawFrame + rawLen);
			session.t_authResp = micros();
			session.state = ST_AUTH_RESP;
			break;
		case ST_AUTH_RESP:
			if (ev != EV_ASSOC_REQUEST) return false;
			session.assocReq.assign(rawFrame, rawFrame + rawLen);
			session.t_assocReq = micros();
			session.state = ST_ASSOC_REQ;
			break;
		case ST_ASSOC_REQ:
			if (ev != EV_ASSOC_RESPONSE) return false;
			session.assocResp.assign(rawFrame, rawFrame + rawLen);
			session.t_assocResp = micros();
			session.state = ST_ASSOC_RESP;
			break;
		case ST_ASSOC_RESP:
			if (ev != EV_M1) return false;
			if (session.sae) { session.A1.assign(rawFrame, rawFrame + rawLen); session.t_A1 = micros(); }
			else { session.M1.assign(rawFrame, rawFrame + rawLen); session.t_M1 = micros(); }
			session.state = ST_M1;
			break;
		case ST_M1:
			if (ev != EV_M2) return false;
			if (session.sae && session.A4.empty()) { session.A2.assign(rawFrame, rawFrame + rawLen); session.t_A2 = micros(); }
			else { session.M2.assign(rawFrame, rawFrame + rawLen); session.t_M2 = micros(); }
			session.state = ST_M2;
			break;
		case ST_M2:
			if (ev != EV_M3) return false;
			if (session.sae && session.A4.empty()) {
				session.A3.assign(rawFrame, rawFrame + rawLen); session.t_A3 = micros();
				session.state = ST_M3;
			} else {
				session.M3.assign(rawFrame, rawFrame + rawLen); session.t_M3 = micros();
				session.state = ST_DONE;
			}
			break;
		case ST_M3:
			if (ev != EV_M4) return false;
			session.A4.assign(rawFrame, rawFrame + rawLen);
			session.t_A4 = micros();
			session.state = ST_SAE_DONE;
			break;
		case ST_SAE_DONE:
			if (ev != EV_M1) return false;
			session.M1.assign(rawFrame, rawFrame + rawLen);
			session.t_M1 = micros();
			session.state = ST_M1;
			break;
		default: return false;
	}
	session.lastMsgTime = now;
	return true;
}

void trackEapolMessage(AP_Info &ap, STA_Info &sta, uint8_t *rawFrame, int rawLen, uint8_t *eapol, int eapolLen) {
	EapolKeyInfo info = parseEapolKeyInfo(eapol, eapolLen);
	if (!info.valid) return;
	const char* name = eapolMsgName(info);
	unsigned long now = millis();

	auto saeIt = sta.sessions.find(SAE_SESSION_KEY);
	if (saeIt != sta.sessions.end() && saeIt->second.sae) {
		HandshakeSession &session = saeIt->second;
		SessionEvent ev;
		if (session.state == ST_SAE_DONE) {
			if (strcmp(name, "M1")) return;
			ev = EV_M1;
		} else if (session.state == ST_M1 && !session.A4.empty()) {
			if (strcmp(name, "M2") || info.replayCounter != session.replayCounter) return;
			ev = EV_M2;
		} else if (session.state == ST_M2 && !session.A4.empty()) {
			if (strcmp(name, "M3") || info.replayCounter != session.replayCounter + 1) return;
			ev = EV_M3;
		} else return;

		if (!advanceSession(session, ev, rawFrame, rawLen, now)) return;
		if (ev == EV_M1) session.replayCounter = info.replayCounter;

		if (session.state == ST_DONE) {
			logBoth(TFT_WHITE, "Handshake captured (SAE): %s -> %s", formatMac(sta.mac), ap.ssid[0] ? ap.ssid : formatMac(ap.bssid));
			queueSessionForSave(ap.ssid[0] ? ap.ssid : formatMac(ap.bssid), ap.bssid, sta.mac, ap.beaconRaw, ap.beacon_ts_us, session);
			sta.sessions.erase(saeIt);
		}
		return;
	}

	if (!strcmp(name, "M1")) {
		if (!sta.pendingValid || sta.pending->state != ST_ASSOC_RESP || sta.pending->sae) return;
		if (!advanceSession(*sta.pending, EV_M1, rawFrame, rawLen, now)) return;
		sta.pending->replayCounter = info.replayCounter;
		capStaSessions(sta);
		sta.sessions[info.replayCounter] = std::move(*sta.pending);
		sta.pendingValid = false;
		sta.pending.reset();

		int eOff = hc_findEapolOffset(rawFrame, rawLen);
		if (eOff != -1) {
			EapolParsed p1 = hc_parseEapolKey(rawFrame + eOff, rawLen - eOff);
			if (p1.valid) {
				uint8_t pmkid[16];
				if (hc_extractPMKID(p1.keyData, p1.keyDataLen, pmkid)) {
					queuePmkidForSave(ap.ssid[0] ? ap.ssid : formatMac(ap.bssid), ap.bssid, sta.mac, ap.beaconRaw, pmkid);
				}
			}
		}
		return;
	}

	// M3's replay counter is M1's + 1, so an M3 with replayCounter==0 has no
	// valid M1 to pair with -- and the naive (replayCounter - 1) underflows a
	// uint64_t to UINT64_MAX, which is SAE_SESSION_KEY. That would look up
	// (and then corrupt/erase) an unrelated in-progress SAE session for this
	// STA instead of failing the lookup.
	if (!strcmp(name, "M3") && info.replayCounter == 0) {
		logBoth(TFT_ORANGE, "M3 with replay counter 0 from AP:%s", ap.ssid[0] ? ap.ssid : formatMac(ap.bssid));
		return;
	}
	uint64_t m1Replay = (!strcmp(name, "M2")) ? info.replayCounter : info.replayCounter - 1;
	if (m1Replay == SAE_SESSION_KEY) return; // never let a WPA2 lookup alias the reserved SAE slot
	auto it = sta.sessions.find(m1Replay);
	if (it == sta.sessions.end()) {
		if (!strcmp(name, "M3")) {
			logBoth(TFT_ORANGE, "M3 without M2 from AP:%s", ap.ssid[0] ? ap.ssid : formatMac(ap.bssid));
		}
		return;
	}
	HandshakeSession &session = it->second;

	if (!strcmp(name, "M4")) {
		logBoth(TFT_GOLD, "M4 seen for %s (not needed, ignoring)", ap.ssid[0] ? ap.ssid : formatMac(ap.bssid));
		return;
	}

	SessionEvent ev = !strcmp(name, "M2") ? EV_M2 : !strcmp(name, "M3") ? EV_M3 : (SessionEvent)-1;
	if ((int)ev == -1 || !advanceSession(session, ev, rawFrame, rawLen, now)) return;

	if (session.state == ST_DONE) {
		logBoth(TFT_WHITE, "Handshake captured: %s -> %s", formatMac(sta.mac), ap.ssid[0] ? ap.ssid : formatMac(ap.bssid));
		queueSessionForSave(ap.ssid[0] ? ap.ssid : formatMac(ap.bssid), ap.bssid, sta.mac, ap.beaconRaw, ap.beacon_ts_us, session);
		bool full = !session.M1.empty() && !session.M2.empty() && !session.M3.empty();
		sta.sessions.erase(it);
		if (full) ap.ignore = true;
	}
}

void startAuthSession(AP_Info &ap, STA_Info &sta, uint8_t *rawFrame, int rawLen, bool sae) {
	if (sae) {
		auto existing = sta.sessions.find(SAE_SESSION_KEY);
		if (existing != sta.sessions.end() && existing->second.sae) return;
	}
	HandshakeSession *session = new(std::nothrow) HandshakeSession();
	if (!session) {
		DBG("HandshakeSession alloc failed, heap:%u\n", (unsigned)ESP.getFreeHeap());
		return;
	}
	sta.pending = unique_ptr<HandshakeSession>(session);
	sta.pending->sae = sae;
	sta.pending->authReq.assign(rawFrame, rawFrame + rawLen);
	sta.pending->t_authReq = micros();
	sta.pending->lastMsgTime = millis();
	sta.pendingValid = true;
}

bool trackPendingEvent(STA_Info &sta, SessionEvent ev, uint8_t *rawFrame, int rawLen) {
	if (!sta.pendingValid) return false;
	return advanceSession(*sta.pending, ev, rawFrame, rawLen, millis());
}

void trackSaeMessage(AP_Info &ap, STA_Info &sta, uint8_t *rawFrame, int rawLen, bool fromAP) {
	if (rawLen < 28) return;
	uint16_t authAlg = rawFrame[24] | (rawFrame[25] << 8);
	uint16_t authSeq = rawFrame[26] | (rawFrame[27] << 8);
	if (authAlg != 3) return;
	unsigned long now = millis();

	if (authSeq == 1 && !fromAP) {
		auto existing = sta.sessions.find(SAE_SESSION_KEY);
		if (existing != sta.sessions.end() && existing->second.sae) {
			existing->second.A1.assign(rawFrame, rawFrame + rawLen);
			existing->second.t_A1 = micros();
			existing->second.lastMsgTime = now;
			return;
		}
		if (!sta.pendingValid || !sta.pending->sae) return;
		sta.pending->state = ST_M1;
		sta.pending->A1.assign(rawFrame, rawFrame + rawLen);
		sta.pending->t_A1 = micros();
		sta.pending->lastMsgTime = now;
		capStaSessions(sta);
		sta.sessions[SAE_SESSION_KEY] = std::move(*sta.pending);
		sta.pendingValid = false;
		sta.pending.reset();
		return;
	}

	auto it = sta.sessions.find(SAE_SESSION_KEY);
	if (it == sta.sessions.end() || !it->second.sae) return;
	HandshakeSession &session = it->second;

	SessionEvent ev;
	if (authSeq == 1 && fromAP) ev = EV_M2;
	else if (authSeq == 2 && !fromAP) ev = EV_M3;
	else if (authSeq == 2 && fromAP) ev = EV_M4;
	else return;
	if (!advanceSession(session, ev, rawFrame, rawLen, now)) return;
}

STA_Info* findOrCreateSTA(AP_Info &ap, const Mac &mac, const char *viaSuffix = "") {
	STA_Info *sta = findSTA(ap, mac);
	if (sta || ap.STAs.size() >= 20) return sta;
	if (!heapHasMargin(sizeof(STA_Info) * 4)) {
		DBG("STAs.push_back skipped, heap too low, largest:%u\n", (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
		return nullptr;
	}
	try {
		ap.STAs.push_back(STA_Info());
		sta = &ap.STAs.back();
		sta->mac = mac;
		sta->lastScoreUpdate = millis();
		char staMacBuf[32];
		snprintf(staMacBuf, sizeof(staMacBuf), "%s", formatMac(mac));
		log1(TFT_GREENYELLOW, "+ %s AP: %s%s", staMacBuf, ap.ssid[0] ? ap.ssid : formatMac(ap.bssid), viaSuffix);
	} catch (...) {
		DBG("STAs.push_back failed, heap:%u largest:%u\n", (unsigned)ESP.getFreeHeap(), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
		sta = nullptr;
	}
	return sta;
}

void handlePacket(wifi_promiscuous_pkt_t *pkt) {
	uint8_t *buf = pkt->payload;
	// Must check before touching buf[0]/computing len: payload is malloc'd to exactly
	// sig_len bytes (see onPacket), so sig_len<4 means buf[0] below would be a heap
	// over-read, and len would go negative -- which then silently underflows to a huge
	// value when passed into queueRawCapture's uint32_t len parameter.
	if (pkt->rx_ctrl.sig_len < 4) return;
	int len = pkt->rx_ctrl.sig_len - 4;
	uint8_t type = buf[0] & 0x0C, pktSubtype = buf[0] & 0xF0;

	int rssi = pkt->rx_ctrl.rssi;
	packetCounts::packetCount++;
	packetCounts::processedPacketCount++;
	packetCounts::rssiTmp += rssi;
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
			// bit 2 of the Data-type subtype nibble means "no frame body" for both
			// QoS and non-QoS variants (Null/QoS-Null/CF-Poll/CF-Ack-no-data) -- these
			// are real presence/RSSI signal but carry no payload, so they shouldn't
			// count toward dataCount, which hop.h reads as a throughput signal.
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
	// Reject malformed driver data before using sig_len for the allocation and copy.
	// A corrupt length here would otherwise let one bad callback overrun the heap.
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
