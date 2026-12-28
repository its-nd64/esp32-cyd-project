#pragma once

#define MAX_SESSIONS_PER_STA 4

void capStaSessions(STA_Info &sta) {
	while (sta.sessions.size() >= MAX_SESSIONS_PER_STA) {
		auto oldest = sta.sessions.begin();
		for (auto it = sta.sessions.begin(); it != sta.sessions.end(); ++it) {
			if (it->second.lastMsgTime < oldest->second.lastMsgTime) oldest = it;
		}
		sta.sessions.erase(oldest);
	}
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

	// replayCounter == 0 would underflow to SAE_SESSION_KEY.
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
