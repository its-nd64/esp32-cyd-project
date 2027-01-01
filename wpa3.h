#pragma once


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

float encScore(Encryption e) {
	switch (e) {
		case ENC_OPEN: return 0.0f;
		case ENC_WPA2: return 60.0f;
		case ENC_MIXED: return 40.0f;
		case ENC_WPA3_ONLY: return 0.0f;
		default: return 0.0f;
	}
}

inline uint16_t colorizeAP(Encryption e) {
	switch (e) {
		case ENC_OPEN: return TFT_CYAN;
		case ENC_WPA2: return COLOR_BLUEGREY;
		case ENC_MIXED: return COLOR_OLIVE;
		case ENC_WPA3_ONLY: return TFT_YELLOW;
		default: return TFT_WHITE;
	}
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
