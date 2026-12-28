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

// BSSID2NAME()/formatMac() share one buffer, so copy each name. Costly: call only when logging.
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
