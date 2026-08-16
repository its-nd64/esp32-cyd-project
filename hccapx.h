#pragma once
#include "Arduino.h"
#include "types.h"

inline void bytesToHex(const uint8_t *in, size_t len, char *out) {
	static const char hexTab[] = "0123456789abcdef";
	for (size_t i = 0; i < len; i++) {
		out[i * 2]     = hexTab[in[i] >> 4];
		out[i * 2 + 1] = hexTab[in[i] & 0x0F];
	}
	out[len * 2] = 0;
}

inline void macToHex(const Mac &m, char *out) {
	bytesToHex(m.data(), 6, out);
}

inline void ssidToHex(const vector<uint8_t> &beacon, char *out) {
	out[0] = 0;
	if (beacon.size() < 38) return;
	const uint8_t *buf = beacon.data();
	int len = (int)beacon.size();
	if (buf[36] != 0x00) return;
	uint8_t ssidLen = buf[37];
	if (ssidLen > 32 || 38 + ssidLen > len) return;
	bytesToHex(buf + 38, ssidLen, out);
}

inline int hc_findEapolOffset(const uint8_t *buf, int len) {
	if (len < 1) return -1; // buf[0] below would be a heap over-read on an empty vector's data()
	uint8_t pktSubtype = buf[0] & 0xF0;
	int llcOffset = (pktSubtype & 0x80) ? 26 : 24;
	if (len < llcOffset + 8) return -1;
	if (buf[llcOffset + 6] != 0x88 || buf[llcOffset + 7] != 0x8E) return -1;
	return llcOffset + 8;
}

struct EapolParsed {
	bool valid = false;
	uint8_t nonce[32] = {0};
	uint8_t mic[16] = {0};
	uint16_t keyDataLen = 0;
	const uint8_t *keyData = nullptr;
	bool micPresent = false;
};

inline EapolParsed hc_parseEapolKey(const uint8_t *eapol, int eapolLen) {
	EapolParsed p;
	if (eapolLen < 99) return p;
	if (eapol[1] != 0x03) return p;

	uint16_t keyInfo = (eapol[5] << 8) | eapol[6];
	p.micPresent = keyInfo & 0x0100;

	memcpy(p.nonce, eapol + 17, 32);
	memcpy(p.mic, eapol + 81, 16);
	p.keyDataLen = (eapol[97] << 8) | eapol[98];
	if (99 + p.keyDataLen > eapolLen) { p.keyDataLen = eapolLen - 99; }
	p.keyData = eapol + 99;
	p.valid = true;
	return p;
}

inline bool hc_extractPMKID(const uint8_t *keyData, uint16_t keyDataLen, uint8_t *pmkidOut) {
	int pos = 0;
	while (pos + 2 <= keyDataLen) {
		uint8_t type = keyData[pos];
		uint8_t len = keyData[pos + 1];
		if (pos + 2 + len > keyDataLen) break;
		if (type == 0xDD && len >= 4 + 16) {
			const uint8_t *ie = keyData + pos + 2;
			if (ie[0] == 0x00 && ie[1] == 0x0F && ie[2] == 0xAC && ie[3] == 0x04) {
				memcpy(pmkidOut, ie + 4, 16);
				return true;
			}
		}
		pos += 2 + len;
	}
	return false;
}

inline void writePmkidLine(FILE *f, const Mac &apMac, const Mac &staMac, const vector<uint8_t> &beacon, const uint8_t pmkid[16]) {
	char apHexBuf[13], staMacHex[13], ssidHex[65], pmkidHex[33];
	macToHex(apMac, apHexBuf);
	macToHex(staMac, staMacHex);
	ssidToHex(beacon, ssidHex);
	bytesToHex(pmkid, 16, pmkidHex);
	fprintf(f, "WPA*01*%s*%s*%s*%s**\n", pmkidHex, apHexBuf, staMacHex, ssidHex);
}

inline int writeHc22000(FILE *f, const HandshakeDump *dump) {
	int written = 0;
	char staMacHex[13], ssidHex[65], apHexBuf[13];
	macToHex(dump->staMac, staMacHex);
	macToHex(dump->apMac, apHexBuf);
	ssidToHex(dump->beacon, ssidHex);

	if (!dump->m2.empty() && (!dump->m1.empty() || !dump->m3.empty())) {
		int e2Off = hc_findEapolOffset(dump->m2.data(), (int)dump->m2.size());
		const vector<uint8_t> &nonceSrc = !dump->m3.empty() ? dump->m3 : dump->m1;
		int eNOff = hc_findEapolOffset(nonceSrc.data(), (int)nonceSrc.size());
		if (e2Off != -1 && eNOff != -1) {
			EapolParsed pN = hc_parseEapolKey(nonceSrc.data() + eNOff, (int)nonceSrc.size() - eNOff);
			EapolParsed p2 = hc_parseEapolKey(dump->m2.data() + e2Off, (int)dump->m2.size() - e2Off);
			if (pN.valid && p2.valid && p2.micPresent) {
				char anonceHex[65], micHex[33];
				bytesToHex(pN.nonce, 32, anonceHex);
				bytesToHex(p2.mic, 16, micHex);

				int eapolLen = (int)dump->m2.size() - e2Off;
				uint8_t *eapolZeroed = (uint8_t*)malloc(eapolLen);
				char *eapolHex = (char*)malloc(eapolLen * 2 + 1);
				if (eapolZeroed && eapolHex) {
					memcpy(eapolZeroed, dump->m2.data() + e2Off, eapolLen);
					if (eapolLen >= 97) memset(eapolZeroed + 81, 0, 16);
					bytesToHex(eapolZeroed, eapolLen, eapolHex);
					uint8_t mp = (!dump->m3.empty() ? 0x02 : 0x00) | 0x80;
					fprintf(f, "WPA*02*%s*%s*%s*%s*%s*%s*%02x\n",
						micHex, apHexBuf, staMacHex, ssidHex, anonceHex, eapolHex, mp);
					written++;
				}
				free(eapolZeroed);
				free(eapolHex);
			}
		}
	}

	return written;
}
