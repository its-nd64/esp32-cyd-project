#pragma once
#include "esp_wifi.h"
#include "types.h"
#include "log.h"
#include "algorithm"
#include "display.h"
#include "settings.h"
#include "wpa3.h"

#define PROBE_INTERVAL_MS 1000
#define PROBE_COOLDOWN_MS 5000
#define PROBE_BURST_COUNT 5
#define PROBE_BURST_GAP_MS 15
#define QUICK_HOP_DWELL_MS 120
#define HOT_AP_COOLDOWN_MS 20000
#define SESSION_STALE_MS 30000UL

#define AP_LIST_SWEEP_DWELL_MS 350
volatile bool extrasApSweepPending = false;

void extrasApScanReset() {
	extrasApScanComplete = channels.empty();
	extrasApSweepPending = !channels.empty();
}

void tuneChannel(uint8_t ch) {
	wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
	if (ht40Enabled) {
		xSemaphoreTake(apsMutex, portMAX_DELAY);
		for (auto &ap : APs) {
			if (ap.channel == ch && ap.ht40Direction) {
				second = (ap.ht40Direction == 1) ? WIFI_SECOND_CHAN_ABOVE : WIFI_SECOND_CHAN_BELOW;
				break;
			}
		}
		xSemaphoreGive(apsMutex);
	}
	esp_wifi_set_channel(ch, second);
}

float rssiScore(int rssi) {
	rssi = constrain(rssi, -100, -20);
	float x = (float)(rssi - (-85));
	if (x < 0) x = 0;
	return (1.0f - expf(-0.08f * x)) * 100.0f;
}

float cap(float v, float c) { return min(100.0f, v / c * 100.0f); }

#define SCORE_EMA_ALPHA 0.33f

float emaUpdate(float score, float newVal) {
	return SCORE_EMA_ALPHA * newVal + (1.0f - SCORE_EMA_ALPHA) * score;
}

unsigned long sessionGraceMs(float apScore, int staCount) {
	float apFactor = constrain(apScore / 80.0f, 0.0f, 1.0f);
	float staFactor = constrain(staCount / 4.0f, 0.0f, 1.0f);
	float weight = apFactor * 0.6f + staFactor * 0.4f;
	return 500 + (unsigned long)(weight * 4500.0f);
}

void currentChannelStats(float &bestScore, int &staCount) {
	bestScore = 0; staCount = 0;
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	for (auto &ap : APs) {
		if (ap.channel != channels[channelIndex]) continue;
		staCount += ap.STAs.size();
		if (!ap.ignore && ap.score > bestScore) bestScore = ap.score;
	}
	xSemaphoreGive(apsMutex);
}

uint32_t quickHopPeek(uint8_t channel) {
	quickPeekCounter = 0;
	tuneChannel(channel);
	delay(QUICK_HOP_DWELL_MS);
	uint32_t seen = quickPeekCounter;
	tuneChannel(channels[channelIndex]);
	return seen;
}

void updateScores() {
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	channelLastSeen[channelIndex] = millis();

	unsigned long now = millis();

	for (auto &ap : APs) {
		for (auto &sta : ap.STAs) {
			for (auto it = sta.sessions.begin(); it != sta.sessions.end(); ) {
				if (now - it->second.lastMsgTime > SESSION_STALE_MS) it = sta.sessions.erase(it);
				else ++it;
			}
		}
	}

	float sum = 0;
	int count = 0;
	for (auto &ap : APs) {
		if (ap.channel != channels[channelIndex]) continue;

		float elapsedSec = max(0.05f, (now - ap.lastScoreUpdate) / 1000.0f);

		ap.lastScoreUpdate = now;
		ap.rssi = ap.rssiSamples ? ap.rssiTmp / ap.rssiSamples : ap.rssi;
		ap.rssiTmp = 0; ap.rssiSamples = 0;

		for (auto &sta : ap.STAs) {
			float staElapsedSec = max(0.05f, (now - sta.lastScoreUpdate) / 1000.0f);
			sta.lastScoreUpdate = now;

			bool staHadActivity = (sta.rssiSamples > 0 || sta.packetCount > 0);

			sta.rssi = sta.rssiSamples ? sta.rssiTmp / sta.rssiSamples : sta.rssi;
			sta.rssiTmp = 0; sta.rssiSamples = 0;

			sta.scActivity = cap(sta.packetCount / staElapsedSec, 20) * 0.6f;
			sta.scRssi = rssiScore(sta.rssi) * 0.4f;
			float rawSta = sta.scActivity + sta.scRssi;
			sta.score = emaUpdate(sta.score, rawSta);
			sta.dispPacketCount = sta.packetCount;
			sta.packetCount = 0;

			sta.staleVisits = staHadActivity ? 0 : sta.staleVisits + 1;
		}

		float bestStaRssi = -1e9;
		for (auto &sta : ap.STAs) bestStaRssi = max(bestStaRssi, rssiScore(sta.rssi));
		float apRssiRaw = rssiScore(ap.rssi);
		float combinedRssi = ap.STAs.empty() ? apRssiRaw : (apRssiRaw + bestStaRssi) / 2.0f;

		ap.scActivity = cap(ap.packetCount / elapsedSec, 50) * 0.25f;
		ap.scData = cap(sqrtf(ap.dataCount / elapsedSec), sqrtf(30)) * 0.20f;
		ap.scRssi = combinedRssi * 0.40f;
		ap.scEnc = encScore(ap.enc) * 0.15f;
		float rawAp = ap.scActivity + ap.scData + ap.scRssi + ap.scEnc + min(30.0f, (float)ap.STAs.size() * 6.0f);

		bool hadActivity = (ap.rssiSamples > 0 || ap.packetCount > 0 || ap.beaconCount > 0 || ap.dataCount > 0);
		ap.score = emaUpdate(ap.score, rawAp);

		ap.packetCount = 0; ap.beaconCount = 0; ap.dataCount = 0;
		ap.staleVisits = hadActivity ? 0 : ap.staleVisits + 1;
		if (!ap.ignore) {
			sum += ap.score; count++;
			for (auto &sta : ap.STAs) { sum += sta.score; count++; }
		}

		ap.STAs.erase(std::remove_if(ap.STAs.begin(), ap.STAs.end(), [](const STA_Info &s){ return s.staleVisits >= 5; }), ap.STAs.end());
	}
	channelGrade = count ? sum / count : 0;
	channelGrades[channelIndex] = channelGrade;
	if (!hopPaused) channelBoredom[channelIndex]++;
	if (channelBoredom[channelIndex] > 60) channelBoredom[channelIndex] = 60;

	portENTER_CRITICAL(&packetCountsMux);
	packetCounts::rssi = packetCounts::packetCount ? packetCounts::rssiTmp / (int)packetCounts::packetCount : packetCounts::rssi;

	packetCounts::dispPacketCount = packetCounts::packetCount;
	packetCounts::dispBeaconCount = packetCounts::beaconCount;
	packetCounts::dispDeauthCount = packetCounts::deauthCount;
	packetCounts::dispProbeCount = packetCounts::probeCount;
	packetCounts::dispDataCount = packetCounts::dataCount;
	packetCounts::dispEapolCount = packetCounts::eapolCount;
	packetCounts::dispbaCount = packetCounts::baCount;
	packetCounts::dispRssi = packetCounts::rssi;

	packetCounts::packetCount = packetCounts::rssiTmp = 0;
	portEXIT_CRITICAL(&packetCountsMux);
	packetCounts::beaconCount = packetCounts::deauthCount = packetCounts::probeCount = packetCounts::dataCount = packetCounts::baCount = 0;

	for (auto &a : APs) if (a.staleVisits >= 5) log1(TFT_RED, "- %s (%d stas)", a.ssid[0] ? a.ssid : formatMac(a.bssid), a.STAs.size());
	APs.erase(std::remove_if(APs.begin(), APs.end(), [](const AP_Info &a){ return a.staleVisits >= 5; }), APs.end());

	for (auto &ap : APs) ap.probeTargeted = false;
	AP_Info *bestTarget = nullptr;
	for (auto &ap : APs) {
		if (ap.channel != channels[channelIndex]) continue;
		if (ap.ignore) continue;
		if (!bestTarget || ap.score > bestTarget->score) bestTarget = &ap;
	}
	if (bestTarget) bestTarget->probeTargeted = true;

	xSemaphoreGive(apsMutex);
}

namespace hopSched {
	unsigned long belowBestSince = 0;
	unsigned long lastSweepTime = 0;
	unsigned long lastBoredJump = 0;
	unsigned long graceUntil = 0;

	float hotApThreshold = 40.0f;
	unsigned long hotProtectUntil = 0;
	Mac hotApBssid;
	bool hotApValid = false;

	unsigned long channelEnteredAt = 0;
	unsigned long finalProbeAt = 0;
	bool forceHopPending = false;
}

bool findHotAp(Mac &outBssid, size_t &outChIdx) {
	bool found = false;
	float bestScore = hopSched::hotApThreshold;
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	for (auto &ap : APs) {
		if (ap.ignore) continue;
		if (ap.channel == channels[channelIndex]) continue;
		if (millis() - ap.lastHotVisit < HOT_AP_COOLDOWN_MS) continue;
		if (ap.score < bestScore) continue;
		bestScore = ap.score;
		outBssid = ap.bssid;
		for (size_t i = 0; i < channels.size(); i++) if (channels[i] == ap.channel) { outChIdx = i; break; }
		found = true;
	}
	xSemaphoreGive(apsMutex);
	return found;
}

void checkFakeHotAp() {
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	AP_Info *top = nullptr;
	int topCount = 0, secondCount = 0;
	for (auto &ap : APs) {
		if (ap.ignore) continue;
		if (ap.fakeHotCount > topCount) {
			secondCount = topCount;
			topCount = ap.fakeHotCount;
			top = &ap;
		} else if (ap.fakeHotCount > secondCount) {
			secondCount = ap.fakeHotCount;
		}
	}
	if (top && secondCount > 0 && topCount >= (int)(secondCount * 1.5f)) {
		DBG("fakeHot: %s count:%d >> runner-up:%d, forcing move on\n", top->ssid[0] ? top->ssid : formatMac(top->bssid), topCount, secondCount);
		DBG("Fake hot: %s, moving on\n", top->ssid[0] ? top->ssid : formatMac(top->bssid));
		top->fakeHotCount = 0;
		hopSched::forceHopPending = true;
	}
	xSemaphoreGive(apsMutex);
}

int checkHandshakeTimeoutsAndFindIncomplete() {
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	unsigned long now = millis();
	int result = -1;
	for (auto &ap : APs) {
		bool incomplete = false;
		for (auto &sta : ap.STAs) {
			if (sta.pendingValid && now - sta.pending->lastMsgTime >= 2000) { sta.pendingValid = false; sta.pending.reset(); }

			for (auto it = sta.sessions.begin(); it != sta.sessions.end();) {
				HandshakeSession &session = it->second;
				if (now - session.lastMsgTime >= 2000) {
					if (session.state == ST_M2) {
						printf("Possible wrong password: %s AP: %s ch:%d\n", formatMac(sta.mac), ap.ssid[0] ? ap.ssid : formatMac(ap.bssid), ap.channel);
						logBoth(TFT_RED, "Wrong pass?: %s", ap.ssid[0] ? ap.ssid : formatMac(ap.bssid));
					}
					DBG("handshake: session for %s on %s timed out in state %d\n", formatMac(sta.mac), ap.ssid[0] ? ap.ssid : formatMac(ap.bssid), (int)session.state);
					queueSessionForSave(ap.ssid[0] ? ap.ssid : formatMac(ap.bssid), ap.bssid, sta.mac, ap.beaconRaw, ap.beacon_ts_us, session);
					it = sta.sessions.erase(it);
				} else ++it;
			}

			if (sta.pendingValid || !sta.sessions.empty()) incomplete = true;
		}
		if (incomplete && result == -1) {
			for (size_t i = 0; i < channels.size(); i++) if (channels[i] == ap.channel) { result = (int)i; break; }
		}
	}
	xSemaphoreGive(apsMutex);
	return result;
}

void doFullSweep() {
	DBG("sweep: full sweep starting from ch%d\n", channels[channelIndex]);
	unsigned long sweepStart = millis();
	for (size_t i = 0; i < channels.size(); i++) {
		if (hopPaused) { DBG("sweep: aborted (hopPaused) at ch%d\n", channels[i]); break; }
		channelIndex = i;
		tuneChannel(channels[channelIndex]);
		quickPeekCounter = 0;
		delay(QUICK_HOP_DWELL_MS);
		bool active = quickPeekCounter > 0;
		if (active) delay(2000 - QUICK_HOP_DWELL_MS);
		updateScores();
		DBG("sweep: ch%d %s grade:%.1f\n", channels[channelIndex], active ? "dwelled 2s" : "skipped(idle)", channelGrade);
		display_draw();
	}
	hopSched::lastSweepTime = millis();
	DBG("sweep: full sweep done in %lums\n", hopSched::lastSweepTime - sweepStart);
}

void doApListSweep() {
	size_t origIdx = channelIndex;
	bool completed = true;
	for (size_t i = 0; i < channels.size(); i++) {
		if (hopPaused) { completed = false; break; }
		channelIndex = i;
		tuneChannel(channels[i]);
		quickPeekCounter = 0;
		delay(QUICK_HOP_DWELL_MS);
		if (quickPeekCounter) delay(AP_LIST_SWEEP_DWELL_MS - QUICK_HOP_DWELL_MS);
	}
	channelIndex = origIdx;
	tuneChannel(channels[channelIndex]);
	if (completed) extrasApScanComplete = true;
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	size_t apCount = APs.size();
	xSemaphoreGive(apsMutex);
	DBG("apsweep: completed=%d APs=%u heap=%u largest=%u\n", (int)completed, (unsigned)apCount, (unsigned)ESP.getFreeHeap(), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

void init_hop() {
	if (xTaskCreatePinnedToCore([](void *_) {
		doFullSweep();
		hopSched::channelEnteredAt = millis();
		DBG("hop: initial sweep complete, scheduler starting on ch%d\n", channels[channelIndex]);
		while (1) {
			if (hopPaused) { hopSched::belowBestSince = 0; delay(100); continue; }

			if (extrasApSweepPending) {
				extrasApSweepPending = false;
				doApListSweep();
				hopSched::channelEnteredAt = millis();
				hopSched::finalProbeAt = 0;
				continue;
			}

			int handshakeChIdx = checkHandshakeTimeoutsAndFindIncomplete();
			if (handshakeChIdx != -1) {
				if ((size_t)handshakeChIdx != channelIndex) {
					DBG("hop: reversing ch%d -> ch%d, incomplete handshake session\n", channels[channelIndex], channels[handshakeChIdx]);
					DBG("Reverse ch%d: handshake\n", channels[handshakeChIdx]);
					channelIndex = handshakeChIdx;
					tuneChannel(channels[channelIndex]);
					hopSched::channelEnteredAt = millis();
					hopSched::finalProbeAt = 0;
					float bestScore; int staCount;
					currentChannelStats(bestScore, staCount);
					hopSched::graceUntil = millis() + sessionGraceMs(bestScore, staCount);
					display_draw();
				}
				hopSched::belowBestSince = 0;
				delay(100);
				continue;
			}

			if (hopSched::hotApValid && millis() >= hopSched::hotProtectUntil) {
				xSemaphoreTake(apsMutex, portMAX_DELAY);
				AP_Info *ap = findAP(hopSched::hotApBssid);
				bool stillHot = ap && !ap->ignore && ap->score >= hopSched::hotApThreshold;
				if (ap && !stillHot) ap->score *= 0.8f;
				xSemaphoreGive(apsMutex);
				DBG("hotAP: protection window ended for %s, %s\n", formatMac(hopSched::hotApBssid), stillHot ? "confirmed hot, score kept" : "nothing panned out, score reduced");
				hopSched::hotApValid = false;
			}

			if (millis() < hopSched::hotProtectUntil) {
				delay(100);
				continue;
			}

			Mac hotBssid; size_t hotChIdx = 0;
			if (findHotAp(hotBssid, hotChIdx)) {
				DBG("hotAP: ch%d AP %s crossed threshold %.1f, hopping (cooldown %ums)\n", channels[hotChIdx], formatMac(hotBssid), hopSched::hotApThreshold, HOT_AP_COOLDOWN_MS);
				DBG("Hot AP -> ch%d\n", channels[hotChIdx]);
				channelIndex = hotChIdx;
				tuneChannel(channels[channelIndex]);
				hopSched::channelEnteredAt = millis();
				hopSched::finalProbeAt = 0;
				xSemaphoreTake(apsMutex, portMAX_DELAY);
				AP_Info *hotAp = findAP(hotBssid);
				if (hotAp) hotAp->lastHotVisit = millis();
				xSemaphoreGive(apsMutex);
				hopSched::hotApBssid = hotBssid;
				hopSched::hotApValid = true;
				hopSched::hotProtectUntil = millis() + 4000;
				hopSched::belowBestSince = 0;
				display_draw();
				delay(100);
				continue;
			}

			checkFakeHotAp();

			if (hopSched::forceHopPending) {
				int forceIdx = -1; float forceVal = -1e9;
				for (size_t i = 0; i < channels.size(); i++) {
					if (i == channelIndex) continue;
					if (channelGrades[i] > forceVal) { forceVal = channelGrades[i]; forceIdx = i; }
				}
				hopSched::forceHopPending = false;
				if (forceIdx != -1) {
					DBG("hop: forced away from ch%d (probe-exhausted) -> ch%d (grade:%.1f)\n", channels[channelIndex], channels[forceIdx], forceVal);
					DBG("Forced -> ch%d\n", channels[forceIdx]);
					channelIndex = forceIdx;
					tuneChannel(channels[channelIndex]);
					hopSched::channelEnteredAt = millis();
					hopSched::finalProbeAt = 0;
					hopSched::belowBestSince = 0;
					float bestScore; int staCount;
					currentChannelStats(bestScore, staCount);
					hopSched::graceUntil = millis() + sessionGraceMs(bestScore, staCount);
					display_draw();
				} else {
					DBG("hop: force-hop pending but no other channel had a grade, staying put\n");
				}
				delay(100);
				continue;
			}

			int bestOtherIdx = -1;
			float bestOtherVal = -1e9;
			for (size_t i = 0; i < channels.size(); i++) {
				if (i == channelIndex) continue;
				if (channelGrades[i] > bestOtherVal) { bestOtherVal = channelGrades[i]; bestOtherIdx = i; }
			}

			static unsigned long lastGraceDbg = 0;
			if (bestOtherIdx != -1 && channelGrades[channelIndex] < bestOtherVal && millis() < hopSched::graceUntil && millis() - lastGraceDbg >= 1000) {
				DBG("hop: ch%d grade:%.1f < ch%d grade:%.1f, blocked by grace, %ldms left\n", channels[channelIndex], channelGrades[channelIndex], channels[bestOtherIdx], bestOtherVal, (long)(hopSched::graceUntil - millis()));
				lastGraceDbg = millis();
			}

			if (millis() >= hopSched::graceUntil && bestOtherIdx != -1 && channelGrades[channelIndex] < bestOtherVal) {
				if (hopSched::belowBestSince == 0) {
					hopSched::belowBestSince = millis();
					DBG("hop: ch%d below best (ch%d grade:%.1f), starting hysteresis timer\n", channels[channelIndex], channels[bestOtherIdx], bestOtherVal);
				}
				if (millis() - hopSched::belowBestSince >= 1250) {
					uint32_t peek = quickHopPeek(channels[bestOtherIdx]);
					DBG("hop: peek ch%d -> %u packets\n", channels[bestOtherIdx], peek);
					if (peek == 0) {
						DBG("Skip ch%d: no peek\n", channels[bestOtherIdx]);
						DBG("hop: skipping ch%d, peek showed no activity\n", channels[bestOtherIdx]);
						hopSched::belowBestSince = 0;
					} else {
						DBG("Hop -> ch%d (grade)\n", channels[bestOtherIdx]);
						channelIndex = bestOtherIdx;
						tuneChannel(channels[channelIndex]);
						hopSched::channelEnteredAt = millis();
						hopSched::finalProbeAt = 0;
						hopSched::belowBestSince = 0;
						float bestScore; int staCount;
						currentChannelStats(bestScore, staCount);
						hopSched::graceUntil = millis() + sessionGraceMs(bestScore, staCount);
						DBG("hop: committed -> ch%d, new grace:%lums\n", channels[channelIndex], hopSched::graceUntil - millis());
						display_draw();
					}
				}
			} else hopSched::belowBestSince = 0;

			if (channelBoredom[channelIndex] >= 50 && millis() - hopSched::lastBoredJump >= 25000) {
				int activeApCount = 0;
				xSemaphoreTake(apsMutex, portMAX_DELAY);
				for (auto &ap : APs) {
					if (ap.channel != channels[channelIndex]) continue;
					if (ap.ignore) continue;
					if (!ap.STAs.empty()) activeApCount++;
				}
				xSemaphoreGive(apsMutex);

				if (activeApCount > 2) {
					DBG("boredom: blocked, ch%d has %d active APs w/ STAs\n", channels[channelIndex], activeApCount);
				} else {
					int freshIdx = -1;
					unsigned long oldestSeen = ULONG_MAX;
					float currentGrade = channelGrades[channelIndex];
					for (size_t i = 0; i < channels.size(); i++) {
						if (i == channelIndex) continue;
						if (channelGrades[i] > currentGrade) continue;
						if (channelLastSeen[i] < oldestSeen) { oldestSeen = channelLastSeen[i]; freshIdx = i; }
					}
					DBG("boredom: ch%d bored:%d, candidate ch%d last seen %lus ago\n", channels[channelIndex], channelBoredom[channelIndex], freshIdx != -1 ? channels[freshIdx] : -1, freshIdx != -1 ? (millis() - oldestSeen) / 1000 : 0);
					if (freshIdx != -1) {
						uint32_t peek = quickHopPeek(channels[freshIdx]);
						DBG("boredom: peek ch%d -> %u packets\n", channels[freshIdx], peek);
						if (peek == 0) {
							DBG("Skip bored ch%d: no peek\n", channels[freshIdx]);
							DBG("boredom: skipping ch%d, peek showed no activity\n", channels[freshIdx]);
							hopSched::lastBoredJump = millis();
						} else {
							DBG("Hop -> ch%d (bored)\n", channels[freshIdx]);
							channelIndex = freshIdx;
							tuneChannel(channels[channelIndex]);
							hopSched::channelEnteredAt = millis();
							hopSched::finalProbeAt = 0;
							hopSched::belowBestSince = 0;
							hopSched::lastBoredJump = millis();
							float bestScore; int staCount;
							currentChannelStats(bestScore, staCount);
							hopSched::graceUntil = millis() + sessionGraceMs(bestScore, staCount);
							DBG("boredom: committed -> ch%d, new grace:%lums\n", channels[channelIndex], hopSched::graceUntil - millis());
							display_draw();
						}
					}
				}
			}

			if (millis() - hopSched::lastSweepTime >= 150000 && !hopPaused) {
				DBG("sweep: periodic full sweep triggered (150s elapsed)\n");
				DBG("Periodic sweep\n");
				doFullSweep();
				hopSched::channelEnteredAt = millis();
				hopSched::finalProbeAt = 0;
			}

			delay(100);
		}
	}, "hop", 3000, NULL, 2, NULL, 1) != pdPASS) DBG("failed to create hop task\n");

	if (xTaskCreatePinnedToCore([](void *_) {
		while (1) {
			if (!hopPaused && !passiveMode) {
				xSemaphoreTake(apsMutex, portMAX_DELAY);
				unsigned long now = millis();
				vector<Mac> targets, allActive;
				for (auto &ap : APs) {
					if (ap.ignore) continue;
					if (ap.channel != channels[channelIndex]) continue;
					allActive.push_back(ap.bssid);
					if (now - ap.lastProbed < PROBE_COOLDOWN_MS) continue;
					targets.push_back(ap.bssid);
				}
				xSemaphoreGive(apsMutex);

				for (auto &bssid : targets) {
					if (hopPaused) break;
					float apScore = 0;
					int staCount = 0;
					bool sentAny = false;
					for (int i = 0; i < PROBE_BURST_COUNT; i++) {
						xSemaphoreTake(apsMutex, portMAX_DELAY);
						AP_Info *ap = findAP(bssid);
						bool skip = !ap || ap->ignore || ap->channel != channels[channelIndex];
						if (!skip) {
							sendProbe(ap);
							apScore = ap->score;
							staCount = (int)ap->STAs.size();
							sentAny = true;
						}
						xSemaphoreGive(apsMutex);
						if (skip) break;
						if (i < PROBE_BURST_COUNT - 1) delay(PROBE_BURST_GAP_MS);
					}
					if (sentAny) {
						xSemaphoreTake(apsMutex, portMAX_DELAY);
						AP_Info *ap = findAP(bssid);
						if (ap) ap->lastProbed = millis();
						xSemaphoreGive(apsMutex);
						hopSched::graceUntil = millis() + sessionGraceMs(apScore, staCount);
						DBG("probe: sent x%d, ch%d grace extended %lums\n", PROBE_BURST_COUNT, channels[channelIndex], hopSched::graceUntil - millis());
					}
				}

				if (!hopSched::forceHopPending && !allActive.empty()) {
					xSemaphoreTake(apsMutex, portMAX_DELAY);
					bool allProbed = true;
					for (auto &bssid : allActive) {
						AP_Info *ap = findAP(bssid);
						if (!ap || ap->lastProbed < hopSched::channelEnteredAt) { allProbed = false; break; }
					}
					xSemaphoreGive(apsMutex);

					if (allProbed && hopSched::finalProbeAt == 0) {
						DBG("probe: all %d APs on ch%d probed, sending final round\n", (int)allActive.size(), channels[channelIndex]);
						for (auto &bssid : allActive) {
							if (hopPaused) break;
							bool sentAny = false;
							for (int i = 0; i < PROBE_BURST_COUNT; i++) {
								xSemaphoreTake(apsMutex, portMAX_DELAY);
								AP_Info *ap = findAP(bssid);
								bool skip = !ap || ap->ignore || ap->channel != channels[channelIndex];
								if (!skip) { sendProbe(ap); sentAny = true; }
								xSemaphoreGive(apsMutex);
								if (skip) break;
								if (i < PROBE_BURST_COUNT - 1) delay(PROBE_BURST_GAP_MS);
							}
							if (sentAny) {
								xSemaphoreTake(apsMutex, portMAX_DELAY);
								AP_Info *ap = findAP(bssid);
								if (ap) ap->lastProbed = millis();
								xSemaphoreGive(apsMutex);
							}
						}
						hopSched::finalProbeAt = millis();
					} else if (allProbed && hopSched::finalProbeAt != 0 && millis() - hopSched::finalProbeAt >= 2000) {
						xSemaphoreTake(apsMutex, portMAX_DELAY);
						for (auto &bssid : allActive) {
							AP_Info *ap = findAP(bssid);
							if (!ap) continue;
							ap->fakeHotCount++;
							if (ap->score < hopSched::hotApThreshold * 0.5f) {
								ap->score *= 0.8f;
								DBG("probe: %s unresponsive after final round, score reduced\n", formatMac(bssid));
							}
						}
						xSemaphoreGive(apsMutex);
						hopSched::forceHopPending = true;
						DBG("probe: ch%d exhausted, forcing hop\n", channels[channelIndex]);
					}
				}
			}
			delay(PROBE_INTERVAL_MS);
		}
	}, "probe", 1800, NULL, 2, NULL, 0) != pdPASS) DBG("failed to create probe task\n");
}
