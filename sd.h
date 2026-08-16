#pragma once
#include "Arduino.h"
#include "log.h"
#include "driver/spi_common.h"
#include "esp_vfs_fat.h"
#include "dirent.h"
#include "sys/stat.h"
#include "unistd.h"
#include "hccapx.h"
#include "settings.h"

bool haveSD = false;
unsigned long handshakesSaved = 0, pmkidsSaved = 0;

struct CaptureItem { uint8_t *payload; uint32_t len; uint64_t ts_us; };
QueueHandle_t sdCaptureQueue;

#define SD_FLUSH_MS 500
#define SD_PROBE_MS 3000

SemaphoreHandle_t sdMutex;
sdmmc_card_t *sdCard = nullptr;
FILE *capFile = nullptr;
unsigned long capLastFlush = 0;

void sanitizeFilenamePart(const char *in, char *out, size_t outSz) {
	size_t j = 0;
	for (size_t i = 0; in[i] && j < outSz - 1; i++) {
		char c = in[i];
		out[j++] = (isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_';
	}
	out[j] = 0;
}

void ensureDir(const char *path) {
	struct stat st;
	if (stat(path, &st) == 0) return;
	if (mkdir(path, 0777) != 0 && errno != EEXIST) {
		DBG("mkdir failed: %d\n", errno);
	}
}

void writePcapPacket(FILE *f, const uint8_t *payload, uint32_t len, uint64_t ts_us) {
	uint8_t hdr[16] = {0};
	uint32_t ts_sec = (uint32_t)(ts_us / 1000000ULL);
	uint32_t ts_usec = (uint32_t)(ts_us % 1000000ULL);
	uint32_t caplen = len, origlen = len;
	memcpy(hdr + 0, &ts_sec, 4);
	memcpy(hdr + 4, &ts_usec, 4);
	memcpy(hdr + 8, &caplen, 4);
	memcpy(hdr + 12, &origlen, 4);
	fwrite(hdr, 1, 16, f);
	fwrite(payload, 1, len, f);
}

bool trySdMountQuickLocked() {
	spi_bus_config_t bus = {
		.mosi_io_num = 23,
		.miso_io_num = 19,
		.sclk_io_num = 18,
		.quadwp_io_num = -1,
		.quadhd_io_num = -1,
		.max_transfer_sz = 4096,
	};

	sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
	slot.gpio_cs = (gpio_num_t)5;
	slot.host_id = SPI2_HOST;

	sdmmc_host_t host = SDSPI_HOST_DEFAULT();
	host.max_freq_khz = 400;

	esp_vfs_fat_sdmmc_mount_config_t mount = {
		.format_if_mount_failed = false,
		.max_files = 4,
		.allocation_unit_size = 16 * 1024,
	};

	spi_bus_initialize(SPI2_HOST, &bus, SDSPI_DEFAULT_DMA);
	if (esp_vfs_fat_sdspi_mount("/sd", &host, &slot, &mount, &sdCard) == ESP_OK) {
		uint64_t cardSize = (uint64_t)sdCard->csd.capacity * sdCard->csd.sector_size / (1024 * 1024);
		DBG("SD Card Found (quick probe), Size: %lluMB @ 400kHz\n", cardSize);
		return true;
	}
	if (sdCard) { esp_vfs_fat_sdcard_unmount("/sd", sdCard); sdCard = nullptr; }
	spi_bus_free(SPI2_HOST);
	return false;
}

bool trySdMountLocked() {
	spi_bus_config_t bus = {
		.mosi_io_num = 23,
		.miso_io_num = 19,
		.sclk_io_num = 18,
		.quadwp_io_num = -1,
		.quadhd_io_num = -1,
		.max_transfer_sz = 4096,
	};

	sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
	slot.gpio_cs = (gpio_num_t)5;
	slot.host_id = SPI2_HOST;

	sdmmc_host_t host = SDSPI_HOST_DEFAULT();

	esp_vfs_fat_sdmmc_mount_config_t mount = {
		.format_if_mount_failed = false,
		.max_files = 4,
		.allocation_unit_size = 16 * 1024,
	};

	static const int freqs[] = { 20000, 10000, 5000, 1000, 400 };
	for (int freq : freqs) {
		host.max_freq_khz = freq;
		spi_bus_initialize(SPI2_HOST, &bus, SDSPI_DEFAULT_DMA);
		if (esp_vfs_fat_sdspi_mount("/sd", &host, &slot, &mount, &sdCard) == ESP_OK) {
			uint64_t cardSize = (uint64_t)sdCard->csd.capacity * sdCard->csd.sector_size / (1024 * 1024);
			DBG("SD Card Found, Size: %lluMB @ %dkHz\n", cardSize, host.max_freq_khz);
			return true;
		}
		if (sdCard) { esp_vfs_fat_sdcard_unmount("/sd", sdCard); sdCard = nullptr; }
		spi_bus_free(SPI2_HOST);
	}
	return false;
}

void unmountSdLocked(bool isError = true) {
	if (!haveSD) return;
	if (capFile) { fclose(capFile); capFile = nullptr; }
	if (sdCard) { esp_vfs_fat_sdcard_unmount("/sd", sdCard); sdCard = nullptr; }
	spi_bus_free(SPI2_HOST);
	haveSD = false;
	if (isError) logBoth(PAL_RED, "SD card error, unmounted");
	else logBoth(PAL_ORANGE, "SD disabled, unmounted");
	DBG("SD unmounted\n");
}

bool sdWriteFailedLocked(FILE *f) {
	if (!f || ferror(f)) {
		DBG("SD write error, dismounting\n");
		unmountSdLocked();
		return true;
	}
	return false;
}

void openCaptureFileLocked() {
	ensureDir("/sd/captures");
	char path[64];
	int n = 0;
	do { snprintf(path, sizeof(path), "/sd/captures/capture_%d.pcap", n++); } while (access(path, F_OK) == 0);
	capFile = fopen(path, "wb");
	if (!capFile) {
		DBG("capture open failed: %s errno:%d\n", path, errno);
		unmountSdLocked();
		return;
	}
	static const uint8_t pcapHdr[24] = {
		0xD4, 0xC3, 0xB2, 0xA1,
		0x02, 0x00,
		0x04, 0x00,
		0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00,
		0xFF, 0xFF, 0x00, 0x00,
		0x69, 0x00, 0x00, 0x00,
	};
	fwrite(pcapHdr, 1, 24, capFile);
	fflush(capFile);
	if (sdWriteFailedLocked(capFile)) return;
	capLastFlush = millis();
	DBG("capture started: %s\n", path);
}

void closeCaptureFileLocked() {
	if (!capFile) return;
	fflush(capFile);
	fsync(fileno(capFile));
	fclose(capFile);
	capFile = nullptr;
	DBG("capture stopped\n");
}

void toggleCapture() {
	xSemaphoreTake(sdMutex, portMAX_DELAY);
	if (captureEnabled && haveSD) { if (!capFile) openCaptureFileLocked(); }
	else if (capFile) closeCaptureFileLocked();
	xSemaphoreGive(sdMutex);
}

void writeRawCapture(const uint8_t *payload, uint32_t len, uint64_t ts_us) {
	if (!captureEnabled) return;
	xSemaphoreTake(sdMutex, portMAX_DELAY);
	if (haveSD && capFile) {
		writePcapPacket(capFile, payload, len, ts_us);
		if (!sdWriteFailedLocked(capFile)) {
			unsigned long now = millis();
			if (now - capLastFlush >= SD_FLUSH_MS) {
				fflush(capFile);
				capLastFlush = now;
				sdWriteFailedLocked(capFile);
			}
		}
	}
	xSemaphoreGive(sdMutex);
}

void queueRawCapture(const uint8_t *payload, uint32_t len, uint64_t ts_us) {
	if (!captureEnabled || !haveSD) return;
	CaptureItem *item = new CaptureItem();
	item->payload = (uint8_t*)malloc(len);
	if (!item->payload) { delete item; return; }
	memcpy(item->payload, payload, len);
	item->len = len;
	item->ts_us = ts_us;
	if (!sdCaptureQueue || xQueueSend(sdCaptureQueue, &item, 0) != pdTRUE) {
		free(item->payload);
		delete item;
	}
}

void applySdDisabled() {
	if (!sdDisabled) return;
	xSemaphoreTake(sdMutex, portMAX_DELAY);
	unmountSdLocked(false);
	xSemaphoreGive(sdMutex);
}

void init_sd() {
	sdMutex = xSemaphoreCreateMutex();

	xSemaphoreTake(sdMutex, portMAX_DELAY);
	haveSD = sdDisabled ? false : trySdMountLocked();
	if (!haveSD) DBG("No SD Card!\n");
	xSemaphoreGive(sdMutex);

	sdDumpQueue = xQueueCreate(8, sizeof(HandshakeDump*));
	sdPmkidQueue = xQueueCreate(8, sizeof(PmkidDump*));
	sdCaptureQueue = xQueueCreate(128, sizeof(CaptureItem*));

	if (haveSD && captureEnabled) {
		xSemaphoreTake(sdMutex, portMAX_DELAY);
		openCaptureFileLocked();
		xSemaphoreGive(sdMutex);
	}

	xTaskCreatePinnedToCore([](void *_) {
		static unsigned long lastProbeAttempt = 0;
		while (1) {
			if (specPauseTasks) { delay(50); continue; }

			// Blocking wait on the highest-volume, most latency-sensitive queue.
			// Anything queued here gets handled almost immediately; the 200ms
			// timeout just caps how long dump/pmkid/probe can be starved.
			CaptureItem *capItem;
			if (xQueueReceive(sdCaptureQueue, &capItem, pdMS_TO_TICKS(200)) == pdTRUE) {
				writeRawCapture(capItem->payload, capItem->len, capItem->ts_us);
				free(capItem->payload);
				delete capItem;
			}

			// Drain fully non-blocking -- these are rare/bursty (one item per
			// captured handshake/PMKID), never worth blocking capture on.
			HandshakeDump *dump;
			while (xQueueReceive(sdDumpQueue, &dump, 0) == pdTRUE) {
				DBG("sdDumpQueue dequeued, depth:%d\n", (int)uxQueueMessagesWaiting(sdDumpQueue));

				xSemaphoreTake(sdMutex, portMAX_DELAY);
				if (!haveSD) {
					DBG("no SD, dropping handshake dump for %s\n", dump->apName);
					xSemaphoreGive(sdMutex);
					delete dump;
					continue;
				}

				char ssidSafe[33];
				sanitizeFilenamePart(dump->apName[0] ? dump->apName : formatMac(dump->apMac), ssidSafe, sizeof(ssidSafe));
				char apMacSafe[18];
				sanitizeFilenamePart(formatMac(dump->apMac), apMacSafe, sizeof(apMacSafe));
				char staSafe[18];
				sanitizeFilenamePart(formatMac(dump->staMac), staSafe, sizeof(staSafe));

				ensureDir("/sd/captures");
				char apDir[96];
				snprintf(apDir, sizeof(apDir), "/sd/captures/%s_%s", ssidSafe, apMacSafe);
				ensureDir(apDir);

				char basePath[176];
				int n = 0;
				char pcapPath[192], hcPath[192];
				do {
					if (n == 0) snprintf(basePath, sizeof(basePath), "%s/%s_%s", apDir, staSafe, dump->pairLabel);
					else snprintf(basePath, sizeof(basePath), "%s/%s_%s_%d", apDir, staSafe, dump->pairLabel, n);
					snprintf(pcapPath, sizeof(pcapPath), "%s.pcap", basePath);
					n++;
				} while (access(pcapPath, F_OK) == 0);
				snprintf(hcPath, sizeof(hcPath), "%s.hc22000", basePath);
				DBG("writing pcap: %s\n", pcapPath);

				FILE *f = fopen(pcapPath, "wb");
				if (!f) {
					DBG("pcap open failed: %s errno:%d\n", pcapPath, errno);
					unmountSdLocked();
					xSemaphoreGive(sdMutex);
					delete dump;
					continue;
				}

				static const uint8_t pcapHdr[24] = {
					0xD4, 0xC3, 0xB2, 0xA1,
					0x02, 0x00,
					0x04, 0x00,
					0x00, 0x00, 0x00, 0x00,
					0x00, 0x00, 0x00, 0x00,
					0xFF, 0xFF, 0x00, 0x00,
					0x69, 0x00, 0x00, 0x00,
				};
				fwrite(pcapHdr, 1, 24, f);

				if (!dump->beacon.empty()) writePcapPacket(f, dump->beacon.data(), (uint32_t)dump->beacon.size(), dump->t_beacon);
				if (!dump->authReq.empty()) writePcapPacket(f, dump->authReq.data(), (uint32_t)dump->authReq.size(), dump->t_authReq);
				if (!dump->authResp.empty()) writePcapPacket(f, dump->authResp.data(), (uint32_t)dump->authResp.size(), dump->t_authResp);
				if (!dump->a1.empty()) writePcapPacket(f, dump->a1.data(), (uint32_t)dump->a1.size(), dump->t_a1);
				if (!dump->a2.empty()) writePcapPacket(f, dump->a2.data(), (uint32_t)dump->a2.size(), dump->t_a2);
				if (!dump->a3.empty()) writePcapPacket(f, dump->a3.data(), (uint32_t)dump->a3.size(), dump->t_a3);
				if (!dump->a4.empty()) writePcapPacket(f, dump->a4.data(), (uint32_t)dump->a4.size(), dump->t_a4);
				if (!dump->assocReq.empty()) writePcapPacket(f, dump->assocReq.data(), (uint32_t)dump->assocReq.size(), dump->t_assocReq);
				if (!dump->assocResp.empty()) writePcapPacket(f, dump->assocResp.data(), (uint32_t)dump->assocResp.size(), dump->t_assocResp);
				if (!dump->m1.empty()) writePcapPacket(f, dump->m1.data(), (uint32_t)dump->m1.size(), dump->t_m1);
				if (!dump->m2.empty()) writePcapPacket(f, dump->m2.data(), (uint32_t)dump->m2.size(), dump->t_m2);
				if (!dump->m3.empty()) writePcapPacket(f, dump->m3.data(), (uint32_t)dump->m3.size(), dump->t_m3);

				fflush(f);
				fsync(fileno(f));
				if (sdWriteFailedLocked(f)) {
					// sdWriteFailedLocked() already called unmountSdLocked(), which does
					// f_mount(NULL,...) and frees the FATFS volume state. fclose(f) here
					// would route through FATFS's f_close() and touch that just-freed
					// state (use-after-free) -- the handle is moot anyway, drop it.
					xSemaphoreGive(sdMutex);
					delete dump;
					continue;
				}
				fclose(f);

				DBG("writing hc22000: %s\n", hcPath);
				FILE *hf = fopen(hcPath, "w");
				int hcLines = 0;
				if (hf) {
					hcLines = writeHc22000(hf, dump);
					fflush(hf);
					fsync(fileno(hf));
					if (sdWriteFailedLocked(hf)) {
						// see note above: sdWriteFailedLocked() already unmounted the
						// card, fclose(hf) here would touch the freed FATFS volume state
						xSemaphoreGive(sdMutex);
						delete dump;
						continue;
					}
					fclose(hf);
					if (hcLines == 0) { remove(hcPath); DBG("hc22000 empty, removed: %s\n", hcPath); }
				} else {
					DBG("hc22000 open failed: %s errno:%d\n", hcPath, errno);
					unmountSdLocked();
				}

				xSemaphoreGive(sdMutex);

				if (hcLines > 0) handshakesSaved++;
				logBoth(PAL_WHITE, "Saved %s.pcap (%d hash%s)", dump->pairLabel, hcLines, hcLines == 1 ? "" : "es");
				delete dump;
			}

			PmkidDump *pdump;
			while (xQueueReceive(sdPmkidQueue, &pdump, 0) == pdTRUE) {
				DBG("sdPmkidQueue dequeued, depth:%d\n", (int)uxQueueMessagesWaiting(sdPmkidQueue));

				xSemaphoreTake(sdMutex, portMAX_DELAY);
				if (!haveSD) {
					DBG("no SD, dropping pmkid for %s\n", pdump->apName);
					xSemaphoreGive(sdMutex);
					delete pdump;
					continue;
				}

				char ssidSafe[33];
				sanitizeFilenamePart(pdump->apName[0] ? pdump->apName : formatMac(pdump->apMac), ssidSafe, sizeof(ssidSafe));
				char apMacSafe[18];
				sanitizeFilenamePart(formatMac(pdump->apMac), apMacSafe, sizeof(apMacSafe));
				char staSafe[18];
				sanitizeFilenamePart(formatMac(pdump->staMac), staSafe, sizeof(staSafe));

				ensureDir("/sd/captures");
				char apDir[96];
				snprintf(apDir, sizeof(apDir), "/sd/captures/%s_%s", ssidSafe, apMacSafe);
				ensureDir(apDir);

				char pmkidPath[176];
				snprintf(pmkidPath, sizeof(pmkidPath), "%s/%s_pmkid.hc22000", apDir, staSafe);
				DBG("writing pmkid: %s\n", pmkidPath);

				FILE *f = fopen(pmkidPath, "a");
				if (!f) {
					DBG("pmkid open failed: %s errno:%d\n", pmkidPath, errno);
					unmountSdLocked();
					xSemaphoreGive(sdMutex);
					delete pdump;
					continue;
				}
				writePmkidLine(f, pdump->apMac, pdump->staMac, pdump->beacon, pdump->pmkid);
				fflush(f);
				fsync(fileno(f));
				if (sdWriteFailedLocked(f)) {
					// see note above: sdWriteFailedLocked() already unmounted the
					// card, fclose(f) here would touch the freed FATFS volume state
					xSemaphoreGive(sdMutex);
					delete pdump;
					continue;
				}
				fclose(f);

				xSemaphoreGive(sdMutex);

				pmkidsSaved++;
				logBoth(PAL_WHITE, "Saved PMKID: %s", staSafe);
				delete pdump;
			}

			// Reconnect probe, same SD_PROBE_MS cadence as before, just
			// piggybacked on this task's loop instead of its own.
			unsigned long now = millis();
			if (!haveSD && !sdDisabled && now - lastProbeAttempt >= SD_PROBE_MS) {
				lastProbeAttempt = now;
				xSemaphoreTake(sdMutex, portMAX_DELAY);
				if (!haveSD && trySdMountQuickLocked()) {
					haveSD = true;
					logBoth(PAL_GREEN, "SD card inserted");
					if (captureEnabled) openCaptureFileLocked();
				}
				xSemaphoreGive(sdMutex);
			}
		}
	}, "sd worker", 4600, NULL, 2, NULL, 1);
}
