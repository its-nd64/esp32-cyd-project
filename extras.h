#pragma once
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_mac.h"
#include "lwip/pbuf.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "display.h"
#include "lan_clients.h"
#include "settings.h"
#include "whitelist.h"
#include "sd.h"

extern esp_netif_t *esp_netif;

extern uint8_t gateway_ip[4];
extern uint8_t gateway_ipv6[16];
extern uint8_t gateway_mac[6];

extern uint8_t self_mac[6];
extern uint8_t self_mac_v6[16];
extern uint8_t broadcast_mac[6];

extern uint16_t gateway_lifetime;
extern bool got_gateway;

static void extrasNetInit();

void sendArpRequest(const uint8_t targetIp[4]) {
	struct pbuf *pbuf = pbuf_alloc(PBUF_RAW, 14 + 28, PBUF_RAM);
	if (!pbuf) return;
	uint8_t *buf = (uint8_t *)pbuf->payload;

	memcpy(buf, broadcast_mac, 6);
	memcpy(buf + 6, self_mac, 6);
	buf[12] = 0x08;
	buf[13] = 0x06;

	uint8_t *arp = buf + 14;
	arp[0] = 0x00; arp[1] = 0x01;
	arp[2] = 0x08; arp[3] = 0x00;
	arp[4] = 6;
	arp[5] = 4;
	arp[6] = 0x00; arp[7] = 0x01;
	memcpy(arp + 8, self_mac, 6);
	memcpy(arp + 14, lanSelfIp, 4);
	memset(arp + 18, 0, 6);
	memcpy(arp + 24, targetIp, 4);

	esp_netif_transmit_wrap(esp_netif, pbuf->payload, pbuf->len, pbuf);
	pbuf_free(pbuf);
}

static void extrasHeapLog(const char *tag) {
	printf("%s: heap free=%u min=%u largest=%u\n", tag, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
}

static esp_err_t extrasChk(const char *what, esp_err_t e) {
	printf("%s=0x%X\n", what, (unsigned)e);
	return e;
}

static volatile uint32_t extrasAllocFailCount = 0;
static volatile size_t extrasAllocFailSize = 0;
static volatile uint32_t extrasAllocFailCaps = 0;
static const char * volatile extrasAllocFailFunc = nullptr;
static uint32_t extrasAllocFailReported = 0;

static void extrasAllocFailed(size_t size, uint32_t caps, const char *func) {
	extrasAllocFailSize = size;
	extrasAllocFailCaps = caps;
	extrasAllocFailFunc = func;
	extrasAllocFailCount = extrasAllocFailCount + 1;
}

static void extrasAllocReport() {
	uint32_t c = extrasAllocFailCount;
	if (c == extrasAllocFailReported) return;
	extrasAllocFailReported = c;
	const char *f = extrasAllocFailFunc;
	printf("ALLOC FAIL count=%u last size=%u caps=0x%X func=%s\n", (unsigned)c, (unsigned)extrasAllocFailSize, (unsigned)extrasAllocFailCaps, f ? f : "?");
	extrasHeapLog("alloc fail");
}

static volatile bool extrasDiscFlag = false;
static bool extrasWifiReady = false;
static int extrasCycleCount = 0;

static bool extrasWaitDisconnected(uint32_t timeoutMs) {
	uint32_t waited = 0;
	while (!extrasDiscFlag && waited < timeoutMs) {
		vTaskDelay(pdMS_TO_TICKS(10));
		waited += 10;
	}
	return extrasDiscFlag;
}

void startSnifferWifi() {
	esp_event_loop_create_default();

	if (!extrasWifiReady) {
		heap_caps_register_failed_alloc_callback(extrasAllocFailed);
		extrasNetInit();
		wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
		cfg.nvs_enable = false;
		cfg.static_rx_buf_num = 6;
		cfg.dynamic_rx_buf_num = 16;
		cfg.ampdu_rx_enable = 0;
		extrasHeapLog("startSnifferWifi before init");
		esp_err_t err = extrasChk("startSnifferWifi: init", esp_wifi_init(&cfg));
		if (err == ESP_OK) err = extrasChk("startSnifferWifi: set_storage", esp_wifi_set_storage(WIFI_STORAGE_RAM));
		if (err == ESP_OK) err = extrasChk("startSnifferWifi: set_mode", esp_wifi_set_mode(WIFI_MODE_STA));
		if (err == ESP_OK) err = extrasChk("startSnifferWifi: start", esp_wifi_start());
		extrasWifiReady = err == ESP_OK;
		if (!extrasWifiReady) {
			kbLogAdd("WiFi init failed");
			return;
		}
	}

	applyHt40();

	extrasChk("startSnifferWifi: set_rx_cb", esp_wifi_set_promiscuous_rx_cb(onPacket));

	wifi_promiscuous_filter_t filter;
	filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA | WIFI_PROMIS_FILTER_MASK_CTRL;
	extrasChk("startSnifferWifi: set_filter", esp_wifi_set_promiscuous_filter(&filter));

	filter.filter_mask = WIFI_PROMIS_CTRL_FILTER_MASK_BA;
	extrasChk("startSnifferWifi: set_ctrl_filter", esp_wifi_set_promiscuous_ctrl_filter(&filter));

	bool nowOn = false;
	extrasChk("startSnifferWifi: set_promiscuous", esp_wifi_set_promiscuous(true));
	esp_wifi_get_promiscuous(&nowOn);
	printf("startSnifferWifi: promiscuous now=%d\n", nowOn);

	kbLogAdd("Sniffer resumed");
}

#define EXTRAS_TAP_SLACK 25

static_assert(sizeof(Mac) == 6, "Mac is not 6 bytes -- fix the memcpy in extrasConnectToAp()");

static bool extrasWasHopPaused = false;

static bool extrasApsListWasHopPaused = false;

#define AP_TARGET_MAX 32
Mac apTargetList[AP_TARGET_MAX];
uint8_t apTargetCount = 0;

bool isApTarget(const Mac &mac) {
	for (uint8_t i = 0; i < apTargetCount; i++) if (apTargetList[i] == mac) return true;
	return false;
}

void apTargetToggle(const Mac &mac) {
	for (uint8_t i = 0; i < apTargetCount; i++) {
		if (apTargetList[i] == mac) {
			for (uint8_t j = i; j < apTargetCount - 1; j++) apTargetList[j] = apTargetList[j + 1];
			apTargetCount--;
			return;
		}
	}
	if (apTargetCount < AP_TARGET_MAX) apTargetList[apTargetCount++] = mac;
}

void (*apTargetAction)(AP_Info *) = nullptr;

void apTargetRunAction() {
	if (!apTargetAction) return;
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	for (uint8_t i = 0; i < apTargetCount; i++) {
		for (auto &ap : APs) {
			if (ap.bssid == apTargetList[i]) {
				apTargetAction(&ap);
				break;
			}
		}
	}
	xSemaphoreGive(apsMutex);
}

bool extrasApAt(int idx, Mac &outMac, char *outSsid, size_t ssidLen, uint8_t &outChannel, Encryption &outEnc) {
	bool found = false;
	xSemaphoreTake(apsMutex, portMAX_DELAY);
	int i = 0;
	for (auto &ap : APs) {
		if (i++ == idx) {
			outMac = ap.bssid;
			strncpy(outSsid, ap.ssid, ssidLen - 1);
			outSsid[ssidLen - 1] = 0;
			outChannel = ap.channel;
			outEnc = ap.enc;
			found = true;
			break;
		}
	}
	xSemaphoreGive(apsMutex);
	return found;
}

#define APCRED_NVS_NS "apcreds"

void apCredKey(const Mac &mac, char *out) {
	snprintf(out, 13, "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

bool loadApPassword(const Mac &mac, char *outPw, size_t pwLen) {
	nvs_handle_t h;
	if (nvs_open(APCRED_NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
	char key[13];
	apCredKey(mac, key);
	size_t len = pwLen;
	esp_err_t err = nvs_get_str(h, key, outPw, &len);
	nvs_close(h);
	return err == ESP_OK;
}

void saveApPassword(const Mac &mac, const char *pw) {
	if (!pw[0]) return;
	nvs_handle_t h;
	if (nvs_open(APCRED_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
	char key[13];
	apCredKey(mac, key);
	esp_err_t err = nvs_set_str(h, key, pw);
	if (err == ESP_OK) nvs_commit(h);
	nvs_close(h);
}

void forgetApPassword(const Mac &mac) {
	nvs_handle_t h;
	if (nvs_open(APCRED_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
	char key[13];
	apCredKey(mac, key);
	nvs_erase_key(h, key);
	nvs_commit(h);
	nvs_close(h);
}

const char* wifiDisconnectReasonStr(int reason) {
	switch (reason) {
		case 2: return "auth expired";
		case 15: return "handshake timeout (likely wrong password)";
		case 23: return "802.1X auth failed";
		case 200: return "beacon timeout (AP out of range)";
		case 201: return "AP not found";
		case 202: return "auth failed";
		case 203: return "assoc failed";
		case 204: return "handshake timeout";
		case 205: return "connection failed";
		default: return "see reason code";
	}
}

static void extrasClearLan() {
	if (lanMutex) xSemaphoreTake(lanMutex, portMAX_DELAY);
	lanClientCount = 0;
	lanSelfKnown = false;
	lanGatewayKnown = false;
	if (lanMutex) xSemaphoreGive(lanMutex);
	lanScanning = false;
}

static void extrasWifiEventHandler(void *arg, esp_event_base_t base, int32_t id, void *data) {
	if (base == WIFI_EVENT) {
		if (id == WIFI_EVENT_STA_CONNECTED) {
			printf("evt: connected\n");
			extrasHeapLog("evt connected");
			sdProbeSuspended = false;
			if (extrasConnState == EXTRAS_CONN_CONNECTING) {
				extrasConnState = EXTRAS_CONN_CONNECTED;
				saveApPassword(extrasConnMac, extrasApPassword);
				kbLogAdd("L2 associated + authenticated");

				hopPaused = true;
				esp_wifi_set_channel(extrasConnChannel, WIFI_SECOND_CHAN_NONE);

				esp_wifi_set_promiscuous_rx_cb(onPacket);
				wifi_promiscuous_filter_t filter;
				filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA | WIFI_PROMIS_FILTER_MASK_CTRL;
				esp_wifi_set_promiscuous_filter(&filter);
				filter.filter_mask = WIFI_PROMIS_CTRL_FILTER_MASK_BA;
				esp_wifi_set_promiscuous_ctrl_filter(&filter);
				esp_wifi_set_promiscuous(true);

				display_draw();
			}
		} else if (id == WIFI_EVENT_STA_DISCONNECTED) {
			extrasDiscFlag = true;
			wifi_event_sta_disconnected_t *dEvt = (wifi_event_sta_disconnected_t *)data;
			printf("evt: disconnected reason=%d\n", dEvt ? (int)dEvt->reason : -1);
			extrasHeapLog("evt disconnected");
			sdProbeSuspended = false;
			if (extrasConnState != EXTRAS_CONN_IDLE) {
				wifi_event_sta_disconnected_t *evt = (wifi_event_sta_disconnected_t *)data;
				int reason = evt ? evt->reason : -1;
				char buf[KB_LOG_LINE_MAX];
				snprintf(buf, sizeof(buf), "Disconnected: %s (%d)", wifiDisconnectReasonStr(reason), reason);
				kbLogAdd(buf);
				extrasClearLan();
				got_gateway = false;
				gateway_lifetime = 0;
				memset(gateway_ip, 0, 4);
				memset(gateway_mac, 0, 6);
				extrasConnIp[0] = 0;
				extrasConnChannel = 0;
				extrasConnState = EXTRAS_CONN_IDLE;
				display_draw();
			}
		}
	} else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
		if (extrasConnState == EXTRAS_CONN_CONNECTED) {
			ip_event_got_ip_t *evt = (ip_event_got_ip_t *)data;
			char buf[KB_LOG_LINE_MAX];
			snprintf(buf, sizeof(buf), "Got IP " IPSTR, IP2STR(&evt->ip_info.ip));
			kbLogAdd(buf);
			snprintf(extrasConnIp, sizeof(extrasConnIp), IPSTR, IP2STR(&evt->ip_info.ip));
			memcpy(gateway_ip, &evt->ip_info.gw, 4);
			extrasKeyboardOpen = false;
			extrasKbBuffer[0] = 0;
			extrasKbLen = 0;
			extrasKbShift = false;
			extrasKbSymbols = false;
			display_draw();

            start2();
		}
	}
}

static void extrasNetInit() {
	static bool ready = false;
	if (ready) return;
	esp_netif_init();
	esp_event_loop_create_default();
	esp_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
	if (!esp_netif) esp_netif = esp_netif_create_default_wifi_sta();
	esp_read_mac(self_mac, ESP_MAC_WIFI_STA);
	memset(broadcast_mac, 0xFF, 6);
	self_mac_v6[0] = 0xFE;
	self_mac_v6[1] = 0x80;
	memset(self_mac_v6 + 2, 0, 6);
	self_mac_v6[8] = self_mac[0] ^ 0x02;
	self_mac_v6[9] = self_mac[1];
	self_mac_v6[10] = self_mac[2];
	self_mac_v6[11] = 0xFF;
	self_mac_v6[12] = 0xFE;
	self_mac_v6[13] = self_mac[3];
	self_mac_v6[14] = self_mac[4];
	self_mac_v6[15] = self_mac[5];
	got_gateway = false;
	gateway_lifetime = 0;
	esp_err_t e1 = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, extrasWifiEventHandler, NULL);
	esp_err_t e2 = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, extrasWifiEventHandler, NULL);
	ready = e1 == ESP_OK && e2 == ESP_OK;
	if (!ready) kbLogAdd("Event handler register failed");
}

void extrasConnectToAp(const Mac &bssid, const char *ssid, uint8_t channel) {
	bool sniffing = true;
	esp_wifi_get_promiscuous(&sniffing);
	if (sniffing) extrasWasHopPaused = hopPaused;
	hopPaused = true;
	vTaskDelay(pdMS_TO_TICKS(50));

	extrasCycleCount++;
	printf("extrasConnectToAp: cycle=%d\n", extrasCycleCount);
	sdProbeSuspended = true;
	extrasHeapLog("extrasConnectToAp start");
	extrasChk("extrasConnectToAp: promiscuous_off", esp_wifi_set_promiscuous(false));
	wifi_promiscuous_filter_t resetFilter;
	resetFilter.filter_mask = WIFI_PROMIS_FILTER_MASK_ALL;
	extrasChk("extrasConnectToAp: reset_filter", esp_wifi_set_promiscuous_filter(&resetFilter));
	resetFilter.filter_mask = WIFI_PROMIS_CTRL_FILTER_MASK_ALL;
	extrasChk("extrasConnectToAp: reset_ctrl_filter", esp_wifi_set_promiscuous_ctrl_filter(&resetFilter));

	extrasNetInit();

	wifi_ap_record_t rec;
	if (esp_wifi_sta_get_ap_info(&rec) == ESP_OK) {
		extrasDiscFlag = false;
		if (extrasChk("extrasConnectToAp: disconnect", esp_wifi_disconnect()) == ESP_OK) {
			printf("extrasConnectToAp: disc event=%d\n", extrasWaitDisconnected(2000));
		}
	}

	wifi_config_t conf = {};
	conf.sta.pmf_cfg.capable = true;
	conf.sta.pmf_cfg.required = false;
	conf.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
	conf.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
	conf.sta.failure_retry_cnt = 5;
	strncpy((char *)conf.sta.ssid, ssid, sizeof(conf.sta.ssid) - 1);

	memcpy(conf.sta.bssid, bssid.data(), 6);
	conf.sta.bssid_set = true;
	conf.sta.channel = channel;

	size_t pwLen = strnlen(extrasApPassword, sizeof(conf.sta.password) - 1);
	memcpy(conf.sta.password, extrasApPassword, pwLen);
	conf.sta.password[pwLen] = 0;

	extrasConnMac = bssid;
	snprintf(extrasConnSsid, sizeof(extrasConnSsid), "%s", ssid);
	extrasConnIp[0] = 0;
	extrasConnChannel = channel;
	extrasConnState = EXTRAS_CONN_CONNECTING;

	esp_err_t err = extrasChk("extrasConnectToAp: set_bandwidth", esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));
	if (err == ESP_OK) err = extrasChk("extrasConnectToAp: set_channel", esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE));
	if (err == ESP_OK) err = extrasChk("extrasConnectToAp: set_config", esp_wifi_set_config(WIFI_IF_STA, &conf));
	if (err == ESP_OK) err = extrasChk("extrasConnectToAp: set_ps", esp_wifi_set_ps(WIFI_PS_NONE));
	if (err == ESP_OK) err = extrasChk("extrasConnectToAp: connect", esp_wifi_connect());
	if (err != ESP_OK) {
		kbLogAdd(esp_err_to_name(err));
		extrasConnState = EXTRAS_CONN_IDLE;
		sdProbeSuspended = false;
	}
}

void extrasDisconnectAp() {
	loop1lActive = false;
	loop2lActive = false;
	loop3lActive = false;
	loop4lActive = false;
	loop5lActive = false;
	loop6lActive = false;
	loop7lActive = false;
	extrasClearLan();
	got_gateway = false;
	gateway_lifetime = 0;
	memset(gateway_ip, 0, 4);
	memset(gateway_mac, 0, 6);
	extrasConnIp[0] = 0;
	extrasConnChannel = 0;
	extrasConnState = EXTRAS_CONN_IDLE;
	extrasChk("extrasDisconnectAp: promiscuous_off", esp_wifi_set_promiscuous(false));
	extrasDiscFlag = false;
	if (extrasChk("extrasDisconnectAp: disconnect", esp_wifi_disconnect()) == ESP_OK) {
		printf("extrasDisconnectAp: disc event=%d\n", extrasWaitDisconnected(2000));
	}
	startSnifferWifi();
	tuneChannel(channels[channelIndex]);
	hopPaused = extrasWasHopPaused;
	extrasHeapLog("extrasDisconnectAp done");
}

bool handleExtrasKbTouch(bool touched, int16_t x, int16_t y, unsigned long now, bool &kbTouch) {
	if (!(extrasKeyboardOpen || kbTouch)) return false;

	static unsigned long kbDownTime = 0;
	static bool kbDownOnBksp = false, kbHoldFired = false;
	static int16_t kbDownX = 0, kbDownY = 0;
	static bool kbSwipeFired = false;
	const unsigned long KB_BKSP_HOLD_MS = 500;

	if (touched) {
		if (!kbTouch) {
			kbTouch = true;
			kbDownTime = now;
			kbDownOnBksp = false;
			kbHoldFired = false;
			kbDownX = x;
			kbDownY = y;
			kbSwipeFired = false;
			int row, col;
			if (touchGesture::wasTouched) {
			} else if (findKbFieldAt(x, y)) {
				extrasKbBuffer[0] = 0;
				extrasKbLen = 0;
				extrasKbShift = false;
				display_draw();
			} else if (findKbKeyAt(x, y, row, col)) {
				const KbRow *layout = kbPurpose != KB_PURPOSE_PASSWORD ? kbLayoutNumeric : (extrasKbSymbols ? kbLayoutSymbols : kbLayoutLower);
				const KbKey &k = layout[row].keys[col];
				const bool wasShift = extrasKbShift;
				switch (k.special) {
					case 0:
						if (extrasKbLen < (int)sizeof(extrasKbBuffer) - 1) {
							char ch = extrasKbShift ? kbShiftedChar(k.ch) : k.ch;
							extrasKbBuffer[extrasKbLen++] = ch;
							extrasKbBuffer[extrasKbLen] = 0;
							extrasKbShift = false;
						}
						break;
					case 1:
						extrasKbShift = !extrasKbShift;
						break;
					case 2:
						if (extrasKbLen > 0) extrasKbBuffer[--extrasKbLen] = 0;
						break;
					case 3:
						extrasKbSymbols = !extrasKbSymbols;
						break;
					case 4:
						if (extrasKbLen < (int)sizeof(extrasKbBuffer) - 1) {
							extrasKbBuffer[extrasKbLen++] = ' ';
							extrasKbBuffer[extrasKbLen] = 0;
						}
						break;
					case 5:
						if (kbPurpose == KB_PURPOSE_LOOP1OPT) {
							loop1option = atoi(extrasKbBuffer);
							loopCfgMarkDirty();
							extrasKeyboardOpen = false;
							extrasKbBuffer[0] = 0;
							extrasKbLen = 0;
							extrasKbShift = false;
							kbPurpose = KB_PURPOSE_PASSWORD;
							break;
						}
						if (kbPurpose == KB_PURPOSE_LOOP2OPT) {
							loop2option = atoi(extrasKbBuffer);
							loopCfgMarkDirty();
							extrasKeyboardOpen = false;
							extrasKbBuffer[0] = 0;
							extrasKbLen = 0;
							extrasKbShift = false;
							kbPurpose = KB_PURPOSE_PASSWORD;
							break;
						}
						if (extrasKbLen < 8 || extrasKbLen > 63) {
							kbLogAdd("Password needs 8-63 characters");
							break;
						}
						if (extrasConnState != EXTRAS_CONN_IDLE) break;
						strncpy(extrasApPassword, extrasKbBuffer, sizeof(extrasApPassword) - 1);
						extrasApPassword[sizeof(extrasApPassword) - 1] = 0;
						kbLogAdd("Connecting...");
						extrasConnectToAp(extrasKbTargetMac, extrasKbTargetSsid, extrasKbTargetChannel);
						break;
					case 6:
						if (kbPurpose == KB_PURPOSE_PASSWORD && extrasConnState != EXTRAS_CONN_CONNECTED) {
							bool sniffing = true;
							esp_wifi_get_promiscuous(&sniffing);
							if (!sniffing) extrasDisconnectAp();
						}
						extrasKeyboardOpen = false;
						extrasKbBuffer[0] = 0;
						extrasKbLen = 0;
						extrasKbShift = false;
						extrasKbSymbols = false;
						kbPurpose = KB_PURPOSE_PASSWORD;
						break;
				}
				if (k.special == 0 || k.special == 2 || k.special == 4) {
					kbDownOnBksp = k.special == 2;
					if (wasShift != extrasKbShift) display_draw();
					else kbFieldRefresh();
				} else display_draw();
			}
		}
		if (kbDownOnBksp && !kbHoldFired && now - kbDownTime >= KB_BKSP_HOLD_MS) {
			extrasKbBuffer[0] = 0;
			extrasKbLen = 0;
			kbHoldFired = true;
			kbFieldRefresh();
		}
		if (!kbSwipeFired && extrasKeyboardOpen) {
			int dx = x - kbDownX, dy = y - kbDownY;
			if (dx <= -touchGesture::SWIPE_MIN_DIST && abs(dy) <= touchGesture::SWIPE_MAX_VERT) {
				kbSwipeFired = true;
				if (kbPurpose == KB_PURPOSE_PASSWORD && extrasConnState != EXTRAS_CONN_CONNECTED) {
					bool sniffing = true;
					esp_wifi_get_promiscuous(&sniffing);
					if (!sniffing) extrasDisconnectAp();
				}
				extrasKeyboardOpen = false;
				extrasKbBuffer[0] = 0;
				extrasKbLen = 0;
				extrasKbShift = false;
				extrasKbSymbols = false;
				kbPurpose = KB_PURPOSE_PASSWORD;
				display_draw();
			}
		}
	} else {
		kbTouch = false;
	}
	return true;
}

bool handleExtrasOverlayTouch(bool touched, int16_t x, int16_t y, unsigned long now) {
	extrasAllocReport();
	static bool extrasOverlayTouch = false;
	static int16_t extrasDownX = 0, extrasDownY = 0;
	static bool extrasDownOnButton = false, extrasDownInBox = false, extrasDownInList = false;
	static bool extrasTargetDownInBox = false, extrasTargetDownInList = false;
	static unsigned long extrasDownTime = 0;
	static bool extrasListHoldFired = false;
	static int extrasLoopOptDown = 0;
	static bool extrasLoopOptHoldFired = false;
	const unsigned long EXTRAS_LIST_HOLD_MS = 500;

	if (!(showExtrasOverlay || extrasOverlayTouch)) return false;

	if (touched) {
		if (!extrasOverlayTouch) {
			extrasDownX = x; extrasDownY = y;
			extrasDownTime = now;
			extrasListHoldFired = false;
			extrasDownOnButton = findExtrasButtonAt(x, y);
			extrasDownInBox = findExtrasConnectBoxAt(x, y);
			extrasDownInList = findExtrasListAt(x, y);
			extrasTargetDownInBox = findExtrasTargetBoxAt(x, y);
			extrasTargetDownInList = findExtrasTargetListAt(x, y);
			extrasLoopOptHoldFired = false;
			extrasLoopOptDown = uiHit(offlineLoopBtnRect, x, y) ? 1 : uiHit(loop2BtnRect, x, y) ? 2 : 0;
		}
		extrasOverlayTouch = true;
		if (extrasLoopOptDown && !extrasLoopOptHoldFired && now - extrasDownTime >= EXTRAS_LIST_HOLD_MS) {
			extrasLoopOptHoldFired = true;
			if (extrasLoopOptDown == 1) {
				kbPurpose = KB_PURPOSE_LOOP1OPT;
				snprintf(extrasKbBuffer, sizeof(extrasKbBuffer), "%d", loop1option);
			} else {
				kbPurpose = KB_PURPOSE_LOOP2OPT;
				snprintf(extrasKbBuffer, sizeof(extrasKbBuffer), "%d", loop2option);
			}
			extrasKbLen = strlen(extrasKbBuffer);
			extrasKbShift = false;
			extrasKbSymbols = false;
			extrasKeyboardOpen = true;
			display_draw();
		}
		if (extrasDownInList && !extrasListHoldFired && now - extrasDownTime >= EXTRAS_LIST_HOLD_MS) {
			int idx;
			if (findExtrasListRowAt(extrasDownX, extrasDownY, idx)) {
				Mac mac; char ssid[33]; uint8_t ch; Encryption enc;
				if (extrasApAt(idx, mac, ssid, sizeof(ssid), ch, enc) && enc != ENC_OPEN && ssid[0] &&
					!(extrasConnState != EXTRAS_CONN_IDLE && mac == extrasConnMac)) {
					char savedPw[65];
					if (loadApPassword(mac, savedPw, sizeof(savedPw))) {
						extrasListHoldFired = true;
						extrasKbTargetMac = mac;
						strncpy(extrasKbTargetSsid, ssid, sizeof(extrasKbTargetSsid) - 1);
						extrasKbTargetSsid[sizeof(extrasKbTargetSsid) - 1] = 0;
						extrasKbTargetChannel = ch;
						strncpy(extrasKbBuffer, savedPw, sizeof(extrasKbBuffer) - 1);
						extrasKbBuffer[sizeof(extrasKbBuffer) - 1] = 0;
						extrasKbLen = strlen(extrasKbBuffer);
						extrasKbShift = false;
						extrasKbSymbols = false;
						extrasKeyboardOpen = true;
						display_draw();
					}
				}
			}
		}
	} else if (extrasOverlayTouch) {
		extrasOverlayTouch = false;
		int dx = x - extrasDownX, dy = y - extrasDownY;
		if (extrasDownOnButton && findExtrasButtonAt(x, y)) {
			showExtrasOverlay = false;

			if (extrasApsOpen && extrasConnState == EXTRAS_CONN_IDLE) hopPaused = extrasApsListWasHopPaused;
			extrasApsOpen = false;
			extrasClientsOpen = false;
			extrasTargetsOpen = false;
			display_draw();
		} else if (extrasClientsOpen) {
			const bool tap = abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK;
			const bool swipe = !tap && abs(dx) >= touchGesture::SWIPE_MIN_DIST && abs(dy) <= touchGesture::SWIPE_MAX_VERT;
			if (tap && uiHit(lanScanRect, extrasDownX, extrasDownY)) { clientsReset(); lanScanStart(); }
			else if (swipe && dx < 0) extrasClientsOpen = false;
			else if (!tap && !swipe && abs(dy) > abs(dx)) lanScroll = max(0, lanScroll + (dy < 0 ? 1 : -1) * max(1, lanVisibleRows - 1));
			display_draw();
		} else if (uiHit(clientListBtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			extrasClientsOpen = true;
			lanScroll = 0;
			display_draw();
		} else if (uiHit(loopBtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			if (extrasConnState == EXTRAS_CONN_CONNECTED) {
				loop1lActive = !loop1lActive;
				display_draw();
			}
		} else if (uiHit(loop2lBtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			if (extrasConnState == EXTRAS_CONN_CONNECTED) {
				loop2lActive = !loop2lActive;
				display_draw();
			}
		} else if (uiHit(loop3lBtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			if (extrasConnState == EXTRAS_CONN_CONNECTED) {
				loop3lActive = !loop3lActive;
				display_draw();
			}
		} else if (uiHit(loop4lBtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			if (extrasConnState == EXTRAS_CONN_CONNECTED) {
				loop4lActive = !loop4lActive;
				display_draw();
			}
		} else if (uiHit(loop5lBtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			if (extrasConnState == EXTRAS_CONN_CONNECTED) {
				loop5lActive = !loop5lActive;
				display_draw();
			}
		} else if (uiHit(loop6lBtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			if (extrasConnState == EXTRAS_CONN_CONNECTED) {
				loop6lActive = !loop6lActive;
				display_draw();
			}
		} else if (uiHit(loop7lBtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			if (extrasConnState == EXTRAS_CONN_CONNECTED) {
				loop7lActive = !loop7lActive;
				display_draw();
			}
		} else if (extrasLoopOptHoldFired) {
		} else if (uiHit(offlineLoopBtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			if (apTargetCount) { loop1rActive = !loop1rActive; loopCfgMarkDirty(); }
			display_draw();
		} else if (uiHit(e1BtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			e1_enable = !e1_enable;
			loopCfgMarkDirty();
			display_draw();
		} else if (uiHit(loop2BtnRect, extrasDownX, extrasDownY) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			loop2_active = !loop2_active;
			loopCfgMarkDirty();
			display_draw();
		} else if (extrasDownInBox && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			if (extrasConnState == EXTRAS_CONN_CONNECTED) extrasDisconnectAp();
			else {
				bool wasOpen = extrasApsOpen;
				extrasApsOpen = !extrasApsOpen;

				if (extrasApsOpen && !wasOpen && extrasConnState == EXTRAS_CONN_IDLE) {
					extrasApsListWasHopPaused = hopPaused;
					hopPaused = false;
					extrasApScanReset();
				} else if (!extrasApsOpen && wasOpen && extrasConnState == EXTRAS_CONN_IDLE) {
					hopPaused = extrasApsListWasHopPaused;
				}
			}
			display_draw();
		} else if (extrasTargetDownInBox && findExtrasTargetBoxAt(x, y) && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			extrasTargetsOpen = !extrasTargetsOpen;
			display_draw();
		} else if (extrasTargetDownInList && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			int tidx;
			if (findExtrasTargetListRowAt(extrasDownX, extrasDownY, tidx)) {
				Mac mac; char ssid[33]; uint8_t ch; Encryption enc;
				if (extrasApAt(tidx, mac, ssid, sizeof(ssid), ch, enc)) apTargetToggle(mac);
			}
			display_draw();
		} else if (extrasTargetDownInList && abs(dy) >= EXTRAS_TAP_SLACK && abs(dy) > abs(dx)) {
			extrasTargetScroll = max(0, extrasTargetScroll + (dy < 0 ? 1 : -1) * max(1, extrasTargetListVisibleRows - 1));
			display_draw();
		} else if (extrasListHoldFired) {
		} else if (extrasDownInList && abs(dx) < EXTRAS_TAP_SLACK && abs(dy) < EXTRAS_TAP_SLACK) {
			int idx;
			if (findExtrasListRowAt(extrasDownX, extrasDownY, idx)) {
				Mac mac; char ssid[33]; uint8_t ch; Encryption enc;
				if (extrasApAt(idx, mac, ssid, sizeof(ssid), ch, enc)) {
					if (extrasConnState != EXTRAS_CONN_IDLE && mac == extrasConnMac) {
						extrasDisconnectAp();
					} else if (extrasConnState == EXTRAS_CONN_IDLE && ssid[0]) {
						char savedPw[65];
						if (enc == ENC_OPEN) {
							extrasApPassword[0] = 0;
							extrasConnectToAp(mac, ssid, ch);
						} else if (loadApPassword(mac, savedPw, sizeof(savedPw))) {
							extrasKbTargetMac = mac;
							snprintf(extrasKbTargetSsid, sizeof(extrasKbTargetSsid), "%s", ssid);
							extrasKbTargetChannel = ch;
							snprintf(extrasKbBuffer, sizeof(extrasKbBuffer), "%s", savedPw);
							extrasKbLen = strlen(extrasKbBuffer);
							extrasKbShift = false;
							extrasKbSymbols = false;
							extrasKeyboardOpen = true;
							snprintf(extrasApPassword, sizeof(extrasApPassword), "%s", savedPw);
							kbLogAdd("Connecting...");
							display_draw();
							extrasConnectToAp(mac, ssid, ch);
						} else {
							extrasKbTargetMac = mac;
							strncpy(extrasKbTargetSsid, ssid, sizeof(extrasKbTargetSsid) - 1);
							extrasKbTargetSsid[sizeof(extrasKbTargetSsid) - 1] = 0;
							extrasKbTargetChannel = ch;
							extrasKbBuffer[0] = 0;
							extrasKbLen = 0;
							extrasKbShift = false;
							extrasKbSymbols = false;
							extrasKeyboardOpen = true;
						}
					}
				}
			}
			display_draw();
		} else if (extrasDownInList && abs(dy) >= EXTRAS_TAP_SLACK && abs(dy) > abs(dx)) {
			extrasApScroll = max(0, extrasApScroll + (dy < 0 ? 1 : -1) * max(1, extrasListVisibleRows - 1));
			display_draw();
		}
	}
	return true;
}