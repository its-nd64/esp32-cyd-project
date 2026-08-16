#include "Arduino.h"
#include "esp_wifi.h"
#include "esp_bt.h"
#include "nvs_flash.h"
#include "esp_task_wdt.h"
#include "esp_sleep.h"
#include "types.h"
#include "whitelist.h"
#include "packet_proc.h"
#include "hop.h"
#include "display.h"
#include "sd.h"
#include "mon.h"
#include "touch.h"

// TODO: utilize rtc fast memory(free 8kb), remember, only for core 0!!!!!!!!!
// TODO: utilize rtc slow memory(free 8kb), remember, slow af!!!!!!!


#define FILTER_MASK (WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_CTRL | WIFI_PROMIS_FILTER_MASK_DATA | WIFI_PROMIS_FILTER_MASK_MISC)
#define FILTER_MASK_CTRL WIFI_PROMIS_CTRL_FILTER_MASK_BA

void init_led() {
	ledcSetup(1, 5000, 8);
	ledcSetup(2, 5000, 8);
	ledcSetup(3, 5000, 8);
	ledcAttachPin(4, 1);
	ledcAttachPin(16, 2);
	ledcAttachPin(17, 3);
	ledcWrite(1, 255);
	ledcWrite(2, 255);
	ledcWrite(3, 255);
}

void handleSerialCommand(const char *cmd) {
	printf("Command: '%s'\n", cmd);
	if (cmd[0] == 'b') { printf("smp_num is now hardcoded, 'b' command disabled\n"); }
	else if (cmd[0] == 'c') {
		printf("CRASH NOW!\n"); int *p = new int[10];
		delete[] p;
		delete[] p; 
	} // abort(); assert(0);
}

#define LIGHT_SLEEP_TIMEOUT_MS 15UL * 60 * 1000
#define DEEP_SLEEP_TIMEOUT_MS  15UL * 60 * 1000

bool lightSleepWarned = false;

bool lightSleepWasHopPaused = false;
volatile bool sleepCycleInProgress = false;

void enterLightSleepCycle() {
	// Guards against the "sleep" task's auto-timeout and the touch task's manual
	// "Sleep Now" button both calling this at once -- esp_light_sleep_start()/
	// esp_deep_sleep_start() aren't meant to be entered concurrently from two tasks.
	if (sleepCycleInProgress) return;
	sleepCycleInProgress = true;

	DBG("light sleep at %lums (idle %lums)\n", millis(), millis() - lastActivityTime);
	log1(PAL_GOLD, "Sleeping (idle %lus)", (millis() - lastActivityTime) / 1000);

	// hop.h's "hop"/"probe" tasks only check hopPaused, not specPauseTasks -- without this,
	// they keep calling esp_wifi_set_channel()/esp_wifi_80211_tx() in the window between
	// esp_wifi_set_promiscuous(false) below and the chip actually going to sleep (and again
	// right as it wakes), against a WiFi driver that's mid-teardown. Spectrum mode already
	// sets both flags on entry for the same reason; light sleep needs to as well.
	lightSleepWasHopPaused = hopPaused;
	hopPaused = true;
	specPauseTasks = true;
	esp_wifi_set_promiscuous(false);

	delay(100);

	ledcWrite(BL_CHANNEL, 0);

	esp_sleep_enable_ext0_wakeup(GPIO_NUM_0, 0);
	esp_sleep_enable_timer_wakeup(DEEP_SLEEP_TIMEOUT_MS * 1000ULL);
	esp_light_sleep_start(); // blocks here

	esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

	if (cause == ESP_SLEEP_WAKEUP_EXT0) {
		DBG("light sleep woken at %lums\n", millis());
		ledcWrite(BL_CHANNEL, lcdBrightness);
		esp_wifi_set_promiscuous(true);
		specPauseTasks = false;
		hopPaused = lightSleepWasHopPaused;
		lastActivityTime = millis();
		lightSleepWarned = false;
		skipNextIo0Toggle = true; // the GPIO0 press that woke us also looks like an edge to io0Tick()
		sleepCycleInProgress = false;
	} else {
		DBG("deep sleep at %lums (no wake during light sleep window)\n", millis());
		log1(PAL_RED, "Deep sleeping (no activity)");
		esp_sleep_enable_ext0_wakeup(GPIO_NUM_0, 0);
		esp_deep_sleep_start(); // bye!
	}
}

void sleepCycleTick() {
	if (sleepDisabledThisSession) return;
	unsigned long idle = millis() - lastActivityTime;

	if (!lightSleepWarned && idle >= LIGHT_SLEEP_TIMEOUT_MS - 60000) {
		lightSleepWarned = true;
		DBG("sleeping in 1min (idle %lums)\n", idle);
		log1(PAL_RED, "Sleeping in 1 min!");
	}

	if (idle >= LIGHT_SLEEP_TIMEOUT_MS) enterLightSleepCycle();
}

void check_crash() {
	if (crashInfo.magic == 0xBADFFFF) {
		sprite.fillSprite(PAL_BLACK);
		sprite.setTextSize(1);
		sprite.setTextWrap(true, false); // lazy af to handle

		crash_snapshot_t &snap = crashInfo.buffer[crashInfo.active];
		sprite.setTextColor(PAL_RED);
		sprite.printf("THE ESP32 HAS CRASHED! Snapshot at %ums\n", snap.millis);

		sprite.setTextColor(PAL_GOLD);
		sprite.printf("RAM:%.1f%%(Frag:%.1f%%) Free:%.1fKB/%.1fKB\n\n",
			(1.0f - (float)snap.heap / snap.heap_size) * 100.0f,
			100.0f * (1.0f - (float)snap.largest_free / snap.heap),
			snap.heap / 1024.0f,
			snap.heap_size / 1024.0f);

		sprite.setTextColor(PAL_WHITE);
		sprite.printf("Reason: %s\n", crashInfo.reason);
		if (crashInfo.assertMsg[0]) sprite.printf("%s\n", crashInfo.assertMsg);
		sprite.printf("PC:0x%08lx EXCVADDR:0x%08lx\n\n", crashInfo.pc, crashInfo.excvaddr);

		task_snapshot_t sorted[20];
		memcpy(sorted, snap.tasks, sizeof(task_snapshot_t) * snap.taskCount);
		for (UBaseType_t i = 0; i < snap.taskCount; i++)
			for (UBaseType_t j = i + 1; j < snap.taskCount; j++)
				if (sorted[j].cpuPercentCurrent > sorted[i].cpuPercentCurrent) {
					task_snapshot_t t = sorted[i]; sorted[i] = sorted[j]; sorted[j] = t;
				}

		sprite.setTextColor(PAL_WHITE);
		sprite.println("Name            CPU    Stack  Prio #");
		sprite.setTextColor(0xC7DE);

		for (UBaseType_t i = 0; i < snap.taskCount; i++) {
			float cpu = sorted[i].cpuPercentCurrent;
			bool isIdle = strncmp(sorted[i].name, "IDLE", 4) == 0;

			sprite.setTextColor(isIdle ? 0xC7DE : (cpu > 80.0f ? PAL_RED : cpu > 40.0f ? PAL_GOLD : (uint16_t)0xC7DE));

			sprite.printf("%-14.14s  %4.4s%%  %-5u  %-2u   %d\n",
				sorted[i].name,
				(cpu > 99.9) ? " 100" : (cpu < 10.0) ? String(cpu, 2).c_str() : String(cpu, 1).c_str(),
				sorted[i].stackHighWaterMark,
				sorted[i].priority,
				(sorted[i].coreId == tskNO_AFFINITY) ? 1 : sorted[i].coreId);
		}

		sprite.pushSprite(0, 0);

		bool holdTouched = false;
		unsigned long holdStart = 0;
		int16_t holdX = 0, holdY = 0;
		while (1) {
			int16_t x, y;
			if (getCalibratedTouch(x, y)) {
				if (!holdTouched) {
					holdTouched = true;
					holdStart = millis();
					holdX = x; holdY = y;
				} else if (abs(x - holdX) <= touchGesture::HOLD_MAX_DRIFT && abs(y - holdY) <= touchGesture::HOLD_MAX_DRIFT) 
					if (millis() - holdStart >= touchGesture::HOLD_MS) break;
				else holdTouched = false;
			} else holdTouched = false;
			delay(10);
		}
	}
	sprite.setTextWrap(false, false);
}

void setup() {
	esp_task_wdt_init(2147483647, true);

	lastActivityTime = millis();
	if (esp_reset_reason() == ESP_RST_DEEPSLEEP) DBG("woke from deep sleep (cause:%d)\n", (int)esp_sleep_get_wakeup_cause());

	APs.reserve(40);
	esp_bt_controller_mem_release(ESP_BT_MODE_BTDM);
	Serial.begin(115200);

	nvs_flash_init();
	loadSettings();

	init_display();
	init_mon();
	delay(100);
	init_touch();

	xTaskCreatePinnedToCore([](void*) {
		while (1) {
			sleepCycleTick();
			delay(1000);
		}
	}, "sleep", 2500, NULL, 3, NULL, 0);

	check_crash();

	xTaskCreatePinnedToCore([](void*) {
		while (1) {
			xSemaphoreTake(monMutex, portMAX_DELAY);

			uint8_t next = crashInfo.active ^ 1;
			crash_snapshot_t s{};   // build fresh, don't seed from old buffer — count/order can differ each cycle

			s.heap = ESP.getFreeHeap();
			s.heap_size = ESP.getHeapSize();
			s.largest_free = ESP.getMaxAllocHeap();
			s.millis = millis();
			UBaseType_t count = validTaskCount;
			s.taskCount = count < 20 ? count : 20;
			s.taskCount = count < 20 ? count : 20;

			for (UBaseType_t i = 0; i < s.taskCount; i++) {
				strlcpy(s.tasks[i].name, taskStatusArray[i].pcTaskName, configMAX_TASK_NAME_LEN);
				s.tasks[i].cpuPercentCurrent = taskCpuPercent[i];
				s.tasks[i].cpuPercentTotal = totalRunTime
					? ((float)taskStatusArray[i].ulRunTimeCounter / totalRunTime) * 100.0f
					: 0.0f;
				s.tasks[i].stackHighWaterMark = taskStatusArray[i].usStackHighWaterMark;
				s.tasks[i].priority = taskStatusArray[i].uxCurrentPriority;   // added
				s.tasks[i].coreId = taskStatusArray[i].xCoreID;
			}

			crashInfo.buffer[next] = s;   // one full struct copy, then flip
			crashInfo.active = next;
			crashInfo.magic = 0xBADFFFF;

			xSemaphoreGive(monMutex);
			delay(200);
		}
	}, "housekeeper", 2048, NULL, 5, NULL, 0); // our shits which is on core 1 usually crash so core 0 it is

	init_touch();
	init_led();
	init_settings();

	nvs_flash_init();
	// esp_netif_init() intentionally omitted: no netif is ever created
	// (no esp_netif_create_default_wifi_sta()), promiscuous capture + raw
	// esp_wifi_80211_tx bypass lwIP entirely. Skipping this avoids spawning
	// lwIP's idle tcpip_task (~2.5KB stack + mailbox) for a stack we never use.
	esp_event_loop_create_default();
	wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
	cfg.ampdu_tx_enable = false;
	cfg.nvs_enable = false;
	cfg.static_tx_buf_num = 2;
	cfg.dynamic_tx_buf_num = 4;
	cfg.mgmt_sbuf_num = 8;
	esp_wifi_init(&cfg);
	esp_wifi_set_storage(WIFI_STORAGE_RAM);
	esp_wifi_set_mode(WIFI_MODE_STA);
	esp_wifi_start();
	applyHt40();

	// menuIndex = 4;
	init_packet_processor();

	esp_wifi_set_promiscuous_rx_cb(onPacket);

	wifi_promiscuous_filter_t filter;
	filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA | WIFI_PROMIS_FILTER_MASK_CTRL;
	esp_wifi_set_promiscuous_filter(&filter);

	filter.filter_mask = FILTER_MASK_CTRL;
	esp_wifi_set_promiscuous_ctrl_filter(&filter);

	esp_wifi_set_promiscuous(true);

	init_sd();
	init_hop();
	init_spectrumTask();
	init_oui();
	init_whitelist();

	printf("monitoring started\n");

	xTaskCreatePinnedToCore([](void* _) {
		while (1) {
			io0Tick();
			touchGestureTick();
			delay(20);
		}
	}, "touch", 5000, NULL, 3, NULL, 0);

	xTaskCreatePinnedToCore([](void* _) {
		while (1) {
			unsigned long frameStart = micros();
			display_draw();

			if (menuIndex == 4) {
				long remaining = (long)SPEC_FRAME_US - (long)(micros() - frameStart);
				if (remaining > 0) {
					if (remaining >= 1000) delay(remaining / 1000);
					remaining %= 1000;
					if (remaining > 0) delayMicroseconds(remaining);
				}
			} else {
				delay(menuIndex == 0 ? 50 : 200);
			}
		}
	}, "display", 3000, NULL, 3, NULL, 1);

	xTaskCreatePinnedToCore([](void* _) {
		while (1) {
			delay(1000);
			if (specPauseTasks) continue;
			updateScores();
		}
	}, "update", 2000, NULL, 3, NULL, 1);
	xTaskCreatePinnedToCore([](void* _) { // i need a way to still access serial commands while spectrum is active
		while (1) {
			static char serialBuf[32];
			static int serialLen = 0;
			while (Serial.available()) {
				char c = Serial.read();
				if (c == '\n' || c == '\r') {
					if (serialLen > 0) { serialBuf[serialLen] = 0; handleSerialCommand(serialBuf); serialLen = 0; }
				} else if (serialLen < (int)sizeof(serialBuf) - 1) {
					serialBuf[serialLen++] = c;
				}
			}
			delay(50);
		}
	}, "cmd handler", 2500, NULL, 3, NULL, 1);

}
void loop() { vTaskDelete(NULL); }