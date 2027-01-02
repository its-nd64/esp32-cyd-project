#include "Arduino.h"
#include "esp_wifi.h"
#include "esp_bt.h"
#include "nvs_flash.h"
#include "esp_task_wdt.h"
#include "esp_sleep.h"
#include "driver/rtc_io.h"
#include "types.h"
#include "whitelist.h"
#include "packet_proc.h"
#include "synthetic.h"
#include "hop.h"
#include "display.h"
#include "sd.h"
#include "mon.h"
#include "touch.h"


#define FILTER_MASK (WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_CTRL | WIFI_PROMIS_FILTER_MASK_DATA | WIFI_PROMIS_FILTER_MASK_MISC)
#define FILTER_MASK_CTRL WIFI_PROMIS_CTRL_FILTER_MASK_BA

void init_led() {
	ledcSetup(1, 5000, 8);
	ledcAttachPin(4, 1);
	ledcWrite(1, 255);
}

static int cmpTaskRuntime(const void *x, const void *y) {
	uint32_t a = ((const TaskStatus_t*)x)->ulRunTimeCounter, b = ((const TaskStatus_t*)y)->ulRunTimeCounter;
	return a < b ? 1 : a > b ? -1 : 0;
}

static void dumpTasks(uint32_t windowMs) {
	const UBaseType_t cap = uxTaskGetNumberOfTasks() + 8;
	TaskStatus_t *before = (TaskStatus_t*)heap_caps_malloc(2 * cap * sizeof(TaskStatus_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!before) {
		printf("tasks: no memory\n");
		return;
	}
	TaskStatus_t *now = before + cap;
	uint32_t t0 = 0, t1 = 0;
	UBaseType_t n0 = uxTaskGetSystemState(before, cap, &t0);
	delay(windowMs);
	UBaseType_t n1 = uxTaskGetSystemState(now, cap, &t1);
	const uint32_t total = t1 - t0;
	if (!n0 || !n1 || !total) {
		printf("tasks: snapshot failed\n");
		free(before);
		return;
	}
	float load[2] = {0.0f, 0.0f};
	for (UBaseType_t i = 0; i < n1; i++) {
		for (UBaseType_t j = 0; j < n0; j++)
			if (before[j].xTaskNumber == now[i].xTaskNumber) {
				now[i].ulRunTimeCounter -= before[j].ulRunTimeCounter;
				break;
			}
		if (!strncmp(now[i].pcTaskName, "IDLE", 4)) {
			int core = now[i].xCoreID == 1 ? 1 : 0;
			load[core] = max(0.0f, 100.0f - now[i].ulRunTimeCounter * 100.0f / total);
		}
	}
	qsort(now, n1, sizeof(TaskStatus_t), cmpTaskRuntime);
	printf("tasks %u window %ums core0 %.1f%% core1 %.1f%%\n", (unsigned)n1, (unsigned)windowMs, load[0], load[1]);
	printf("Name            Core Prio State   CPU%%  StackFree\n");
	for (UBaseType_t i = 0; i < n1; i++) {
		const char core = now[i].xCoreID == tskNO_AFFINITY ? '-' : (char)('0' + now[i].xCoreID);
		const char state = now[i].eCurrentState <= eDeleted ? "XRBSD"[now[i].eCurrentState] : '?';
		printf("%-15.15s %-4c %-4u %-5c %5.1f%%  %u\n",
			now[i].pcTaskName, core, (unsigned)now[i].uxCurrentPriority, state,
			now[i].ulRunTimeCounter * 100.0f / total, (unsigned)now[i].usStackHighWaterMark);
	}
	free(before);
}

void handleSerialCommand(const char *cmd) {
	printf("Command: '%s'\n", cmd);
	if (cmd[0] == 't') {
		const char *arg = cmd + 1;
		while (*arg == ' ') arg++;
		if (*arg == 0) {
			printf("usage: t <ack|ba|beacon-small|beacon-large|data|max|fuzz|all> [seconds]\n");
			return;
		}
		if (!strncmp(arg, "all", 3)) {
			uint32_t durationSeconds = 6;
			const char *durationArg = strchr(arg, ' ');
			if (durationArg) durationSeconds = strtoul(durationArg + 1, nullptr, 10);
			if (durationSeconds == 0) durationSeconds = 1;
			if (durationSeconds > 3600) durationSeconds = 3600;
			runSyntheticAllWorkloads(durationSeconds * 1000UL);
			return;
		}
		SyntheticPacketProfile profile = SYN_BA;
		if (!strncmp(arg, "ack", 3)) profile = SYN_ACK;
		else if (!strncmp(arg, "beacon-small", 12)) profile = SYN_BEACON_SMALL;
		else if (!strncmp(arg, "beacon-large", 12)) profile = SYN_BEACON_LARGE;
		else if (!strncmp(arg, "data", 4)) profile = SYN_DATA;
		else if (!strncmp(arg, "max", 3)) profile = SYN_MAX;
		else if (!strncmp(arg, "fuzz", 4)) profile = SYN_FUZZ;
		uint32_t durationSeconds = 6;
		const char *durationArg = strchr(arg, ' ');
		if (durationArg) durationSeconds = strtoul(durationArg + 1, nullptr, 10);
		if (durationSeconds == 0) durationSeconds = 1;
		if (durationSeconds > 3600) durationSeconds = 3600;
		if (!startSyntheticPacketWorkload(profile, durationSeconds * 1000UL)) printf("synthetic workload already running or failed\n");
		else printf("synthetic %s started: %us, %u producers on core 1, unlimited\n",
			syntheticProfileName(profile), (unsigned)durationSeconds,
			(unsigned)SYNTHETIC_PRODUCER_COUNT);
	}
	else if (cmd[0] == 's') {
		int sec = 1;
		sscanf(cmd + 1, "%d", &sec);
		dumpTasks(constrain(sec, 1, 10) * 1000);
	}
	else if (cmd[0] == 'b') {
		runSdBenchmark();
	}
	else if (cmd[0] == 'l') {
		runLittleFsBenchmark();
	}
	else if (cmd[0] == 'c') {
		if (strstr(cmd, "clear")) specFloorCalClear();
		else specFloorCalStart();
	}
	else if (cmd[0] == 'x') {
		int mhz = 2442;
		sscanf(cmd + 1, "%d", &mhz);
		if (mhz < SPEC_LO_MIN_MHZ || mhz > SPEC_LO_MAX_MHZ) printf("usage: x [%d..%d]\n", SPEC_LO_MIN_MHZ, SPEC_LO_MAX_MHZ);
		else specCompareStart(mhz);
	}
	else if (cmd[0] == 'p') {
		int mhz = 2442, msps = 80;
		sscanf(cmd + 1, "%d %d", &mhz, &msps);
		if (mhz < SPEC_LO_MIN_MHZ || mhz > SPEC_LO_MAX_MHZ || (msps != 80 && msps != 40 && msps != 16))
			printf("usage: p [mhz] [80|40|16]\n");
		else specProbeStart(mhz, msps);
	}
	else if (cmd[0] == 'f') {
		int code = -1;
		sscanf(cmd + 1, "%d", &code);
		specSetFilter(code);
		printf("filter %d\n", code < 0 ? -1 : min(code, 127));
	}
	else if (cmd[0] == 'g') {
		int gain = -1;
		sscanf(cmd + 1, "%d", &gain);
		specSetGain(gain);
		printf("gain %d\n", specManualGain);
	}
	else if (cmd[0] == 'm') {
		int clean = 0;
		if (sscanf(cmd + 1, "%d", &clean) != 1 || (clean != 0 && clean != 1)) printf("usage: m <0|1>\n");
		else {
			specSetClean(clean);
			printf("mode %s\n", clean ? "clean" : "coverage");
		}
	}
}

#define LIGHT_SLEEP_TIMEOUT_MS 15UL * 60 * 1000
#define DEEP_SLEEP_TIMEOUT_MS  15UL * 60 * 1000

bool lightSleepWarned = false;

bool lightSleepWasHopPaused = false;
volatile bool sleepCycleInProgress = false;

void enterLightSleepCycle() {
	if (sleepCycleInProgress) return;
	sleepCycleInProgress = true;

	DBG("light sleep at %lums (idle %lums)\n", millis(), millis() - lastActivityTime);
	log1(TFT_GOLD, "Sleeping (idle %lus)", (millis() - lastActivityTime) / 1000);

	lightSleepWasHopPaused = hopPaused;
	hopPaused = true;
	specPauseTasks = true;
	specSleeping = true;
	esp_wifi_set_promiscuous(false);

	delay(100);

	ledcWrite(BL_CHANNEL, 0);

	esp_sleep_enable_ext0_wakeup(GPIO_NUM_0, 0);
	esp_sleep_enable_ext1_wakeup(1ULL << GPIO_NUM_36, ESP_EXT1_WAKEUP_ALL_LOW);
	esp_sleep_enable_timer_wakeup(DEEP_SLEEP_TIMEOUT_MS * 1000ULL);
	esp_light_sleep_start();

	esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

	if (cause == ESP_SLEEP_WAKEUP_EXT0 || cause == ESP_SLEEP_WAKEUP_EXT1) {
		rtc_gpio_deinit(GPIO_NUM_36);
		while (cause == ESP_SLEEP_WAKEUP_EXT1 && digitalRead(36) == LOW) delay(10);
		DBG("light sleep woken at %lums\n", millis());
		ledcWrite(BL_CHANNEL, lcdBrightness);
		esp_wifi_set_promiscuous(true);
		specPauseTasks = false;
		hopPaused = lightSleepWasHopPaused;
		lastActivityTime = millis();
		lightSleepWarned = false;
		skipNextIo0Toggle = cause == ESP_SLEEP_WAKEUP_EXT0;
		specReinit = true;
		specSleeping = false;
		sleepCycleInProgress = false;
	} else {
		DBG("deep sleep at %lums (no wake during light sleep window)\n", millis());
		log1(TFT_RED, "Deep sleeping (no activity)");
		esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
		esp_sleep_enable_ext0_wakeup(GPIO_NUM_0, 0);
		esp_deep_sleep_start();
	}
}

void sleepCycleTick() {
	if (sleepDisabledThisSession) return;
	unsigned long idle = millis() - lastActivityTime;

	if (!lightSleepWarned && idle >= LIGHT_SLEEP_TIMEOUT_MS - 60000) {
		lightSleepWarned = true;
		DBG("sleeping in 1min (idle %lums)\n", idle);
		log1(TFT_RED, "Sleeping in 1 min!");
	}

	if (idle >= LIGHT_SLEEP_TIMEOUT_MS) enterLightSleepCycle();
}

void check_crash() {
	if (crashInfo.magic == CRASH_MAGIC && crashInfo.panicked == CRASH_MAGIC) {
		sprite.fillSprite(TFT_BLACK);
		sprite.setTextSize(1);
		sprite.setTextWrap(true, false);

		crash_snapshot_t &snap = crashInfo.buffer[crashInfo.active & 1];
		if (snap.taskCount > 20) snap.taskCount = 0;
		sprite.setTextColor(TFT_RED);
		sprite.printf("THE ESP32 HAS CRASHED! Snapshot at %ums\n", snap.millis);

		sprite.setTextColor(TFT_GOLD);
		sprite.printf("RAM:%.1f%%(Frag:%.1f%%) Free:%.1fKB/%.1fKB\n",
			(1.0f - (float)snap.heap / snap.heap_size) * 100.0f,
			100.0f * (1.0f - (float)snap.largest_free / snap.heap),
			snap.heap / 1024.0f,
			snap.heap_size / 1024.0f);
		sprite.printf("PSRAM:%.1f%%(Frag:%.1f%%) Free:%.1fKB/%.1fKB\n\n",
			snap.psram_size ? (1.0f - (float)snap.psram_free / snap.psram_size) * 100.0f : 0.0f,
			snap.psram_free ? 100.0f * (1.0f - (float)snap.psram_largest_free / snap.psram_free) : 0.0f,
			snap.psram_free / 1024.0f,
			snap.psram_size / 1024.0f);

		sprite.setTextColor(TFT_WHITE);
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

		sprite.setTextColor(TFT_WHITE);
		sprite.println("Name            CPU    Stack  Prio #");
		sprite.setTextColor(0xC7DE);

		for (UBaseType_t i = 0; i < snap.taskCount; i++) {
			float cpu = sorted[i].cpuPercentCurrent;
			bool isIdle = strncmp(sorted[i].name, "IDLE", 4) == 0;

			sprite.setTextColor(isIdle ? 0xC7DE : (cpu > 80.0f ? TFT_RED : cpu > 40.0f ? TFT_GOLD : (uint16_t)0xC7DE));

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
				} else if (abs(x - holdX) <= touchGesture::HOLD_MAX_DRIFT && abs(y - holdY) <= touchGesture::HOLD_MAX_DRIFT) {
					if (millis() - holdStart >= touchGesture::HOLD_MS) break;
				} else holdTouched = false;
			} else holdTouched = false;
			delay(10);
		}

	}
	memset((void *)&crashInfo, 0, sizeof(crashInfo));
	sprite.setTextWrap(false, false);
}

void setup() {
	Serial.begin(115200);
	DBG("reset reason:%d\n", (int)esp_reset_reason());
	esp_task_wdt_init(2147483647, true);
	psramInit();

	lastActivityTime = millis();
	if (esp_reset_reason() == ESP_RST_DEEPSLEEP) DBG("woke from deep sleep (cause:%d)\n", (int)esp_sleep_get_wakeup_cause());

	APs.reserve(40);
	esp_bt_controller_mem_release(ESP_BT_MODE_BTDM);

	nvs_flash_init();
	loadSettings();

	init_display();
	init_mon();
	DBG("heap after display+mon: internal free=%u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
	init_touch();

	if (xTaskCreatePinnedToCore([](void*) {
		while (1) {
			sleepCycleTick();
			delay(1000);
		}
	}, "sleep", 2500, NULL, 3, NULL, 0) != pdPASS) DBG("failed to create sleep task\n");

	check_crash();

	if (xTaskCreatePinnedToCore([](void*) {
		while (1) {
			xSemaphoreTake(monMutex, portMAX_DELAY);

			uint8_t next = (crashInfo.active & 1) ^ 1;
			crash_snapshot_t s{};

			s.heap = ESP.getFreeHeap();
			s.heap_size = ESP.getHeapSize();
			s.largest_free = ESP.getMaxAllocHeap();
			s.psram_free = ESP.getFreePsram();
			s.psram_size = ESP.getPsramSize();
			s.psram_largest_free = ESP.getMaxAllocPsram();
			s.millis = millis();
			UBaseType_t count = validTaskCount;
			s.taskCount = count < 20 ? count : 20;

			for (UBaseType_t i = 0; i < s.taskCount; i++) {
				strlcpy(s.tasks[i].name, taskStatusArray[i].pcTaskName, configMAX_TASK_NAME_LEN);
				s.tasks[i].cpuPercentCurrent = taskCpuPercent[i];
				s.tasks[i].cpuPercentTotal = totalRunTime
					? ((float)taskStatusArray[i].ulRunTimeCounter / totalRunTime) * 100.0f
					: 0.0f;
				s.tasks[i].stackHighWaterMark = taskStatusArray[i].usStackHighWaterMark;
				s.tasks[i].priority = taskStatusArray[i].uxCurrentPriority;
				s.tasks[i].coreId = taskStatusArray[i].xCoreID;
			}

			crashInfo.buffer[next] = s;
			crashInfo.active = next;
			crashInfo.magic = CRASH_MAGIC;

			xSemaphoreGive(monMutex);
			delay(200);
		}
	}, "housekeeper", 3000, NULL, 5, NULL, 0) != pdPASS) DBG("failed to create housekeeper task\n");   // crashes are usually on core 1, so core 0 it is

	init_led();
	init_settings();

	esp_event_loop_create_default();
	wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
	cfg.ampdu_tx_enable = false;
	cfg.nvs_enable = false;
	cfg.static_rx_buf_num = 16;
	cfg.dynamic_rx_buf_num = 128;
	cfg.static_tx_buf_num = 2;
	cfg.dynamic_tx_buf_num = 4;
	cfg.mgmt_sbuf_num = 8;
	esp_wifi_init(&cfg);
	esp_wifi_set_storage(WIFI_STORAGE_RAM);
	esp_wifi_set_mode(WIFI_MODE_STA);
	esp_wifi_start();
	applyHt40();

	init_packet_processor();

	esp_wifi_set_promiscuous_rx_cb(onPacket);

	wifi_promiscuous_filter_t filter;
	filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA | WIFI_PROMIS_FILTER_MASK_CTRL;
	esp_wifi_set_promiscuous_filter(&filter);

	filter.filter_mask = FILTER_MASK_CTRL;
	esp_wifi_set_promiscuous_ctrl_filter(&filter);

	esp_wifi_set_promiscuous(true);
	start();

	DBG("heap after wifi+packet_proc: internal free=%u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

	init_sd();
	DBG("heap after sd: internal free=%u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
	init_hop();
	DBG("heap after hop: internal free=%u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
	init_spectrumTask();
	DBG("heap after spectrum task: internal free=%u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
	init_oui();
	init_whitelist();
	// Task stacks need MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT, so log both masks.
	DBG("heap before 4 tasks: internal free=%u largest(INTERNAL)=%u largest(INTERNAL|8BIT)=%u (need ~20.5KB total, largest single ask is touch's 7000B)\n",
		(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		(unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
		(unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));

	printf("monitoring started\n");

	if (xTaskCreatePinnedToCore([](void* _) {
		while (1) {
			io0Tick();
			touchGestureTick();
			delay(20);
		}
	}, "touch", 4000, NULL, 3, NULL, 0) != pdPASS) {
		DBG("failed to create touch task, free=%u largest(INTERNAL)=%u largest(8BIT)=%u\n",
			(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
			(unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
		log1(TFT_RED, "FAILED: touch task (low RAM) - touch input is dead");
	}
	bool displayTaskOk = xTaskCreatePinnedToCore([](void* _) {
		while (1) {
			if (specPauseTasks && menuIndex != 4) { delay(50); continue; }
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
	}, "display", 6000, NULL, 3, NULL, 1) == pdPASS;
	if (!displayTaskOk) {
		DBG("failed to create display task, free=%u largest(INTERNAL)=%u largest(8BIT)=%u\n",
			(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
			(unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
		// No display task means nothing else will draw, so draw once directly.
		if (xSemaphoreTake(drawSemaphore, 5000)) {
			sprite.fillSprite(TFT_BLACK);
			sprite.setTextSize(1);
			sprite.setTextWrap(true, false);
			sprite.setTextColor(TFT_RED);
			sprite.println("DISPLAY TASK FAILED TO START");
			sprite.setTextColor(TFT_WHITE);
			sprite.println("(low internal RAM)");
			sprite.println("Screen will not update further.");
			sprite.println("Still capturing in the background -- reboot to retry.");
			sprite.pushSprite(0, 0);
			xSemaphoreGive(drawSemaphore);
		}
	}

	if (xTaskCreatePinnedToCore([](void* _) {
		while (1) {
			delay(1000);
			lanScanTick();
			if (specPauseTasks) continue;
			updateScores();

			static unsigned long lastOffered = 0;
			static unsigned long lastProcessed = 0;
			unsigned long currentOffered = packetCounts::offeredPacketCount;
			unsigned long currentProcessed = packetCounts::processedPacketCount;
			unsigned long offeredRate = currentOffered - lastOffered;
			unsigned long processedRate = currentProcessed - lastProcessed;
			lastOffered = currentOffered;
			lastProcessed = currentProcessed;

			Serial.printf(
				"pkt=%u/%u freeFast=%u freeSlow=%u pkt/s=%lu processed/s=%lu drops=%lu "
				"internal=%u dma=%u dmaMin=%u psram=%u\n",
				(unsigned)uxQueueMessagesWaiting(pktQueue),
				(unsigned)uxQueueSpacesAvailable(pktQueue),
				(unsigned)uxQueueMessagesWaiting(pktFreeQueueFast),
				(unsigned)uxQueueMessagesWaiting(pktFreeQueueSlow),
				offeredRate, processedRate,
				packetCounts::droppedPackets,
				(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
				(unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
				(unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_DMA),
				(unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM)
			);
		}
	}, "update", 4000, NULL, 3, NULL, 1) != pdPASS) {
		DBG("failed to create update task, free=%u largest(INTERNAL)=%u largest(8BIT)=%u\n",
			(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
			(unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
		log1(TFT_RED, "FAILED: update task (low RAM) - scoring/stats frozen");
	}
	if (xTaskCreatePinnedToCore([](void* _) {
		while (1) {
			if (!lanScanning || extrasConnState != EXTRAS_CONN_CONNECTED) { delay(50); continue; }
			uint8_t target[4] = { lanSelfIp[0], lanSelfIp[1], lanSelfIp[2], 0 };
			for (int host = 1; host <= 254 && lanScanning && extrasConnState == EXTRAS_CONN_CONNECTED; host++) {
				target[3] = host;
				if (memcmp(target, lanSelfIp, 4) != 0) sendArpRequest(target);
				delay(20);
			}
			while (lanScanning) delay(50);
		}
	}, "arpscan", 3000, NULL, 3, NULL, 1) != pdPASS) {
		DBG("failed to create arpscan task, free=%u largest(INTERNAL)=%u largest(8BIT)=%u\n",
			(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
			(unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
		log1(TFT_RED, "FAILED: arpscan task (low RAM) - active LAN scan dead");
	}
	if (xTaskCreatePinnedToCore([](void* _) { // i need a way to still access serial commands while spectrum is active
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
	}, "cmd handler", 3000, NULL, 3, NULL, 1) != pdPASS) {
		DBG("failed to create cmd handler task, free=%u largest(INTERNAL)=%u largest(8BIT)=%u\n",
			(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
			(unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
		log1(TFT_RED, "FAILED: cmd handler task (low RAM) - serial commands dead");
	}
}
void loop() { vTaskDelete(NULL); }  