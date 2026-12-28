#pragma once
#include "Arduino.h"
#include "unordered_map"
#include "types.h"

static uint32_t prevRuntime, prevIdle0Runtime, prevIdle1Runtime;
uint32_t totalRunTime;
volatile UBaseType_t validTaskCount = 0;
float cpuUsage0, cpuUsage1;
TaskStatus_t* taskStatusArray;
float* taskCpuPercent = nullptr;   // parallel to taskStatusArray: % of the 1s window each task ran
SemaphoreHandle_t monMutex = xSemaphoreCreateMutex();

// Keyed by task handle: array indices shift when the task count changes.
static bool monFirstSample = true;
static unordered_map<TaskHandle_t, uint32_t, std::hash<TaskHandle_t>, std::equal_to<TaskHandle_t>,
	PsramAllocator<std::pair<const TaskHandle_t, uint32_t>>> prevTaskRuntime;

#define STACK_WARN_THRESHOLD_BYTES 256
#define STACK_WARN_INTERVAL_MS 60000
struct StackWarnState { char name[configMAX_TASK_NAME_LEN]; unsigned long lastWarned; };
static StackWarnState stackWarnState[24];
static int stackWarnCount = 0;

void checkStackHeadroom(const char *name, uint32_t headroomBytes) {
	if (headroomBytes >= STACK_WARN_THRESHOLD_BYTES) return;
	unsigned long now = millis();
	for (int i = 0; i < stackWarnCount; i++) {
		if (!strcmp(stackWarnState[i].name, name)) {
			if (now - stackWarnState[i].lastWarned < STACK_WARN_INTERVAL_MS) return;
			stackWarnState[i].lastWarned = now;
			DBG("LOW STACK: task '%s' has %u bytes headroom\n", name, (unsigned)headroomBytes);
			return;
		}
	}
	if (stackWarnCount < 24) {
		strlcpy(stackWarnState[stackWarnCount].name, name, sizeof(stackWarnState[stackWarnCount].name));
		stackWarnState[stackWarnCount].lastWarned = now;
		stackWarnCount++;
		DBG("LOW STACK: task '%s' has %u bytes headroom\n", name, (unsigned)headroomBytes);
	}
}

void init_mon() {
	if (xTaskCreatePinnedToCore([](void* _) {
		unsigned int orgTaskCount = 0;
		while (1) {
			if (specPauseTasks) { delay(50); continue; }
			xSemaphoreTake(monMutex, portMAX_DELAY);
			const UBaseType_t taskCount = uxTaskGetNumberOfTasks();
			if (taskCount != orgTaskCount || !taskStatusArray || !taskCpuPercent) {
				TaskStatus_t *newStatusArray = (TaskStatus_t*)malloc(taskCount * sizeof(TaskStatus_t));
				float *newCpuPercent = (float*)calloc(taskCount, sizeof(float));
				if (newStatusArray && newCpuPercent) {
					free(taskStatusArray);
					free(taskCpuPercent);
					taskStatusArray = newStatusArray;
					taskCpuPercent = newCpuPercent;
					orgTaskCount = taskCount;
				} else {
					free(newStatusArray);
					free(newCpuPercent);
					DBG("mon: alloc for %u tasks failed, heap:%u\n", (unsigned)taskCount, (unsigned)ESP.getFreeHeap());
				}
			}
			if (!taskStatusArray || !taskCpuPercent) {
				xSemaphoreGive(monMutex);
				delay(1000);
				continue;
			}
			// Bound by what is allocated (orgTaskCount), not the live task count.
			const UBaseType_t safeCount = (taskCount < orgTaskCount) ? taskCount : orgTaskCount;

			totalRunTime = portGET_RUN_TIME_COUNTER_VALUE();
			uxTaskGetSystemState(taskStatusArray, safeCount, &totalRunTime);
			validTaskCount = safeCount;
			uint32_t deltaTotal = totalRunTime - prevRuntime;

			for (UBaseType_t i = 0; i < safeCount; i++) {
				if (strcmp(taskStatusArray[i].pcTaskName, "IDLE0") == 0) {
					cpuUsage0 = (!monFirstSample && totalRunTime) ? fabsf(100.0f - ((taskStatusArray[i].ulRunTimeCounter - prevIdle0Runtime) / (float)(totalRunTime - prevRuntime)) * 100.0f) : 0;
					prevIdle0Runtime = taskStatusArray[i].ulRunTimeCounter;
				}
				if (strcmp(taskStatusArray[i].pcTaskName, "IDLE1") == 0) {
					cpuUsage1 = (!monFirstSample && totalRunTime) ? fabsf(100.0f - ((taskStatusArray[i].ulRunTimeCounter - prevIdle1Runtime) / (float)(totalRunTime - prevRuntime)) * 100.0f) : 0;
					prevIdle1Runtime = taskStatusArray[i].ulRunTimeCounter;
				}

				TaskHandle_t h = taskStatusArray[i].xHandle;
				auto it = prevTaskRuntime.find(h);
				// First sighting: seed, otherwise runtime since boot counts as this window.
				uint32_t prev = (it != prevTaskRuntime.end()) ? it->second : taskStatusArray[i].ulRunTimeCounter;
				uint32_t deltaTask = taskStatusArray[i].ulRunTimeCounter - prev;
				taskCpuPercent[i] = deltaTotal ? ((float)deltaTask / deltaTotal) * 100.0f : 0.0f;
				prevTaskRuntime[h] = taskStatusArray[i].ulRunTimeCounter;

				checkStackHeadroom(taskStatusArray[i].pcTaskName, taskStatusArray[i].usStackHighWaterMark);
			}

			for (auto it = prevTaskRuntime.begin(); it != prevTaskRuntime.end(); ) {
				bool stillAlive = false;
				for (UBaseType_t i = 0; i < safeCount; i++) {
					if (taskStatusArray[i].xHandle == it->first) { stillAlive = true; break; }
				}
				if (stillAlive) ++it;
				else it = prevTaskRuntime.erase(it);
			}

			prevRuntime = totalRunTime;
			monFirstSample = false;
			xSemaphoreGive(monMutex);
			delay(1000);
		}
	}, "mon dude", 2500, NULL, 3, NULL, 1) != pdPASS) DBG("failed to create mon dude task\n");
}
