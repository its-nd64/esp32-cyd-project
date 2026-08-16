#pragma once
#include "Arduino.h"
#include "unordered_map"

static uint32_t prevRuntime, prevIdle0Runtime, prevIdle1Runtime;
uint32_t totalRunTime;
volatile UBaseType_t validTaskCount = 0;
float cpuUsage0, cpuUsage1;
TaskStatus_t* taskStatusArray;
float* taskCpuPercent = nullptr; // parallel to taskStatusArray, same index -- % of the
                                  // 1s sample window each task actually ran, so "why is
                                  // core X pegged" narrows to a specific task via 't'
SemaphoreHandle_t monMutex = xSemaphoreCreateMutex();

// Keyed by task handle (stable for a task's lifetime) rather than array index,
// since taskStatusArray's index for a given task can shift whenever the task
// count changes and the array gets reallocated/repopulated.
static unordered_map<TaskHandle_t, uint32_t> prevTaskRuntime;

void init_mon() {
	xTaskCreatePinnedToCore([](void* _) {
		unsigned int orgTaskCount = uxTaskGetNumberOfTasks();
		taskStatusArray = (TaskStatus_t*)malloc(orgTaskCount * sizeof(TaskStatus_t));
		taskCpuPercent = (float*)calloc(orgTaskCount, sizeof(float));
		while (1) {
			if (specPauseTasks) { delay(50); continue; }
			xSemaphoreTake(monMutex, portMAX_DELAY);
			const UBaseType_t taskCount = uxTaskGetNumberOfTasks();
			if (taskCount != orgTaskCount) {
				orgTaskCount = taskCount;
				free(taskStatusArray);
				free(taskCpuPercent);
				taskStatusArray = (TaskStatus_t*)malloc(orgTaskCount * sizeof(TaskStatus_t));
				taskCpuPercent = (float*)calloc(orgTaskCount, sizeof(float));
			}

			totalRunTime = portGET_RUN_TIME_COUNTER_VALUE();
			uxTaskGetSystemState(taskStatusArray, taskCount, &totalRunTime);
			validTaskCount = taskCount;
			uint32_t deltaTotal = totalRunTime - prevRuntime;

			for (UBaseType_t i = 0; i < taskCount; i++) {
				if (strcmp(taskStatusArray[i].pcTaskName, "IDLE0") == 0) {
					cpuUsage0 = totalRunTime ? fabsf(100.0f - ((taskStatusArray[i].ulRunTimeCounter - prevIdle0Runtime) / (float)(totalRunTime - prevRuntime)) * 100.0f) : 0;
					prevIdle0Runtime = taskStatusArray[i].ulRunTimeCounter;
				}
				if (strcmp(taskStatusArray[i].pcTaskName, "IDLE1") == 0) {
					cpuUsage1 = totalRunTime ? fabsf(100.0f - ((taskStatusArray[i].ulRunTimeCounter - prevIdle1Runtime) / (float)(totalRunTime - prevRuntime)) * 100.0f) : 0;
					prevIdle1Runtime = taskStatusArray[i].ulRunTimeCounter;
				}

				TaskHandle_t h = taskStatusArray[i].xHandle;
				auto it = prevTaskRuntime.find(h);
				// First time seeing this handle: seed instead of diffing against 0,
				// same reasoning as the cpuUsage0/1 first-sample skew -- otherwise
				// a newly-tracked task reports its whole runtime-since-boot as this
				// window's percentage.
				uint32_t prev = (it != prevTaskRuntime.end()) ? it->second : taskStatusArray[i].ulRunTimeCounter;
				uint32_t deltaTask = taskStatusArray[i].ulRunTimeCounter - prev;
				taskCpuPercent[i] = deltaTotal ? ((float)deltaTask / deltaTotal) * 100.0f : 0.0f;
				prevTaskRuntime[h] = taskStatusArray[i].ulRunTimeCounter;
			}

			prevRuntime = totalRunTime;
			xSemaphoreGive(monMutex);
			delay(1000);
		}
	}, "mon dude", 1400, NULL, 3, NULL, 1);
}
