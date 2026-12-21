#ifndef TASK_MANAGER_TEST_TASK_H
#define TASK_MANAGER_TEST_TASK_H
#include "FreeRTOS.h"
TickType_t xTaskGetTickCount(void);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
unsigned uxTaskGetStackHighWaterMark(TaskHandle_t task);
void vTaskDelay(TickType_t ticks);
void vTaskDelayUntil(TickType_t *wake, TickType_t period);
#endif
