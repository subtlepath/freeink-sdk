#pragma once
#include "FreeRTOS.h"
inline void vTaskDelay(int) {}
inline unsigned ulTaskNotifyTake(int,TickType_t) { return 0; }
inline int xTaskNotifyGive(TaskHandle_t) { return 1; }
inline TaskHandle_t xTaskGetCurrentTaskHandle() { return nullptr; }
inline TickType_t xTaskGetTickCount() { return 0; }
inline int xTaskCreate(void (*)(void*),const char*,int,void*,int,void**) { return 0; }
