#pragma once
using QueueHandle_t=void*;
using TaskHandle_t=void*;
using TickType_t=unsigned;
constexpr int pdTRUE=1;
constexpr int pdPASS=1;
#define pdMS_TO_TICKS(x) (x)
