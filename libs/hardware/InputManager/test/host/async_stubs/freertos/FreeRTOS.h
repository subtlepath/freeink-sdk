#pragma once
// FreeRTOS on threads, for the async polling test: tasks are detached std::threads, task
// notifications and queues wait on condition variables, and a tick is a real millisecond.
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <mutex>
#include <vector>
using TickType_t = uint32_t;
struct FakeTask {
  std::mutex m;
  std::condition_variable cv;
  uint32_t notes = 0;
};
struct FakeQueue {
  std::mutex m;
  std::condition_variable cv;
  size_t capacity = 0, itemSize = 0;
  std::deque<std::vector<uint8_t>> items;
};
using TaskHandle_t = FakeTask*;
using QueueHandle_t = FakeQueue*;
constexpr int pdTRUE = 1, pdFALSE = 0, pdPASS = 1;
#define pdMS_TO_TICKS(x) (static_cast<TickType_t>(x))
