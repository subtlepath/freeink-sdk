#pragma once
#include <thread>

#include "FreeRTOS.h"
inline thread_local FakeTask* fakeCurrentTask = nullptr;
inline int xTaskCreate(void (*fn)(void*), const char*, int, void* arg, int, TaskHandle_t* out) {
  auto* task = new FakeTask;
  if (out) *out = task;  // FreeRTOS writes the handle before the task can run
  std::thread([fn, arg, task] {
    fakeCurrentTask = task;
    fn(arg);
  }).detach();
  return pdPASS;
}
inline TaskHandle_t xTaskGetCurrentTaskHandle() { return fakeCurrentTask; }
inline TickType_t xTaskGetTickCount() {
  using namespace std::chrono;
  static const auto start = steady_clock::now();
  return static_cast<TickType_t>(duration_cast<milliseconds>(steady_clock::now() - start).count());
}
inline void vTaskDelay(TickType_t ticks) { std::this_thread::sleep_for(std::chrono::milliseconds(ticks)); }
inline int xTaskNotifyGive(TaskHandle_t task) {
  std::lock_guard<std::mutex> lock(task->m);
  ++task->notes;
  task->cv.notify_all();
  return pdPASS;
}
inline uint32_t ulTaskNotifyTake(int clear, TickType_t ticks) {
  FakeTask* task = fakeCurrentTask;
  std::unique_lock<std::mutex> lock(task->m);
  task->cv.wait_for(lock, std::chrono::milliseconds(ticks), [task] { return task->notes > 0; });
  const uint32_t notes = task->notes;
  if (notes) task->notes = clear ? 0 : notes - 1;
  return notes;
}
