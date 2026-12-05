#pragma once
#include "FreeRTOS.h"
inline QueueHandle_t xQueueCreate(unsigned length, unsigned itemSize) {
  auto* q = new FakeQueue;
  q->capacity = length;
  q->itemSize = itemSize;
  return q;
}
inline int xQueueSend(QueueHandle_t q, const void* item, TickType_t) {
  std::lock_guard<std::mutex> lock(q->m);
  if (q->items.size() >= q->capacity) return pdFALSE;
  const auto* bytes = static_cast<const uint8_t*>(item);
  q->items.emplace_back(bytes, bytes + q->itemSize);
  q->cv.notify_all();
  return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t q, void* item, TickType_t ticks) {
  std::unique_lock<std::mutex> lock(q->m);
  if (!q->cv.wait_for(lock, std::chrono::milliseconds(ticks), [q] { return !q->items.empty(); })) return pdFALSE;
  std::memcpy(item, q->items.front().data(), q->itemSize);
  q->items.pop_front();
  return pdTRUE;
}
inline void xQueueReset(QueueHandle_t q) {
  std::lock_guard<std::mutex> lock(q->m);
  q->items.clear();
}
