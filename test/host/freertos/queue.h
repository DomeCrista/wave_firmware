#pragma once
#include "FreeRTOS.h"
#include <cstddef>
#include <cstring>
#include <deque>
#include <vector>
using QueueHandle_t = void*;
struct TestQueue { size_t capacity, size; std::deque<std::vector<uint8_t>> entries; };
inline QueueHandle_t xQueueCreate(unsigned count, unsigned size) {
    return new TestQueue{count, size, {}};
}
inline void vQueueDelete(QueueHandle_t q) { delete static_cast<TestQueue*>(q); }
inline int xQueueReset(QueueHandle_t q) {
    auto* queue = static_cast<TestQueue*>(q);
    if (!queue) return 0;
    queue->entries.clear(); return pdPASS;
}
inline int xQueueSend(QueueHandle_t q, const void* value, unsigned) {
    auto* queue = static_cast<TestQueue*>(q);
    if (!queue || queue->entries.size() == queue->capacity) return 0;
    const auto* bytes = static_cast<const uint8_t*>(value);
    queue->entries.emplace_back(bytes, bytes + queue->size); return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t q, void* value, unsigned) {
    auto* queue = static_cast<TestQueue*>(q);
    if (!queue || queue->entries.empty()) return 0;
    memcpy(value, queue->entries.front().data(), queue->size);
    queue->entries.pop_front(); return pdTRUE;
}
