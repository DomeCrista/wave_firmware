#pragma once
#include "FreeRTOS.h"
using TaskHandle_t = void*;
extern uint32_t test_ticks;
extern void (*test_delay_hook)(uint32_t);
inline uint32_t xTaskGetTickCount() { return test_ticks; }
inline void vTaskDelay(uint32_t ticks) {
    if (test_delay_hook) test_delay_hook(ticks);
    test_ticks += ticks;
}
inline void vTaskSuspend(void*) {}
namespace host_task {
inline uint32_t& stackHighWaterMark() { static uint32_t bytes = 8192; return bytes; }
}
inline uint32_t uxTaskGetStackHighWaterMark(TaskHandle_t task) {
    (void)task; return host_task::stackHighWaterMark();
}
inline int xTaskCreate(void (*)(void*), const char*, unsigned, void*, int, TaskHandle_t*) { return pdPASS; }
