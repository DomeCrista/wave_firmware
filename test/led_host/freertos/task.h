#pragma once
#include "../../host/freertos/task.h"
inline void vTaskDelayUntil(TickType_t* wake, TickType_t period) {
    *wake += period;
    if (test_ticks < *wake) vTaskDelay(*wake - test_ticks);
}
