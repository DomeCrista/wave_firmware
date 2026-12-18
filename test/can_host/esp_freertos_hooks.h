#pragma once
#include "driver/gpio.h"
namespace can_host {
inline bool (*&idleCallback())() { static bool (*callback)() = nullptr; return callback; }
inline int& idleRegistrationResult() { static int result = ESP_OK; return result; }
}
inline int esp_register_freertos_idle_hook_for_cpu(bool (*callback)(), unsigned cpu) {
    assert(cpu == 0);
    if(can_host::idleRegistrationResult()!=ESP_OK)return can_host::idleRegistrationResult();
    can_host::idleCallback()=callback;return ESP_OK;
}
