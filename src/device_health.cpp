#include "device_health.h"
#include "esp_freertos_hooks.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_ota_ops.h"
#include "esp_spi_flash.h"
#include <Arduino.h>

namespace {
struct CoreIdle { volatile uint32_t last_us = 0, busy_us = 0; };
CoreIdle core_idle[2];
bool hooks_registered = false;

template <unsigned Core> bool idleHook() {
    CoreIdle& c = core_idle[Core];
    const uint32_t now = static_cast<uint32_t>(esp_timer_get_time());
    const uint32_t previous = c.last_us;
    c.last_us = now;
    if (previous && now - previous > device_health::idle_gap_threshold_us) c.busy_us += now - previous;
    return false; // Called again as fast as possible while the core is idle.
}

health_ResetReason resetReason() {
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return health_ResetReason_RESET_POWERON;
    case ESP_RST_EXT: return health_ResetReason_RESET_EXT;
    case ESP_RST_SW: return health_ResetReason_RESET_SW;
    case ESP_RST_PANIC: return health_ResetReason_RESET_PANIC;
    case ESP_RST_INT_WDT: return health_ResetReason_RESET_INT_WDT;
    case ESP_RST_TASK_WDT: return health_ResetReason_RESET_TASK_WDT;
    case ESP_RST_WDT: return health_ResetReason_RESET_WDT;
    case ESP_RST_DEEPSLEEP: return health_ResetReason_RESET_DEEPSLEEP;
    case ESP_RST_BROWNOUT: return health_ResetReason_RESET_BROWNOUT;
    case ESP_RST_SDIO: return health_ResetReason_RESET_SDIO;
    case ESP_RST_UNKNOWN: return health_ResetReason_RESET_UNKNOWN;
    default: return health_ResetReason_RESET_OTHER;
    }
}
}

namespace device_health {
void begin() {
    if (hooks_registered) return;
    hooks_registered = esp_register_freertos_idle_hook_for_cpu(idleHook<0>, 0) == ESP_OK &&
                       esp_register_freertos_idle_hook_for_cpu(idleHook<1>, 1) == ESP_OK;
}

void capture(health_EspHealth& out, uint64_t now_ms) {
    // Window state and temperature cache belong to the single caller (loopTask).
    static uint32_t window_start_us = 0, busy_at_start[2] = {0, 0};
    static bool window_primed = false, has_load = false;
    static uint32_t load_x10[2] = {0, 0};
    static uint64_t temperature_at_ms = 0; static bool has_temp = false; static int32_t temp_x10 = 0;

    out = health_EspHealth_init_zero;
    out.cpu_freq_mhz = getCpuFrequencyMhz();
    const uint32_t now_us = static_cast<uint32_t>(esp_timer_get_time());
    if (hooks_registered) {
        uint32_t busy[2];
        for (unsigned c = 0; c < 2; ++c) {
            // A core that never reached the idle task since the last hook call is busy right now.
            const uint32_t pending = now_us - core_idle[c].last_us;
            busy[c] = core_idle[c].busy_us + (core_idle[c].last_us && pending > idle_gap_threshold_us ? pending : 0);
        }
        if (!window_primed) { window_start_us = now_us; busy_at_start[0] = busy[0]; busy_at_start[1] = busy[1]; window_primed = true; }
        else if (now_us - window_start_us >= min_window_us) {
            const uint32_t total = now_us - window_start_us;
            load_x10[0] = loadX10(busy[0] - busy_at_start[0], total);
            load_x10[1] = loadX10(busy[1] - busy_at_start[1], total);
            has_load = true;
            window_start_us = now_us; busy_at_start[0] = busy[0]; busy_at_start[1] = busy[1];
        }
        if (has_load) {
            out.has_cpu_load_core0_x10 = out.has_cpu_load_core1_x10 = true;
            out.cpu_load_core0_x10 = load_x10[0]; out.cpu_load_core1_x10 = load_x10[1];
        }
    }
    if (!has_temp || now_ms - temperature_at_ms >= temperature_refresh_ms) {
        const float t = temperatureRead();
        temperature_at_ms = now_ms;
        has_temp = t == t && t > -40.0f && t < 150.0f;
        if (has_temp) temp_x10 = static_cast<int32_t>(t * 10.0f + (t < 0 ? -0.5f : 0.5f));
    }
    if (has_temp) { out.has_temperature_c_x10 = true; out.temperature_c_x10 = temp_x10; }

    out.heap_total = static_cast<uint32_t>(heap_caps_get_total_size(MALLOC_CAP_INTERNAL));
    out.heap_free = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    out.heap_min_free = static_cast<uint32_t>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
    out.heap_largest_block = static_cast<uint32_t>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    out.psram_total = static_cast<uint32_t>(heap_caps_get_total_size(MALLOC_CAP_SPIRAM));
    out.psram_free = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    // Immutable for the whole run: read once (getSketchSize parses the flash image header).
    static uint32_t flash_size = 0, partition_size = 0, image_size = 0; static bool flash_read = false;
    if (!flash_read) {
        flash_read = true;
        flash_size = ESP.getFlashChipSize(); image_size = ESP.getSketchSize();
        if (const esp_partition_t* running = esp_ota_get_running_partition()) partition_size = running->size;
    }
    out.flash_size = flash_size; out.app_partition_size = partition_size; out.app_image_size = image_size;
    out.reset_reason = resetReason();
}
}
