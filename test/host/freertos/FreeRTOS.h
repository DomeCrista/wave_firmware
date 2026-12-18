#pragma once
#include <cstdint>
#include <mutex>
using portMUX_TYPE = std::mutex;
using TickType_t = uint32_t;
constexpr int pdTRUE = 1, pdPASS = 1, portTICK_PERIOD_MS = 1;
#define portMUX_INITIALIZER_UNLOCKED {}
#define pdMS_TO_TICKS(ms) (ms)
#define portENTER_CRITICAL(mux) ((mux)->lock())
#define portEXIT_CRITICAL(mux) ((mux)->unlock())
