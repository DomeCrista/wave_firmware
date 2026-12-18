#pragma once
#include "../../host/freertos/FreeRTOS.h"
#ifdef HOST_CAN_TICK_MS
// Override conversions without changing the shared modem/analytics fixtures.
#undef pdMS_TO_TICKS
#define pdMS_TO_TICKS(ms) ((ms) / HOST_CAN_TICK_MS)
#define portTICK_PERIOD_MS HOST_CAN_TICK_MS
#endif
using BaseType_t = int;
constexpr BaseType_t pdFALSE = 0;
#define portYIELD_FROM_ISR() do {} while (0)
#define portENTER_CRITICAL_ISR(mux) portENTER_CRITICAL(mux)
#define portEXIT_CRITICAL_ISR(mux) portEXIT_CRITICAL(mux)
