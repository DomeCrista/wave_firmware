#pragma once
#include "esp_log.h"

// APP_LOG_LEVEL: 0=NORMAL, 1=DEBUG, 2=TRACE. Legacy flag remains compatible.
#ifndef APP_DEBUG_LOGS
#define APP_DEBUG_LOGS 0
#endif
#define APP_LOG_NORMAL 0
#define APP_LOG_LEVEL_DEBUG 1
#define APP_LOG_LEVEL_TRACE 2
#ifndef APP_LOG_LEVEL
#define APP_LOG_LEVEL APP_DEBUG_LOGS
#endif
#if APP_LOG_LEVEL < 0 || APP_LOG_LEVEL > 2
#error "APP_LOG_LEVEL must be 0 (NORMAL), 1 (DEBUG), or 2 (TRACE)"
#endif
#if APP_DEBUG_LOGS != 0 && APP_DEBUG_LOGS != 1
#error "APP_DEBUG_LOGS deve valere 0 oppure 1"
#endif

namespace app_log {
inline void initialize() {
    // Modificare solo i tag del progetto, lasciando al framework gli altri componenti.
    const esp_log_level_t level = APP_LOG_LEVEL ? ESP_LOG_DEBUG : ESP_LOG_INFO;
    const char* tags[] = {"APP", "SYS", "NET", "MODEM", "AT", "MQTT", "GNSS", "I2C", "INCIDENT", "CAN", "CAN-SCHED", "CAN-IRQ", "DRIVE"};
    for (const char* tag : tags)
        esp_log_level_set(tag, level);
}
inline const char* levelName() { return APP_LOG_LEVEL == 2 ? "TRACE" : APP_LOG_LEVEL == 1 ? "DEBUG" : "NORMAL"; }
}

// Usare il logger ESP-IDF direttamente: Arduino può filtrare le macro ESP_LOGx
// secondo CORE_DEBUG_LEVEL, indipendentemente dalla configurazione del progetto.
// L'uscita rimane la console ESP32 e non usa la UART1 riservata al modem.
#define APP_LOG_ERROR(tag, ...) ESP_LOG_LEVEL(ESP_LOG_ERROR, tag, __VA_ARGS__)
#define APP_LOG_WARNING(tag, ...) ESP_LOG_LEVEL(ESP_LOG_WARN, tag, __VA_ARGS__)
#define APP_LOG_INFO(tag, ...) ESP_LOG_LEVEL(ESP_LOG_INFO, tag, __VA_ARGS__)
#if APP_LOG_LEVEL >= 1
#define APP_LOG_DEBUG(tag, ...) ESP_LOG_LEVEL(ESP_LOG_DEBUG, tag, __VA_ARGS__)
#else
// Nessuna formattazione né valutazione degli argomenti quando Debug è disabilitato.
#define APP_LOG_DEBUG(...) do {} while (0)
#endif
#if APP_LOG_LEVEL >= 2
#define APP_LOG_TRACE(tag, ...) ESP_LOG_LEVEL(ESP_LOG_DEBUG, tag, __VA_ARGS__)
#else
#define APP_LOG_TRACE(...) do {} while (0)
#endif
