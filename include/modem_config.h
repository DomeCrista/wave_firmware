#pragma once
#include <cstdint>

namespace modem_config {
// Probing AT immediato: tempi in millisecondi, senza attesa fissa iniziale.
// Periodo di lettura AT+CBC / AT+CPMUTEMP (slot AT libero, prima del polling GNSS).
constexpr uint32_t health_poll_ms = 5000;
constexpr uint32_t bootstrap_at_timeout_ms = 1000;
constexpr uint32_t bootstrap_retry_ms = 750;
constexpr uint32_t bootstrap_error_retry_ms = 400;
constexpr uint32_t bootstrap_timeout_ms = 60000;
static_assert(bootstrap_at_timeout_ms > 0 && bootstrap_retry_ms > 0 &&
              bootstrap_error_retry_ms > 0 && bootstrap_error_retry_ms <= bootstrap_retry_ms &&
              bootstrap_timeout_ms >= bootstrap_at_timeout_ms &&
              bootstrap_timeout_ms <= 300000, "Temporizzazioni bootstrap non valide");
// Global reset settling: watchdog never bypasses the silence requirement.
constexpr uint32_t QCRDY_QUIET_WINDOW_MS = 2000;
constexpr uint32_t QCRDY_SETTLING_TIMEOUT_MS = 15000;
constexpr uint32_t qcrdy_verify_retry_ms = 2000;
static_assert(QCRDY_QUIET_WINDOW_MS > 0 && QCRDY_QUIET_WINDOW_MS < QCRDY_SETTLING_TIMEOUT_MS,
              "Temporizzazioni settling non valide");
}
