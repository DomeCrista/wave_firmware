#pragma once
#include "modem_manager.h"
#include "i2c_diagnostics.h"
#include "diagnostic_history.h"

namespace diagnostics {
// ESP-IDF task stack sizes and uxTaskGetStackHighWaterMark() are in bytes.
constexpr uint32_t task_stack_bytes = 10240;
constexpr uint32_t stack_warning_bytes = 2048;
struct CachedState {
    uint64_t uptime_ms = 0;
    uint32_t free_heap = 0, psram_total = 0, psram_free = 0;
    ModemSnapshot network;
    MqttSnapshot mqtt;
    GnssMetrics gnss;
    GnssSnapshot fix;
    I2cDiagSnapshot i2c;
};
class Logger {
public:
    // Diagnostic task only. Formatting/output never runs in ModemTask incident hooks.
    void tick(const CachedState&);
    void logIncidentSnapshot(Incident reason, const CachedState&);
    static const char* networkStateName(ModemState);
private:
    void summary(const CachedState&);
    void checkStack(bool log_summary);
    // Single Diagnostics task owns this scratch space; no heap allocation or
    // shared static buffer between Logger instances. Formatting holds no lock.
    HistorySnapshot history_;
    bool stack_warning_logged_ = false;
    uint64_t next_summary_ms_ = 60000;
    uint64_t previous_summary_ms_ = 0;
    uint32_t previous_publish_count_ = 0;
};
}
