#pragma once
#include "app_log.h"
#include "freertos/FreeRTOS.h"
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cstdio>

namespace diagnostics {
enum class AtResult { success, partial_success, failed, timeout, interrupted, not_ready, corrupted };
inline const char* resultName(AtResult r) {
    const char* names[] = {"SUCCESS", "PARTIAL_SUCCESS", "FAILED", "TIMEOUT", "INTERRUPTED", "NOT_READY", "CORRUPTED"};
    return names[static_cast<unsigned>(r)];
}
enum class Incident { qcrdy, at_timeout, network_loss, mqtt_disconnect, mqtt_repeated_failure };
inline const char* reasonName(Incident r) {
    const char* names[] = {"QCRDY", "AT_TIMEOUT", "NETWORK_UNEXPECTED_LOSS", "MQTT_UNEXPECTED_DISCONNECT", "MQTT_REPEATED_FAILURE"};
    return names[static_cast<unsigned>(r)];
}
struct AtEntry {
    uint32_t id = 0, duration_ms = 0;
    uint64_t timestamp_ms = 0;
    char command[24]{};
    AtResult result = AtResult::failed;
    bool qcrdy_seen = false;
    int urc_result = 0;
    bool has_urc_result = false;
};
struct AtMetrics {
    uint64_t at_commands_total = 0, at_success = 0, at_not_ready = 0, at_failed = 0, at_timeouts = 0;
    uint64_t at_total_duration_ms = 0;
    uint32_t at_max_duration_ms = 0;
};
struct HistorySnapshot {
    AtMetrics metrics;
    AtEntry entries[20]{}; // Chronological: oldest to newest.
    size_t count = 0;
    uint32_t incident_queue_dropped = 0;
};
inline void shortCommand(char* out, size_t capacity, const char* command) {
    const char* name = !strncmp(command, "AT+", 3) ? command + 3 : command;
    size_t n = strcspn(name, "=?\r\n");
    if (n >= capacity) n = capacity - 1;
    memcpy(out, name, n); out[n] = 0;
}
// Shared by ModemTask and the application logger; fixed storage, no heap allocation.
class History {
public:
    static History& instance() { static History history; return history; }
    void record(uint32_t id, const char* command, AtResult result, uint32_t duration,
                uint64_t now, bool qcrdy, bool has_urc = false, int urc_result = 0) {
        AtEntry entry; entry.id = id; entry.duration_ms = duration; entry.timestamp_ms = now;
        entry.result = result; entry.qcrdy_seen = qcrdy;
        entry.has_urc_result = has_urc; entry.urc_result = urc_result;
        shortCommand(entry.command, sizeof(entry.command), command);
        portENTER_CRITICAL(&lock_);
        entries_[next_] = entry; next_ = (next_ + 1) % 20;
        if (count_ < 20) ++count_;
        ++metrics_.at_commands_total;
        if (result == AtResult::success || result == AtResult::partial_success) ++metrics_.at_success;
        else if (result == AtResult::not_ready) ++metrics_.at_not_ready;
        else if (result != AtResult::timeout) ++metrics_.at_failed;
        metrics_.at_total_duration_ms += duration;
        if (duration > metrics_.at_max_duration_ms) metrics_.at_max_duration_ms = duration;
        portEXIT_CRITICAL(&lock_);
        if (has_urc) {
            APP_LOG_DEBUG("AT", "id=%lu cmd=%s result=%s duration=%lums qcrdy=%d urc_result=%d",
                static_cast<unsigned long>(id), entry.command, resultName(result),
                static_cast<unsigned long>(duration), qcrdy, urc_result);
        } else {
            APP_LOG_DEBUG("AT", "id=%lu cmd=%s result=%s duration=%lums qcrdy=%d",
                static_cast<unsigned long>(id), entry.command, resultName(result), static_cast<unsigned long>(duration), qcrdy);
        }
    }
    HistorySnapshot snapshot() const {
        HistorySnapshot copy;
        snapshotInto(copy);
        return copy;
    }
    // Diagnostic consumer can copy directly into persistent storage, avoiding a
    // full history on its task stack. Same lock and semantics as snapshot().
    void snapshotInto(HistorySnapshot& copy) const {
        portENTER_CRITICAL(&lock_);
        copy.metrics = metrics_; copy.count = count_; copy.incident_queue_dropped = dropped_;
        // Derived for standalone history readers; no second mutable UART-timeout counter.
        copy.metrics.at_timeouts = metrics_.at_commands_total - metrics_.at_success - metrics_.at_not_ready - metrics_.at_failed;
        for (size_t i = 0; i < count_; ++i) copy.entries[i] = entries_[(next_ + 20 - count_ + i) % 20];
        portEXIT_CRITICAL(&lock_);
    }
    void incident(Incident reason) {
        portENTER_CRITICAL(&lock_);
        // Coalesce an already-pending cause; bursts must not starve the application.
        for (size_t i = 0; i < event_count_; ++i) {
            const auto pending = events_[(event_head_ + i) % 8];
            if (pending == reason || (reason == Incident::network_loss && pending == Incident::qcrdy)) {
                portEXIT_CRITICAL(&lock_); return;
            }
        }
        if (event_count_ < 8) { events_[(event_head_ + event_count_) % 8] = reason; ++event_count_; }
        else ++dropped_;
        portEXIT_CRITICAL(&lock_);
    }
    bool popIncident(Incident& reason) {
        portENTER_CRITICAL(&lock_);
        if (!event_count_) { portEXIT_CRITICAL(&lock_); return false; }
        reason = events_[event_head_]; event_head_ = (event_head_ + 1) % 8; --event_count_;
        portEXIT_CRITICAL(&lock_); return true;
    }
private:
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    AtEntry entries_[20]{};
    AtMetrics metrics_;
    size_t next_ = 0, count_ = 0, event_head_ = 0, event_count_ = 0;
    Incident events_[8]{};
    uint32_t dropped_ = 0;
};
inline void requestIncident(Incident reason) { History::instance().incident(reason); }
} // namespace diagnostics
