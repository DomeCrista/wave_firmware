#include "diagnostic_logger.h"
#include "freertos/task.h"
#include <cassert>
#include <string>
#include <vector>
#include <thread>
#include <cstdio>

std::vector<std::string> output;
void testLogMessage(const char* tag, const char* text) { output.push_back(std::string(tag) + "|" + text); }
static bool contains(const char* text) {
    for (const auto& line : output) if (line.find(text) != std::string::npos) return true;
    return false;
}
int main() {
    using namespace diagnostics;
    unsigned evaluated = 0;
    APP_LOG_DEBUG("APP", "debug=%u", ++evaluated);
    APP_LOG_TRACE("APP", "trace=%u", ++evaluated);
    assert(evaluated == (APP_LOG_LEVEL == 2 ? 2U : APP_LOG_LEVEL == 1 ? 1U : 0U));
    auto& history = History::instance();
    output.clear();
    for (uint32_t id = 1; id <= 25; ++id)
        history.record(id, id == 1 ? "AT" : "AT+CMQTTPUB=0,1,60,1",
                       id == 25 ? AtResult::timeout : id == 1 ? AtResult::not_ready : AtResult::success,
                       id, 1000 + id, id == 24, id != 25, 0);
    const auto saved = history.snapshot();
    assert(saved.count == 20 && saved.entries[0].id == 6 && saved.entries[19].id == 25);
    assert(saved.entries[18].qcrdy_seen);
    assert(saved.metrics.at_commands_total == 25 && saved.metrics.at_success == 23 && saved.metrics.at_not_ready == 1 && saved.metrics.at_timeouts == 1);
    assert(saved.metrics.at_total_duration_ms == 325 && saved.metrics.at_max_duration_ms == 25);
    assert(!strcmp(saved.entries[0].command, "CMQTTPUB"));
#if APP_LOG_LEVEL >= 1
    assert(output.size() == 25);
    assert(contains("AT|id=24 cmd=CMQTTPUB result=SUCCESS duration=24ms qcrdy=1 urc_result=0"));
#else
    assert(output.empty());
#endif
    output.clear();
    Logger logger; CachedState state; state.network.state = ModemState::online;
    state.network.command_timeout_count = 999; // An independently sampled counter cannot break category totals.
    state.network.cereg = 5; state.network.packet_attached = state.network.data_service_ready = true;
    state.psram_total = 8388608; state.psram_free = 7340032;
    state.mqtt.mqtt_queue_size = 12; state.mqtt.mqtt_queue_payload_bytes = 1234;
    state.mqtt.mqtt_queue_psram_bytes = 1280; state.mqtt.mqtt_queue_dropped = 3;
    state.mqtt.mqtt_queue_alloc_failures = 2;
    state.mqtt.mqtt_backlog_draining = true; state.mqtt.mqtt_backlog_drain_count = 3;
    state.mqtt.mqtt_backlog_drain_remaining_messages = 7;
    state.mqtt.mqtt_backlog_drain_initial_messages = 10; state.mqtt.mqtt_backlog_drain_drained_messages = 3;
    state.mqtt.mqtt_backlog_drain_live_messages = 5; state.mqtt.mqtt_backlog_drain_total_published = 3;
    state.mqtt.mqtt_last_drain_messages = 50; state.mqtt.mqtt_last_drain_duration_ms = 7000;
    observeCsq(state.network.mobile_network.power, "+CSQ: 18,99", mobile_QueryStatus_OK, 59000);
    observeCops(state.network.mobile_network.connection, "+COPS: 0,2,\"22210\",7", mobile_QueryStatus_OK, 59000);
    state.network.action_attempts = 15; state.network.action_failures = 2;
    state.mqtt.mqtt_publish_attempts = 63; state.mqtt.mqtt_publish_failures = 3;
    state.mqtt.mqtt_last_publish_latency_ms = 42;
    state.mqtt.mqtt_publish_successes = 60;
    state.mqtt.mqtt_publish_observed = true; state.mqtt.mqtt_last_publish_uptime_ms = 59000;
    state.uptime_ms = 59999; logger.tick(state); assert(output.empty());
    state.uptime_ms = 60000; logger.tick(state);
    assert(output.size() == 13 && contains("60s SUMMARY") && contains("AT|total=25 success=23 not_ready=1 failed=0 timeout=1 avg_ms=13 max_ms=25"));
    assert(contains("MQTT_TIMING|limit=1203 verified=0") && contains("total_ms=42"));
    assert(contains("Diagnostics stack_hwm=8192 bytes stack_size=10240"));
    assert(contains("MOBILE|csq=18 rssi_dbm=-77 technology=FOUR_G cops_act=7 signal_age_ms=1000 invalidated=0"));
    assert(contains("action_attempts=15 action_failures=2 publish_attempts=63 publish_failures=3 last_publish_latency_ms=42"));
    assert(contains("qcrdy_storm_count=0 qcrdy_storm_start_ms=0 qcrdy_storm_last_ms=0 qcrdy_storm_duration_ms=0 qcrdy_settling_timeouts=0"));
    assert(contains("psram_total=8388608 psram_free=7340032") && contains("last_qcrdy=never"));
    assert(contains("psram_used=1048576"));
    assert(contains("queue_messages=12 queue_payload_bytes=1234 queue_psram_bytes=1280 queue_dropped=3 queue_alloc_failures=2"));
    assert(contains("backlog_draining=1 backlog_drain_count=3 backlog_remaining=7 last_drain_messages=50 last_drain_duration_ms=7000"));
    assert(contains("backlog_initial_messages=10 backlog_drained_messages=3 live_messages_during_drain=5 total_published_during_window=3"));
    assert(contains("mqtt_publish_rate_hz=1.000 mqtt_last_publish_age_ms=1000"));
    for (const auto& line : output) {
        const auto separator = line.find('|');
        assert(line.compare(separator + 1, separator + 2, line.substr(0, separator) + ": ") != 0);
    }
    output.clear(); logger.tick(state); assert(output.empty()); // No per-loop summary spam.
    snprintf(state.network.last_at_before_qcrdy, sizeof(state.network.last_at_before_qcrdy), "AT+CEREG?");
    snprintf(state.network.qcrdy_phase, sizeof(state.network.qcrdy_phase), "NETWORK");
    state.network.time_since_last_at_ms = 123;
    history.incident(Incident::qcrdy); history.incident(Incident::qcrdy); history.incident(Incident::network_loss);
    logger.tick(state);
    assert(contains("INCIDENT|reason=QCRDY") && contains("AT HISTORY last=20"));
    assert(contains("time_since_last_at_ms=123 last_at_before_qcrdy=AT+CEREG? phase=NETWORK"));
    assert(output.size() == 25 && contains("AT: id=6 cmd=CMQTTPUB") && contains("AT: id=25 cmd=CMQTTPUB"));
    output.clear(); logger.tick(state); assert(output.empty());
    state.uptime_ms = 120000; state.mqtt.mqtt_publish_successes = 180;
    state.mqtt.mqtt_last_publish_uptime_ms = 119500;
    state.network.qcrdy_total = 1; state.network.qcrdy_last_uptime_ms = 119000;
    logger.tick(state);
    assert(contains("60s SUMMARY") && contains("Diagnostics stack_hwm=8192"));
    assert(contains("mqtt_publish_rate_hz=2.000 mqtt_last_publish_age_ms=500")); // Window, not lifetime average 1.5 Hz.
    assert(contains("last_qcrdy_age_ms=1000"));
    output.clear(); state.uptime_ms = 180000; logger.tick(state);
    assert(contains("60s SUMMARY") && contains("Diagnostics stack_hwm=8192"));
    assert(contains("mqtt_publish_rate_hz=0.000 mqtt_last_publish_age_ms=60500"));
    output.clear(); state.uptime_ms = 250000; state.mqtt.mqtt_publish_successes = 250;
    logger.tick(state); assert(contains("mqtt_publish_rate_hz=1.000")); // Actual elapsed 70 s, no new timer.
    output.clear(); Logger never_published; CachedState empty_state; empty_state.uptime_ms = 60000;
    never_published.tick(empty_state); assert(contains("mqtt_last_publish_age_ms=never"));
    assert(contains("MOBILE|csq=unknown rssi_dbm=unknown technology=UNKNOWN cops_act=unknown signal_age_ms=never"));
    assert(contains("psram_total=0 psram_free=0 psram_used=0"));
    history.record(26, "AT+CEREG?", AtResult::failed, 10, 2000, false);
    assert(history.snapshot().metrics.at_failed == 1);
    // Snapshot/read contention must not corrupt order or counters. No logs in the reader.
    std::thread reader([&] {
        for (unsigned n = 0; n < 1000; ++n) {
            const auto view = history.snapshot();
            assert(view.count == 20);
            const auto& counts = view.metrics;
            assert(counts.at_commands_total == counts.at_success + counts.at_not_ready + counts.at_failed + counts.at_timeouts);
            for (size_t i = 1; i < view.count; ++i) assert(view.entries[i].id == view.entries[i - 1].id + 1);
        }
    });
    for (unsigned id = 27; id < 127; ++id) history.record(id, "AT", AtResult::success, 1, 2000 + id, false);
    reader.join();
    // A fresh logger simulates the current task's lifetime watermark. Boundary
    // is strict; after the first warning, low-stack ticks/summaries stay quiet.
    output.clear(); Logger stack_logger; CachedState stack_state;
    host_task::stackHighWaterMark() = stack_warning_bytes;
    stack_logger.tick(stack_state); assert(output.empty());
    host_task::stackHighWaterMark() = stack_warning_bytes - 1;
    stack_logger.tick(stack_state);
    assert(output.size() == 1 && contains("Diagnostics stack low: stack_hwm=2047 bytes threshold=2048"));
    output.clear(); stack_logger.tick(stack_state); assert(output.empty());
    stack_state.uptime_ms = 60000; stack_logger.tick(stack_state);
    assert(output.size() == 13 && contains("Diagnostics stack_hwm=2047 bytes stack_size=10240"));
    output.clear(); host_task::stackHighWaterMark() = 0;
    stack_logger.tick(stack_state); assert(output.empty());
    host_task::stackHighWaterMark() = 8192;
    puts("Diagnostics passed: levels, compact AT, chronological bounded history, counters, summary cadence, incidents and concurrent snapshots");
}
