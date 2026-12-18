#include "diagnostic_logger.h"
#include "freertos/task.h"

namespace diagnostics {
const char* Logger::networkStateName(ModemState s) {
    const char* names[] = {"OFFLINE", "BOOTING", "WAIT_SIM", "CONFIGURING", "WAIT_NETWORK",
        "WAIT_PACKET", "OPEN_DATA", "DATA_READY", "RECOVERY", "MODEM_SETTLING"};
    return names[static_cast<unsigned>(s)];
}
void Logger::tick(const CachedState& state) {
    Incident reason;
    if (History::instance().popIncident(reason)) logIncidentSnapshot(reason, state);
    const bool summary_due = state.uptime_ms >= next_summary_ms_;
    if (summary_due) {
        next_summary_ms_ = state.uptime_ms + 60000;
        summary(state);
    }
    // Sample AFTER output so this watermark includes the first summary/incident
    // formatting peak, rather than only the cheap snapshot sampling path.
    checkStack(summary_due);
}
void Logger::checkStack(bool log_summary) {
    const auto hwm = uxTaskGetStackHighWaterMark(nullptr);
    if (log_summary)
        APP_LOG_INFO("SYS", "Diagnostics stack_hwm=%lu bytes stack_size=%lu",
            static_cast<unsigned long>(hwm), static_cast<unsigned long>(task_stack_bytes));
    // The watermark is a lifetime minimum: recovery above the threshold cannot
    // reset it. One warning per Logger/boot avoids permanent per-loop spam.
    if (hwm < stack_warning_bytes && !stack_warning_logged_) {
        stack_warning_logged_ = true;
        APP_LOG_WARNING("SYS", "Diagnostics stack low: stack_hwm=%lu bytes threshold=%lu",
            static_cast<unsigned long>(hwm), static_cast<unsigned long>(stack_warning_bytes));
    }
}
void Logger::summary(const CachedState& s) {
    History::instance().snapshotInto(history_);
    const auto& history = history_;
    const auto& at = history.metrics;
    APP_LOG_INFO("SYS", "===== 60s SUMMARY =====");
    APP_LOG_INFO("SYS", "uptime=%llu free_heap=%lu psram_total=%lu psram_free=%lu psram_used=%lu incident_queue_dropped=%lu",
        static_cast<unsigned long long>(s.uptime_ms), static_cast<unsigned long>(s.free_heap),
        static_cast<unsigned long>(s.psram_total), static_cast<unsigned long>(s.psram_free),
        static_cast<unsigned long>(s.psram_total >= s.psram_free ? s.psram_total - s.psram_free : 0),
        static_cast<unsigned long>(history.incident_queue_dropped));
    char qcrdy_age[64] = "last_qcrdy=never";
    if (s.network.qcrdy_total)
        snprintf(qcrdy_age, sizeof(qcrdy_age), "last_qcrdy_age_ms=%llu", static_cast<unsigned long long>(
            s.uptime_ms >= s.network.qcrdy_last_uptime_ms ? s.uptime_ms - s.network.qcrdy_last_uptime_ms : 0));
    APP_LOG_INFO("NET", "state=%s cereg=%d cgatt=%d netopen=%d qcrdy=%lu recoveries=%lu %s",
        networkStateName(s.network.state), s.network.cereg, s.network.packet_attached, s.network.data_service_ready,
        static_cast<unsigned long>(s.network.qcrdy_total), static_cast<unsigned long>(s.network.modem_recovery_count), qcrdy_age);
    APP_LOG_INFO("NET", "qcrdy_storm_count=%lu qcrdy_storm_start_ms=%llu qcrdy_storm_last_ms=%llu qcrdy_storm_duration_ms=%llu qcrdy_settling_timeouts=%lu",
        static_cast<unsigned long>(s.network.qcrdy_storm_count),
        static_cast<unsigned long long>(s.network.qcrdy_storm_start_ms),
        static_cast<unsigned long long>(s.network.qcrdy_storm_last_ms),
        static_cast<unsigned long long>(s.network.qcrdy_storm_duration_ms),
        static_cast<unsigned long>(s.network.qcrdy_settling_timeouts));
    const auto& mobile = s.network.mobile_network;
    const auto& power = mobile.power;
    char signal_age[24] = "never", csq[16] = "unknown", rssi[16] = "unknown", act[16] = "unknown";
    if (power.observation.has_observation)
        snprintf(signal_age, sizeof(signal_age), "%llu", static_cast<unsigned long long>(
            s.uptime_ms >= power.observation.observed_uptime_ms ? s.uptime_ms - power.observation.observed_uptime_ms : 0));
    if (power.has_csq_code) snprintf(csq, sizeof(csq), "%lu", static_cast<unsigned long>(power.csq_code));
    if (power.has_rssi_dbm) snprintf(rssi, sizeof(rssi), "%ld", static_cast<long>(power.rssi_dbm));
    if (mobile.connection.has_cops_act) snprintf(act, sizeof(act), "%lu", static_cast<unsigned long>(mobile.connection.cops_act));
    const char* technologies[] = {"UNKNOWN", "TWO_G", "THREE_G", "FOUR_G"};
    APP_LOG_INFO("MOBILE", "csq=%s rssi_dbm=%s technology=%s cops_act=%s signal_age_ms=%s invalidated=%d",
        csq, rssi, technologies[static_cast<unsigned>(mobile.connection.technology)], act, signal_age, power.observation.invalidated);
    APP_LOG_INFO("NET", "action_attempts=%lu action_failures=%lu publish_attempts=%lu publish_failures=%lu last_publish_latency_ms=%lu",
        static_cast<unsigned long>(s.network.action_attempts), static_cast<unsigned long>(s.network.action_failures),
        static_cast<unsigned long>(s.mqtt.mqtt_publish_attempts), static_cast<unsigned long>(s.mqtt.mqtt_publish_failures),
        static_cast<unsigned long>(s.mqtt.mqtt_last_publish_latency_ms));
    const uint64_t window_ms = s.uptime_ms - previous_summary_ms_;
    const uint32_t window_published = s.mqtt.mqtt_publish_successes - previous_publish_count_;
    const double publish_rate = window_ms ? static_cast<double>(window_published) * 1000.0 / window_ms : 0;
    previous_summary_ms_ = s.uptime_ms; previous_publish_count_ = s.mqtt.mqtt_publish_successes;
    char publish_age[24] = "never";
    if (s.mqtt.mqtt_publish_observed)
        snprintf(publish_age, sizeof(publish_age), "%llu", static_cast<unsigned long long>(
            s.uptime_ms >= s.mqtt.mqtt_last_publish_uptime_ms ? s.uptime_ms - s.mqtt.mqtt_last_publish_uptime_ms : 0));
    APP_LOG_INFO("MQTT_TIMING", "limit=%u verified=%u bytes=%u encode_us=%llu uart_write_us=%llu payload_ms=%lu pub_result_ms=%lu total_ms=%lu queue_age_ms=%llu oldest_can_age_ms=%llu can_age_valid=%u oversize_dropped=%lu probe_failures=%lu",
        unsigned(s.mqtt.mqtt_payload_limit), s.mqtt.mqtt_payload_limit_verified, unsigned(s.mqtt.mqtt_last_payload_bytes),
        static_cast<unsigned long long>(s.mqtt.mqtt_serialization_us), static_cast<unsigned long long>(s.mqtt.mqtt_payload_uart_us),
        static_cast<unsigned long>(s.mqtt.mqtt_payload_input_ms), static_cast<unsigned long>(s.mqtt.mqtt_pub_result_ms),
        static_cast<unsigned long>(s.mqtt.mqtt_last_publish_latency_ms), static_cast<unsigned long long>(s.mqtt.mqtt_queue_age_ms),
        static_cast<unsigned long long>(s.mqtt.mqtt_modem_ack_oldest_can_age_ms), s.mqtt.mqtt_can_age_observed,
        static_cast<unsigned long>(s.mqtt.mqtt_oversize_dropped), static_cast<unsigned long>(s.mqtt.mqtt_payload_probe_failures));
    APP_LOG_INFO("MQTT", "state=%s connected=%d queue=%u published=%lu failed=%lu dropped=%lu reconnects=%lu connect_attempts=%lu connect_success=%lu disconnects=%lu last_error=%d reconnect_delay_ms=%lu mqtt_publish_rate_hz=%.3f mqtt_last_publish_age_ms=%s queue_messages=%u queue_payload_bytes=%u queue_psram_bytes=%u queue_dropped=%lu queue_alloc_failures=%lu backlog_draining=%d backlog_drain_count=%lu backlog_remaining=%u last_drain_messages=%lu last_drain_duration_ms=%llu backlog_initial_messages=%u backlog_drained_messages=%lu live_messages_during_drain=%llu total_published_during_window=%lu",
        MqttService::stateName(s.mqtt.state), s.mqtt.connected, static_cast<unsigned>(s.mqtt.mqtt_queue_size),
        static_cast<unsigned long>(s.mqtt.mqtt_publish_successes), static_cast<unsigned long>(s.mqtt.mqtt_publish_failures),
        static_cast<unsigned long>(s.mqtt.mqtt_queue_dropped), static_cast<unsigned long>(s.mqtt.mqtt_reconnects),
        static_cast<unsigned long>(s.mqtt.mqtt_connect_attempts), static_cast<unsigned long>(s.mqtt.mqtt_connect_successes),
        static_cast<unsigned long>(s.mqtt.mqtt_disconnects), s.mqtt.mqtt_last_error,
        static_cast<unsigned long>(s.mqtt.mqtt_reconnect_delay_ms), publish_rate, publish_age,
        static_cast<unsigned>(s.mqtt.mqtt_queue_size), static_cast<unsigned>(s.mqtt.mqtt_queue_payload_bytes),
        static_cast<unsigned>(s.mqtt.mqtt_queue_psram_bytes), static_cast<unsigned long>(s.mqtt.mqtt_queue_dropped),
        static_cast<unsigned long>(s.mqtt.mqtt_queue_alloc_failures), s.mqtt.mqtt_backlog_draining,
        static_cast<unsigned long>(s.mqtt.mqtt_backlog_drain_count), static_cast<unsigned>(s.mqtt.mqtt_backlog_drain_remaining_messages),
        static_cast<unsigned long>(s.mqtt.mqtt_last_drain_messages),
        static_cast<unsigned long long>(s.mqtt.mqtt_last_drain_duration_ms),
        static_cast<unsigned>(s.mqtt.mqtt_backlog_drain_initial_messages),
        static_cast<unsigned long>(s.mqtt.mqtt_backlog_drain_drained_messages),
        static_cast<unsigned long long>(s.mqtt.mqtt_backlog_drain_live_messages),
        static_cast<unsigned long>(s.mqtt.mqtt_backlog_drain_total_published));
    APP_LOG_INFO("GNSS", "state=%s valid=%d age_ms=%llu lat=%.7f lon=%.7f queries=%llu valid_responses=%llu failures=%llu fix_losses=%llu fix_recoveries=%llu",
        GnssService::stateName(s.gnss.gnss_state), s.gnss.gnss_position_valid,
        static_cast<unsigned long long>(s.gnss.gnss_fix_age_ms), s.fix.latitude, s.fix.longitude,
        static_cast<unsigned long long>(s.gnss.gnss_queries), static_cast<unsigned long long>(s.gnss.gnss_valid_responses),
        static_cast<unsigned long long>(s.gnss.gnss_query_failures), static_cast<unsigned long long>(s.gnss.gnss_fix_losses),
        static_cast<unsigned long long>(s.gnss.gnss_fix_recoveries));
    APP_LOG_INFO("AT", "total=%llu success=%llu not_ready=%llu failed=%llu timeout=%llu avg_ms=%llu max_ms=%lu total_duration_ms=%llu",
        static_cast<unsigned long long>(at.at_commands_total), static_cast<unsigned long long>(at.at_success),
        static_cast<unsigned long long>(at.at_not_ready), static_cast<unsigned long long>(at.at_failed),
        static_cast<unsigned long long>(at.at_timeouts),
        static_cast<unsigned long long>(at.at_commands_total ? at.at_total_duration_ms / at.at_commands_total : 0),
        static_cast<unsigned long>(at.at_max_duration_ms), static_cast<unsigned long long>(at.at_total_duration_ms));
    APP_LOG_INFO("I2C", "devices=%lu errors=%lu timeouts=%lu",
        static_cast<unsigned long>(s.i2c.i2c_scan_devices), static_cast<unsigned long>(s.i2c.i2c_errors),
        static_cast<unsigned long>(s.i2c.i2c_timeouts));
    APP_LOG_INFO("SYS", "=======================");
}
void Logger::logIncidentSnapshot(Incident reason, const CachedState& s) {
    History::instance().snapshotInto(history_);
    const auto& history = history_;
    const AtEntry* last = history.count ? &history.entries[history.count - 1] : nullptr;
    const char* last_name = *s.network.diagnostic_last_at_name ? s.network.diagnostic_last_at_name : last ? last->command : "none";
    const uint64_t last_at_ms = *s.network.diagnostic_last_at_name ? s.network.diagnostic_last_at_uptime_ms : last ? last->timestamp_ms : 0;
    APP_LOG_WARNING("INCIDENT", "reason=%s uptime=%llu", reasonName(reason), static_cast<unsigned long long>(s.uptime_ms));
    APP_LOG_WARNING("INCIDENT", "NET: state=%s CEREG=%d CGATT=%d NETOPEN=%d qcrdy_total=%lu recovery_count=%lu",
        networkStateName(s.network.state), s.network.cereg, s.network.packet_attached, s.network.data_service_ready,
        static_cast<unsigned long>(s.network.qcrdy_total), static_cast<unsigned long>(s.network.modem_recovery_count));
    APP_LOG_WARNING("INCIDENT", "MQTT: state=%s queue=%u GNSS: state=%s fix_age_ms=%llu",
        MqttService::stateName(s.mqtt.state), static_cast<unsigned>(s.mqtt.mqtt_queue_size),
        GnssService::stateName(s.gnss.gnss_state), static_cast<unsigned long long>(s.gnss.gnss_fix_age_ms));
    APP_LOG_WARNING("INCIDENT", "AT: last_command=%s time_since_last_at_ms=%llu last_at_before_qcrdy=%s phase=%s",
        last_name, static_cast<unsigned long long>(reason == Incident::qcrdy ? s.network.time_since_last_at_ms :
            s.uptime_ms >= last_at_ms ? s.uptime_ms - last_at_ms : 0),
        reason == Incident::qcrdy ? s.network.last_at_before_qcrdy : "n/a",
        reason == Incident::qcrdy ? s.network.qcrdy_phase : "n/a");
    APP_LOG_WARNING("INCIDENT", "AT HISTORY last=%u", static_cast<unsigned>(history.count));
    for (size_t i = 0; i < history.count; ++i) {
        const auto& e = history.entries[i];
        APP_LOG_WARNING("INCIDENT", "AT: id=%lu cmd=%s result=%s duration=%lums timestamp_ms=%llu qcrdy=%d",
            static_cast<unsigned long>(e.id), e.command, resultName(e.result), static_cast<unsigned long>(e.duration_ms),
            static_cast<unsigned long long>(e.timestamp_ms), e.qcrdy_seen);
    }
}
}
