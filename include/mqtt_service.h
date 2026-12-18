#pragma once
#include "mqtt_publisher.h"

enum class MqttState { disabled, waiting_network, starting, acquiring_client, connecting,
                       connected, reconnect_wait, stopping, error };
struct MqttSnapshot {
    MqttState state = MqttState::disabled;
    bool network_ready = false, connected = false;
    bool will_retain_verified = false; // Not exposed by the documented SIM767XX AT interface.
    uint32_t mqtt_connect_attempts = 0, mqtt_connect_successes = 0, mqtt_disconnects = 0;
    uint32_t mqtt_publish_successes = 0, mqtt_publish_failures = 0, mqtt_reconnects = 0;
    uint32_t mqtt_publish_attempts = 0, mqtt_last_publish_latency_ms = 0;
    size_t mqtt_payload_limit = MqttConfig::unverified_payload_capacity;
    bool mqtt_payload_limit_verified = false;
    uint32_t mqtt_payload_probe_failures = 0, mqtt_oversize_dropped = 0;
    uint64_t mqtt_serialization_us = 0, mqtt_latest_producer_encode_us = 0, mqtt_payload_uart_us = 0;
    uint32_t mqtt_payload_input_ms = 0, mqtt_pub_result_ms = 0;
    size_t mqtt_last_payload_bytes = 0;
    uint64_t mqtt_modem_ack_oldest_can_age_ms = 0, mqtt_queue_age_ms = 0;
    bool mqtt_can_age_observed = false;
    bool mqtt_publish_in_progress = false;
    bool mqtt_publish_observed = false;
    uint64_t mqtt_last_publish_uptime_ms = 0;
    bool mqtt_backlog_draining = false;
    uint32_t mqtt_backlog_drain_count = 0;
    uint64_t mqtt_backlog_drain_start_ms = 0;
    size_t mqtt_backlog_drain_initial_messages = 0;
    uint32_t mqtt_backlog_drain_drained_messages = 0, mqtt_last_drain_messages = 0;
    uint64_t mqtt_last_drain_duration_ms = 0;
    size_t mqtt_backlog_drain_remaining_messages = 0;
    uint64_t mqtt_backlog_drain_live_messages = 0;
    uint32_t mqtt_backlog_drain_total_published = 0, mqtt_backlog_drain_dropped_messages = 0;
    size_t mqtt_queue_size = 0;
    size_t mqtt_queue_payload_bytes = 0, mqtt_queue_psram_bytes = 0;
    uint32_t mqtt_queue_alloc_failures = 0;
    uint32_t mqtt_queue_dropped = 0, mqtt_queue_rejected = 0;
    int mqtt_last_error = 0;
    uint32_t mqtt_reconnect_delay_ms = 0;
};
struct MqttCommand {
    char text[256]{};
    const char* result_prefix = "";
    const uint8_t* bytes = nullptr;
    size_t length = 0;
    uint32_t timeout_ms = 5000;
};

// Runs exclusively on ModemTask, except begin (before task creation), publisher and snapshot.
// No UART API: ModemManager is the existing AtChannel / sole transaction owner.
class MqttService {
public:
    void begin(const uint8_t mac[6]);
    const MqttConfig& config() const { return config_; }
    MqttPublisher& publisher() { return publisher_; }
    bool enabled() const { return enabled_; }
    void tick(uint32_t now, bool network_ready);
    void invalidate(uint32_t now, bool qcrdy = false);
    const MqttCommand* next(uint32_t now); // Only called by the idle AT owner after network work.
    bool onUrc(const char*, uint32_t now);
    void inputWritten(uint64_t duration_us); // Called only by the UART owner after exact-length write.
    void complete(bool transport_ok, bool timeout, uint32_t now);
    // True when next() would start a new publish right now (idle, due, something queued). ModemTask only.
    // Lets the AT owner read the SIM supply voltage just before the transaction, never inside it.
    bool publishAboutToStart(uint32_t now) const;
    bool resultSeen() const { return result_seen_; }
    int diagnosticResult() const { return result_; }
    bool resultOk() const { return !fault_ && result_ == 0 && (!asynchronous() || result_seen_); }
    bool asynchronous() const { return *command_.result_prefix; }
    const MqttCommand& command() const { return command_; }
    MqttSnapshot snapshot() const;
    static const char* stateName(MqttState);
private:
    enum class Step { echo_off, disc, release, stop, start, acquire, ca_upload, ssl_version, ssl_authmode,
                      ssl_ignore_time, ssl_negotiate, ssl_cacert, ssl_sni, mqtt_ssl, version, binary,
                      operation_timeout, payload_test, will_topic, will_message, connect, idle,
                      topic, payload, publish };
    void transition(MqttState);
    void fail(int error, uint32_t now);
    void exportSnapshot();
    uint64_t diagnosticUptime(uint32_t now) const;
    void beginBacklogDrain(uint32_t now);
    void updateBacklogDrain(const MqttQueueMetrics& queue);
    bool isInitialBacklog(uint64_t id) const;
    bool publishing() const { return step_ == Step::topic || step_ == Step::payload || step_ == Step::publish; }
    MqttConfig config_;
    MqttPublisher publisher_;
    MqttMessage inflight_;
    MqttCommand command_;
    MqttSnapshot status_, published_;
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    Step step_ = Step::echo_off;
    bool enabled_ = false, pending_ = false, invalidated_ = false, fault_ = false;
    bool result_seen_ = false, online_pending_ = false, stabilizing_ = false, ca_uploaded_ = false;
    unsigned failures_ = 0;
    int result_ = 0;
    uint32_t retry_at_ = 0, publish_at_ = 0, publish_started_ms_ = 0;
    uint32_t diagnostic_now_ = 0, diagnostic_state_since_ = 0;
    uint32_t diagnostic_last_tick_ = 0;
    uint64_t diagnostic_uptime_ms_ = 0;
    bool diagnostic_backlog_active_ = false;
    uint64_t diagnostic_backlog_progress_ms_ = 0;
    uint64_t diagnostic_backlog_first_id_ = 0, diagnostic_backlog_last_id_ = 0;
    uint32_t stabilization_until_ = 0;
    size_t payload_candidate_ = 0;
    uint32_t payload_started_ms_ = 0, pub_started_ms_ = 0;
    bool pub_result_timed_ = false;
};
