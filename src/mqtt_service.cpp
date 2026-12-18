#include "mqtt_service.h"
#include "status_led_service.h"
#include "modem_protocol.h"
#include "app_log.h"
#include "diagnostic_history.h"
#include <cstdio>
#include <cstring>

namespace {
constexpr uint32_t stabilization_ms = 2000;
constexpr uint32_t backlog_progress_interval_ms = 5000;
constexpr uint32_t tls_timeout_ms = 120000; // CCERTDOWN / CSSLCFG per SIM767XX manual.
constexpr size_t backlog_progress_min_messages = 20;
constexpr int error_timeout = -1, error_terminal = -2, error_network = -3, error_qcrdy = -4;
}
const char* MqttService::stateName(MqttState state) {
    const char* const names[] = {"DISABLED", "WAITING_NETWORK", "STARTING", "ACQUIRING_CLIENT",
        "CONNECTING", "CONNECTED", "RECONNECT_WAIT", "STOPPING", "ERROR"};
    return names[static_cast<unsigned>(state)];
}
void MqttService::begin(const uint8_t mac[6]) {
    if (enabled_) return;
    config_.initialize(mac); enabled_ = true;
    transition(MqttState::waiting_network); exportSnapshot();
    APP_LOG_INFO("MQTT", "deviceId=%s clientId=%s broker=%s:%u tls=%u", config_.device_id,
                 config_.client_id, config_.broker, config_.port, config_.tls);
    if (config_.tls && !*config_.username)
        APP_LOG_WARNING("MQTT", "TLS broker without credentials: create include/mqtt_secrets.local.h (see .example)");
    APP_LOG_WARNING("MQTT", "LWT offline QoS1 configured on connect; Will retain NOT verified: documented AT interface has no retain parameter");
}
void MqttService::transition(MqttState next) {
    if (status_.state == next) return;
    const char* reason = next == MqttState::connected ? "connect_result" :
        next == MqttState::waiting_network ? "network_unavailable" :
        next == MqttState::reconnect_wait ? "mqtt_failure" : "session_progress";
    APP_LOG_INFO("MQTT", "%s -> %s reason=%s duration=%lums", stateName(status_.state), stateName(next), reason,
                 static_cast<unsigned long>(diagnostic_now_ - diagnostic_state_since_));
    diagnostic_state_since_ = diagnostic_now_;
    if (status_.state == MqttState::connected && next == MqttState::reconnect_wait)
        diagnostics::requestIncident(diagnostics::Incident::mqtt_disconnect);
    status_.state = next;
    StatusLedService::instance().onMqttState(next);
    status_.connected = next == MqttState::connected;
    if (!status_.connected) status_.mqtt_backlog_draining = false;
    else beginBacklogDrain(diagnostic_now_);
}
uint64_t MqttService::diagnosticUptime(uint32_t now) const {
    return diagnostic_uptime_ms_ + static_cast<uint32_t>(now - diagnostic_last_tick_);
}
void MqttService::beginBacklogDrain(uint32_t now) {
    if (!status_.connected) return;
    if (diagnostic_backlog_active_) {
        status_.mqtt_backlog_draining = true; return; // Preserve the original cohort on reconnect.
    }
    const auto queue = publisher_.metrics();
    if (queue.size < 2) return;
    status_.mqtt_backlog_draining = true;
    diagnostic_backlog_active_ = true;
    diagnostic_backlog_first_id_ = queue.oldest_id;
    diagnostic_backlog_last_id_ = queue.last_enqueued_id;
    ++status_.mqtt_backlog_drain_count;
    status_.mqtt_backlog_drain_start_ms = diagnosticUptime(now);
    status_.mqtt_backlog_drain_initial_messages = queue.size;
    status_.mqtt_backlog_drain_drained_messages = 0;
    status_.mqtt_backlog_drain_remaining_messages = queue.size;
    status_.mqtt_backlog_drain_live_messages = 0;
    status_.mqtt_backlog_drain_total_published = status_.mqtt_backlog_drain_dropped_messages = 0;
    diagnostic_backlog_progress_ms_ = status_.mqtt_backlog_drain_start_ms;
    APP_LOG_INFO("MQTT", "backlog drain started queued=%u", static_cast<unsigned>(queue.size));
}
bool MqttService::isInitialBacklog(uint64_t id) const {
    return diagnostic_backlog_active_ && id >= diagnostic_backlog_first_id_ && id <= diagnostic_backlog_last_id_;
}
void MqttService::updateBacklogDrain(const MqttQueueMetrics& queue) {
    if (!diagnostic_backlog_active_) return;
    status_.mqtt_backlog_drain_live_messages = queue.last_enqueued_id - diagnostic_backlog_last_id_;
    // IDs are assigned at enqueue, never from producer timestamps. New live entries
    // cannot extend the cohort. A dropped in-flight copy can still finish publishing.
    const uint64_t oldest = queue.size ? queue.oldest_id : queue.last_enqueued_id + 1;
    size_t remaining = oldest <= diagnostic_backlog_last_id_
        ? static_cast<size_t>(diagnostic_backlog_last_id_ - oldest + 1) : 0;
    if (publishing() && isInitialBacklog(inflight_.id) && inflight_.id < oldest) ++remaining;
    status_.mqtt_backlog_drain_remaining_messages = remaining;
    if (!status_.mqtt_backlog_draining) return;
    const uint64_t now = diagnosticUptime(diagnostic_now_);
    const uint64_t duration = now - status_.mqtt_backlog_drain_start_ms;
    if (!remaining) {
        status_.mqtt_last_drain_messages = status_.mqtt_backlog_drain_drained_messages;
        status_.mqtt_last_drain_duration_ms = duration;
        status_.mqtt_backlog_draining = diagnostic_backlog_active_ = false;
        status_.mqtt_backlog_drain_dropped_messages = static_cast<uint32_t>(status_.mqtt_backlog_drain_initial_messages) -
            status_.mqtt_backlog_drain_drained_messages;
        APP_LOG_INFO("MQTT", "backlog drain completed initial=%u drained=%lu live_during_drain=%llu duration_ms=%llu total_published_during_window=%lu dropped=%lu",
            static_cast<unsigned>(status_.mqtt_backlog_drain_initial_messages),
            static_cast<unsigned long>(status_.mqtt_last_drain_messages),
            static_cast<unsigned long long>(status_.mqtt_backlog_drain_live_messages),
            static_cast<unsigned long long>(duration), static_cast<unsigned long>(status_.mqtt_backlog_drain_total_published),
            static_cast<unsigned long>(status_.mqtt_backlog_drain_dropped_messages));
    } else if (status_.mqtt_backlog_drain_initial_messages >= backlog_progress_min_messages &&
               now - diagnostic_backlog_progress_ms_ >= backlog_progress_interval_ms) {
        diagnostic_backlog_progress_ms_ = now;
        const double rate = duration ? static_cast<double>(status_.mqtt_backlog_drain_drained_messages) * 1000.0 / duration : 0;
        APP_LOG_INFO("MQTT", "backlog drain progress remaining=%u drained=%lu rate_hz=%.3f",
            static_cast<unsigned>(remaining), static_cast<unsigned long>(status_.mqtt_backlog_drain_drained_messages), rate);
    }
}
void MqttService::exportSnapshot() {
    status_.mqtt_publish_in_progress = publishing() && !invalidated_;
    const auto queue = publisher_.metrics();
    status_.mqtt_latest_producer_encode_us = queue.serialization_us;
    status_.mqtt_payload_limit = publisher_.payloadLimit();
    status_.mqtt_queue_size = queue.size; status_.mqtt_queue_dropped = queue.dropped;
    status_.mqtt_queue_rejected = queue.rejected;
    status_.mqtt_queue_payload_bytes = queue.payload_bytes;
    status_.mqtt_queue_psram_bytes = queue.psram_bytes;
    status_.mqtt_queue_alloc_failures = queue.alloc_failures;
    updateBacklogDrain(queue);
    portENTER_CRITICAL(&lock_); published_ = status_; portEXIT_CRITICAL(&lock_);
}
MqttSnapshot MqttService::snapshot() const {
    portENTER_CRITICAL(&lock_); auto copy = published_; portEXIT_CRITICAL(&lock_); return copy;
}
void MqttService::invalidate(uint32_t now, bool qcrdy) {
    diagnostic_now_ = now;
    if (!enabled_) return;
    stabilizing_ = false;
    if (qcrdy) {
        ca_uploaded_ = false; // Modem reset: re-provision the CA on the next session.
        publisher_.setPayloadLimit(MqttConfig::unverified_payload_capacity);
        status_.mqtt_payload_limit_verified = false; payload_candidate_ = 0;
    }
    if (invalidated_ && !qcrdy) return; // Preserve the original QCRDY/error and deadline.
    if (status_.connected) ++status_.mqtt_disconnects;
    if (publishing() && !invalidated_) {
        ++status_.mqtt_publish_failures;
        publisher_.failed(inflight_);
        publisher_.notifyPublishFailure(now);
    }
    invalidated_ = true; online_pending_ = false; fault_ = false;
    status_.network_ready = false;
    status_.mqtt_last_error = qcrdy ? error_qcrdy : error_network;
    // Keep the active command/binary buffer alive until the AT owner releases its transaction.
    // The queued envelope remains frozen and is retried after LTE and MQTT return.
    if (!pending_) step_ = Step::echo_off;
    retry_at_ = now;
    if (qcrdy || status_.state != MqttState::error) transition(MqttState::waiting_network);
    exportSnapshot();
}
void MqttService::fail(int error, uint32_t now) {
    diagnostic_now_ = now;
    if (status_.connected) ++status_.mqtt_disconnects;
    if (publishing()) {
        ++status_.mqtt_publish_failures;
        publisher_.failed(inflight_);
        publisher_.notifyPublishFailure(now);
    }
    status_.mqtt_last_error = error;
    static const uint32_t delays[] = {0, 2000, 5000, 10000, 30000};
    status_.mqtt_reconnect_delay_ms = delays[failures_ < 4 ? failures_ : 4];
    if (failures_ < 4) ++failures_;
    if (failures_ == 3) diagnostics::requestIncident(diagnostics::Incident::mqtt_repeated_failure);
    retry_at_ = now + status_.mqtt_reconnect_delay_ms;
    ++status_.mqtt_reconnects;
    online_pending_ = false; fault_ = false; step_ = Step::disc;
    transition(MqttState::reconnect_wait);
    APP_LOG_WARNING("MQTT", "mqtt_last_error=%d mqtt_reconnect_delay_ms=%lu", error,
                    static_cast<unsigned long>(status_.mqtt_reconnect_delay_ms));
    exportSnapshot();
}
void MqttService::tick(uint32_t now, bool ready) {
    // Diagnostic clock only: extend the existing tick across millis() wrap.
    diagnostic_uptime_ms_ += static_cast<uint32_t>(now - diagnostic_last_tick_);
    diagnostic_last_tick_ = now;
    diagnostic_now_ = now;
    if (!enabled_) return;
    if (!ready && status_.network_ready) invalidate(now);
    if (ready && !status_.network_ready) {
        stabilization_until_ = now + stabilization_ms;
        stabilizing_ = true;
        APP_LOG_INFO("MQTT", "network ready, stabilization 2000 ms");
    }
    status_.network_ready = ready;
    exportSnapshot();
}
bool MqttService::publishAboutToStart(uint32_t now) const {
    if (!enabled_ || pending_ || !status_.network_ready || status_.state == MqttState::error || stabilizing_ ||
        step_ != Step::idle || !modem_protocol::due(now, publish_at_)) return false;
    if (online_pending_) return true;
    const auto queue = publisher_.metrics();
    return queue.size > 0 || queue.event_pending;
}
const MqttCommand* MqttService::next(uint32_t now) {
    diagnostic_now_ = now;
    if (!enabled_ || pending_ || !status_.network_ready || status_.state == MqttState::error) return nullptr;
    if (stabilizing_) {
        if (!modem_protocol::due(now, stabilization_until_)) return nullptr;
        stabilizing_ = false;
        APP_LOG_INFO("MQTT", "stabilization complete, starting CMQTT flow");
    }
    if (status_.state == MqttState::reconnect_wait && !modem_protocol::due(now, retry_at_)) return nullptr;
    if (status_.state == MqttState::waiting_network || status_.state == MqttState::reconnect_wait) {
        invalidated_ = false;
        step_ = status_.state == MqttState::waiting_network ? Step::echo_off : Step::disc;
        transition(MqttState::starting);
    }
    if (step_ == Step::idle) {
        if (!modem_protocol::due(now, publish_at_)) return nullptr;
        if (online_pending_) {
            // Keep the large in-flight payload in its member storage, off the 6KB task stack.
            inflight_.led = {};
            inflight_.id = 0; inflight_.created_uptime_ms = 0;
            inflight_.oldest_can_sample_ms = UINT64_MAX; inflight_.serialization_us = 0;
            snprintf(inflight_.topic, sizeof(inflight_.topic), "%s", config_.status);
            memcpy(inflight_.payload, "online", 6); inflight_.length = 6;
            inflight_.qos = 1; inflight_.retain = true;
        } else {
            if (!publisher_.peek(inflight_)) return nullptr;
            if (inflight_.length > publisher_.payloadLimit()) {
                if (publisher_.discardOversize(inflight_.id)) ++status_.mqtt_oversize_dropped;
                APP_LOG_WARNING("MQTT", "Queued payload exceeds current modem limit; bytes=%u limit=%u",
                    unsigned(inflight_.length), unsigned(publisher_.payloadLimit()));
                exportSnapshot(); return nullptr;
            }
        }
        ++status_.mqtt_publish_attempts;
        publish_started_ms_ = now;
        step_ = Step::topic;
    }
    command_ = MqttCommand{}; result_seen_ = false; result_ = 0;
    switch (step_) {
    case Step::echo_off: snprintf(command_.text, sizeof(command_.text), "ATE0"); break;
    case Step::disc:
        transition(MqttState::stopping);
        snprintf(command_.text, sizeof(command_.text), "AT+CMQTTDISC=0,60");
        command_.result_prefix = "+CMQTTDISC:"; command_.timeout_ms = 65000; break;
    case Step::release: snprintf(command_.text, sizeof(command_.text), "AT+CMQTTREL=0"); break;
    case Step::stop:
        snprintf(command_.text, sizeof(command_.text), "AT+CMQTTSTOP");
        command_.result_prefix = "+CMQTTSTOP:"; command_.timeout_ms = 15000; break;
    case Step::start:
        transition(MqttState::starting);
        snprintf(command_.text, sizeof(command_.text), "AT+CMQTTSTART");
        command_.result_prefix = "+CMQTTSTART:"; command_.timeout_ms = 15000; break;
    case Step::acquire:
        transition(MqttState::acquiring_client);
        snprintf(command_.text, sizeof(command_.text), "AT+CMQTTACCQ=0,\"%s\",%u", config_.client_id, config_.tls ? 1u : 0u); break;
    case Step::ca_upload: {
        const size_t length = strlen(config_.ca_pem);
        command_.bytes = reinterpret_cast<const uint8_t*>(config_.ca_pem); command_.length = length;
        snprintf(command_.text, sizeof(command_.text), "AT+CCERTDOWN=\"%s\",%u", config_.ca_file, static_cast<unsigned>(length));
        command_.timeout_ms = tls_timeout_ms; break;
    }
    // TLS 1.2 only, server authentication against the CA, certificate dates checked: no insecure fallback.
    case Step::ssl_version: snprintf(command_.text, sizeof(command_.text), "AT+CSSLCFG=\"sslversion\",0,3"); command_.timeout_ms = tls_timeout_ms; break;
    case Step::ssl_authmode: snprintf(command_.text, sizeof(command_.text), "AT+CSSLCFG=\"authmode\",0,1"); command_.timeout_ms = tls_timeout_ms; break;
    case Step::ssl_ignore_time: snprintf(command_.text, sizeof(command_.text), "AT+CSSLCFG=\"ignorelocaltime\",0,0"); command_.timeout_ms = tls_timeout_ms; break;
    case Step::ssl_negotiate: snprintf(command_.text, sizeof(command_.text), "AT+CSSLCFG=\"negotiatetime\",0,60"); command_.timeout_ms = tls_timeout_ms; break;
    case Step::ssl_cacert:
        snprintf(command_.text, sizeof(command_.text), "AT+CSSLCFG=\"cacert\",0,\"%s\"", config_.ca_file); command_.timeout_ms = tls_timeout_ms; break;
    case Step::ssl_sni: snprintf(command_.text, sizeof(command_.text), "AT+CSSLCFG=\"enableSNI\",0,1"); command_.timeout_ms = tls_timeout_ms; break;
    case Step::mqtt_ssl: snprintf(command_.text, sizeof(command_.text), "AT+CMQTTSSLCFG=0,0"); command_.timeout_ms = 10000; break;
    case Step::version: snprintf(command_.text, sizeof(command_.text), "AT+CMQTTCFG=\"version\",0,4"); break;
    case Step::binary: snprintf(command_.text, sizeof(command_.text), "AT+CMQTTCFG=\"checkUTF8\",0,0"); break;
    case Step::operation_timeout: snprintf(command_.text, sizeof(command_.text), "AT+CMQTTCFG=\"optimeout\",0,20"); break;
    case Step::payload_test:
        payload_candidate_ = 0;
        snprintf(command_.text, sizeof(command_.text), "AT+CMQTTPAYLOAD=?"); break;
    case Step::will_topic:
        command_.bytes = reinterpret_cast<const uint8_t*>(config_.status); command_.length = strlen(config_.status);
        snprintf(command_.text, sizeof(command_.text), "AT+CMQTTWILLTOPIC=0,%u", static_cast<unsigned>(command_.length)); break;
    case Step::will_message:
        command_.bytes = reinterpret_cast<const uint8_t*>("offline"); command_.length = 7;
        snprintf(command_.text, sizeof(command_.text), "AT+CMQTTWILLMSG=0,7,1"); break;
    case Step::connect:
        transition(MqttState::connecting); ++status_.mqtt_connect_attempts;
        // The SIM767XX keeps the tcp:// scheme also for TLS (selected by ACCQ server_type). ModemManager redacts the credentials in logs.
        if (*config_.username)
            snprintf(command_.text, sizeof(command_.text), "AT+CMQTTCONNECT=0,\"tcp://%s:%u\",%u,1,\"%s\",\"%s\"",
                     config_.broker, config_.port, config_.keep_alive_s, config_.username, config_.password);
        else
            snprintf(command_.text, sizeof(command_.text), "AT+CMQTTCONNECT=0,\"tcp://%s:%u\",%u,1",
                     config_.broker, config_.port, config_.keep_alive_s);
        command_.result_prefix = "+CMQTTCONNECT:"; command_.timeout_ms = 130000; break;
    case Step::topic:
        command_.bytes = reinterpret_cast<const uint8_t*>(inflight_.topic); command_.length = strlen(inflight_.topic);
        snprintf(command_.text, sizeof(command_.text), "AT+CMQTTTOPIC=0,%u", static_cast<unsigned>(command_.length)); break;
    case Step::payload:
        payload_started_ms_ = now;
        command_.bytes = inflight_.payload; command_.length = inflight_.length;
        snprintf(command_.text, sizeof(command_.text), "AT+CMQTTPAYLOAD=0,%u", static_cast<unsigned>(command_.length)); break;
    case Step::publish:
        pub_started_ms_ = now; pub_result_timed_ = false;
        snprintf(command_.text, sizeof(command_.text), "AT+CMQTTPUB=0,%u,60,%u", inflight_.qos, inflight_.retain);
        command_.result_prefix = "+CMQTTPUB:"; command_.timeout_ms = 65000; break;
    case Step::idle: return nullptr;
    }
    pending_ = true; exportSnapshot(); return &command_;
}
bool MqttService::onUrc(const char* line, uint32_t now) {
    diagnostic_now_ = now;
    if (!modem_protocol::starts(line, "+CMQTT")) return false;
    if (pending_ && step_ == Step::payload_test && modem_protocol::starts(line, "+CMQTTPAYLOAD:")) {
        unsigned first = 9, last = 0, minimum = 0, maximum = 0; int used = 0;
        if (sscanf(line, "+CMQTTPAYLOAD: (%1u-%1u),(%1u-%5u)%n", &first, &last, &minimum, &maximum, &used) == 4 &&
            !line[used] && first == 0 && last <= 1 && minimum == 1 && maximum >= minimum && maximum <= 65535)
            payload_candidate_ = maximum < MqttConfig::payload_capacity ? maximum : MqttConfig::payload_capacity;
        return true;
    }
    int client = -1, code = -1, used = 0;
    if (sscanf(line, "+CMQTTCONNLOST: %d,%d%n", &client, &code, &used) == 2 && !line[used] && client == 0) {
        // Spontaneous disconnect, DNS/transport errors never call LTE recovery.
        if (pending_ && (status_.connected || step_ == Step::connect || publishing())) {
            if (status_.connected) ++status_.mqtt_disconnects;
            fault_ = true; result_ = code ? code : 11;
            transition(MqttState::reconnect_wait); exportSnapshot();
        }
        else if (status_.connected || status_.state == MqttState::connecting) fail(code ? code : 11, now);
    } else if (!strcmp(line, "+CMQTTNONET")) {
        if (pending_ && (status_.connected || step_ == Step::connect || publishing())) {
            if (status_.connected) ++status_.mqtt_disconnects;
            fault_ = true; result_ = 9;
            transition(MqttState::reconnect_wait); exportSnapshot();
        }
        else if (!pending_ && status_.connected) fail(9, now);
    }
    if (pending_ && asynchronous() && modem_protocol::starts(line, command_.result_prefix)) {
        const char* value = line + strlen(command_.result_prefix);
        if (step_ == Step::start || step_ == Step::stop) {
            if (sscanf(value, " %d%n", &code, &used) == 1 && !value[used]) {
                result_seen_ = true; result_ = code;
            }
        } else if (sscanf(value, " %d,%d%n", &client, &code, &used) == 2 && !value[used] && client == 0) {
            result_seen_ = true; result_ = code;
        }
    } else if (pending_ && !asynchronous() &&
               modem_protocol::starts(command_.text, "AT+CMQTT")) {
        // Synchronous writes can report an operation-specific error before ERROR.
        const char* equals = strchr(command_.text + 3, '=');
        char prefix[40]{};
        if (equals) {
            snprintf(prefix, sizeof(prefix), "+%.*s:", static_cast<int>(equals - (command_.text + 3)), command_.text + 3);
            if (modem_protocol::starts(line, prefix) &&
                sscanf(line + strlen(prefix), " %d,%d%n", &client, &code, &used) == 2 &&
                !(line + strlen(prefix))[used] && client == 0) result_ = code;
        }
    }
    if (pending_ && step_ == Step::publish && result_seen_ && !pub_result_timed_) {
        status_.mqtt_pub_result_ms = now - pub_started_ms_; pub_result_timed_ = true;
    }
    return true; // Never let a MQTT URC satisfy GNSS/network response matching.
}
void MqttService::complete(bool transport_ok, bool timeout, uint32_t now) {
    diagnostic_now_ = now;
    if (!pending_) return;
    pending_ = false;
    if (invalidated_ || !status_.network_ready) {
        step_ = Step::echo_off; exportSnapshot(); return;
    }
    if (step_ == Step::payload_test) {
        if (transport_ok && !timeout && !fault_ && payload_candidate_) {
            publisher_.setPayloadLimit(payload_candidate_);
            status_.mqtt_payload_limit_verified = true;
            APP_LOG_INFO("MQTT", "CMQTTPAYLOAD capability verified firmware_limit=%u", unsigned(payload_candidate_));
        } else {
            ++status_.mqtt_payload_probe_failures;
            APP_LOG_WARNING("MQTT", "CMQTTPAYLOAD capability unavailable; keeping limit=%u verified=%u",
                unsigned(publisher_.payloadLimit()), status_.mqtt_payload_limit_verified);
        }
        step_ = Step::will_topic; exportSnapshot(); return; // Optional diagnostic never escalates LTE.
    }
    if (step_ == Step::payload) status_.mqtt_payload_input_ms = now - payload_started_ms_;
    bool ok = transport_ok && result_ == 0 && (!asynchronous() || result_seen_) && !fault_;
    if (step_ == Step::disc) {
        // Idempotent stale-session cleanup: not acquired / not connected / already stopped is normal.
        step_ = Step::release;
    } else if (step_ == Step::release) step_ = Step::stop;
    else if (step_ == Step::stop) step_ = Step::start;
    else if (!ok) {
        fail(timeout ? error_timeout : result_ ? result_ : error_terminal, now);
    } else {
        switch (step_) {
        case Step::echo_off: step_ = Step::disc; break;
        case Step::start: step_ = Step::acquire; break;
        case Step::acquire: step_ = !config_.tls ? Step::version : ca_uploaded_ ? Step::ssl_version : Step::ca_upload; break;
        case Step::ca_upload: ca_uploaded_ = true; step_ = Step::ssl_version; break;
        case Step::ssl_version: step_ = Step::ssl_authmode; break;
        case Step::ssl_authmode: step_ = Step::ssl_ignore_time; break;
        case Step::ssl_ignore_time: step_ = Step::ssl_negotiate; break;
        case Step::ssl_negotiate: step_ = Step::ssl_cacert; break;
        case Step::ssl_cacert: step_ = Step::ssl_sni; break;
        case Step::ssl_sni: step_ = Step::mqtt_ssl; break;
        case Step::mqtt_ssl: step_ = Step::version; break;
        case Step::version: step_ = Step::binary; break;
        case Step::binary: step_ = Step::operation_timeout; break;
        case Step::operation_timeout: step_ = Step::payload_test; break;
        case Step::will_topic: step_ = Step::will_message; break;
        case Step::will_message: step_ = Step::connect; break;
        case Step::connect:
            ++status_.mqtt_connect_successes; failures_ = 0;
            status_.mqtt_last_error = 0; status_.mqtt_reconnect_delay_ms = 0;
            transition(MqttState::connected); online_pending_ = true;
            publish_at_ = now; step_ = Step::idle; break;
        case Step::topic: step_ = Step::payload; break;
        case Step::payload: step_ = Step::publish; break;
        case Step::publish: {
            StatusLedService::instance().notifyModemPublish(now);
            ++status_.mqtt_publish_successes;
            status_.mqtt_last_publish_latency_ms = now - publish_started_ms_;
            status_.mqtt_publish_observed = true;
            status_.mqtt_last_publish_uptime_ms = diagnostic_uptime_ms_ + static_cast<uint32_t>(now - diagnostic_last_tick_);
            status_.mqtt_last_payload_bytes = inflight_.length;
            status_.mqtt_serialization_us = inflight_.serialization_us;
            status_.mqtt_can_age_observed = inflight_.oldest_can_sample_ms != UINT64_MAX;
            const uint64_t ack = diagnosticUptime(now);
            status_.mqtt_modem_ack_oldest_can_age_ms = status_.mqtt_can_age_observed && ack >= inflight_.oldest_can_sample_ms ? ack - inflight_.oldest_can_sample_ms : 0;
            status_.mqtt_queue_age_ms = !online_pending_ && ack >= inflight_.created_uptime_ms ? ack - inflight_.created_uptime_ms : 0;
            APP_LOG_DEBUG("MQTT", "publish bytes=%u encode_us=%llu uart_us=%llu payload_ms=%lu pub_result_ms=%lu total_ms=%lu queue=%u can_age_ms=%llu queue_age_ms=%llu can_age_valid=%u can_source_age_ms=%llu",
                unsigned(inflight_.length), static_cast<unsigned long long>(status_.mqtt_serialization_us),
                static_cast<unsigned long long>(status_.mqtt_payload_uart_us), static_cast<unsigned long>(status_.mqtt_payload_input_ms),
                static_cast<unsigned long>(status_.mqtt_pub_result_ms), static_cast<unsigned long>(status_.mqtt_last_publish_latency_ms),
                unsigned(publisher_.metrics().size), static_cast<unsigned long long>(status_.mqtt_modem_ack_oldest_can_age_ms),
                static_cast<unsigned long long>(status_.mqtt_queue_age_ms), unsigned(status_.mqtt_can_age_observed),
                static_cast<unsigned long long>(status_.mqtt_can_age_observed && inflight_.created_uptime_ms>=inflight_.oldest_can_sample_ms?
                    inflight_.created_uptime_ms-inflight_.oldest_can_sample_ms:0));
            if (online_pending_) {
                online_pending_ = false;
            } else {
                if (status_.mqtt_backlog_draining) {
                    ++status_.mqtt_backlog_drain_total_published;
                    if (isInitialBacklog(inflight_.id)) ++status_.mqtt_backlog_drain_drained_messages;
                }
                publisher_.confirmed(inflight_, now);
                publisher_.acknowledge(inflight_.id, now);
            }
            step_ = Step::idle; publish_at_ = now + MqttConfig::publish_interval_ms; break;
        }
        default: break;
        }
    }
    exportSnapshot();
}

void MqttService::inputWritten(uint64_t duration_us) {
    if (pending_ && step_ == Step::payload) status_.mqtt_payload_uart_us = duration_us;
}
