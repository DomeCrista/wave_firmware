#include "modem_manager.h"
#include "status_led_service.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "app_log.h"
#include "modem_config.h"
#include "i2c_diagnostics.h"
#include "board_pins.h"
#include "diagnostic_history.h"
#if defined(__has_include)
#  if __has_include("mqtt_secrets.local.h")
#    include "mqtt_secrets.local.h" // Optional MODEM_APN (git-ignored).
#  endif
#endif
#ifndef MODEM_APN
#  define MODEM_APN "internet" // Placeholder: set your SIM operator APN in mqtt_secrets.local.h.
#endif
#include <cassert>
#include <cstdio>
#include <cstring>

using namespace modem_protocol;
namespace {
constexpr uart_port_t modem_uart = UART_NUM_1;
constexpr int tx_pin = board_pins::modem_tx, rx_pin = board_pins::modem_rx, baud = 115200, cid = 1;
constexpr char apn[] = MODEM_APN;
constexpr uint32_t health_ms = 600000, natural_wait_ms = 120000;
constexpr uint32_t operator_wait_ms = 120000, radio_cooldown_ms = 600000;
constexpr const char* tag = "NET";
constexpr unsigned max_data_open_attempts = 4;
uint32_t recoveryBackoff(unsigned failures) {
    return failures >= 6 ? 30000 : (failures ? failures : 1) * 5000U;
}
uint32_t nowMs() { return xTaskGetTickCount() * portTICK_PERIOD_MS; }
const char* stateName(ModemState s) {
    static const char* names[] = {"OFFLINE", "BOOTING", "WAIT_SIM", "CONFIGURING",
        "WAIT_NETWORK", "WAIT_PACKET", "OPEN_DATA", "DATA_READY", "RECOVERY", "MODEM_SETTLING"};
    return names[static_cast<unsigned>(s)];
}
}
ModemManager& ModemManager::instance() { static ModemManager manager; return manager; }
bool ModemManager::begin() {
    // Chiamare una sola volta da setup, prima che altri componenti inviino richieste.
    if (task_) return true;
    requests_ = xQueueCreate(8, sizeof(ModemRequest));
    if (!requests_) return false;
    backend_events_ = xQueueCreate(8, sizeof(ModemRequest));
    if (!backend_events_) { vQueueDelete(requests_); requests_ = nullptr; return false; }
    if (xTaskCreate(taskEntry, "ModemTask", 6144, this, 1, &task_) != pdPASS) {
        vQueueDelete(backend_events_); backend_events_ = nullptr;
        vQueueDelete(requests_); requests_ = nullptr; task_ = nullptr; return false;
    }
    return true;
}
bool ModemManager::request(ModemRequest r) {
    QueueHandle_t queue = (r == ModemRequest::backend_up || r == ModemRequest::backend_down)
        ? backend_events_ : requests_;
    return queue && xQueueSend(queue, &r, 0) == pdTRUE;
}
ModemSnapshot ModemManager::snapshot() const {
    portENTER_CRITICAL(&lock_); auto copy = published_; portEXIT_CRITICAL(&lock_); return copy;
}
GnssSnapshot ModemManager::gnssSnapshot() const {
    return gnss_service_.snapshot();
}
void ModemManager::networkSnapshots(ModemSnapshot& network, MqttSnapshot& mqtt) const {
    portENTER_CRITICAL(&lock_); network = published_; mqtt = published_mqtt_; portEXIT_CRITICAL(&lock_);
}
void ModemManager::publish() {
    assert(status_.state != ModemState::online || status_.isDataReadyInvariant());
    if (qcrdy_storm_active_) status_.qcrdy_storm_duration_ms = gnss_uptime_ - status_.qcrdy_storm_start_ms;
    status_.at_stable = modemStable();
    StatusLedService::instance().onNetworkState(status_.state, status_.error,
        status_.state == ModemState::online && status_.modem_ready && status_.sim_ready &&
        status_.isDataReadyInvariant() && !qcrdy_pending_ && !qcrdy_checking_);
    status_.gnss_active = active_ == Op::gnss_on || active_ == Op::gnss_power;
    const auto mqtt = mqtt_service_.snapshot();
    portENTER_CRITICAL(&lock_); published_ = status_; published_mqtt_ = mqtt; portEXIT_CRITICAL(&lock_);
}
bool ModemManager::modemStable() const {
    if (!status_.modem_ready || boot_probing_ || startup_rx_ != StartupRx::normal ||
        qcrdy_pending_ || qcrdy_checking_ || quarantine_ || sync_needed_) return false;
    switch (status_.state) {
    case ModemState::sim_wait: case ModemState::configuring: case ModemState::network_wait:
    case ModemState::packet_wait: case ModemState::data_open: case ModemState::online: return true;
    default: return false;
    }
}
bool ModemManager::gnssNetworkReady() const {
    return modemStable() && status_.state == ModemState::online && status_.sim_ready &&
        status_.isDataReadyInvariant();
}
bool ModemManager::gnssAllowed(uint32_t now) const {
    return gnssNetworkReady() && gnss_network_waiting_ &&
        due(now, gnss_network_since_ + gnss_config::GNSS_NETWORK_STABLE_DELAY_MS);
}
void ModemManager::recordQcrdy(uint32_t now) {
    const uint64_t uptime = gnssNow(now);
    invalidateMobile(status_.mobile_network, uptime);
    invalidateModemHealth(status_.modem_health, uptime);
    signal_due_ms_ = uptime + 10000; operator_due_ms_ = uptime + 1000;
    supply_due_ms_ = uptime + 2000; module_temp_due_ms_ = uptime + 4500;
    const auto gnss = gnss_service_.metrics(uptime); // Capture before suspension/reset of the interval counter.
    const auto i2c = I2cDiagnostics::instance().snapshot(); // Cached only: never access Wire/GPIO from ModemTask.
    (void)gnss; (void)i2c; // Detailed cached diagnostics are printed only in TRACE.
    ++status_.qcrdy_count; status_.last_qcrdy_ms = now;
    if (!qcrdy_storm_active_) {
        qcrdy_storm_active_ = true;
        status_.qcrdy_storm_count = 0; status_.qcrdy_storm_start_ms = uptime;
        qcrdy_watchdog_ms_ = now;
        diagnostics::requestIncident(diagnostics::Incident::qcrdy);
    }
    ++status_.qcrdy_storm_count;
    status_.qcrdy_storm_last_ms = uptime;
    status_.qcrdy_storm_duration_ms = uptime - status_.qcrdy_storm_start_ms;
    status_.qcrdy_total = status_.qcrdy_count; status_.qcrdy_last_uptime_ms = uptime;
    const char* phase = active_ == Op::none ? "IDLE" : active_ == Op::mqtt ? "MQTT" : gnssOp(active_) ? "GNSS" : "NETWORK";
    snprintf(status_.qcrdy_phase, sizeof(status_.qcrdy_phase), "%s", phase);
    status_.time_since_last_at_ms = now - last_command_ms_;
    if (active_ == Op::none) ++status_.qcrdy_during_idle;
    else if (gnssOp(active_)) ++status_.qcrdy_during_gnss;
    else ++status_.qcrdy_during_network;
    snprintf(status_.last_at_before_qcrdy, sizeof(status_.last_at_before_qcrdy), "%s", command_);
    APP_LOG_TRACE(tag, "QCRDY #%lu; phase=%s; lastAT=%s; CEREG=%d; CGATT=%d; NETOPEN_verified=%d; GNSS=%s; "
                 "queries_since_QCRDY=%llu; power_on_observed=%d; since_power_on_ms=%llu; "
                 "query_observed=%d; since_query_ms=%llu; I2C_enabled=%d; I2C_initialized=%d; "
                 "I2C_errors=%lu; SDA_state=%s; SCL_state=%s",
                 static_cast<unsigned long>(status_.qcrdy_total), phase, command_, status_.cereg,
                 status_.packet_attached, status_.data_service_ready, GnssService::stateName(gnss.gnss_state),
                 static_cast<unsigned long long>(gnss.gnss_queries_since_last_qcrdy), gnss.gnss_power_on_observed,
                 static_cast<unsigned long long>(gnss.time_since_gnss_power_on_ms), gnss.gnss_query_observed,
                 static_cast<unsigned long long>(gnss.time_since_last_gnss_query_ms), i2c.enabled, i2c.initialized,
                 static_cast<unsigned long>(i2c.i2c_errors), I2cDiagnostics::lineName(i2c.sda_state), I2cDiagnostics::lineName(i2c.scl_state));
    gnss_service_.noteQcrdy(); gnss_network_waiting_ = false;
    APP_LOG_WARNING("MODEM", "QCRDY storm %s count=%lu total=%lu last_at_before_qcrdy=%s time_since_last_at_ms=%llu phase=%s",
        status_.qcrdy_storm_count == 1 ? "started" : "update",
        static_cast<unsigned long>(status_.qcrdy_storm_count), static_cast<unsigned long>(status_.qcrdy_total),
        *command_ ? command_ : "none", static_cast<unsigned long long>(status_.time_since_last_at_ms), phase);
}
void ModemManager::enterQcrdySettling(uint32_t now) {
    // Preserve the pre-reset context once per episode; never resume an interrupted write.
    const bool first = status_.qcrdy_storm_count == 1;
    if (first) {
        qcrdy_resume_ = active_ != Op::none ? active_ : next_;
        qcrdy_resume_state_ = status_.state;
    }
    mqtt_service_.invalidate(now, true);
    if (active_ != Op::none) {
        const Op interrupted = active_;
        command_qcrdy_seen_ = true; terminal_ok_ = false;
        recordCommandResult(interrupted, CommandResult::failed, now);
        active_ = Op::none;
        if (interrupted == Op::mqtt) mqtt_service_.complete(false, false, now);
    }
    qcrdy_pending_ = true; qcrdy_checking_ = false;
    qcrdy_checks_valid_ = qcrdy_ok_ = false;
    qcrdy_last_startup_ms_ = now; qcrdy_not_before_ = now;
    boot_probing_ = false; startup_rx_ = StartupRx::normal;
    quarantine_ = sync_needed_ = false; mqtt_input_owed_ = 0; // The modem restarted.
    registration_urc_pending_ = data_revalidation_pending_ = false;
    open_verifying_ = packet_waiting_ = false;
    invalidateData();
    status_.modem_ready = status_.sim_ready = false;
    status_.network_registered = status_.packet_attached = false; status_.cereg = -1;
    gnss_service_.suspend();
    response_seen_ = terminal_result_received_ = command_semantically_valid_ = false;
    response_[0] = prefix_[0] = 0; lines_.reset();
    next_ = Op::qcrdy_at;
    transition(ModemState::modem_settling, now);
}
void ModemManager::updateQcrdyWatchdog(uint32_t now) {
    if (!qcrdy_storm_active_ || !due(now, qcrdy_watchdog_ms_ + modem_config::QCRDY_SETTLING_TIMEOUT_MS)) return;
    qcrdy_watchdog_ms_ = now; ++status_.qcrdy_settling_timeouts;
    APP_LOG_WARNING("MODEM", "QCRDY settling timeout count=%lu qcrdy_settling_timeouts=%lu duration_ms=%llu; quiet window still required, AT suspended while settling",
        static_cast<unsigned long>(status_.qcrdy_storm_count), static_cast<unsigned long>(status_.qcrdy_settling_timeouts),
        static_cast<unsigned long long>(gnssNow(now) - status_.qcrdy_storm_start_ms));
}
uint64_t ModemManager::gnssNow(uint32_t now) {
    gnss_uptime_ += static_cast<uint32_t>(now - gnss_last_clock_);
    gnss_last_clock_ = now;
    return gnss_uptime_;
}
void ModemManager::taskEntry(void* self) { static_cast<ModemManager*>(self)->run(); }
void ModemManager::run() {
    gnss_service_.start(); // All service writes belong to this task, including startup.
    uart_config_t cfg{};
    cfg.baud_rate = baud; cfg.data_bits = UART_DATA_8_BITS; cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1; cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE; cfg.source_clk = UART_SCLK_APB;
    esp_err_t err = uart_driver_install(modem_uart, 4096, 256, 16, &uart_events_, 0);
    const bool installed = err == ESP_OK;
    if (installed) err = uart_param_config(modem_uart, &cfg);
    if (err == ESP_OK) err = uart_set_pin(modem_uart, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        status_.error = ModemError::uart_init;
        APP_LOG_ERROR("MODEM", "Inizializzazione UART fallita: %s", esp_err_to_name(err));
        if (installed) uart_driver_delete(modem_uart);
        // Lasciare attiva l'applicazione; un errore del driver UART non richiede un ripristino radio.
        publish(); vTaskSuspend(nullptr);
    }
    APP_LOG_INFO("MODEM", "UART1 pronta: TX=%d RX=%d, %d baud, 8N1", tx_pin, rx_pin, baud);
    synchronizeUartRx();
    startBootstrap(nowMs());
    for (;;) {
        uint32_t now = nowMs();
        receive(now);
        if (active_ != Op::none && due(now, deadline_)) finish(false, true, now, true);
        tick(now); publish();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
void ModemManager::synchronizeUartRx() {
    // Solo alla prima apertura UART: il modem puo essere rimasto acceso al reset ESP32.
    // Non interpretare frammenti/URC precedenti al primo AT come errori del protocollo.
    uart_flush_input(modem_uart);
    vTaskDelay(pdMS_TO_TICKS(100));
    uart_flush_input(modem_uart);
    xQueueReset(uart_events_);
    lines_.reset();
    APP_LOG_TRACE(tag, "UART RX sincronizzata; buffer iniziale svuotato");
}
void ModemManager::startBootstrap(uint32_t now) {
    status_.error = ModemError::none;
    clearRuntime();
    startup_rx_ = StartupRx::normal;
    boot_probing_ = true; bootstrap_deadline_ = now + modem_config::bootstrap_timeout_ms;
    quarantine_ = false; sync_needed_ = false; mqtt_input_owed_ = 0;
    qcrdy_pending_ = false; qcrdy_checking_ = false;
    at_failures_ = 0;
    next_ = Op::at;
    transition(ModemState::booting, now);
    APP_LOG_INFO("MODEM", "Probing modem: AT immediato, retry timeout %lu ms / ERROR %lu ms, deadline %lu ms",
                 static_cast<unsigned long>(modem_config::bootstrap_retry_ms),
                 static_cast<unsigned long>(modem_config::bootstrap_error_retry_ms),
                 static_cast<unsigned long>(modem_config::bootstrap_timeout_ms));
}
void ModemManager::flushStartupRx() {
    uart_flush_input(modem_uart);
    if (uart_events_) xQueueReset(uart_events_);
    lines_.reset();
}
void ModemManager::bootstrapUnavailable(uint32_t now) {
    if (active_ != Op::none) recordCommandResult(active_, CommandResult::failed, now);
    status_.error = ModemError::bootstrap_timeout;
    boot_probing_ = false; active_ = Op::none; next_ = Op::at;
    if (startup_rx_ != StartupRx::normal) flushStartupRx();
    startup_rx_ = StartupRx::normal;
    clearRuntime();
    APP_LOG_ERROR(tag, "Modem non disponibile dopo %lu secondi (%u tentativi AT)",
                  static_cast<unsigned long>(modem_config::bootstrap_timeout_ms / 1000), at_failures_);
    transition(ModemState::offline, now);
    retry(now);
}
ModemState ModemManager::dataValidationState() const {
    if (!status_.network_registered || (status_.cereg != 1 && status_.cereg != 5)) return ModemState::network_wait;
    if (!status_.packet_attached) return ModemState::packet_wait;
    return status_.isDataReadyInvariant() ? ModemState::online : ModemState::data_open;
}
void ModemManager::resumeDataValidation(uint32_t now, uint32_t delay) {
    switch (dataValidationState()) {
    case ModemState::network_wait: next_ = Op::reg; transition(ModemState::network_wait, now, delay); break;
    case ModemState::packet_wait: startPacketWait(now); next_due_ = now + delay; break;
    case ModemState::data_open: next_ = Op::net_query; transition(ModemState::data_open, now, delay); break;
    default: break; // Only a completed NETOPEN verification promotes DATA_READY.
    }
}
void ModemManager::reconcileDataState(uint32_t now) {
    if (status_.state == ModemState::online && !status_.isDataReadyInvariant()) invalidateData();
    if (!data_revalidation_pending_ || active_ != Op::none || qcrdy_pending_ || qcrdy_checking_ ||
        startup_rx_ != StartupRx::normal || !status_.modem_ready || !status_.sim_ready) return;
    if (status_.state != ModemState::online && status_.state != ModemState::network_wait &&
        status_.state != ModemState::packet_wait && status_.state != ModemState::data_open) return;
    if (open_verifying_) return; // Preserve the existing bounded NETOPEN verification flow.
    const auto target = dataValidationState();
    if (status_.state != target || next_ == Op::health_reg || next_ == Op::health_attach ||
        next_ == Op::health_net || next_ == Op::none) {
        // Preserve retry pauses from an old fallback to CEREG. A registration
        // return is handled immediately in registrationChanged(), not here.
        const uint32_t pause = next_ == Op::reg && !due(now, next_due_) ? next_due_ - now : 0;
        resumeDataValidation(now, pause);
    }
}
void ModemManager::invalidateData() {
    if (status_.data_service_ready && !qcrdy_storm_active_) diagnostics::requestIncident(diagnostics::Incident::network_loss);
    mqtt_service_.invalidate(nowMs());
    // Release an indeterminate MQTT operation promptly so existing LTE recovery can run.
    if (active_ == Op::mqtt) {
        const uint32_t interrupted_deadline = nowMs() + 1000;
        if (due(deadline_, interrupted_deadline)) deadline_ = interrupted_deadline;
    }
    gnss_network_waiting_ = false;
    if (status_.data_service_ready) APP_LOG_WARNING("NET", "network lost reason=data_invalidated");
    if (status_.backend_connected) APP_LOG_WARNING(tag, "Connessione al server interrotta");
    if (status_.backend_connected) ++status_.backend_disconnect_count;
    status_.backend_connected = false; status_.data_service_ready = false;
    if (status_.state == ModemState::online) {
        if (!qcrdy_pending_ && !qcrdy_checking_ && startup_rx_ == StartupRx::normal) {
            data_revalidation_pending_ = true;
            resumeDataValidation(nowMs());
        } else {
            // Keep the QCRDY/startup transaction and deadline; only revoke DATA_READY.
            const uint32_t scheduled = next_due_;
            transition(dataValidationState(), nowMs()); next_due_ = scheduled;
        }
    }
}
void ModemManager::clearRuntime() {
    invalidateMobile(status_.mobile_network, gnss_uptime_);
    operator_due_ms_ = gnss_uptime_ + 1000;
    invalidateData(); status_.modem_ready = false; status_.sim_ready = false;
    status_.network_registered = false; status_.packet_attached = false; status_.cereg = -1;
    configured_ = false; packet_waiting_ = false; data_revalidation_pending_ = false;
    open_verifying_ = false;
    registration_urc_pending_ = false;
    pdp_qcrdy_recovery_ = false;
    gnss_service_.suspend();
}
void ModemManager::transition(ModemState s, uint32_t now, uint32_t delay) {
    if (s == ModemState::online && !status_.isDataReadyInvariant()) s = dataValidationState();
    if (s != ModemState::online) gnss_network_waiting_ = false;
    if (status_.state != s) {
        const uint32_t previous_state_entered_ms = diagnostic_state_since_;
        // A nested invalidateData() transition may use a newer nowMs() than
        // the outer handler's cached `now`. Keep the diagnostic clock ordered
        // across those calls (also across rollover), without changing deadlines.
        const uint32_t clock_now = nowMs();
        const uint32_t transition_now = due(clock_now, now) ? clock_now : now;
        const uint32_t duration = transition_now - previous_state_entered_ms;
        const char* reason = s == ModemState::online ? "registered_attached_netopen_verified" :
            s == ModemState::recovery ? "recovery_required" : s == ModemState::network_wait ? "registration_required" :
            s == ModemState::packet_wait ? "packet_attach_required" : s == ModemState::data_open ? "verify_data_service" :
            s == ModemState::modem_settling ? "qcrdy_settling" : "initialization_progress";
        APP_LOG_INFO("NET", "%s -> %s reason=%s duration=%lums", stateName(status_.state), stateName(s), reason,
                     static_cast<unsigned long>(duration));
        diagnostic_state_since_ = transition_now;
    }
    status_.state = s; next_due_ = now + delay;
}
void ModemManager::retry(uint32_t now, const char* reason) {
    uint32_t wait = backoff(++failures_);
    APP_LOG_WARNING(tag, "Retry dopo %s: %s; stato=%s, attesa=%lu ms", command_,
                    reason ? reason : "risposta assente, non valida o stato non pronto",
                    stateName(status_.state), static_cast<unsigned long>(wait));
    next_due_ = now + wait;
}
void ModemManager::registrationChanged(int reg, uint32_t now) {
    if (reg < 0) return;
    bool registered = reg == 1 || reg == 5;
    if (status_.cereg != reg) {
        if (registered)
            APP_LOG_INFO(tag, "Rete registrata: %s (CEREG=%d)", reg == 1 ? "rete domestica" : "roaming", reg);
        else
            APP_LOG_WARNING(tag, "Rete non registrata: CEREG=%d%s", reg, reg == 3 ? " (registrazione rifiutata)" : "");
    }
    if (reg == 3 && status_.cereg != 3) {
        ++status_.registration_denied_count; denied_checked_ = false;
    }
    if (status_.cereg != reg) operator_due_ms_ = gnssNow(now) + 1000;
    if (status_.network_registered && !registered) {
        invalidateMobile(status_.mobile_network, gnssNow(now), true);
        ++status_.network_disconnect_count;
        network_since_ = now; recovery_level_ = 0;
    }
    if (!status_.network_registered && registered) status_.last_successful_registration_ms = now;
    status_.cereg = reg; status_.network_registered = registered;
    if (!registered) registration_urc_pending_ = false;
    if (!registered) { packet_waiting_ = false; status_.packet_attached = false; invalidateData(); }
    else if (data_revalidation_pending_ && status_.state == ModemState::network_wait &&
             !qcrdy_pending_ && !qcrdy_checking_ && status_.modem_ready && status_.sim_ready)
        resumeDataValidation(now);
}
void ModemManager::receive(uint32_t now) {
    uart_event_t event;
    while (xQueueReceive(uart_events_, &event, 0) == pdTRUE) {
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
            event.type == UART_PARITY_ERR || event.type == UART_FRAME_ERR) {
            if (startup_rx_ != StartupRx::normal || qcrdy_pending_) { flushStartupRx(); continue; }
            ++status_.parser_error_count;
            APP_LOG_WARNING(tag, "Errore nel flusso UART: %d", static_cast<int>(event.type));
            // Scartare l'ingresso solo dopo una perdita effettiva di dati, non prima dei normali comandi.
            uart_flush_input(modem_uart); lines_.reset();
            if (active_ != Op::none) finish(false, true, now);
        }
    }
    uint8_t bytes[256];
    for (unsigned batch = 0; batch < 16; ++batch) {
        int count = uart_read_bytes(modem_uart, bytes, sizeof(bytes), 0);
        if (count <= 0) break;
        last_rx_ = now;
        for (int i = 0; i < count; ++i) {
            // MQTT input prompts are not CR/LF terminated. Only the existing UART owner
            // writes the exact announced byte count; embedded NUL and Ctrl-Z are ordinary bytes.
            if (mqtt_prompt_space_) {
                mqtt_prompt_space_ = false;
                if (bytes[i] == ' ') continue;
            }
            if (active_ == Op::mqtt && !mqtt_prompt_sent_ && bytes[i] == '>' &&
                !lines_.partial() && mqtt_service_.command().length) {
                const auto& input = mqtt_service_.command();
                mqtt_prompt_sent_ = true; mqtt_prompt_space_ = true;
                const int64_t started_us = esp_timer_get_time();
                const int written = uart_write_bytes(modem_uart, reinterpret_cast<const char*>(input.bytes), input.length);
                mqtt_service_.inputWritten(esp_timer_get_time() - started_us);
                if (written != static_cast<int>(input.length)) finish(false, true, now);
                continue;
            }
            Frame frame = lines_.feed(bytes[i]);
            if (frame == Frame::line) line(lines_.line(), now);
            else if (frame == Frame::invalid) {
                if (startup_rx_ != StartupRx::normal || qcrdy_pending_) continue; // Reset activity is not an AT response.
                ++status_.parser_error_count;
                // Raw evidence for the (still unknown) corruption source; printable prefix, hex tail.
                char following[3 * 8 + 1] = "";
                size_t written_hex = 0;
                for (int j = i + 1; j < count && j <= i + 8; ++j)
                    written_hex += snprintf(following + written_hex, sizeof(following) - written_hex, "%02X ", unsigned(bytes[j]));
                APP_LOG_WARNING(tag, "Riga UART corrotta o troppo lunga; risposta scartata byte=0x%02X prefix_len=%u prefix=\"%.32s\" next=%s cmd=%s",
                    unsigned(lines_.invalidByte()), unsigned(strlen(lines_.line())), lines_.line(), following,
                    active_ != Op::none ? command_ : "none");
                if (active_ != Op::none) { command_corrupted_ = true; finish(false, true, now); }
            }
        }
    }
}
void ModemManager::line(const char* s, uint32_t now) {
    APP_LOG_TRACE("AT", "AT RX: %s", s);
    if (!strcmp(s, "QCRDY")) {
        StatusLedService::instance().notifyQcrdy(now);
        recordQcrdy(now);
        enterQcrdySettling(now);
        return;
    }
    if (qcrdy_pending_) {
        if (!strcmp(s, "+CPIN: READY") || !strcmp(s, "SMS DONE")) {
            qcrdy_last_startup_ms_ = now; // Activity diagnostics only: QCRDY controls the quiet deadline.
            APP_LOG_TRACE("MODEM", "Reinitialization activity during MODEM_SETTLING: %s", s);
        }
        return; // Ignore orphan results and all state-changing URCs until the controlled check.
    }
    if (!strcmp(s, "+SIMCARD: NOT AVAILABLE") && status_.state == ModemState::recovery) {
        // CFUN=0 può notificare la rimozione della SIM. Mantenere attiva la sequenza di ripristino
        // per garantire l'esecuzione del successivo CFUN=1.
        invalidateMobile(status_.mobile_network, gnssNow(now), true);
        status_.sim_ready = false; status_.network_registered = false;
        status_.packet_attached = false; invalidateData(); return;
    }
    if (!strcmp(s, "+SIMCARD: NOT AVAILABLE")) {
        APP_LOG_WARNING(tag, "SIM non disponibile");
        // L'assenza della SIM non spegne né l'interfaccia AT né il GNSS.
        invalidateMobile(status_.mobile_network, gnssNow(now), true);
        status_.sim_ready = false; status_.network_registered = false;
        status_.packet_attached = false; status_.cereg = -1;
        configured_ = false; pdp_qcrdy_recovery_ = false; invalidateData();
        if (boot_probing_) return; // La SIM non cambia la condizione di uscita AT -> OK.
        if (active_ != Op::none) recordCommandResult(active_, CommandResult::failed, now);
        if (active_ == Op::mqtt) mqtt_service_.complete(false, false, now);
        active_ = Op::none; lines_.reset();
        qcrdy_checking_ = false;
        quarantine_ = true; sync_needed_ = true; quarantine_until_ = now + 2000;
        next_ = Op::sim;
        transition(ModemState::sim_wait, now, 2000);
        return;
    }
    if (starts(s, "+CPIN:")) {
        bool was_ready = status_.sim_ready;
        status_.sim_ready = !strcmp(s, "+CPIN: READY");
        if (status_.sim_ready != was_ready) {
            if (status_.sim_ready) APP_LOG_INFO(tag, "SIM pronta");
            else APP_LOG_WARNING(tag, "SIM non pronta: %s", s);
        }
        if (!status_.sim_ready) {
            invalidateMobile(status_.mobile_network, gnssNow(now), true);
            status_.network_registered = false; status_.packet_attached = false; invalidateData();
        }
    }
    if (starts(s, "+CEREG:")) {
        bool query = false;
        int reg = registration(s, query); registrationChanged(reg, now);
        if (!query) {
            if (reg >= 0) registration_urc_pending_ = (reg == 1 || reg == 5) &&
                status_.state == ModemState::network_wait && next_ == Op::reg;
            return; // Un URC intercalato non è la risposta a CEREG?.
        }
    }
    if (starts(s, "+CIPEVENT: NETWORK CLOSED") || starts(s, "+NETCLOSE:")) {
        invalidateData();
        // Una chiusura piu recente invalida il payload NETOPEN? gia ricevuto.
        // Il solo OK tardivo non puo riconfermare un servizio appena chiuso.
        if (active_ == Op::net_query || active_ == Op::health_net || active_ == Op::qcrdy_net)
            response_seen_ = false;
    }
    if (starts(s, "+CMQTTCONNLOST:")) {
        if (status_.backend_connected) APP_LOG_WARNING(tag, "Connessione MQTT persa: %s", s);
        if (status_.backend_connected) ++status_.backend_disconnect_count;
        status_.backend_connected = false;
    }
    if (mqtt_service_.onUrc(s, now)) {
        if (active_ == Op::mqtt && mqtt_service_.asynchronous() && mqtt_service_.resultSeen()) {
            response_seen_ = true;
            snprintf(response_, sizeof(response_), "%s", s);
        }
        if (active_ == Op::mqtt && mqtt_service_.asynchronous() &&
            mqtt_service_.resultSeen() && terminal_result_received_)
            finish(terminal_ok_, false, now);
        return;
    }
    if (active_ == Op::none) {
        if (error(s) || !strcmp(s, "OK"))
            APP_LOG_TRACE("AT", "Terminale AT orfano scartato (ultima transazione %lu): %s",
                          static_cast<unsigned long>(status_.last_transaction_id), s);
        return;
    }
    if (!strcmp(s, command_)) return;
    if (error(s)) {
        terminal_result_received_ = true;
        if (boot_probing_ && active_ == Op::at)
            APP_LOG_TRACE("AT", "AT probing: modem temporaneamente non pronto (%s)", s);
        else APP_LOG_WARNING("AT", "%s: %s", command_, s);
        if (active_ == Op::net_open) {
            // Sul firmware reale anche ERROR può precedere un URC di completamento ritardato.
            net_terminal_error_ = true;
            if (net_result_seen_) finish(false, false, now);
        } else finish(false, false, now);
        return;
    }
    if (!strcmp(s, "OK")) {
        terminal_result_received_ = true;
        terminal_ok_ = true;
        if (active_ == Op::mqtt && mqtt_service_.asynchronous() && !mqtt_service_.resultSeen()) return;
        if (active_ != Op::net_open || net_result_seen_) finish(true, false, now);
        return;
    }
    if (active_ == Op::net_open && starts(s, "+NETOPEN:")) {
        net_result_seen_ = true;
        snprintf(response_, sizeof(response_), "%s", s);
        APP_LOG_INFO(tag, "Risultato operazione NETOPEN: %s (da verificare con interrogazione)", s);
        if (terminal_ok_ || net_terminal_error_) finish(!net_terminal_error_, false, now);
        return;
    }
    if (*prefix_ && starts(s, prefix_)) {
        response_seen_ = true; snprintf(response_, sizeof(response_), "%s", s);
        if (active_ == Op::apn) {
            // Solo il contesto richiesto e completamente parsato rende utile la query incompleta.
            if (context(s, cid, nullptr)) command_semantically_valid_ = true;
            if (context(s, cid, apn)) apn_correct_ = true;
        }
    } else APP_LOG_TRACE("AT", "URC: %s", s);
}
namespace {
// AT+CMQTTCONNECT=0,"url",ka,clean,"user","pass" -> credentials replaced for logs and command_.
void redactedCommand(const char* cmd, char* out, size_t size) {
    const char* credentials = nullptr;
    if (!strncmp(cmd, "AT+CMQTTCONNECT=", 16)) {
        const char* q = strchr(cmd, '"');
        if (q && (q = strchr(q + 1, '"')) && (q = strchr(q + 1, '"'))) credentials = q - 1; // comma before user
    }
    if (credentials) snprintf(out, size, "%.*s,<redacted>", static_cast<int>(credentials - cmd), cmd);
    else snprintf(out, size, "%s", cmd);
}
}
void ModemManager::send(Op op, const char* cmd, const char* prefix, uint32_t timeout, uint32_t now) {
    char shown[sizeof(command_)];
    redactedCommand(cmd, shown, sizeof(shown)); // Never log MQTT credentials.
    if (qcrdy_pending_ || (status_.state == ModemState::modem_settling && !qcrdy_checking_)) return;

    if (active_ != Op::none || startup_rx_ != StartupRx::normal) {
        APP_LOG_ERROR(tag, "Transazione AT sovrapposta o durante settling bloccata: %s", shown); return;
    }
    if (gnssOp(op) && !gnssAllowed(now)) {
        gnss_service_.suspend(); APP_LOG_TRACE("GNSS", "GNSS query deferred: modem not stable"); return;
    }
    if (queryOp(op) && !gnssNetworkReady()) return;
    // Count explicit network control/read transactions, excluding GNSS, MQTT and radio diagnostics.
    if (op != Op::mqtt && !queryOp(op) && !gnssOp(op))
        ++status_.action_attempts;
    if (queryOp(op)) {
        const auto uptime = gnssNow(now);
        auto& o = op == Op::signal_query ? status_.mobile_network.power.observation :
            op == Op::operator_query ? status_.mobile_network.connection.observation :
            op == Op::supply_query ? status_.modem_health.supply : status_.modem_health.temperature;
        o.has_attempt = true; o.attempt_uptime_ms = uptime;
    }
    ++transaction_id_;
    last_command_ms_ = now;
    status_.diagnostic_last_at_uptime_ms = gnss_uptime_ + static_cast<uint32_t>(now - gnss_last_clock_);
    diagnostics::shortCommand(status_.diagnostic_last_at_name, sizeof(status_.diagnostic_last_at_name), cmd);
    APP_LOG_TRACE("AT", "AT TX: %s; id=%lu, attesa massima %lu ms", shown,
                  static_cast<unsigned long>(transaction_id_), static_cast<unsigned long>(timeout));
    active_ = op; deadline_ = now + timeout;
    if (op == Op::mqtt) mqtt_prompt_sent_ = mqtt_prompt_space_ = false;
    snprintf(command_, sizeof(command_), "%s", shown);
    snprintf(prefix_, sizeof(prefix_), "%s", prefix);
    response_[0] = 0; response_seen_ = false; terminal_ok_ = false;
    terminal_result_received_ = false; command_semantically_valid_ = false;
    command_qcrdy_seen_ = false; command_corrupted_ = false;
    apn_correct_ = false; net_result_seen_ = false; net_terminal_error_ = false;
    char wire[288];
    int len = snprintf(wire, sizeof(wire), "%s\r", cmd);
    if (len <= 0 || len >= static_cast<int>(sizeof(wire)) || uart_write_bytes(modem_uart, wire, len) != len)
        finish(false, true, now);
}
void ModemManager::finish(bool ok, bool timeout, uint32_t now, bool terminal_timeout) {
    if (active_ == Op::none) return;
    Op op = active_; active_ = Op::none;
    if (op == Op::mqtt) {
        bool success = ok && terminal_ok_ && mqtt_service_.resultOk() && !command_qcrdy_seen_ &&
            (!mqtt_service_.command().length || mqtt_prompt_sent_);
        recordCommandResult(op, success ? CommandResult::success : CommandResult::failed, now, timeout);
        // MQTT failures never enter complete()/retry(), CFUN or the LTE escalation ladder.
        if (timeout) {
            ++status_.command_timeout_count;
            quarantine_ = true; quarantine_until_ = now + 2000;
            // Neither a terminal nor a served prompt: the modem may sit in input mode and
            // would swallow the next AT commands as data. Released when quarantine ends.
            if (mqtt_service_.command().length && !mqtt_prompt_sent_ && !terminal_result_received_)
                mqtt_input_owed_ = mqtt_service_.command().length;
        }
        mqtt_service_.complete(success, timeout, now);
        return;
    }
    if (qcrdy_checking_ && op >= Op::qcrdy_at && op <= Op::qcrdy_net) {
        const bool success = ok && terminal_ok_ && (!*prefix_ || response_seen_);
        recordCommandResult(op, success ? CommandResult::success : CommandResult::failed, now, timeout);
        if (timeout) ++status_.command_timeout_count;
        complete(op, success ? CommandResult::success : CommandResult::failed, now);
        return;
    }
    // Eccezione esplicita per CGDCONT?: nessun URC sostituisce il risultato terminale.
    // Errori UART/parser e terminali negativi non attivano questa tolleranza.
    bool semantic_success = timeout && terminal_timeout && op == Op::apn &&
        response_seen_ && command_semantically_valid_ && !terminal_result_received_;
    CommandResult result = ok && terminal_ok_ && (!*prefix_ || response_seen_)
        ? CommandResult::success : CommandResult::failed;
    if (op == Op::apn && !command_semantically_valid_) result = CommandResult::failed;
    if (semantic_success) result = CommandResult::partial_success;
    // GNSS transactions crossing QCRDY are indeterminate, including a later OK.
    if (command_qcrdy_seen_ && (op == Op::gnss_on || op == Op::gnss_power || op == Op::gnss_info))
        result = CommandResult::failed;
    recordCommandResult(op, result, now, timeout);
    if (queryOp(op)) {
        const auto query = (command_qcrdy_seen_ || !gnssNetworkReady()) ? mobile_QueryStatus_LINK_LOST : timeout ? mobile_QueryStatus_TIMEOUT :
            result == CommandResult::success ? mobile_QueryStatus_OK :
            terminal_ok_ ? mobile_QueryStatus_INVALID_RESPONSE : mobile_QueryStatus_ERROR;
        if (op == Op::signal_query) observeCsq(status_.mobile_network.power, response_, query, gnssNow(now));
        else if (op == Op::operator_query) observeCops(status_.mobile_network.connection, response_, query, gnssNow(now));
        else if (op == Op::supply_query) observeCbc(status_.modem_health, response_, query, gnssNow(now));
        else observeCpmutemp(status_.modem_health, response_, query, gnssNow(now));
    }
    if (timeout) {
        ++status_.command_timeout_count;
        if (boot_probing_ && op == Op::at) {
            // Durante il probing tutti i tentativi hanno lo stesso comando, senza scritture.
            // Un OK tardivo indica comunque che l'interfaccia sta diventando disponibile.
            APP_LOG_TRACE(tag, "AT non ancora pronto: risposta assente o incompleta");
        } else {
            if (!semantic_success && !command_corrupted_) APP_LOG_WARNING("AT", "Tempo di attesa scaduto per %s", command_);
            quarantine_ = true; sync_needed_ = true; quarantine_until_ = now + 2000;
        }
    }
    complete(op, result, now);
}
void ModemManager::releaseMqttInput(uint32_t now) {
    // Exactly the announced count, then CR. In input mode the filler completes the command;
    // otherwise the AT parser answers ERROR, discarded as orphan. Never published: the
    // failed session is always torn down before any CMQTTPUB.
    APP_LOG_WARNING("MQTT", "Rilascio input modem dopo prompt abortito bytes=%u", unsigned(mqtt_input_owed_));
    char filler[64];
    memset(filler, 'X', sizeof(filler));
    for (size_t left = mqtt_input_owed_; left;) {
        const size_t chunk = left < sizeof(filler) ? left : sizeof(filler);
        if (uart_write_bytes(modem_uart, filler, chunk) != static_cast<int>(chunk)) break;
        left -= chunk;
    }
    uart_write_bytes(modem_uart, "\r", 1);
    mqtt_input_owed_ = 0;
    quarantine_until_ = now + 500; // Drain the reply before the next transaction.
}
void ModemManager::recordCommandResult(Op op, CommandResult result, uint32_t now, bool timed_out) {
    if (op != Op::mqtt && !queryOp(op) && !gnssOp(op) &&
        result != CommandResult::success && result != CommandResult::partial_success) ++status_.action_failures;
    const auto diagnostic_result = timed_out && command_corrupted_ ? diagnostics::AtResult::corrupted :
        timed_out ? diagnostics::AtResult::timeout :
        result == CommandResult::success ? diagnostics::AtResult::success :
        result == CommandResult::partial_success ? diagnostics::AtResult::partial_success :
        command_qcrdy_seen_ ? diagnostics::AtResult::interrupted :
        (boot_probing_ && op == Op::at && terminal_result_received_ && !terminal_ok_ && startup_rx_ == StartupRx::normal)
            ? diagnostics::AtResult::not_ready : diagnostics::AtResult::failed;
    const uint32_t duration = now - last_command_ms_;
    diagnostics::History::instance().record(transaction_id_, command_, diagnostic_result, duration,
        gnss_uptime_ + static_cast<uint32_t>(now - gnss_last_clock_), command_qcrdy_seen_,
        op == Op::mqtt && mqtt_service_.resultSeen(), mqtt_service_.diagnosticResult());
    if (timed_out && !boot_probing_ && !qcrdy_storm_active_ && duration >= 5000)
        diagnostics::requestIncident(diagnostics::Incident::at_timeout);
    status_.last_transaction_id = transaction_id_;
    status_.last_command_result = result;
    if (op == Op::apn) status_.last_cgdcont_result = result;
    status_.last_command_completed_ms = now;
    status_.last_response_received = response_seen_;
    status_.last_terminal_result_received = terminal_result_received_;
    status_.last_command_semantically_valid = command_semantically_valid_;
    status_.last_command_qcrdy_seen = command_qcrdy_seen_;
    snprintf(status_.last_command, sizeof(status_.last_command), "%s", command_);
    if (result == CommandResult::partial_success) {
        ++status_.partial_success_count;
        APP_LOG_WARNING("AT", "%s: PARTIAL_SUCCESS; risposta PDP valida ma terminale OK mancante", command_);
    }
    if (command_qcrdy_seen_ && !terminal_ok_) {
        ++status_.qcrdy_interrupt_count;
        if (startup_rx_ != StartupRx::normal)
            APP_LOG_TRACE(tag, "%s: transazione interrotta da startup/QCRDY; nessun retry AT conteggiato", command_);
        else APP_LOG_WARNING("AT", "%s: comando senza OK dopo QCRDY (interruzioni=%lu)", command_,
                             static_cast<unsigned long>(status_.qcrdy_interrupt_count));
    }
    APP_LOG_TRACE("AT", "Comando %s: %s; risposta=%d, terminale=%d, dato valido=%d, QCRDY=%d", command_,
                  result == CommandResult::success ? "SUCCESS" :
                  result == CommandResult::partial_success ? "PARTIAL_SUCCESS" :
                  startup_rx_ != StartupRx::normal ? "INTERRUPTED" :
                  (boot_probing_ && op == Op::at && terminal_result_received_ && !terminal_ok_)
                      ? "NOT_READY" : "FAILED",
                  response_seen_, terminal_result_received_, command_semantically_valid_, command_qcrdy_seen_);
}
void ModemManager::healthDone(bool ok, uint32_t now) {
    if (ok) {
        if (qcrdy_pending_) {
            // Una transazione intercalata da QCRDY non può riconfermare da sola il servizio.
            status_.data_service_ready = false; next_ = Op::health_reg; next_due_ = now + health_ms; return;
        }
        if (!status_.data_service_ready) APP_LOG_INFO("NET", "network ready reason=registered_attached_netopen_verified;  registrazione, aggancio e NETOPEN verificati");
        health_failures_ = 0; failures_ = 0; status_.data_service_ready = true;
        data_revalidation_pending_ = false;
        data_open_attempts_ = 0;
        open_verifying_ = false;
        // Anche un servizio trovato gia aperto conferma un profilo utilizzabile.
        socketProfileConfigured_ = socketProfileAttempted_ = true;
        status_.error = ModemError::none; // Il servizio dati verificato conferma il recupero.
        next_ = Op::health_reg; transition(ModemState::online, now, health_ms); return;
    }
    ++health_failures_;
    APP_LOG_WARNING(tag, "Controllo periodico fallito: %u/3", health_failures_);
    next_ = Op::health_reg; next_due_ = now + health_ms;
    if (health_failures_ < 3) return;
    APP_LOG_WARNING(tag, "Tre controlli consecutivi falliti; avvio del ripristino progressivo");
    ++status_.modem_recovery_count; health_failures_ = 0; invalidateData();
    if (!health_responsive_) {
        clearRuntime(); next_ = Op::at; transition(ModemState::booting, now, 30000);
    }
    else if (!status_.modem_ready) { next_ = Op::at; transition(ModemState::booting, now, 30000); }
    else if (!status_.sim_ready) { next_ = Op::sim; transition(ModemState::sim_wait, now); }
    else if (!status_.network_registered) {
        network_since_ = now; recovery_level_ = 0;
        next_ = Op::reg; transition(ModemState::network_wait, now);
    } else if (!status_.packet_attached) {
        next_ = Op::attach; transition(ModemState::packet_wait, now, 30000);
    } else { next_ = Op::net_query; transition(ModemState::data_open, now, 30000); }
}
void ModemManager::complete(Op op, CommandResult result, uint32_t now) {
    const bool ok = result == CommandResult::success;
    switch (op) {
    case Op::signal_query: case Op::operator_query: case Op::supply_query: case Op::module_temp_query: break;
    case Op::mqtt: break; // Completed exclusively by MqttService in finish().
    case Op::qcrdy_at:
        health_responsive_ = ok; qcrdy_checks_valid_ = ok;
        if (!ok) { finishQcrdyCheck(false, now); break; }
        status_.modem_ready = true; next_ = Op::qcrdy_sim; next_due_ = now; break;
    case Op::qcrdy_sim:
        qcrdy_checks_valid_ = qcrdy_checks_valid_ && ok && response_seen_ && starts(response_, "+CPIN:");
        if (!qcrdy_checks_valid_) { finishQcrdyCheck(false, now); break; }
        status_.sim_ready = !strcmp(response_, "+CPIN: READY");
        next_ = Op::qcrdy_reg; next_due_ = now; break;
    case Op::qcrdy_reg: {
        bool query = false;
        int reg = ok && response_seen_ ? registration(response_, query) : -1;
        qcrdy_checks_valid_ = qcrdy_checks_valid_ && reg >= 0;
        if (!qcrdy_checks_valid_) { finishQcrdyCheck(false, now); break; }
        qcrdy_ok_ = reg == 1 || reg == 5;
        next_ = Op::qcrdy_attach; next_due_ = now; break;
    }
    case Op::qcrdy_attach: {
        int attached = ok && response_seen_ ? integer(response_, "+CGATT:") : -1;
        qcrdy_checks_valid_ = qcrdy_checks_valid_ && (attached == 0 || attached == 1);
        if (!qcrdy_checks_valid_) { finishQcrdyCheck(false, now); break; }
        if (attached >= 0) status_.packet_attached = attached == 1 && status_.network_registered;
        qcrdy_ok_ = qcrdy_ok_ && attached == 1;
        next_ = Op::qcrdy_net; next_due_ = now; break;
    }
    case Op::qcrdy_net: {
        int opened = ok && response_seen_ ? integer(response_, "+NETOPEN:") : -1;
        qcrdy_checks_valid_ = qcrdy_checks_valid_ && (opened == 0 || opened == 1);
        finishQcrdyCheck(qcrdy_ok_ && opened == 1 && status_.sim_ready &&
                         status_.network_registered && status_.packet_attached, now); break;
    }
    case Op::sync:
        // Un OK tardivo isolato non sincronizza il canale: serve anche il contenuto della risposta.
        sync_needed_ = !(ok && response_seen_ && integer(response_, "+CFUN:") >= 0);
        if (sync_needed_) {
            quarantine_ = true; quarantine_until_ = now + backoff(++sync_failures_);
            if (sync_failures_ >= 3) {
                clearRuntime(); next_ = Op::at; transition(ModemState::booting, now, 30000);
                sync_needed_ = false; sync_failures_ = 0;
            }
        } else sync_failures_ = 0;
        break;
    case Op::at:
        if (boot_probing_ && due(now, bootstrap_deadline_)) {
            ++at_failures_; bootstrapUnavailable(now); break;
        }
        if (ok) {
            if (!status_.modem_ready) APP_LOG_INFO("MODEM", "Interfaccia AT pronta");
            boot_probing_ = false;
            status_.modem_ready = true; at_failures_ = 0; next_ = Op::cmee; next_due_ = now;
        } else {
            ++at_failures_;
            // Un terminale negativo prova che il modem risponde: riprovare prima.
            const uint32_t retry_ms = boot_probing_ && terminal_result_received_ && !terminal_ok_
                ? modem_config::bootstrap_error_retry_ms : modem_config::bootstrap_retry_ms;
            APP_LOG_TRACE(tag, "Modem non ancora pronto, tentativo AT %u; retry tra %lu ms",
                          at_failures_, static_cast<unsigned long>(retry_ms));
            next_ = Op::at; next_due_ = now + retry_ms;
        }
        break;
    case Op::cmee:
        if (!ok) APP_LOG_WARNING(tag, "CMEE fallito; il risultato finale ERROR viene comunque gestito");
        next_ = Op::boot_radio_query; next_due_ = now; break;
    case Op::boot_radio_query:
        if (ok && response_seen_) {
            int mode = integer(response_, "+CFUN:");
            if (mode == 1) { next_ = Op::sim; transition(ModemState::sim_wait, now); break; }
            if (mode == 0 || mode == 4) {
                APP_LOG_WARNING(tag, "Radio disabilitata (CFUN=%d); ripristino della piena funzionalità", mode);
                next_ = Op::radio_on; transition(ModemState::recovery, now); break;
            }
        }
        next_ = Op::boot_radio_query; retry(now); break;
    case Op::sim:
        if (ok && response_seen_ && !strcmp(response_, "+CPIN: READY")) {
            status_.modem_ready = true; status_.sim_ready = true;
            next_ = Op::apn; verifying_apn_ = false; transition(ModemState::configuring, now);
        } else { status_.sim_ready = false; next_ = Op::sim; retry(now); }
        break;
    case Op::apn:
        pdp_qcrdy_recovery_ = result == CommandResult::partial_success && apn_correct_ && command_qcrdy_seen_;
        if (result == CommandResult::failed) { next_ = Op::apn; retry(now); break; } // Stato sconosciuto: rileggere.
        if (apn_correct_) {
            status_.error = ModemError::none;
            APP_LOG_INFO(tag, "APN verificato per il contesto PDP %d: %s", cid, apn); verifying_apn_ = false;
            if (pdp_qcrdy_recovery_ && !configured_) network_since_ = now;
            if (configured_) { next_ = Op::reg; transition(ModemState::network_wait, now, 30000); }
            else if (ceregReportingConfigured_) {
                if (!pdp_qcrdy_recovery_) network_since_ = now;
                configured_ = true; next_ = Op::reg; transition(ModemState::network_wait, now);
            }
            else { next_ = Op::cereg_enable; next_due_ = now; }
        } else if (verifying_apn_) {
            status_.error = ModemError::apn_verification;
            APP_LOG_ERROR(tag, "Verifica APN tramite rilettura fallita"); verifying_apn_ = false; next_ = Op::apn; retry(now);
        } else { next_ = Op::apn_write; next_due_ = now; }
        break;
    case Op::apn_write:
        // Rileggere sempre, anche dopo ERROR o scadenza dell'attesa: la scrittura può essere stata applicata.
        verifying_apn_ = true; next_ = Op::apn; next_due_ = now + 1000; break;
    case Op::cereg_enable:
        if (!ok) { next_ = Op::cereg_enable; retry(now); break; }
        ceregReportingConfigured_ = true;
        configured_ = true;
        if (!pdp_qcrdy_recovery_) network_since_ = now;
        if (status_.network_registered) {
            pdp_qcrdy_recovery_ = false;
            next_ = Op::attach; transition(ModemState::packet_wait, now);
        } else {
            next_ = Op::reg; transition(ModemState::network_wait, now, pdp_qcrdy_recovery_ ? 2000 : 0);
        }
        break;
    case Op::reg: {
        bool query = false;
        int reg = ok && response_seen_ ? registration(response_, query) : -1;
        if (reg < 0) {
            // Stato non verificato: ricontrollare AT, SIM e configurazione prima di modificare la radio.
            clearRuntime(); next_ = Op::at; transition(ModemState::booting, now); retry(now); break;
        }
        if (reg == 1 || reg == 5) {
            // La query appena completata basta: non inserire set/query CEREG ridondanti.
            startPacketWait(now); break;
        }
        if (reg == 3 && !denied_checked_) {
            denied_checked_ = true; next_ = Op::ceer_denied; next_due_ = now; break;
        }
        if (due(now, network_since_ + (recovery_level_ ? operator_wait_ms : natural_wait_ms))) {
            pdp_qcrdy_recovery_ = false;
            if (!recovery_level_) {
                ++status_.modem_recovery_count;
                APP_LOG_WARNING(tag, "Ripristino livello 1: selezione automatica dell'operatore dopo attesa naturale");
                next_ = Op::cops; transition(ModemState::recovery, now);
            } else if (!status_.radio_restart_count || due(now, radio_last_ + radio_cooldown_ms)) {
                APP_LOG_WARNING(tag, "Ripristino livello 2: diagnostica CEER e riavvio radio");
                next_ = Op::ceer_reset; transition(ModemState::recovery, now);
            } else { next_ = Op::reg; next_due_ = now + 30000; }
        } else { next_ = Op::reg; next_due_ = now + (reg == 3 ? 30000 :
                    (pdp_qcrdy_recovery_ && reg == 2 ? 2000 : 5000)); }
        break;
    }
    case Op::attach: {
        int attached = ok && response_seen_ ? integer(response_, "+CGATT:") : -1;
        if (attached == 1 && status_.network_registered) {
            if (!status_.packet_attached) APP_LOG_INFO(tag, "Servizio dati a pacchetto agganciato");
            packet_waiting_ = false;
            status_.packet_attached = true; next_ = Op::net_query; transition(ModemState::data_open, now);
        } else {
            status_.packet_attached = false; invalidateData();
            if (status_.network_registered && packet_waiting_ && due(now, packet_since_ + 180000) &&
                (!status_.radio_restart_count || due(now, radio_last_ + radio_cooldown_ms))) {
                ++status_.modem_recovery_count;
                next_ = Op::ceer_reset; transition(ModemState::recovery, now);
            } else if (data_revalidation_pending_) resumeDataValidation(now, 10000);
            else { next_ = Op::reg; transition(ModemState::network_wait, now, 10000); }
        }
        break;
    }
    case Op::net_query: {
        int opened = ok && response_seen_ ? integer(response_, "+NETOPEN:") : -1;
        if (opened == 1 && status_.modem_ready && status_.sim_ready &&
            status_.network_registered && status_.packet_attached) healthDone(true, now);
        else if (opened == 0 && status_.network_registered && status_.packet_attached) {
            if (data_open_attempts_ >= max_data_open_attempts) {
                status_.error = ModemError::data_open_exhausted;
                invalidateData(); next_ = Op::none;
                transition(ModemState::offline, now);
                APP_LOG_ERROR(tag, "NETOPEN: esauriti %u tentativi; servizio chiuso, richiesto riavvio modem/applicazione",
                              data_open_attempts_);
                break;
            }
            next_ = socketProfileAttempted_ ? Op::net_open : Op::profile; next_due_ = now;
        } else {
            next_ = Op::reg; transition(ModemState::network_wait, now); retry(now);
        }
        break;
    }
    case Op::profile:
        socketProfileConfigured_ = ok;
        APP_LOG_INFO(tag, "Profilo socket one-shot: %s; nessuna ripetizione nella sessione",
                     ok ? "confermato" : "esito incerto/negativo, verifica servizio necessaria");
        if (ok && !qcrdy_pending_ && status_.network_registered && status_.packet_attached) {
            next_ = Op::net_open; next_due_ = now;
        }
        else { next_ = Op::net_query; next_due_ = now + recoveryBackoff(1); }
        break;
    case Op::net_open:
        // Il risultato di un'operazione non coincide con lo stato del servizio.
        next_ = Op::health_reg;
        if (ok && net_result_seen_ && integer(response_, "+NETOPEN:") == 0) {
            open_verifying_ = true;
            open_verify_until_ = now + 30000; transition(ModemState::data_open, now, 1000);
        } else {
            APP_LOG_WARNING(tag, "Apertura NETOPEN non confermata; verifica dello stato dopo attesa progressiva");
            open_verifying_ = false; open_verify_until_ = 0; ++status_.netopen_failure_count;
            transition(ModemState::data_open, now, recoveryBackoff(data_open_attempts_));
        }
        break;
    case Op::ceer_denied:
    case Op::ceer_reset:
        if (response_seen_) snprintf(status_.last_ceer, sizeof(status_.last_ceer), "%.159s", response_);
        APP_LOG_WARNING(tag, "CEER: %s", response_seen_ ? response_ : "non disponibile");
        if (op == Op::ceer_denied) { next_ = Op::apn; next_due_ = now + 30000; }
        else { next_ = Op::radio_off; next_due_ = now; }
        break;
    case Op::cops:
        recovery_level_ = 1; // Livello raggiunto solo dopo il tentativo COPS effettivo.
        if (!ok) APP_LOG_WARNING(tag, "COPS non confermato; osservazione dello stato di registrazione");
        network_since_ = now; next_ = Op::reg; transition(ModemState::network_wait, now, 5000); break;
    case Op::radio_off:
        APP_LOG_WARNING(tag, "Riavvio radio: tentativo %lu; riattivazione prevista dopo 4 secondi",
                        static_cast<unsigned long>(status_.radio_restart_count + 1));
        radio_last_ = now; ++status_.radio_restart_count;
        // Solo CFUN=0 confermato apre una nuova sessione radio; semplici query e URC no.
        if (ok) {
            socketProfileConfigured_ = socketProfileAttempted_ = false; data_open_attempts_ = 0;
            ceregReportingConfigured_ = false;
            gnss_service_.resetSession();
        }
        clearRuntime(); next_ = Op::radio_on; next_due_ = now + 4000; break;
    case Op::radio_on:
        next_ = Op::radio_query; next_due_ = now + 1000; break;
    case Op::radio_query:
        if (ok && response_seen_ && integer(response_, "+CFUN:") == 1) {
            status_.modem_ready = true; next_ = Op::sim; transition(ModemState::sim_wait, now, 5000);
        } else { next_ = Op::radio_on; retry(now); }
        break;
    case Op::health_reg: {
        bool query = false;
        int reg = ok && response_seen_ ? registration(response_, query) : -1;
        health_responsive_ = ok;
        health_ok_ = reg == 1 || reg == 5;
        next_ = Op::health_attach; next_due_ = now; break;
    }
    case Op::health_attach: {
        health_responsive_ = health_responsive_ || ok;
        int attached = ok && response_seen_ ? integer(response_, "+CGATT:") : -1;
        if (attached >= 0) status_.packet_attached = attached == 1 && status_.network_registered;
        if (attached == 0) invalidateData();
        health_ok_ = health_ok_ && attached == 1;
        next_ = Op::health_net; next_due_ = now; break;
    }
    case Op::health_net: {
        health_responsive_ = health_responsive_ || ok;
        int opened = ok && response_seen_ ? integer(response_, "+NETOPEN:") : -1;
        if (opened == 0) invalidateData();
        bool ready = health_ok_ && opened == 1 && status_.sim_ready &&
                     status_.network_registered && status_.packet_attached;
        if (status_.state == ModemState::data_open) {
            if (ready) healthDone(true, now);
            else if (health_ok_ && status_.packet_attached && open_verifying_ &&
                     !due(now, open_verify_until_)) {
                next_ = Op::health_reg; next_due_ = now + 3000;
            } else if (open_verifying_) {
                open_verifying_ = false;
                open_verify_until_ = 0; ++status_.netopen_failure_count;
                next_ = Op::reg; transition(ModemState::network_wait, now); retry(now);
            }
            else { next_ = Op::reg; transition(ModemState::network_wait, now, 5000); }
        } else healthDone(ready, now);
        break;
    }
    case Op::gnss_on: case Op::gnss_power: case Op::gnss_info:
        gnss_service_.complete(op == Op::gnss_on ? GnssAction::power_on :
            op == Op::gnss_power ? GnssAction::power_query : GnssAction::position,
            ok, response_, gnssNow(now), command_qcrdy_seen_ || !gnssAllowed(now), terminal_result_received_ && !terminal_ok_);
        break;
    case Op::none: break;
    }
}
void ModemManager::startPacketWait(uint32_t now) {
    registration_urc_pending_ = false;
    if (pdp_qcrdy_recovery_) configured_ = true;
    pdp_qcrdy_recovery_ = false;
    if (!packet_waiting_) { packet_waiting_ = true; packet_since_ = now; }
    next_ = Op::attach; transition(ModemState::packet_wait, now);
}
void ModemManager::finishQcrdyCheck(bool verified, uint32_t now) {
    qcrdy_checking_ = false;
    if (!qcrdy_checks_valid_) {
        // Keep this episode open. Only the QCRDY-specific check is retried.
        qcrdy_pending_ = true; qcrdy_not_before_ = now + modem_config::qcrdy_verify_retry_ms;
        status_.modem_ready = false;
        next_ = Op::qcrdy_at; transition(ModemState::modem_settling, now);
        APP_LOG_WARNING("MODEM", "QCRDY verification incomplete; controlled retry after quiet window");
        return;
    }
    qcrdy_storm_active_ = false;
    status_.qcrdy_storm_duration_ms = gnssNow(now) - status_.qcrdy_storm_start_ms;
    APP_LOG_INFO("MODEM", "QCRDY storm settled count=%lu duration_ms=%llu",
        static_cast<unsigned long>(status_.qcrdy_storm_count),
        static_cast<unsigned long long>(status_.qcrdy_storm_duration_ms));
    status_.error = ModemError::none;
    data_open_attempts_ = 0;
    if (qcrdy_resume_state_ == ModemState::recovery &&
        (qcrdy_resume_ == Op::radio_off || qcrdy_resume_ == Op::radio_on || qcrdy_resume_ == Op::radio_query) &&
        !verified) {
        // A reset during CFUN must not strand a previously planned radio-on.
        // Resume it only after the same global quiet window and controlled check.
        next_ = Op::radio_on; transition(ModemState::recovery, now);
    } else if (!status_.sim_ready) {
        next_ = Op::sim; transition(ModemState::sim_wait, now);
    } else if (!configured_) {
        next_ = Op::apn; transition(ModemState::configuring, now);
    } else if (verified) {
        healthDone(true, now);
    } else if (!status_.network_registered) {
        next_ = Op::reg; transition(ModemState::network_wait, now, 5000);
    } else if (!status_.packet_attached) {
        startPacketWait(now);
    } else {
        next_ = socketProfileAttempted_ ? Op::net_open : Op::profile;
        transition(ModemState::data_open, now);
    }
}
void ModemManager::tick(uint32_t now) {
    updateQcrdyWatchdog(now);
    reconcileDataState(now);
    const uint64_t gnss_now = gnssNow(now);
    // A busy/quarantined AT channel defers MQTT work, but is not itself LTE loss.
    // In particular, a MQTT timeout must not erase its reconnect backoff.
    const bool mqtt_network_ready = status_.state == ModemState::online && status_.modem_ready &&
        status_.sim_ready && status_.isDataReadyInvariant() && !qcrdy_pending_ && !qcrdy_checking_;
    mqtt_service_.tick(now, mqtt_network_ready);
    if (mqtt_service_.enabled()) {
        const bool connected = mqtt_service_.snapshot().connected;
        if (status_.backend_connected && !connected) ++status_.backend_disconnect_count;
        if (!status_.backend_connected && connected) status_.last_backend_connection_ms = now;
        status_.backend_connected = connected;
    }
    if (!gnssNetworkReady()) gnss_network_waiting_ = false;
    else if (!gnss_network_waiting_) {
        gnss_network_waiting_ = true; gnss_network_since_ = now;
        APP_LOG_TRACE("GNSS", "GNSS deferred: attesa rete stabile per %lu ms",
                      static_cast<unsigned long>(gnss_config::GNSS_NETWORK_STABLE_DELAY_MS));
    }
    const bool gnss_available = gnssAllowed(now);
    // Even when UART is busy, update suspension/staleness. No command is queued here.
    gnss_service_.next(gnss_now, gnss_available, false);
    // Gli eventi del server non usano il canale AT e vengono elaborati anche durante operazioni lunghe.
    ModemRequest backend;
    for (unsigned i = 0; i < 8 && backend_events_ &&
         xQueueReceive(backend_events_, &backend, 0) == pdTRUE; ++i) {
        if (mqtt_service_.enabled()) continue; // The native session is the source of truth.
        if (backend == ModemRequest::backend_up && status_.data_service_ready) {
            if (!status_.backend_connected) APP_LOG_INFO(tag, "Connessione al server stabilita");
            status_.backend_connected = true; status_.last_backend_connection_ms = now;
        } else if (backend == ModemRequest::backend_down) {
            if (status_.backend_connected) APP_LOG_WARNING(tag, "Connessione al server interrotta");
            if (status_.backend_connected) ++status_.backend_disconnect_count;
            status_.backend_connected = false;
        }
    }
    if (qcrdy_pending_) {
        if (!due(now, status_.last_qcrdy_ms + modem_config::QCRDY_QUIET_WINDOW_MS) ||
            !due(now, qcrdy_not_before_)) return;
        flushStartupRx();
        qcrdy_pending_ = false; qcrdy_checking_ = true;
        qcrdy_checks_valid_ = true; qcrdy_ok_ = false;
        quarantine_ = sync_needed_ = false;
        next_ = Op::qcrdy_at;
        transition(ModemState::recovery, now);
        APP_LOG_INFO("MODEM", "QCRDY quiet window complete; controlled AT/CPIN/CEREG/CGATT/NETOPEN verification");
    }
    if (!boot_probing_ && active_ == Op::none && next_ == Op::at && due(now, next_due_))
        startBootstrap(now);
    if (boot_probing_) {
        if (due(now, bootstrap_deadline_)) {
            if (active_ == Op::at) finish(false, true, now);
            else bootstrapUnavailable(now);
            return;
        }
        if (active_ == Op::none && due(now, next_due_)) {
            uint32_t remaining = bootstrap_deadline_ - now;
            uint32_t timeout = remaining < modem_config::bootstrap_at_timeout_ms
                ? remaining : modem_config::bootstrap_at_timeout_ms;
            send(Op::at, "AT", "", timeout, now);
        }
        return; // Nessun CFUN/COPS, query SIM o GNSS prima della readiness AT.
    }
    if (active_ != Op::none) return;
    if (quarantine_) {
        if (!due(now, quarantine_until_) || !due(now, last_rx_ + 500)) return;
        if (mqtt_input_owed_) { releaseMqttInput(now); return; }
        lines_.reset(); quarantine_ = false;
    }
    if (sync_needed_ && !qcrdy_checking_) { send(Op::sync, "AT+CFUN?", "+CFUN:", 5000, now); return; }
    if (next_ != Op::none && !qcrdy_checking_ && status_.modem_ready && !status_.sim_ready && status_.state != ModemState::sim_wait &&
        status_.state != ModemState::booting && status_.state != ModemState::recovery) {
        next_ = Op::sim; transition(ModemState::sim_wait, now, 30000);
    }
    // RX e state machine appartengono alla stessa task: l'URC aggiorna la source of truth
    // e questo ciclo la consuma subito, senza attendere next_due_ del polling CEREG.
    if (registration_urc_pending_ && !qcrdy_checking_ && !qcrdy_pending_ && status_.state == ModemState::network_wait &&
        next_ == Op::reg && status_.modem_ready && status_.sim_ready && status_.network_registered) {
        APP_LOG_INFO(tag, "CEREG=%d gia notificato: aggancio dati immediato, polling rete superato", status_.cereg);
        startPacketWait(now);
    }
    // Elaborare le richieste nelle pause pianificate, garantendo la precedenza ai controlli di rete.
    if (!due(now, next_due_) || next_ == Op::none) {
        // Supply voltage is sampled just before each publish so every telemetry epoch carries a reading taken within one publish
        // of its creation. Never inside a CMQTT transaction: the publish has not started yet (mqtt_publish_attempts is the token).
        if (supply_before_publish_ && gnssNetworkReady() && mqtt_service_.publishAboutToStart(now)) {
            const uint32_t attempts = mqtt_service_.snapshot().mqtt_publish_attempts;
            if (attempts != supply_read_for_attempts_) {
                send(Op::supply_query, "AT+CBC", "+CBC:", 3000, now);
                if (active_ == Op::supply_query) {
                    supply_read_for_attempts_ = attempts;
                    supply_due_ms_ = gnss_now + modem_config::health_poll_ms; // The timed poll becomes a fallback for idle periods.
                    return;
                }
            }
        }
        if (gnssNetworkReady()) {
            if (const auto* command = mqtt_service_.next(now)) {
                send(Op::mqtt, command->text, "", command->timeout_ms, now);
                return;
            }
        }
        // Use only a spare AT slot after MQTT; no queries during recovery/settling.
        // Do not split MQTT topic/payload/publish transactions.
        if (gnssNetworkReady() && !mqtt_service_.snapshot().mqtt_publish_in_progress) {
            if (gnss_now >= signal_due_ms_) {
                signal_due_ms_ = gnss_now + 10000;
                send(Op::signal_query, "AT+CSQ", "+CSQ:", 3000, now); return;
            }
            if (gnss_now >= operator_due_ms_) {
                operator_due_ms_ = gnss_now + 60000;
                send(Op::operator_query, "AT+COPS?", "+COPS:", 5000, now); return;
            }
            // SIM7670G supply/temperature: read in the spare slot right before the GNSS poll below.
            if (gnss_now >= supply_due_ms_) {
                supply_due_ms_ = gnss_now + modem_config::health_poll_ms;
                send(Op::supply_query, "AT+CBC", "+CBC:", 3000, now); return;
            }
            if (gnss_now >= module_temp_due_ms_) {
                module_temp_due_ms_ = gnss_now + modem_config::health_poll_ms;
                send(Op::module_temp_query, "AT+CPMUTEMP", "+CPMUTEMP:", 3000, now); return;
            }
        }
        ModemRequest r;
        if (gnss_available && requests_ && xQueueReceive(requests_, &r, 0) == pdTRUE) {
            switch (r) {
            case ModemRequest::backend_up:
            case ModemRequest::backend_down: break; // Inoltrati esclusivamente alla coda backend_events_.
            // Compatibility requests activate the service; they cannot bypass power knowledge or polling rate.
            case ModemRequest::gnss_power_on:
            case ModemRequest::gnss_power_query:
            case ModemRequest::gnss_position: gnss_service_.start(); break;
            }
        }
        switch (gnss_service_.next(gnss_now, gnss_available, true)) {
        case GnssAction::power_query: send(Op::gnss_power, "AT+CGNSSPWR?", "+CGNSSPWR:", 3000, now); break;
        case GnssAction::power_on: send(Op::gnss_on, "AT+CGNSSPWR=1", "", 10000, now); break;
        case GnssAction::position: send(Op::gnss_info, gnss_service_.positionCommand(), gnss_service_.positionPrefix(), 3000, now); break;
        case GnssAction::none: break;
        }
        return;
    }
    switch (next_) {
    case Op::qcrdy_at: send(next_, "AT", "", 2000, now); break;
    case Op::qcrdy_sim: send(next_, "AT+CPIN?", "+CPIN:", 5000, now); break;
    case Op::qcrdy_reg: send(next_, "AT+CEREG?", "+CEREG:", 5000, now); break;
    case Op::qcrdy_attach: send(next_, "AT+CGATT?", "+CGATT:", 5000, now); break;
    case Op::qcrdy_net: send(next_, "AT+NETOPEN?", "+NETOPEN:", 5000, now); break;
    case Op::at: send(next_, "AT", "", 2000, now); break;
    case Op::cmee: send(next_, "AT+CMEE=2", "", 5000, now); break;
    case Op::boot_radio_query: send(next_, "AT+CFUN?", "+CFUN:", 5000, now); break;
    case Op::sim: send(next_, "AT+CPIN?", "+CPIN:", 5000, now); break;
    case Op::apn: send(next_, "AT+CGDCONT?", "+CGDCONT:", 6000, now); break;
    case Op::apn_write: {
        char cmd[160]; snprintf(cmd, sizeof(cmd), "AT+CGDCONT=%d,\"IP\",\"%s\"", cid, apn);
        send(next_, cmd, "", 6000, now); break;
    }
    case Op::cereg_enable:
        if (status_.network_registered) {
            APP_LOG_TRACE(tag, "Rete gia registrata: uso stato CEREG valido senza nuovo set/query");
            configured_ = true; pdp_qcrdy_recovery_ = false;
            next_ = Op::attach; transition(ModemState::packet_wait, now);
        } else if (ceregReportingConfigured_) {
            APP_LOG_TRACE(tag, "CEREG=2 gia confermato nella sessione");
            configured_ = true; next_ = Op::reg;
            transition(ModemState::network_wait, now, pdp_qcrdy_recovery_ ? 2000 : 0);
        } else send(next_, "AT+CEREG=2", "", 5000, now);
        break;
    case Op::reg: case Op::health_reg: send(next_, "AT+CEREG?", "+CEREG:", 5000, now); break;
    case Op::attach: case Op::health_attach: send(next_, "AT+CGATT?", "+CGATT:", 5000, now); break;
    case Op::net_query: case Op::health_net: send(next_, "AT+NETOPEN?", "+NETOPEN:", 5000, now); break;
    case Op::profile:
        if (socketProfileAttempted_) { next_ = Op::net_query; next_due_ = now; break; }
        socketProfileAttempted_ = true;
        send(next_, "AT+CSOCKSETPN=1,1", "", 5000, now); break;
    case Op::net_open:
        ++data_open_attempts_;
        APP_LOG_INFO(tag, "NETOPEN: tentativo %u/%u, profilo socket=%s", data_open_attempts_,
                     max_data_open_attempts, socketProfileConfigured_ ? "confermato" : "da verificare");
        send(next_, "AT+NETOPEN", "", 120000, now); break;
    case Op::ceer_denied: case Op::ceer_reset: send(next_, "AT+CEER", "+CEER:", 5000, now); break;
    case Op::cops: send(next_, "AT+COPS=0", "", 120000, now); break;
    case Op::radio_off: send(next_, "AT+CFUN=0", "", 15000, now); break;
    case Op::radio_on: send(next_, "AT+CFUN=1", "", 15000, now); break;
    case Op::radio_query: send(next_, "AT+CFUN?", "+CFUN:", 5000, now); break;
    default: break;
    }
}
