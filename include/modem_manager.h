#pragma once
#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "modem_protocol.h"
#include "gnss_service.h"
#include "mqtt_service.h"
#include "mobile_network_cache.h"
#include "modem_health_cache.h"

enum class ModemState { offline, booting, sim_wait, configuring, network_wait,
                        packet_wait, data_open, online, recovery, modem_settling };
enum class ModemError { none, uart_init, bootstrap_timeout, apn_verification, data_open_exhausted };
struct ModemSnapshot {
    ModemState state = ModemState::offline;
    ModemError error = ModemError::none;
    bool modem_ready = false, sim_ready = false, network_registered = false;
    bool at_stable = false;
    bool packet_attached = false, data_service_ready = false, backend_connected = false;
    mobile_MobileNetworkData mobile_network = initialMobileNetwork();
    health_ModemHealth modem_health = initialModemHealth();
    uint32_t action_attempts = 0, action_failures = 0;
    bool gnss_active = false;
    int cereg = -1;
    uint32_t network_disconnect_count = 0, registration_denied_count = 0;
    uint32_t radio_restart_count = 0, modem_recovery_count = 0;
    uint32_t netopen_failure_count = 0, backend_disconnect_count = 0;
    uint32_t command_timeout_count = 0, parser_error_count = 0;
    uint32_t qcrdy_count = 0, last_qcrdy_ms = 0;
    uint32_t qcrdy_total = 0, qcrdy_during_gnss = 0, qcrdy_during_network = 0, qcrdy_during_idle = 0;
    uint64_t qcrdy_last_uptime_ms = 0;
    char last_at_before_qcrdy[160]{};
    char qcrdy_phase[12]{};
    uint64_t time_since_last_at_ms = 0;
    uint32_t qcrdy_storm_count = 0, qcrdy_settling_timeouts = 0;
    uint64_t qcrdy_storm_start_ms = 0, qcrdy_storm_last_ms = 0, qcrdy_storm_duration_ms = 0;
    uint32_t qcrdy_interrupt_count = 0, partial_success_count = 0;
    modem_protocol::CommandResult last_command_result = modem_protocol::CommandResult::none;
    modem_protocol::CommandResult last_cgdcont_result = modem_protocol::CommandResult::none;
    uint32_t last_command_completed_ms = 0;
    uint64_t diagnostic_last_at_uptime_ms = 0;
    char diagnostic_last_at_name[24]{};
    uint32_t last_transaction_id = 0;
    bool last_response_received = false, last_terminal_result_received = false;
    bool last_command_semantically_valid = false, last_command_qcrdy_seen = false;
    char last_command[160]{};
    uint32_t last_successful_registration_ms = 0, last_backend_connection_ms = 0;
    char last_ceer[160]{};
    // data_service_ready is the cached NETOPEN verification, cleared on loss.
    bool isDataReadyInvariant() const {
        return network_registered && (cereg == 1 || cereg == 5) &&
            packet_attached && data_service_ready;
    }
};

// Solo richieste strutturate; l'accesso alla UART modem è riservato alla task del manager.
enum class ModemRequest { gnss_power_on, gnss_power_query, gnss_position, backend_up, backend_down };
class ModemManager {
public:
    ModemManager(const ModemManager&) = delete;
    ModemManager& operator=(const ModemManager&) = delete;
    static ModemManager& instance();
    bool begin();
    bool request(ModemRequest request); // Coda limitata, chiamata non bloccante; false indica coda piena o manager non avviato.
    ModemSnapshot snapshot() const;
    GnssSnapshot gnssSnapshot() const;
    void networkSnapshots(ModemSnapshot& network, MqttSnapshot& mqtt) const;
    MqttService& mqtt() { return mqtt_service_; }
    MqttSnapshot mqttSnapshot() const { return mqtt_service_.snapshot(); }
    GnssMetrics gnssMetrics(uint64_t now_uptime_ms) const { return gnss_service_.metrics(now_uptime_ms); }
    bool isModemReady() const { return snapshot().modem_ready; }
    bool isAtStable() const { return snapshot().at_stable; }
    bool isSimReady() const { return snapshot().sim_ready; }
    bool isNetworkRegistered() const { return snapshot().network_registered; }
    bool isPacketAttached() const { return snapshot().packet_attached; }
    bool isDataReady() const { return snapshot().isDataReadyInvariant(); }
    bool isBackendConnected() const { return snapshot().backend_connected; }
    ModemState getModemState() const { return snapshot().state; }
private:
    friend struct ModemManagerTest;
    ModemManager() = default;
    enum class Op { none, sync, at, cmee, boot_radio_query, sim, apn, apn_write, cereg_enable, reg, attach,
                    net_query, profile, net_open, ceer_denied, ceer_reset, cops,
                    radio_off, radio_on, radio_query, health_reg, health_attach,
                    health_net, gnss_on, gnss_power, gnss_info,
                    qcrdy_at, qcrdy_sim, qcrdy_reg, qcrdy_attach, qcrdy_net, mqtt, signal_query, operator_query,
                    supply_query, module_temp_query };
    static void taskEntry(void*);
    void run();
    void synchronizeUartRx();
    void startBootstrap(uint32_t now);
    void flushStartupRx();
    bool modemStable() const;
    bool gnssNetworkReady() const;
    bool gnssAllowed(uint32_t now) const;
    void recordQcrdy(uint32_t now);
    void enterQcrdySettling(uint32_t now);
    void updateQcrdyWatchdog(uint32_t now);
    // Spare-slot read-only queries: never counted as network actions, never alter the state machine.
    static bool queryOp(Op op) { return op == Op::signal_query || op == Op::operator_query || op == Op::supply_query || op == Op::module_temp_query; }
    static bool gnssOp(Op op) { return op == Op::gnss_on || op == Op::gnss_power || op == Op::gnss_info; }
    void bootstrapUnavailable(uint32_t now);
    void tick(uint32_t now);
    void receive(uint32_t now);
    void line(const char*, uint32_t now);
    void send(Op, const char*, const char* prefix, uint32_t timeout, uint32_t now);
    void finish(bool ok, bool timeout, uint32_t now, bool terminal_timeout = false);
    void releaseMqttInput(uint32_t now);
    void recordCommandResult(Op, modem_protocol::CommandResult, uint32_t now, bool timed_out = false);
    void complete(Op, modem_protocol::CommandResult, uint32_t now);
    void transition(ModemState, uint32_t now, uint32_t delay = 0);
    void publish();
    void invalidateData();
    ModemState dataValidationState() const;
    void resumeDataValidation(uint32_t now, uint32_t delay = 0);
    void reconcileDataState(uint32_t now);
    void clearRuntime();
    void retry(uint32_t now, const char* reason = nullptr);
    void healthDone(bool, uint32_t now);
    void registrationChanged(int, uint32_t now);
    void startPacketWait(uint32_t now);
    void finishQcrdyCheck(bool verified, uint32_t now);
    uint64_t gnssNow(uint32_t now);
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    ModemSnapshot status_{}, published_{};
    MqttSnapshot published_mqtt_{};
    uint64_t signal_due_ms_ = 10000, operator_due_ms_ = 60000;
    uint64_t supply_due_ms_ = 2000, module_temp_due_ms_ = 4500;
    // AT+CBC right before every MQTT publish (once per started publish); the timed poll above only covers idle periods.
    bool supply_before_publish_ = true;
    uint32_t supply_read_for_attempts_ = UINT32_MAX;
    GnssService gnss_service_;
    MqttService mqtt_service_;
    bool mqtt_prompt_sent_ = false, mqtt_prompt_space_ = false;
    bool command_corrupted_ = false;
    size_t mqtt_input_owed_ = 0; // Bytes the modem may still await after an aborted prompt.
    uint32_t gnss_last_clock_ = 0;
    uint64_t gnss_uptime_ = 0;
    bool gnss_network_waiting_ = false;
    uint32_t gnss_network_since_ = 0;
    QueueHandle_t requests_ = nullptr, backend_events_ = nullptr, uart_events_ = nullptr;
    TaskHandle_t task_ = nullptr;
    modem_protocol::Lines lines_;
    Op active_ = Op::none, next_ = Op::at;
    char command_[160]{}, prefix_[32]{}, response_[512]{};
    bool response_seen_ = false, apn_correct_ = false, terminal_ok_ = false;
    bool terminal_result_received_ = false, command_semantically_valid_ = false;
    bool command_qcrdy_seen_ = false;
    bool net_result_seen_ = false, denied_checked_ = false, configured_ = false;
    // Persistono nei recovery software: QCRDY non prova un nuovo power cycle.
    bool socketProfileConfigured_ = false, socketProfileAttempted_ = false;
    bool ceregReportingConfigured_ = false;
    unsigned data_open_attempts_ = 0;
    bool net_terminal_error_ = false, health_responsive_ = false;
    bool verifying_apn_ = false, health_ok_ = false;
    bool pdp_qcrdy_recovery_ = false;
    uint32_t deadline_ = 0, next_due_ = 0, last_rx_ = 0, quarantine_until_ = 0;
    bool quarantine_ = false, sync_needed_ = false;
    bool boot_probing_ = false;
    enum class StartupRx { normal, settling, draining };
    StartupRx startup_rx_ = StartupRx::normal;
    uint32_t transaction_id_ = 0;
    uint32_t diagnostic_state_since_ = 0;
    uint32_t bootstrap_deadline_ = 0;
    bool qcrdy_pending_ = false, qcrdy_checking_ = false, qcrdy_ok_ = false;
    bool qcrdy_storm_active_ = false, qcrdy_checks_valid_ = false;
    uint32_t qcrdy_watchdog_ms_ = 0;
    uint32_t qcrdy_not_before_ = 0, last_command_ms_ = 0;
    uint32_t qcrdy_last_startup_ms_ = 0;
    Op qcrdy_resume_ = Op::at;
    ModemState qcrdy_resume_state_ = ModemState::offline;
    uint32_t network_since_ = 0, radio_last_ = 0, packet_since_ = 0;
    uint32_t open_verify_until_ = 0;
    bool open_verifying_ = false; // Una deadline valida puo valere 0 al wrap del clock.
    bool packet_waiting_ = false;
    bool registration_urc_pending_ = false;
    bool data_revalidation_pending_ = false; // Prevent an in-flight health result from restoring the long online poll.
    unsigned recovery_level_ = 0, failures_ = 0, health_failures_ = 0, at_failures_ = 0, sync_failures_ = 0;
};
