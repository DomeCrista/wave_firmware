#include "modem_manager.h"
#include "modem_config.h"
#include "driver/uart.h"
#include <cassert>
#include <cstdio>
#include <string>
std::string transmitted;
uint32_t test_ticks = 0;
void (*test_delay_hook)(uint32_t) = nullptr;
namespace host_uart {
std::string received;
unsigned flush_count = 0;
}
struct ModemManagerTest {
    using Op = ModemManager::Op;
    static void feed(ModemManager& m, const char* bytes, uint32_t now) {
        for (; *bytes; ++bytes)
            if (m.lines_.feed(*bytes) == modem_protocol::Frame::line) m.line(m.lines_.line(), now);
    }
    static void command(ModemManager& m, uint32_t now, const char* expected) {
        transmitted.clear(); m.tick(now);
        if (transmitted != std::string(expected) + "\r")
            fprintf(stderr, "tempo=%u atteso=%s ricevuto=%s prossimo=%d stato=%d attivo=%d\n",
                    now, expected, transmitted.c_str(), static_cast<int>(m.next_),
                    static_cast<int>(m.status_.state), static_cast<int>(m.active_));
        assert(transmitted == std::string(expected) + "\r");
    }
    static void uartReply(ModemManager& m, const char* bytes, uint32_t now) {
        host_uart::received += bytes; m.receive(now);
    }
    static void advance(ModemManager& m, uint32_t now) {
        // Stesso ordine della task modem: RX, deadline della transazione, state machine.
        m.receive(now);
        if (m.active_ != Op::none && modem_protocol::due(now, m.deadline_))
            m.finish(false, true, now, true);
        m.tick(now);
    }
    static void realNetworkLossResumesValidation() {
        ModemManager m; readyGnssFixture(m); m.configured_ = true;
        m.status_.state = ModemState::online; m.next_ = Op::health_reg; m.next_due_ = 600000;
        const uint8_t mac[6]{}; m.mqtt().begin(mac); m.mqtt().tick(0, true);
        assert(m.status_.isDataReadyInvariant());
        test_ticks = 100;
        feed(m, "+CEREG: 2,A818,0131CA1F,7\r\n+NETCLOSE: 0\r\n", 100);
        assert(m.status_.state == ModemState::network_wait && !m.status_.isDataReadyInvariant());
        assert(!m.status_.packet_attached && !m.status_.data_service_ready);
        m.publish(); assert(m.snapshot().state == ModemState::network_wait);
        test_ticks = 101;
        feed(m, "+CEREG: 1,A818,0131CA1F,7\r\n", 101);
        assert(m.status_.state == ModemState::packet_wait);
        command(m, 101, "AT+CGATT?"); assert(!m.mqttSnapshot().network_ready);
        feed(m, "+CGATT: 1\r\nOK\r\n", 102);
        assert(m.status_.state == ModemState::data_open && !m.status_.isDataReadyInvariant());
        command(m, 102, "AT+NETOPEN?"); assert(!m.mqttSnapshot().network_ready);
        feed(m, "+NETOPEN: 1\r\nOK\r\n", 103);
        assert(m.status_.state == ModemState::online && m.status_.isDataReadyInvariant());
        transmitted.clear(); m.tick(103); assert(transmitted.empty());
        assert(m.mqttSnapshot().network_ready);
        command(m, 2103, "ATE0"); // Existing MQTT stabilization and reconnect flow.
        test_ticks = 0;
    }
    static void packetLossDuringHealthCheck() {
        ModemManager m; readyGnssFixture(m); m.configured_ = true;
        m.status_.state = ModemState::online; m.next_ = Op::health_reg;
        command(m, 0, "AT+CEREG?"); feed(m, "+CEREG: 2,1\r\nOK\r\n", 1);
        command(m, 1, "AT+CGATT?"); feed(m, "+CGATT: 0\r\nOK\r\n", 2);
        assert(m.status_.state == ModemState::packet_wait && !m.status_.isDataReadyInvariant());
        command(m, 2, "AT+CGATT?"); // Do not let the old health chain restore a 600 s pause.
        feed(m, "+CGATT: 0\r\nOK\r\n", 3);
        assert(m.status_.state == ModemState::packet_wait && m.next_due_ == 10003);
        transmitted.clear(); m.tick(10002); assert(transmitted.empty());
        command(m, 10003, "AT+CGATT?"); feed(m, "+CGATT: 1\r\nOK\r\n", 10004);
        command(m, 10004, "AT+NETOPEN?"); feed(m, "+NETOPEN: 1\r\nOK\r\n", 10005);
        assert(m.status_.state == ModemState::online && m.status_.isDataReadyInvariant());
    }
    static void ceregUrcWakeup() {
        for (const char* urc : {"+CEREG: 1,A818,0131CA1F,7\r\n", "+CEREG: 5,\"A818\",\"0131CA1F\",7\r\n"}) {
            ModemManager m;
            m.status_.modem_ready = m.status_.sim_ready = m.configured_ = m.ceregReportingConfigured_ = true;
            m.status_.state = ModemState::network_wait; m.next_ = Op::reg; m.next_due_ = 10000;
            feed(m, urc, 1000);
            assert(m.status_.network_registered && m.registration_urc_pending_ && !m.response_seen_);
            command(m, 1000, "AT+CGATT?"); feed(m, "+CGATT: 1\r\nOK\r\n", 1001);
            assert(m.packet_since_ == 1000 && !m.registration_urc_pending_);
            command(m, 1001, "AT+NETOPEN?"); feed(m, "+NETOPEN: 1\r\nOK\r\n", 1002);
            assert(m.status_.data_service_ready && m.data_open_attempts_ == 0);
        }
        ModemManager waiting;
        waiting.status_.modem_ready = waiting.status_.sim_ready = true;
        waiting.status_.state = ModemState::network_wait; waiting.next_ = Op::reg; waiting.next_due_ = 5000;
        feed(waiting, "+CEREG: 2,A818,0131CA1F,7\r\n", 1000);
        transmitted.clear(); waiting.tick(1000);
        assert(transmitted.empty() && waiting.status_.state == ModemState::network_wait);
        feed(waiting, "+CEREG: 3,A818,0131CA1F,7\r\n", 2000);
        waiting.tick(2000); assert(transmitted.empty() && !waiting.registration_urc_pending_);
        command(waiting, 5000, "AT+CEREG?"); feed(waiting, "+CEREG: 2,3\r\nOK\r\n", 5001);
        assert(waiting.next_ == Op::ceer_denied && waiting.status_.registration_denied_count == 1);

        ModemManager active;
        active.status_.modem_ready = active.status_.sim_ready = true;
        active.status_.state = ModemState::network_wait; active.next_ = Op::reg; active.next_due_ = 5000;
        readyGnssFixture(active); active.status_.state = ModemState::online;
        active.send(Op::gnss_power, "AT+CGNSSPWR?", "+CGNSSPWR:", 10000, 0);
        active.status_.state = ModemState::network_wait; // Network changes while the existing owner is pending.
        feed(active, "+CEREG: 5,A818,0131CA1F,7\r\n", 1000);
        transmitted.clear(); active.tick(1000); assert(transmitted.empty() && active.active_ == Op::gnss_power);
        feed(active, "+CGNSSPWR: 1\r\nOK\r\n", 1001);
        assert(active.gnssMetrics(1001).gnss_power_state == GnssPowerState::UNKNOWN);
        command(active, 1001, "AT+CGATT?");
    }
    static void pdpTerminalGrace() {
        using Result = modem_protocol::CommandResult;
        const char* pdp = "+CGDCONT: 1,\"IP\",\"internet\"\r\n";
        // Nessun QCRDY: la sola risposta valida non accorcia i 6000 ms originali.
        ModemManager normal; normal.next_ = Op::apn;
        command(normal, 0, "AT+CGDCONT?"); feed(normal, pdp, 25);
        assert(normal.deadline_ == 6000);
        advance(normal, 5999); assert(normal.active_ == Op::apn);
        advance(normal, 6000); assert(normal.status_.last_cgdcont_result == Result::partial_success);
    }
    static void ceregReportingSession() {
        ModemManager m;
        m.status_.modem_ready = m.status_.sim_ready = true; m.next_ = Op::cereg_enable;
        command(m, 0, "AT+CEREG=2"); feed(m, "OK\r\n", 1);
        assert(m.ceregReportingConfigured_);
        m.clearRuntime(); // Non dimostra un reset modem: conservare il reporting confermato.
        m.status_.modem_ready = m.status_.sim_ready = true; m.next_ = Op::apn;
        command(m, 2, "AT+CGDCONT?");
        feed(m, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n", 3);
        command(m, 3, "AT+CEREG?"); feed(m, "+CEREG: 2,1\r\nOK\r\n", 4);
        command(m, 4, "AT+CGATT?"); feed(m, "+CGATT: 1\r\nOK\r\n", 5);
        // Anche uno stato CEREG gia noto evita set/query aggiuntivi, senza fingere conferme del set.
        m.ceregReportingConfigured_ = false; m.next_ = Op::cereg_enable;
        transmitted.clear(); m.tick(5); assert(transmitted.empty());
        assert(m.next_ == Op::attach && !m.ceregReportingConfigured_);
        command(m, 5, "AT+CGATT?"); feed(m, "+CGATT: 1\r\nOK\r\n", 6);
        m.ceregReportingConfigured_ = true;
        m.next_ = Op::radio_off; m.status_.state = ModemState::recovery;
        command(m, 7, "AT+CFUN=0"); feed(m, "OK\r\n", 8);
        assert(!m.ceregReportingConfigured_);
        m.next_ = Op::cereg_enable; command(m, 4008, "AT+CEREG=2"); feed(m, "ERROR\r\n", 4009);
        assert(!m.ceregReportingConfigured_ && m.next_ == Op::cereg_enable);
    }
    static void initialUartSynchronization() {
        for (bool warm : {false, true}) {
            ModemManager m;
            m.uart_events_ = xQueueCreate(16, sizeof(uart_event_t));
            host_uart::flush_count = 0; test_ticks = 0; transmitted.clear();
            if (warm) {
                host_uart::received = std::string(600, 'X') + "\x01\r\nERROR\r\n+CER";
                uart_event_t stale{UART_FRAME_ERR};
                assert(xQueueSend(m.uart_events_, &stale, 0) == pdTRUE);
                m.lines_.feed('X');
                test_delay_hook = [](uint32_t ticks) {
                    assert(ticks == pdMS_TO_TICKS(100) && transmitted.empty());
                    assert(host_uart::flush_count == 1 && host_uart::received.empty());
                    // Il modem continua a trasmettere durante la finestra iniziale.
                    host_uart::received = "\x02\r\nQCRDY\r\n+CPIN: REA";
                };
            }
            m.synchronizeUartRx(); test_delay_hook = nullptr;
            assert(test_ticks == pdMS_TO_TICKS(100) && transmitted.empty());
            assert(host_uart::flush_count == 2 && host_uart::received.empty());
            assert(!m.lines_.partial());
            m.startBootstrap(test_ticks);
            assert(m.bootstrap_deadline_ == 100 + modem_config::bootstrap_timeout_ms);
            command(m, 100, "AT");
            m.receive(100); // Nessun byte/evento iniziale viene interpretato come risposta.
            assert(m.active_ == Op::at && m.status_.parser_error_count == 0);
            if (warm) {
                uartReply(m, "OK\r\n", 101);
                assert(m.at_failures_ == 0);
                command(m, 101, "AT+CMEE=2"); uartReply(m, "OK\r\n", 102);
                command(m, 102, "AT+CFUN?"); uartReply(m, "+CFUN: 1\r\nOK\r\n", 103);
                command(m, 103, "AT+CPIN?"); uartReply(m, "+CPIN: READY\r\nOK\r\n", 104);
                command(m, 104, "AT+CGDCONT?");
                uartReply(m, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n", 105);
                command(m, 105, "AT+CEREG=2"); uartReply(m, "OK\r\n", 106);
                command(m, 106, "AT+CEREG?"); uartReply(m, "+CEREG: 2,1\r\nOK\r\n", 107);
                command(m, 107, "AT+CGATT?"); uartReply(m, "+CGATT: 1\r\nOK\r\n", 108);
                command(m, 108, "AT+NETOPEN?"); uartReply(m, "+NETOPEN: 1\r\nOK\r\n", 109);
                assert(m.status_.data_service_ready && m.data_open_attempts_ == 0);
                assert(m.status_.radio_restart_count == 0);
            } else {
                // Cold boot: nessuna nuova pausa nei retry e nessun altro flush.
                uartReply(m, "ERROR\r\n", 101);
                transmitted.clear(); m.tick(101 + modem_config::bootstrap_error_retry_ms - 1);
                assert(transmitted.empty());
                command(m, 101 + modem_config::bootstrap_error_retry_ms, "AT");
                uartReply(m, "OK\r\n", 102 + modem_config::bootstrap_error_retry_ms);
                assert(m.status_.modem_ready && !m.boot_probing_);
            }
            assert(host_uart::flush_count == 2 && m.status_.parser_error_count == 0);
            // Dopo il drain il normale parser conserva frammenti e rifiuta dati corrotti.
            uartReply(m, "+CER", 1000); assert(m.lines_.partial());
            uartReply(m, "EG: 2\r\n", 1001);
            assert(m.status_.cereg == 2 && !m.lines_.partial());
            uartReply(m, "\x01\r\n", 1002); assert(m.status_.parser_error_count == 1);
            host_uart::received = std::string(600, 'X') + "\r\n"; m.receive(1003);
            assert(m.status_.parser_error_count == 2 && host_uart::flush_count == 2);
            vQueueDelete(m.uart_events_);
        }
    }
    static void startup() {
        ModemManager m;
        m.status_.state = ModemState::booting;
        command(m, 0, "AT"); feed(m, "AT\r\nOK\r\n", 1);
        command(m, 1, "AT+CMEE=2"); feed(m, "OK\r\n", 2);
        command(m, 2, "AT+CFUN?"); feed(m, "+CFUN: 1\r\nOK\r\n", 2);
        command(m, 2, "AT+CPIN?"); feed(m, "+CPIN: READY\r\nOK\r\n", 3);
        command(m, 3, "AT+CGDCONT?");
        feed(m, "+CGDCONT: 1,\"IP\",\"internet\",\"100.105.62.11\"\r\n", 4);
        feed(m, "SMS DONE\r\n$QCSTKURC:254\r\nOK\r\n", 5);
        command(m, 5, "AT+CEREG=2"); feed(m, "OK\r\n", 6);
        command(m, 6, "AT+CEREG?");
        feed(m, "+CER", 7); feed(m, "EG: 2\r\n", 8); // Un URC non può completare l'interrogazione.
        assert(!m.response_seen_ && m.status_.cereg == 2);
        feed(m, "+CEREG: 2,1\r\nOK\r\n", 9);
        command(m, 9, "AT+CGATT?"); feed(m, "+CGATT: 1\r\nOK\r\n", 10);
        command(m, 10, "AT+NETOPEN?"); feed(m, "+NETOPEN: 0\r\nOK\r\n", 11);
        command(m, 11, "AT+CSOCKSETPN=1,1"); feed(m, "OK\r\n", 12);
        assert(m.socketProfileConfigured_ && m.socketProfileAttempted_);
        command(m, 12, "AT+NETOPEN"); feed(m, "OK\r\n", 13);
        assert(m.active_ == Op::net_open && !m.status_.data_service_ready);
        feed(m, "+NETOPEN: 0\r\n", 100);
        assert(m.active_ == Op::none && !m.status_.data_service_ready);
        command(m, 1100, "AT+CEREG?"); feed(m, "+CEREG: 2,1\r\nOK\r\n", 1101);
        command(m, 1101, "AT+CGATT?"); feed(m, "+CGATT: 1\r\nOK\r\n", 1102);
        command(m, 1102, "AT+NETOPEN?"); feed(m, "+NETOPEN: 0\r\nOK\r\n", 1103);
        assert(!m.status_.data_service_ready && m.next_ == Op::health_reg);
        command(m, 4103, "AT+CEREG?"); feed(m, "+CEREG: 2,1\r\nOK\r\n", 4104);
        command(m, 4104, "AT+CGATT?"); feed(m, "+CGATT: 1\r\nOK\r\n", 4105);
        m.status_.error = ModemError::apn_verification; // Un errore precedente non deve sopravvivere al recupero.
        command(m, 4105, "AT+NETOPEN?"); feed(m, "+NETOPEN: 1\r\nOK\r\n", 4106);
        assert(m.status_.data_service_ready && !m.status_.backend_connected);
        assert(m.status_.error == ModemError::none);
        assert(m.status_.state == ModemState::online);
        // I controlli periodici senza esito certo sono tollerati fino al terzo fallimento.
        m.health_responsive_ = false;
        m.healthDone(false, 40000); m.healthDone(false, 60000);
        assert(m.status_.state == ModemState::online);
        m.healthDone(false, 80000);
        assert(m.status_.state == ModemState::booting && m.next_ == Op::at);
    }
    static void startupProbe() {
        ModemManager m;
        m.startBootstrap(0);
        command(m, 0, "AT"); feed(m, "ERROR\r\n", 0);
        assert(m.boot_probing_ && !m.status_.modem_ready);
        assert(m.status_.error == ModemError::none && m.status_.command_timeout_count == 0);
        transmitted.clear(); m.tick(modem_config::bootstrap_error_retry_ms - 1); assert(transmitted.empty());
        command(m, modem_config::bootstrap_error_retry_ms, "AT");
        feed(m, "+CME ERROR: 10\r\n+CPIN: READY\r\nSMS DONE\r\n", modem_config::bootstrap_error_retry_ms);
        assert(!m.qcrdy_pending_ && !m.status_.modem_ready && m.boot_probing_);
        command(m, 2 * modem_config::bootstrap_error_retry_ms, "AT");
        feed(m, "AT\r\nOK\r\n", 2 * modem_config::bootstrap_error_retry_ms + 1);
        command(m, 2 * modem_config::bootstrap_error_retry_ms + 1, "AT+CMEE=2");
        assert(!m.boot_probing_ && m.status_.modem_ready);
    }
    static void bootstrapTimeoutAndDeadline() {
        ModemManager timeout;
        timeout.startBootstrap(0); command(timeout, 0, "AT");
        feed(timeout, "O", 500);
        timeout.finish(false, true, modem_config::bootstrap_at_timeout_ms);
        assert(!timeout.sync_needed_ && !timeout.quarantine_ && timeout.boot_probing_);
        uint32_t retry_at = modem_config::bootstrap_at_timeout_ms + modem_config::bootstrap_retry_ms;
        transmitted.clear(); timeout.tick(retry_at - 1); assert(transmitted.empty());
        command(timeout, retry_at, "AT");
        feed(timeout, "\r\nAT\r\nOK\r\n", retry_at + 1);
        assert(timeout.status_.modem_ready);
        ModemManager unavailable;
        unavailable.startBootstrap(0);
        for (uint32_t now = 0; now < modem_config::bootstrap_timeout_ms; now += modem_config::bootstrap_error_retry_ms) {
            command(unavailable, now, "AT"); feed(unavailable, "ERROR\r\n", now);
        }
        transmitted.clear(); unavailable.tick(modem_config::bootstrap_timeout_ms);
        assert(transmitted.empty() && !unavailable.boot_probing_);
        assert(unavailable.status_.state == ModemState::offline && !unavailable.status_.modem_ready);
        assert(unavailable.status_.error == ModemError::bootstrap_timeout);
        uint32_t backoff_end = modem_config::bootstrap_timeout_ms + modem_protocol::backoff(1);
        unavailable.tick(backoff_end - 1); assert(transmitted.empty());
        feed(unavailable, "OK\r\n", backoff_end - 1);
        assert(!unavailable.status_.modem_ready); // Un terminale senza comando pendente non basta.
        command(unavailable, backoff_end, "AT");
        assert(unavailable.boot_probing_ && !unavailable.status_.radio_restart_count);
        assert(unavailable.status_.error == ModemError::none);
        ModemManager boundary;
        boundary.startBootstrap(0);
        boundary.next_due_ = modem_config::bootstrap_timeout_ms - 500;
        command(boundary, boundary.next_due_, "AT");
        assert(boundary.deadline_ == modem_config::bootstrap_timeout_ms);
        feed(boundary, "OK\r\n", modem_config::bootstrap_timeout_ms);
        assert(!boundary.status_.modem_ready && boundary.status_.state == ModemState::offline);
    }
    static void probingTimeoutAndOperationalErrors() {
        ModemManager silent;
        silent.startBootstrap(0); command(silent, 0, "AT");
        silent.finish(false, true, modem_config::bootstrap_at_timeout_ms, true);
        assert(!silent.terminal_result_received_ && silent.status_.command_timeout_count == 1);
        assert(silent.next_due_ == modem_config::bootstrap_at_timeout_ms + modem_config::bootstrap_retry_ms);
        transmitted.clear(); silent.tick(silent.next_due_ - 1); assert(transmitted.empty());
        uint32_t now = silent.next_due_;
        command(silent, now, "AT"); feed(silent, "OK\r\n", now + 1);
        assert(silent.status_.modem_ready && !silent.boot_probing_);
        assert(silent.bootstrap_deadline_ == modem_config::bootstrap_timeout_ms);
        command(silent, now + 1, "AT+CMEE=2");

        ModemManager ready;
        ready.startBootstrap(0); command(ready, 0, "AT"); feed(ready, "OK\r\n", 1);
        assert(!ready.boot_probing_ && ready.at_failures_ == 0);
        command(ready, 1, "AT+CMEE=2"); feed(ready, "ERROR\r\n", 2);
        assert(ready.status_.last_command_result == modem_protocol::CommandResult::failed);
        command(ready, 2, "AT+CFUN?"); feed(ready, "ERROR\r\n", 3);
        assert(ready.status_.last_command_result == modem_protocol::CommandResult::failed);
        assert(ready.next_ == Op::boot_radio_query && ready.failures_ == 1);
        assert(ready.next_due_ == 3 + modem_protocol::backoff(1));
    }
    static void apnAndTimeout() {
        ModemManager m;
        m.status_.modem_ready = m.status_.sim_ready = true;
        m.status_.state = ModemState::configuring; m.next_ = Op::apn;
        command(m, 0, "AT+CGDCONT?");
        feed(m, "+CGDCONT: 1,\"IP\",\"wrong.apn\"\r\nOK\r\n", 1);
        command(m, 1, "AT+CGDCONT=1,\"IP\",\"internet\"");
        // Scrittura applicata, ma OK perso: verificare tramite rilettura prima di ripetere la scrittura.
        m.finish(false, true, 6001);
        transmitted.clear(); m.tick(6500); assert(transmitted.empty());
        feed(m, "OK\r\n", 7000); // Il risultato finale tardivo viene isolato durante la pausa di sincronizzazione.
        command(m, 8001, "AT+CFUN?");
        feed(m, "+CFUN: 1\r\nOK\r\n", 8002);
        command(m, 8002, "AT+CGDCONT?");
        feed(m, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n", 8003);
        assert(m.next_ == Op::cereg_enable);
    }
    static void apnErrorRecovery() {
        ModemManager m;
        m.status_.modem_ready = m.status_.sim_ready = true;
        m.status_.state = ModemState::configuring; m.next_ = Op::apn; m.verifying_apn_ = true;
        command(m, 0, "AT+CGDCONT?");
        feed(m, "+CGDCONT: 1,\"IP\",\"wrong.apn\"\r\nOK\r\n", 1);
        assert(m.status_.error == ModemError::apn_verification);
        uint32_t retry_at = 1 + modem_protocol::backoff(1);
        command(m, retry_at, "AT+CGDCONT?");
        feed(m, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n", retry_at + 1);
        assert(m.status_.error == ModemError::none && m.next_ == Op::cereg_enable);
    }
    static void recovery() {
        ModemManager m;
        m.status_.modem_ready = m.status_.sim_ready = true;
        m.status_.state = ModemState::network_wait; m.next_ = Op::reg;
        command(m, 0, "AT+CEREG?"); feed(m, "+CEREG: 2,2\r\nOK\r\n", 1);
        assert(m.next_ == Op::reg);
        command(m, 120000, "AT+CEREG?"); feed(m, "+CEREG: 2,2\r\nOK\r\n", 120001);
        assert(m.next_ == Op::cops && !m.status_.radio_restart_count);
        command(m, 120001, "AT+COPS=0"); feed(m, "OK\r\n", 120002);
        command(m, 240002, "AT+CEREG?"); feed(m, "+CEREG: 2,2\r\nOK\r\n", 240003);
        command(m, 240003, "AT+CEER"); feed(m, "+CEER: no coverage\r\nOK\r\n", 240004);
        command(m, 240004, "AT+CFUN=0");
        feed(m, "+SIMCARD: NOT AVAILABLE\r\nOK\r\n", 240005);
        assert(m.next_ == Op::radio_on);
        transmitted.clear(); m.tick(241000); assert(transmitted.empty());
        command(m, 244005, "AT+CFUN=1"); feed(m, "OK\r\n", 244006);
        command(m, 245006, "AT+CFUN?"); feed(m, "+CFUN: 1\r\nOK\r\n", 245007);
        assert(m.next_ == Op::sim && m.status_.radio_restart_count == 1);
    }
    static void asynchronous() {
        ModemManager m;
        m.status_.modem_ready = m.status_.sim_ready = true;
        m.gnss_service_.complete(GnssAction::power_query, true, "+CGNSSPWR: 1", 0);
        m.send(Op::net_open, "AT+NETOPEN", "", 120000, 0);
        feed(m, "ERROR\r\n", 1);
        assert(m.active_ == Op::net_open); // Un risultato tardivo non deve sovrapporsi alla risposta di NETOPEN?.
        feed(m, "+NETOPEN: 0\r\n", 90000);
        assert(m.active_ == Op::none && !m.status_.data_service_ready);
        feed(m, "+SIMCARD: NOT AVAILABLE\r\n", 90001);
        assert(m.status_.modem_ready && !m.status_.sim_ready && (m.gnssMetrics(0).gnss_power_state == GnssPowerState::ON));
        feed(m, "QCRDY\r\n", 90002);
        assert(!m.status_.modem_ready && m.qcrdy_pending_ && m.next_ == Op::qcrdy_at);
    }
    static void semanticQueryBoundaries() {
        // Senza QCRDY si conserva il dato e si sincronizza prima di configurare CEREG.
        ModemManager m;
        m.status_.modem_ready = m.status_.sim_ready = true;
        m.status_.state = ModemState::configuring; m.next_ = Op::apn;
        m.verifying_apn_ = true; m.status_.error = ModemError::apn_verification;
        command(m, 0, "AT+CGDCONT?");
        feed(m, "+CGDCONT: 1,\"IP\",\"internet\"\r\n", 1);
        // Un altro contesto non deve cancellare la validità di quello richiesto.
        feed(m, "+CGDCONT: 2,\"IP\",\"other.apn\"\r\n", 2);
        m.finish(false, true, 6000, true);
        assert(m.status_.last_command_result == modem_protocol::CommandResult::partial_success);
        assert(m.status_.qcrdy_interrupt_count == 0);
        assert(m.next_ == Op::cereg_enable && m.sync_needed_ && m.quarantine_);
        assert(!m.verifying_apn_ && m.status_.error == ModemError::none);
        feed(m, "OK\r\n", 6500); // Risultato tardivo isolato durante la pausa.
        command(m, 8000, "AT+CFUN?"); feed(m, "+CFUN: 1\r\nOK\r\n", 8001);
        command(m, 8001, "AT+CEREG=2");
        const char* invalid[] = {
            "+CGDCONT: 2,\"IP\",\"internet\"\r\n",
            "+CGDCONT: 1,\"IP\",\"internet\r\n"
        };
        for (const char* bytes : invalid) {
            ModemManager bad; bad.next_ = Op::apn;
            command(bad, 0, "AT+CGDCONT?"); feed(bad, bytes, 1);
            assert(!bad.command_semantically_valid_ && !bad.terminal_result_received_);
            bad.finish(false, true, 6000, true);
            assert(bad.status_.last_command_result == modem_protocol::CommandResult::failed);
            assert(bad.next_ == Op::apn && bad.failures_ == 1);
        }
        const char* terminals[] = { "ERROR\r\n", "+CME ERROR: 10\r\n" };
        for (const char* terminal : terminals) {
            ModemManager rejected; rejected.next_ = Op::apn;
            command(rejected, 0, "AT+CGDCONT?");
            feed(rejected, "+CGDCONT: 1,\"IP\",\"internet\"\r\n", 1);
            feed(rejected, terminal, 2);
            assert(rejected.terminal_result_received_ && rejected.next_ == Op::apn);
            assert(rejected.status_.last_command_result == modem_protocol::CommandResult::failed);
            assert(rejected.failures_ == 1);
        }
        ModemManager corrupt; corrupt.next_ = Op::apn;
        command(corrupt, 0, "AT+CGDCONT?");
        feed(corrupt, "+CGDCONT: 1,\"IP\",\"internet\"\r\n", 1);
        corrupt.finish(false, true, 2); // Perdita UART: non è un semplice terminale mancante.
        assert(corrupt.next_ == Op::apn && corrupt.failures_ == 1);
        ModemManager wrong; wrong.next_ = Op::apn;
        command(wrong, 0, "AT+CGDCONT?");
        feed(wrong, "+CGDCONT: 1,\"IP\",\"wrong.apn\"\r\n", 1);
        wrong.finish(false, true, 6000, true);
        assert(wrong.next_ == Op::apn_write); // Dato valido, configurazione realmente errata.
        ModemManager other_query;
        other_query.status_.network_registered = true;
        other_query.send(Op::attach, "AT+CGATT?", "+CGATT:", 6000, 0);
        feed(other_query, "+CGATT: 1\r\n", 1);
        other_query.finish(false, true, 6000, true);
        assert(!other_query.command_semantically_valid_ && !other_query.status_.packet_attached);
        assert(other_query.next_ == Op::reg);
    }
    static void formalResultsAndQcrdyCounts() {
        using Result = modem_protocol::CommandResult;
        ModemManager normal; normal.next_ = Op::apn;
        command(normal, 0, "AT+CGDCONT?");
        feed(normal, "+CGD", 1);
        feed(normal, "CONT: 1,\"IP\",\"internet\",\"100.104.1.2\"\r\nO", 2);
        feed(normal, "K\r\n", 3);
        assert(normal.status_.last_command_result == Result::success);
        assert(normal.status_.last_response_received && normal.status_.last_terminal_result_received);
        assert(normal.status_.last_command_semantically_valid && normal.status_.partial_success_count == 0);
        normal.publish(); assert(normal.snapshot().last_cgdcont_result == Result::success);
        ModemManager no_data; no_data.next_ = Op::apn;
        command(no_data, 0, "AT+CGDCONT?"); feed(no_data, "OK\r\n", 1);
        assert(no_data.status_.last_command_result == Result::failed);
    }
    static void prepareDataOpen(ModemManager& m) {
        m.configured_ = true;
        m.status_.modem_ready = m.status_.sim_ready = m.status_.network_registered = true;
        m.status_.packet_attached = true; m.status_.cereg = 1;
        m.status_.state = ModemState::data_open; m.next_ = Op::net_query;
    }
    static void verifyData(ModemManager& m, uint32_t now, const char* net) {
        command(m, now, "AT+CEREG?"); feed(m, "+CEREG: 2,1\r\nOK\r\n", now);
        command(m, now, "AT+CGATT?"); feed(m, "+CGATT: 1\r\nOK\r\n", now);
        command(m, now, "AT+NETOPEN?"); feed(m, net, now);
    }
    static void socketAlreadyOpenAndSessionLifetime() {
        ModemManager m; prepareDataOpen(m);
        command(m, 0, "AT+NETOPEN?"); feed(m, "+NETOPEN: 1\r\nOK\r\n", 1);
        assert(m.status_.data_service_ready && m.socketProfileConfigured_);
        assert(m.socketProfileAttempted_ && m.data_open_attempts_ == 0);
        m.clearRuntime(); // Un errore di comunicazione non dimostra un nuovo power cycle.
        assert(m.socketProfileConfigured_ && m.socketProfileAttempted_);
        m.startBootstrap(2);
        assert(m.socketProfileConfigured_ && m.socketProfileAttempted_);
        m.boot_probing_ = false; m.status_.state = ModemState::recovery; m.next_ = Op::radio_off;
        command(m, 2, "AT+CFUN=0"); feed(m, "OK\r\n", 3);
        assert(!m.socketProfileConfigured_ && !m.socketProfileAttempted_);
    }
    static void socketProfileFailureAndRetryExhaustion() {
        ModemManager m; prepareDataOpen(m);
        command(m, 0, "AT+NETOPEN?"); feed(m, "+NETOPEN: 0\r\nOK\r\n", 0);
        command(m, 0, "AT+CSOCKSETPN=1,1"); feed(m, "ERROR\r\n", 1);
        assert(m.socketProfileAttempted_ && !m.socketProfileConfigured_);
        command(m, 5001, "AT+NETOPEN?"); feed(m, "+NETOPEN: 0\r\nOK\r\n", 5002);
        for (unsigned attempt = 1; attempt <= 4; ++attempt) {
            uint32_t now = m.next_due_;
            command(m, now, "AT+NETOPEN"); feed(m, "ERROR\r\n+NETOPEN: 1\r\n", now + 1);
            assert(m.data_open_attempts_ == attempt);
            assert(m.next_due_ == now + 1 + attempt * 5000);
            verifyData(m, m.next_due_, "+NETOPEN: 0\r\nOK\r\n");
            // Verifica completata: rileggere rete/aggancio prima di una nuova apertura.
            verifyData(m, m.next_due_, "+NETOPEN: 0\r\nOK\r\n");
        }
        assert(m.status_.error == ModemError::data_open_exhausted);
        assert(m.status_.state == ModemState::offline && m.next_ == Op::none);
        assert(!m.status_.data_service_ready && m.status_.netopen_failure_count == 4);
        transmitted.clear(); m.tick(1000000); assert(transmitted.empty());
        feed(m, "QCRDY\r\n", 1000001); m.tick(1002000); assert(transmitted.empty());
        // Dopo QCRDY, GNSS resta sospeso finche il modem non viene riverificato.
        m.requests_ = xQueueCreate(8, sizeof(ModemRequest));
        assert(m.request(ModemRequest::gnss_power_query));
        transmitted.clear(); m.tick(1002000); assert(transmitted.empty());
        assert(m.gnssMetrics(0).gnss_power_state == GnssPowerState::UNKNOWN);
        vQueueDelete(m.requests_);
        // Un successo tardivo trovato dalla verifica finale evita un falso esaurimento.
        ModemManager late; prepareDataOpen(late);
        late.socketProfileAttempted_ = true; late.data_open_attempts_ = 4;
        command(late, 0, "AT+NETOPEN?"); feed(late, "+NETOPEN: 1\r\nOK\r\n", 1);
        assert(late.status_.data_service_ready && late.data_open_attempts_ == 0);
    }
    static void readyGnssFixture(ModemManager& m) {
        m.status_.modem_ready = m.status_.sim_ready = m.status_.network_registered = true;
        m.status_.packet_attached = m.status_.data_service_ready = true; m.status_.cereg = 1;
        m.gnss_network_waiting_ = true;
        m.gnss_network_since_ = 0U - gnss_config::GNSS_NETWORK_STABLE_DELAY_MS; // Fixture already stable before this scenario.
        m.supply_due_ms_ = m.module_temp_due_ms_ = UINT64_MAX; // Module health scheduling is covered by mobile_network_test.
    }
    static void gnssUrcAndScheduling() {
        ModemManager m;
        m.status_.modem_ready = m.status_.sim_ready = true;
        m.status_.state = ModemState::online;
        m.next_ = Op::health_reg; m.next_due_ = 20000;
        m.gnss_service_.start(); readyGnssFixture(m);
        command(m, 10, "AT+CGNSSPWR?");
        feed(m, "+CPIN: READY\r\nSMS DONE\r\n+CGNSSPWR: 1\r\nOK\r\n", 11);
        command(m, 11, "AT+CGNSSINFO");
        transmitted.clear();
        for (unsigned i = 0; i < 4; ++i) {
            m.tick(12 + i); (void)m.gnssSnapshot();
            assert(transmitted.empty()); // Telemetry readers do not touch UART while GPS waits.
        }
        feed(m, "+CPIN: READY\r\nSMS DONE\r\n+CEREG: 1\r\n"
                "+CGNSSINFO: 3,9,5,2,1,4057.6628,N,01655.1249,E,131026,152708.000,216.5,0.14,0.00,1.1,0.8,0.7,14\r\nOK\r\n", 20);
        assert(m.gnssSnapshot().has_fix && m.gnssMetrics(20).gnss_parse_errors == 0);
        command(m, 2020, "AT+CGNSSINFO");
        feed(m, "+CME ERROR: 515\r\n", 2021);
        assert(m.gnssSnapshot().has_fix && m.gnssMetrics(2021).gnss_query_failures == 1);
        assert(m.status_.modem_recovery_count == 0 && m.status_.radio_restart_count == 0);
        // Network checks due now take priority over the due GNSS retry.
        m.next_due_ = 3021; command(m, 3021, "AT+CEREG?");
        for (auto op : {Op::gnss_power, Op::gnss_on, Op::gnss_info}) {
            ModemManager interrupted;
            interrupted.status_.modem_ready = interrupted.status_.sim_ready = true;
            interrupted.status_.state = ModemState::online;
            interrupted.next_ = Op::health_reg; interrupted.next_due_ = 20000;
            interrupted.gnss_service_.start(); readyGnssFixture(interrupted);
            interrupted.gnss_service_.complete(GnssAction::position, true,
                "+CGPSINFO: 4057,N,01655,E,131026,152708.000,1,2,3", 0);
            const char* cmd = op == Op::gnss_power ? "AT+CGNSSPWR?" : op == Op::gnss_on ? "AT+CGNSSPWR=1" : "AT+CGNSSINFO";
            const char* prefix = op == Op::gnss_power ? "+CGNSSPWR:" : op == Op::gnss_info ? "+CGNSSINFO:" : "";
            interrupted.send(op, cmd, prefix, 3000, 100);
            feed(interrupted, "QCRDY\r\n+CPIN: READY\r\nSMS DONE\r\n", 101);
            feed(interrupted, op == Op::gnss_power ? "+CGNSSPWR: 1\r\nOK\r\n" : op == Op::gnss_on ? "OK\r\n" :
                 "+CGNSSINFO: 3,9,5,2,1,4157,N,01655,E,131026,152709.000,1,2,3,1.1,0.8,0.7,14\r\nOK\r\n", 102);
            assert(interrupted.status_.last_command_result == modem_protocol::CommandResult::failed);
            assert(interrupted.gnssSnapshot().has_fix && interrupted.gnssSnapshot().fix_uptime_ms == 0);
            assert(interrupted.gnssMetrics(102).gnss_power_state == GnssPowerState::UNKNOWN);
            transmitted.clear(); interrupted.tick(103); assert(transmitted.empty());
        }
        ModemManager clock;
        assert(clock.gnssNow(0xfffffff0U) == 0xfffffff0ULL);
        assert(clock.gnssNow(20) == 0x100000014ULL);
    }
    static void backendAndGnss() {
        ModemManager m;
        m.requests_ = xQueueCreate(8, sizeof(ModemRequest));
        m.backend_events_ = xQueueCreate(8, sizeof(ModemRequest));
        m.status_.modem_ready = true; m.status_.sim_ready = true;
        m.status_.data_service_ready = true; m.status_.backend_connected = true;
        m.status_.state = ModemState::online;
        readyGnssFixture(m);
        m.send(Op::net_open, "AT+NETOPEN", "", 120000, 0);
        assert(m.request(ModemRequest::backend_down));
        m.tick(1); // Elaborare gli eventi anche mentre una transazione AT asincrona è in attesa.
        assert(!m.status_.backend_connected && m.status_.data_service_ready);
        assert(m.status_.backend_disconnect_count == 1 && m.active_ == Op::net_open);
        m.active_ = Op::none; m.next_ = Op::health_reg; m.next_due_ = 20000;
        assert(m.request(ModemRequest::gnss_power_on));
        readyGnssFixture(m);
        command(m, 2, "AT+CGNSSPWR?"); feed(m, "+CGNSSPWR: 0\r\nOK\r\n", 3);
        command(m, 3, "AT+CGNSSPWR=1"); feed(m, "OK\r\n", 4);
        assert((m.gnssMetrics(0).gnss_power_state == GnssPowerState::ON) && m.next_ == Op::health_reg);
        // Una coda piena rifiuta nuove richieste senza bloccare il chiamante.
        for (unsigned i = 0; i < 8; ++i) assert(m.request(ModemRequest::gnss_position));
        assert(!m.request(ModemRequest::gnss_position));
        vQueueDelete(m.requests_); vQueueDelete(m.backend_events_);
    }
    static void radioDisabledAndAttachTimeout() {
        ModemManager boot;
        boot.status_.state = ModemState::booting; boot.status_.modem_ready = true;
        boot.next_ = Op::boot_radio_query;
        command(boot, 0, "AT+CFUN?"); feed(boot, "+CFUN: 0\r\nOK\r\n", 1);
        command(boot, 1, "AT+CFUN=1"); feed(boot, "OK\r\n", 2);
        command(boot, 1002, "AT+CFUN?"); feed(boot, "+CFUN: 1\r\nOK\r\n", 1003);
        assert(boot.next_ == Op::sim && boot.status_.radio_restart_count == 0);
        ModemManager packet;
        packet.status_.modem_ready = packet.status_.sim_ready = true;
        packet.status_.state = ModemState::network_wait; packet.next_ = Op::reg;
        command(packet, 0, "AT+CEREG?"); feed(packet, "+CEREG: 2,1\r\nOK\r\n", 1);
        command(packet, 1, "AT+CGATT?"); feed(packet, "+CGATT: 0\r\nOK\r\n", 2);
        assert(packet.next_ == Op::reg);
        command(packet, 180001, "AT+CEREG?"); feed(packet, "+CEREG: 2,1\r\nOK\r\n", 180002);
        command(packet, 180002, "AT+CGATT?"); feed(packet, "+CGATT: 0\r\nOK\r\n", 180003);
        assert(packet.next_ == Op::ceer_reset); // Scaduto il tempo massimo di osservazione dell'aggancio dati.
        packet.active_ = Op::none; packet.next_ = Op::attach;
        packet.next_due_ = 180004; packet.status_.radio_restart_count = 1; packet.radio_last_ = 180004;
        command(packet, 180004, "AT+CGATT?"); feed(packet, "+CGATT: 0\r\nOK\r\n", 180005);
        assert(packet.next_ == Op::reg); // Nessun secondo ripristino radio entro l'intervallo minimo.
    }
};
// Reset-specific policies are covered by qcrdy_storm_test.cpp.
int main() {
    ModemManagerTest::realNetworkLossResumesValidation();
    ModemManagerTest::packetLossDuringHealthCheck();
    ModemManagerTest::ceregUrcWakeup();
    ModemManagerTest::pdpTerminalGrace();
    ModemManagerTest::ceregReportingSession();
    ModemManagerTest::initialUartSynchronization();
    ModemManagerTest::startupProbe();
    ModemManagerTest::bootstrapTimeoutAndDeadline();
    ModemManagerTest::probingTimeoutAndOperationalErrors();
    ModemManagerTest::startup(); ModemManagerTest::apnAndTimeout();
    ModemManagerTest::apnErrorRecovery();
    ModemManagerTest::recovery(); ModemManagerTest::asynchronous();
    ModemManagerTest::backendAndGnss();
    ModemManagerTest::gnssUrcAndScheduling();
    ModemManagerTest::radioDisabledAndAttachTimeout();
    ModemManagerTest::semanticQueryBoundaries();
    ModemManagerTest::formalResultsAndQcrdyCounts();
    ModemManagerTest::socketAlreadyOpenAndSessionLifetime();
    ModemManagerTest::socketProfileFailureAndRetryExhaustion();
    puts("TEST SUPERATI: avvio, URC intercalati, rilettura APN dopo attesa scaduta, NETOPEN, controlli periodici, ripristino, SIM/riavvio");
}
