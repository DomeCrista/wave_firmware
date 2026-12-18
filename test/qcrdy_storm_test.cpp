#include "modem_manager.h"
#include "modem_config.h"
#include "diagnostic_logger.h"
#include "driver/uart.h"
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

std::string transmitted;
uint32_t test_ticks = 0;
void (*test_delay_hook)(uint32_t) = nullptr;
namespace host_uart { std::string received; unsigned flush_count = 0; }
std::vector<std::string> output;
void testLogMessage(const char* tag, const char* text) { output.push_back(std::string(tag) + "|" + text); }
static unsigned logs(const char* text) {
    unsigned n = 0;
    for (const auto& line : output) if (line.find(text) != std::string::npos) ++n;
    return n;
}

struct ModemManagerTest {
    using Op = ModemManager::Op;
    static void reset() {
        diagnostics::Incident reason;
        while (diagnostics::History::instance().popIncident(reason)) {}
        output.clear(); host_uart::received.clear(); transmitted.clear(); test_ticks = 0;
    }
    static void online(ModemManager& m) {
        m.configured_ = true; m.socketProfileAttempted_ = m.socketProfileConfigured_ = true;
        m.ceregReportingConfigured_ = true;
        m.status_.state = ModemState::online;
        m.status_.modem_ready = m.status_.sim_ready = m.status_.network_registered = true;
        m.status_.packet_attached = m.status_.data_service_ready = true; m.status_.cereg = 1;
        m.next_ = Op::health_reg; m.next_due_ = 600000;
        m.gnss_service_.start();
        const uint8_t mac[6]{}; m.mqtt().begin(mac);
    }
    static void step(ModemManager& m, uint32_t now, const char* rx = "", const char* tx = nullptr,
                     diagnostics::Logger* logger = nullptr) {
        test_ticks = now; transmitted.clear(); host_uart::received += rx;
        m.receive(now);
        if (m.active_ != Op::none && modem_protocol::due(now, m.deadline_)) m.finish(false, true, now, true);
        m.tick(now); m.publish();
        if (tx) {
            const std::string expected = *tx ? std::string(tx) + "\r" : "";
            if (transmitted != expected) fprintf(stderr, "t=%u expected=%s got=%s state=%d next=%d\n", now, tx,
                transmitted.c_str(), int(m.status_.state), int(m.next_));
            assert(transmitted == expected);
        }
        if (!transmitted.empty() && m.qcrdy_storm_active_)
            assert(static_cast<uint32_t>(now - m.status_.last_qcrdy_ms) >= modem_config::QCRDY_QUIET_WINDOW_MS);
        if (m.qcrdy_pending_) {
            assert(transmitted.empty() && m.active_ == Op::none);
            assert(m.status_.state == ModemState::modem_settling);
            assert(!m.status_.data_service_ready && !m.mqttSnapshot().network_ready && !m.gnssAllowed(now));
        }
        if (logger) {
            diagnostics::CachedState s; s.uptime_ms = m.gnss_uptime_;
            s.network = m.snapshot(); s.mqtt = m.mqttSnapshot(); logger->tick(s);
        }
    }
    static void check(ModemManager& m, uint32_t start, int reg = 1, int attach = 1, int opened = 1) {
        step(m, start, "", "AT");
        step(m, start + 1, "OK\r\n", "AT+CPIN?");
        step(m, start + 2, "+CPIN: READY\r\nOK\r\n", "AT+CEREG?");
        char reply[80]; snprintf(reply, sizeof(reply), "+CEREG: 2,%d\r\nOK\r\n", reg);
        step(m, start + 3, reply, "AT+CGATT?");
        snprintf(reply, sizeof(reply), "+CGATT: %d\r\nOK\r\n", attach);
        step(m, start + 4, reply, "AT+NETOPEN?");
        snprintf(reply, sizeof(reply), "+NETOPEN: %d\r\nOK\r\n", opened);
        step(m, start + 5, reply);
    }
    static void quietFromLastQcrdy() {
        reset(); ModemManager m; online(m);
        step(m, 0, "QCRDY\r\n", ""); step(m, 1000, "QCRDY\r\n", "");
        step(m, 2000, "QCRDY\r\n", "");
        step(m, 3999, "+CPIN: READY\r\nSMS DONE\r\nOK\r\n+CEREG: 1\r\n", "");
        assert(!m.status_.sim_ready && !m.status_.network_registered);
        check(m, 4000);
        assert(m.status_.state == ModemState::online && m.mqttSnapshot().network_ready);
        assert(m.status_.qcrdy_total == 3 && m.status_.qcrdy_storm_count == 3);
        assert(m.status_.qcrdy_storm_start_ms == 0 && m.status_.qcrdy_storm_last_ms == 2000);
        assert(m.status_.qcrdy_storm_duration_ms == 4005 && !m.qcrdy_storm_active_);
        assert(logs("storm settled count=3") == 1);
    }
    static void watchdogNeverStartsAt() {
        reset(); ModemManager m; online(m);
        for (uint32_t t = 0; t <= 30000; t += 1000) step(m, t, "QCRDY\r\n", "");
        assert(m.status_.qcrdy_settling_timeouts == 2 && m.status_.qcrdy_total == 31);
        assert(m.transaction_id_ == 0);
        step(m, 31999, "", ""); step(m, 32000, "", "AT");
    }
    static void eightEventEpisode() {
        reset(); ModemManager m; online(m); diagnostics::Logger logger;
        // Real incident spacing: gaps permit controlled checks, but unanswered checks
        // never close the episode, so the next QCRDY remains a compact update.
        const uint32_t events[] = {0, 1100, 2100, 9300, 10400, 16400, 19000, 20100};
        unsigned event = 0;
        for (uint32_t t = 0; t <= 22000; t += 100) {
            const bool q = event < 8 && t == events[event];
            if (q) ++event;
            step(m, t, q ? "QCRDY\r\n" : "", nullptr, &logger);
        }
        assert(event == 8 && m.status_.qcrdy_storm_count == 8 && m.status_.qcrdy_total == 8);
        check(m, 22100);
        assert(logs("INCIDENT|reason=QCRDY") == 1 && logs("INCIDENT|AT HISTORY") == 1);
        assert(logs("storm started count=1") == 1 && logs("storm update count=") == 7);
        assert(logs("storm settled count=8") == 1 && !m.qcrdy_storm_active_);
        step(m, 23000, "QCRDY\r\n", "", &logger);
        assert(m.status_.qcrdy_storm_count == 1 && m.status_.qcrdy_total == 9);
        assert(logs("INCIDENT|reason=QCRDY") == 2);
    }
    static void interruptEveryVerificationStage() {
        for (unsigned stage = 0; stage < 5; ++stage) {
            reset(); ModemManager m; online(m);
            step(m, 0, "QCRDY\r\n", ""); step(m, 2000, "", "AT");
            const char* replies[] = {"OK\r\n", "+CPIN: READY\r\nOK\r\n", "+CEREG: 2,1\r\nOK\r\n", "+CGATT: 1\r\nOK\r\n"};
            for (unsigned i = 0; i < stage; ++i) step(m, 2001 + i, replies[i]);
            const uint32_t q = 2010;
            step(m, q, "QCRDY\r\nOK\r\n+NETOPEN: 1\r\n", "");
            assert(m.status_.last_command_qcrdy_seen && m.status_.qcrdy_interrupt_count == 1);
            assert(m.status_.command_timeout_count == 0 && m.failures_ == 0 && m.at_failures_ == 0);
            auto history = diagnostics::History::instance().snapshot();
            assert(history.entries[history.count - 1].result == diagnostics::AtResult::interrupted);
            assert(m.status_.time_since_last_at_ms == q - (2000 + stage));
            step(m, q + 1999, "", ""); check(m, q + 2000);
            assert(m.status_.isDataReadyInvariant());
        }
    }
    static void globalGateAndOwnership() {
        for (Op op : {Op::at, Op::cmee, Op::boot_radio_query, Op::sim, Op::apn, Op::apn_write,
                      Op::reg, Op::attach, Op::profile, Op::net_open, Op::radio_off, Op::radio_on,
                      Op::radio_query, Op::gnss_power, Op::gnss_on, Op::gnss_info, Op::mqtt}) {
            reset(); ModemManager m; online(m);
            m.gnss_network_waiting_ = true;
            m.gnss_network_since_ = 0U - gnss_config::GNSS_NETWORK_STABLE_DELAY_MS;
            m.gnss_service_.complete(GnssAction::position, true,
                "+CGPSINFO: 4057,N,01655,E,131026,152708.000,1,2,3", 0);
            if (op == Op::at) m.startBootstrap(0);
            if (op == Op::radio_off || op == Op::radio_on || op == Op::radio_query) m.status_.state = ModemState::recovery;
            if (op == Op::mqtt) {
                m.mqtt().tick(0, true); m.mqtt().tick(2000, true);
                assert(m.mqtt().next(2000)); // Real pending buffer ownership.
            }
            m.send(op, "AT", "", 6000, 2000);
            assert(m.active_ == op);
            step(m, 2010, "QCRDY\r\n+CPIN: READY\r\nSMS DONE\r\nOK\r\n", "");
            assert(m.status_.qcrdy_interrupt_count == 1 && m.status_.command_timeout_count == 0);
            assert(m.gnssSnapshot().has_fix && m.gnssSnapshot().fix_uptime_ms == 0);
            assert(m.gnssMetrics(2010).gnss_power_state == GnssPowerState::UNKNOWN);
            if (op == Op::mqtt) { assert(!m.mqtt().next(2010)); assert(m.mqttSnapshot().mqtt_reconnects == 0); }
            transmitted.clear(); m.send(Op::at, "AT", "", 1000, 2011); assert(transmitted.empty());
            step(m, 4009, "", ""); step(m, 4010, "", "AT");
        }
        reset(); ModemManager early; early.startBootstrap(0);
        step(early, 0, "QCRDY\r\n", ""); step(early, 1999, "", ""); step(early, 2000, "", "AT");
    }
    static void minimalResumeAndRetry() {
        for (unsigned mode = 0; mode < 4; ++mode) {
            reset(); ModemManager m; online(m); step(m, 0, "QCRDY\r\n", "");
            check(m, 2000, mode == 0 ? 2 : 1, mode < 2 ? 0 : 1, mode < 3 ? 0 : 1);
            const ModemState expected[] = {ModemState::network_wait, ModemState::packet_wait, ModemState::data_open, ModemState::online};
            assert(m.status_.state == expected[mode]);
            assert(m.mqttSnapshot().network_ready == (mode == 3));
            assert(m.socketProfileAttempted_ && m.ceregReportingConfigured_);
        }
        reset(); ModemManager m; online(m);
        step(m, 0, "QCRDY\r\n", ""); step(m, 2000, "", "AT");
        step(m, 4000, "", ""); // Timeout -> controlled retry, no normal escalation.
        assert(m.qcrdy_pending_ && m.qcrdy_storm_active_ && m.status_.command_timeout_count == 1);
        assert(m.failures_ == 0 && !m.quarantine_ && !m.sync_needed_);
        step(m, 5999, "", ""); check(m, 6000);
        assert(m.status_.data_service_ready);
        reset(); ModemManager bad; online(bad);
        step(bad, 0, "QCRDY\r\n", ""); step(bad, 2000, "", "AT");
        step(bad, 2001, "OK\r\n", "AT+CPIN?");
        step(bad, 2002, "OK\r\n", ""); // Missing payload is not a verified SIM.
        assert(bad.qcrdy_pending_ && !bad.status_.data_service_ready);
        check(bad, 4002); assert(bad.status_.data_service_ready);
    }
    static void interruptedConfigurationAndRadioIntent() {
        reset(); ModemManager cold;
        cold.status_.state = ModemState::configuring;
        cold.send(Op::apn, "AT+CGDCONT?", "+CGDCONT:", 6000, 0);
        step(cold, 1, "+CGDCONT: 1,\"IP\",\"internet\"\r\n", "");
        assert(cold.command_semantically_valid_);
        step(cold, 2, "QCRDY\r\nOK\r\n", "");
        assert(cold.status_.last_cgdcont_result == modem_protocol::CommandResult::failed);
        assert(cold.status_.partial_success_count == 0 && !cold.configured_);
        step(cold, 2001, "\x01\r\nSMS DONE\r\n", "");
        assert(cold.status_.parser_error_count == 0);
        check(cold, 2002);
        assert(cold.status_.state == ModemState::configuring && cold.active_ == Op::apn);
        assert(transmitted == "AT+CGDCONT?\r"); // Read again, never trust a reset-interrupted payload.
        assert(!cold.mqttSnapshot().network_ready);

        for (Op op : {Op::radio_off, Op::radio_on, Op::radio_query}) {
            reset(); ModemManager radio; online(radio);
            radio.status_.state = ModemState::recovery;
            radio.send(op, "AT+CFUN=0", "", 5000, 0);
            step(radio, 1, "QCRDY\r\nOK\r\n", "");
            assert(radio.socketProfileAttempted_ && radio.ceregReportingConfigured_); // No confirmed CFUN=0 OK.
            check(radio, 2001, 0, 0, 0);
            assert(transmitted == "AT+CFUN=1\r" && radio.active_ == Op::radio_on);
            assert(!radio.mqttSnapshot().network_ready);
        }
    }
    static void wraparound() {
        reset(); ModemManager m; online(m);
        step(m, UINT32_MAX - 1000, "QCRDY\r\n", "");
        step(m, UINT32_MAX, "QC", ""); step(m, 0, "RDY\r\n", "");
        step(m, 1000, "QCRDY\r\n", ""); step(m, 2999, "", ""); check(m, 3000);
        assert(m.status_.qcrdy_storm_count == 3 && m.status_.qcrdy_storm_last_ms == 0x1000003e8ULL);
    }
    static void netTransitionDurationOrdering() {
        reset(); ModemManager m; online(m);
        m.diagnostic_state_since_ = 100;
        // Reproduce a cached run-loop timestamp followed by a later clock read
        // inside invalidateData(): DATA_READY -> OPEN_DATA at 1023, then the
        // outer QCRDY handler requests MODEM_SETTLING with cached now=1000.
        test_ticks = 1023;
        m.line("QCRDY", 1000);
        assert(logs("DATA_READY -> OPEN_DATA reason=verify_data_service duration=923ms") == 1);
        if (!logs("OPEN_DATA -> MODEM_SETTLING reason=qcrdy_settling duration=0ms")) {
            for (const auto& line : output) if (line.find("NET|") == 0) fprintf(stderr, "%s\n", line.c_str());
        }
        assert(logs("OPEN_DATA -> MODEM_SETTLING reason=qcrdy_settling duration=0ms") == 1);
        assert(m.diagnostic_state_since_ == 1023);
        // Diagnostics must not change the recovery's original scheduling clock.
        assert(m.next_due_ == 1000 && m.status_.last_qcrdy_ms == 1000);
        assert(m.qcrdy_pending_ && m.next_ == Op::qcrdy_at && m.status_.state == ModemState::modem_settling);
        assert(logs("duration=4294967273ms") == 0);

        reset(); ModemManager normal;
        normal.status_.state = ModemState::data_open; normal.diagnostic_state_since_ = 900;
        test_ticks = 1200; normal.transition(ModemState::modem_settling, 1200, 50);
        assert(logs("OPEN_DATA -> MODEM_SETTLING reason=qcrdy_settling duration=300ms") == 1);
        assert(normal.diagnostic_state_since_ == 1200 && normal.next_due_ == 1250);
        // Staying in the same state must retain its original entry timestamp.
        test_ticks = 1250; normal.transition(ModemState::modem_settling, 1250);
        assert(normal.diagnostic_state_since_ == 1200);
        test_ticks = 1300; normal.transition(ModemState::data_open, 1300);
        assert(logs("MODEM_SETTLING -> OPEN_DATA reason=verify_data_service duration=100ms") == 1);
    }
    static void netTransitionDurationWraparound() {
        reset(); ModemManager m;
        m.status_.state = ModemState::data_open;
        m.diagnostic_state_since_ = UINT32_MAX - 49;
        test_ticks = 25; m.transition(ModemState::modem_settling, 25, 123);
        assert(logs("OPEN_DATA -> MODEM_SETTLING reason=qcrdy_settling duration=75ms") == 1);
        assert(m.diagnostic_state_since_ == 25 && m.next_due_ == 148);

        // The nested transition race must also work across the clock rollover.
        reset(); ModemManager nested; online(nested);
        nested.diagnostic_state_since_ = UINT32_MAX - 99;
        test_ticks = 12; nested.line("QCRDY", UINT32_MAX - 10);
        assert(logs("DATA_READY -> OPEN_DATA reason=verify_data_service duration=112ms") == 1);
        assert(logs("OPEN_DATA -> MODEM_SETTLING reason=qcrdy_settling duration=0ms") == 1);
        assert(nested.diagnostic_state_since_ == 12 && nested.next_due_ == UINT32_MAX - 10);
        assert(nested.status_.last_qcrdy_ms == UINT32_MAX - 10);
        assert(logs("duration=4294967273ms") == 0);
    }
};
int main() {
    ModemManagerTest::quietFromLastQcrdy(); ModemManagerTest::watchdogNeverStartsAt();
    ModemManagerTest::eightEventEpisode(); ModemManagerTest::interruptEveryVerificationStage();
    ModemManagerTest::globalGateAndOwnership(); ModemManagerTest::minimalResumeAndRetry();
    ModemManagerTest::interruptedConfigurationAndRadioIntent();
    ModemManagerTest::wraparound();
    ModemManagerTest::netTransitionDurationOrdering();
    ModemManagerTest::netTransitionDurationWraparound();
    puts("QCRDY storm tests passed: strict quiet window, watchdog, incident grouping, global abort, ownership, controlled verification and clock wrap");
}
