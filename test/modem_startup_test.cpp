#include "modem_manager.h"
#include "modem_config.h"
#include "driver/uart.h"
#include "diagnostic_history.h"
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

std::string transmitted;
uint32_t test_ticks = 0;
void (*test_delay_hook)(uint32_t) = nullptr;
namespace host_uart { std::string received; unsigned flush_count = 0; }

struct ModemManagerTest {
    using Op = ModemManager::Op;
    using Rx = ModemManager::StartupRx;
    static void step(ModemManager& m, uint32_t now, const char* rx = "", const char* tx = "") {
        transmitted.clear(); host_uart::received += rx;
        const uint32_t generation = m.transaction_id_;
        m.receive(now);
        if (m.active_ != Op::none && modem_protocol::due(now, m.deadline_)) m.finish(false, true, now, true);
        // Keep startup/GNSS traces independent of the radio diagnostics scheduler.
        m.signal_due_ms_ = m.operator_due_ms_ = m.supply_due_ms_ = m.module_temp_due_ms_ = UINT64_MAX;
        m.tick(now); m.publish();
        const std::string expected = *tx ? std::string(tx) + "\r" : "";
        if (transmitted != expected) fprintf(stderr, "t=%u RX=%s atteso=%s ricevuto=%s stato=%d\n",
            now, rx, tx, transmitted.c_str(), static_cast<int>(m.status_.state));
        assert(transmitted == expected);
        assert(m.transaction_id_ == generation + (transmitted.empty() ? 0U : 1U));
        if (m.gnssOp(m.active_) && m.transaction_id_ != generation) assert(m.modemStable());
        if (m.startup_rx_ != Rx::normal) assert(!m.isAtStable() && m.active_ == Op::none && transmitted.empty());
    }
    static void start(ModemManager& m) {
        host_uart::received.clear(); host_uart::flush_count = 0;
        m.gnss_service_.start(); m.startBootstrap(0);
        step(m, 0, "", "AT");
    }
    static void probingNotReadyStatistics() {
        const auto before = diagnostics::History::instance().snapshot().metrics;
        ModemManager m; start(m); step(m, 10, "ERROR\r\n");
        const auto after = diagnostics::History::instance().snapshot();
        assert(after.metrics.at_commands_total == before.at_commands_total + 1);
        assert(after.metrics.at_not_ready == before.at_not_ready + 1 && after.metrics.at_failed == before.at_failed);
        assert(after.entries[after.count - 1].result == diagnostics::AtResult::not_ready);
        assert(m.status_.last_command_result == modem_protocol::CommandResult::failed); // Functional classification unchanged.
        assert(m.boot_probing_ && m.status_.modem_recovery_count == 0);
    }

    static void online(ModemManager& m, uint32_t now) {
        m.active_ = Op::none; m.data_revalidation_pending_ = false;
        m.gnss_service_.start();
        m.status_.modem_ready = m.status_.sim_ready = m.status_.network_registered = true;
        m.status_.packet_attached = m.status_.data_service_ready = true; m.status_.cereg = 1;
        m.configured_ = m.socketProfileConfigured_ = m.socketProfileAttempted_ = m.ceregReportingConfigured_ = true;
        m.status_.state = ModemState::online; m.next_ = Op::health_reg; m.next_due_ = now + 20000;
    }
    static void gnssRequiresStableState() {
        for (ModemState state : {ModemState::offline, ModemState::booting, ModemState::modem_settling,
                ModemState::recovery, ModemState::sim_wait, ModemState::configuring,
                ModemState::network_wait, ModemState::packet_wait, ModemState::data_open}) {
            ModemManager m; online(m, 0); m.status_.state = state;
            step(m, 10); step(m, 1500);
            assert(m.gnssMetrics(1500).gnss_power_state == GnssPowerState::UNKNOWN);
            m.send(Op::gnss_power, "AT+CGNSSPWR?", "+CGNSSPWR:", 3000, 1501);
            assert(transmitted.empty() && m.active_ == Op::none);
        }
        // ONLINE alone is insufficient: every authoritative prerequisite must hold.
        for (unsigned missing = 0; missing < 6; ++missing) {
            ModemManager m; online(m, 0);
            if (missing == 0) m.status_.modem_ready = false;
            if (missing == 1) m.status_.sim_ready = false;
            if (missing == 2) m.status_.network_registered = false;
            if (missing == 3) m.status_.cereg = 2;
            if (missing == 4) m.status_.packet_attached = false;
            if (missing == 5) m.status_.data_service_ready = false;
            const char* verification = missing == 2 || missing == 3 ? "AT+CEREG?" :
                missing == 4 ? "AT+CGATT?" : missing == 5 ? "AT+NETOPEN?" : "";
            step(m, 10, "", verification); step(m, 1500); assert(!m.gnss_network_waiting_);
        }
        for (bool already_on : {false, true}) {
            ModemManager m; online(m, 0); m.status_.cereg = already_on ? 5 : 1;
            step(m, 0); step(m, 1499); step(m, 1500, "", "AT+CGNSSPWR?");
            step(m, 1501, already_on ? "+CGNSSPWR: 1\r\nOK\r\n" : "+CGNSSPWR: 0\r\nOK\r\n",
                 already_on ? "AT+CGNSSINFO" : "AT+CGNSSPWR=1");
            if (!already_on) step(m, 1502, "OK\r\n", "AT+CGNSSINFO");
        }
    }
    static void gnssStableWindowCancellation() {
        for (unsigned loss = 0; loss < 3; ++loss) {
            ModemManager m; online(m, 0); step(m, 0); step(m, 499);
            if (loss == 0) step(m, 500, "+CEREG: 2\r\n", "AT+CEREG?");
            else if (loss == 1) {
                m.send(Op::health_attach, "AT+CGATT?", "+CGATT:", 5000, 499);
                step(m, 500, "+CGATT: 0\r\nOK\r\n", "AT+CGATT?");
                step(m, 501, "+CGATT: 0\r\nOK\r\n");
            } else {
                m.send(Op::health_net, "AT+NETOPEN?", "+NETOPEN:", 5000, 499);
                step(m, 500, "+NETOPEN: 0\r\nOK\r\n");
            }
            assert(!m.gnss_network_waiting_);
            step(m, 699); assert(m.gnssMetrics(699).gnss_queries == 0);
            online(m, 700); step(m, 700); step(m, 1500); step(m, 2199);
            step(m, 2200, "", "AT+CGNSSPWR?"); // Full new window, never reuse the old deadline.
        }
        ModemManager wrap; const uint32_t base = UINT32_MAX - 500;
        online(wrap, base); step(wrap, base); step(wrap, base + 1499U);
        step(wrap, base + 1500U, "", "AT+CGNSSPWR?");
        ModemManager interrupted; online(interrupted, 0); step(interrupted, 0);
        step(interrupted, 500, "QCRDY\r\n");
        assert(interrupted.status_.qcrdy_during_idle == 1 && !interrupted.gnss_network_waiting_);
        step(interrupted, 2500, "", "AT"); step(interrupted, 2501, "OK\r\n", "AT+CPIN?");
        step(interrupted, 2502, "+CPIN: READY\r\nOK\r\n", "AT+CEREG?");
        step(interrupted, 2503, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
        step(interrupted, 2504, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
        step(interrupted, 2505, "+NETOPEN: 1\r\nOK\r\n");
        step(interrupted, 3500); step(interrupted, 4004); step(interrupted, 4005, "", "AT+CGNSSPWR?");
    }
    static void gnssInterruptedAndSerialized() {
        const char* real = "+CGNSSINFO: 3,10,07,00,12,40.961151,N,16.918676,E,151026,222735.839,232.7,1.14,133.23,1.39,1.05,0.91,9\r\nOK\r\n";
        for (Op op : {Op::gnss_power, Op::gnss_on, Op::gnss_info}) {
            ModemManager m; online(m, 0); step(m, 0); step(m, 1500, "", "AT+CGNSSPWR?");
            uint32_t q = 1501;
            if (op != Op::gnss_power) {
                step(m, 1501, op == Op::gnss_on ? "+CGNSSPWR: 0\r\nOK\r\n" : "+CGNSSPWR: 1\r\nOK\r\n",
                     op == Op::gnss_on ? "AT+CGNSSPWR=1" : "AT+CGNSSINFO");
                q = 1502;
            }
            if (op == Op::gnss_info) {
                step(m, 1502, real); step(m, 3502, "", "AT+CGNSSINFO"); q = 3503;
            }
            const auto saved = m.gnssSnapshot();
            const std::string interrupted = m.command_;
            step(m, q, "QCRDY\r\n");
            assert(m.gnssMetrics(q).gnss_power_state == GnssPowerState::UNKNOWN && !m.isAtStable());
            assert(m.status_.qcrdy_total == 1 && m.status_.qcrdy_during_gnss == 1);
            assert(m.status_.qcrdy_during_idle == 0 && m.status_.qcrdy_during_network == 0);
            assert(m.status_.qcrdy_last_uptime_ms == q && interrupted == m.status_.last_at_before_qcrdy);
            assert(m.gnssMetrics(q).gnss_queries_since_last_qcrdy == 0);
            step(m, q + 1, op == Op::gnss_info ? real : op == Op::gnss_power ? "+CGNSSPWR: 0\r\nOK\r\n" : "OK\r\n");
            assert(m.status_.last_command_result == modem_protocol::CommandResult::failed);
            assert(m.gnssSnapshot().has_fix == saved.has_fix && m.gnssSnapshot().fix_uptime_ms == saved.fix_uptime_ms);
            step(m, q + 2000, "", "AT"); step(m, q + 2001, "OK\r\n", "AT+CPIN?");
            step(m, q + 2002, "+CPIN: READY\r\nOK\r\n", "AT+CEREG?");
            step(m, q + 2003, "+CEREG: 2,2\r\nOK\r\n", "AT+CGATT?");
            step(m, q + 2004, "+CGATT: 0\r\nOK\r\n", "AT+NETOPEN?");
            step(m, q + 2005, "+NETOPEN: 0\r\nOK\r\n");
            assert(m.status_.state == ModemState::network_wait && !m.gnss_network_waiting_);
            const uint32_t resume = m.next_due_;
            step(m, resume - 1); assert(m.gnssMetrics(resume - 1).gnss_state == GnssState::UNKNOWN);
            if (saved.has_fix) {
                const auto metrics = m.gnssMetrics(resume - 1);
                assert(metrics.gnss_position_valid && metrics.gnss_position_stale && metrics.gnss_fix_age_ms > 2000);
                assert(m.gnssSnapshot().latitude == saved.latitude && m.gnssSnapshot().pdop == saved.pdop);
            }
            step(m, resume, "", "AT+CEREG?");
            step(m, resume + 1, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
            step(m, resume + 2, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
            step(m, resume + 3, "+NETOPEN: 1\r\nOK\r\n");
            assert(m.status_.data_service_ready);
            step(m, resume + 1502); step(m, resume + 1503, "", "AT+CGNSSPWR?");
            step(m, resume + 1504, "+CGNSSPWR: 0\r\nOK\r\n", "AT+CGNSSPWR=1");
            step(m, resume + 1505, "OK\r\n", "AT+CGNSSINFO");
            assert(m.status_.radio_restart_count == 0 && m.status_.qcrdy_total == 1);
        }
        ModemManager serial; start(serial);
        const uint32_t id = serial.transaction_id_;
        transmitted.clear(); serial.send(Op::gnss_power, "AT+CGNSSPWR?", "+CGNSSPWR:", 3000, 1);
        assert(transmitted.empty() && serial.transaction_id_ == id && serial.active_ == Op::at);
        step(serial, 2, "OK\r\n", "AT+CMEE=2");
        step(serial, 3, "ERROR\r\nERROR\r\n", "AT+CFUN?");
        assert(serial.active_ == Op::boot_radio_query && !serial.terminal_result_received_);
        step(serial, 4, "+CFUN: 1\r\nOK\r\n", "AT+CPIN?");
        ModemManager phases; start(phases); step(phases, 10, "QCRDY\r\n"); step(phases, 20, "QCRDY\r\n");
        assert(phases.status_.qcrdy_total == 2 && phases.status_.qcrdy_count == 2);
        assert(phases.status_.qcrdy_during_network == 1 && phases.status_.qcrdy_during_idle == 1);
    }
    static void warmBootWithoutExtraDelay() {
        ModemManager m; test_ticks = 0; m.synchronizeUartRx();
        assert(test_ticks == 100); m.gnss_service_.start(); m.startBootstrap(100);
        step(m, 100, "", "AT"); step(m, 101, "OK\r\n", "AT+CMEE=2");
        step(m, 102, "OK\r\n", "AT+CFUN?"); step(m, 103, "+CFUN: 1\r\nOK\r\n", "AT+CPIN?");
        step(m, 104, "+CPIN: READY\r\nOK\r\n", "AT+CGDCONT?");
        step(m, 105, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n", "AT+CEREG=2");
        step(m, 106, "OK\r\n", "AT+CEREG?"); step(m, 107, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
        step(m, 108, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?"); step(m, 109, "+NETOPEN: 1\r\nOK\r\n");
        assert(m.status_.data_service_ready && m.data_open_attempts_ == 0); // Cellular warm boot timing unchanged.
        step(m, 1608); step(m, 1609, "", "AT+CGNSSPWR?");
        step(m, 1610, "+CGNSSPWR: 1\r\nOK\r\n", "AT+CGNSSINFO");
        step(m, 1611, "+CGNSSINFO: ,,,,,,,,\r\nOK\r\n");
        // The current network health period is ten minutes. The old 130 s window
        // could never exercise six health checks; derive the observation from the schedule.
        const uint32_t health_interval_ms = m.next_due_ - 109; // Data became ready at t=109.
        const uint32_t observation_end = m.next_due_ + 6 * health_interval_ms;
        unsigned checks = 0; uint32_t now = 3611;
        while (now <= observation_end) {
            if (modem_protocol::due(now, m.next_due_)) {
                step(m, now, "", "AT+CEREG?");
                step(m, ++now, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
                step(m, ++now, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
                step(m, ++now, "+NETOPEN: 1\r\nOK\r\n", "AT+CGNSSINFO"); ++checks;
            } else step(m, now, "", "AT+CGNSSINFO");
            step(m, ++now, "+CGNSSINFO: ,,,,,,,,\r\nOK\r\n");
            const auto metrics = m.gnssMetrics(now);
            assert(metrics.gnss_state == GnssState::SEARCHING && metrics.gnss_no_fix_count > 0);
            assert(metrics.gnss_query_errors == 0 && metrics.gnss_parse_errors == 0 && m.status_.data_service_ready);
            assert(m.status_.modem_recovery_count == 0 && m.status_.radio_restart_count == 0);
            assert(m.status_.command_timeout_count == 0 && m.status_.parser_error_count == 0);
            now += 2000;
        }
        assert(checks >= 6 && m.gnssMetrics(now).gnss_power_retries == 0);
    }
    static void coldBootWithGnssAndPendingTimeout() {
        ModemManager m; start(m);
        step(m, 1, "OK\r\n", "AT+CMEE=2"); step(m, 2, "OK\r\n", "AT+CFUN?");
        step(m, 3, "+CFUN: 1\r\nOK\r\n", "AT+CPIN?"); step(m, 4, "+CPIN: READY\r\nOK\r\n", "AT+CGDCONT?");
        step(m, 5, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n", "AT+CEREG=2");
        step(m, 6, "OK\r\n", "AT+CEREG?"); step(m, 7, "+CEREG: 2,2\r\nOK\r\n"); step(m, 8);
        step(m, 5007, "", "AT+CEREG?"); step(m, 5008, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
        step(m, 5009, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
        step(m, 5010, "+NETOPEN: 0\r\nOK\r\n", "AT+CSOCKSETPN=1,1");
        step(m, 5011, "OK\r\n", "AT+NETOPEN"); step(m, 5012, "OK\r\n+NETOPEN: 0\r\n");
        step(m, 6012, "", "AT+CEREG?"); step(m, 6013, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
        step(m, 6014, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?"); step(m, 6015, "+NETOPEN: 1\r\nOK\r\n");
        assert(m.status_.data_service_ready && m.socketProfileConfigured_ && m.ceregReportingConfigured_);
        step(m, 7514); step(m, 7515, "", "AT+CGNSSPWR?");
        step(m, 7516, "+CGNSSPWR: 0\r\nOK\r\n", "AT+CGNSSPWR=1"); step(m, 7517, "OK\r\n", "AT+CGNSSINFO");
        step(m, 7518, "+CGNSSINFO: ,,,,,,,,\r\nOK\r\n");
        step(m, 9518, "", "AT+CGNSSINFO"); step(m, 9519, "QCRDY\r\n"); step(m, 11518);
        assert(m.active_ == Op::none && m.gnssMetrics(12518).gnss_power_state == GnssPowerState::UNKNOWN);
        step(m, 11519, "", "AT"); assert(m.active_ == Op::qcrdy_at); // QCRDY releases the sole owner immediately; quiet window controls restart.
    }
    static void gnssFallbackAndConfirmedSessionChange() {
        for (bool confirmed : {false, true}) {
            ModemManager m; online(m, 0); step(m, 0); step(m, 1500, "", "AT+CGNSSPWR?");
            step(m, 1501, "+CGNSSPWR: 1\r\nOK\r\n", "AT+CGNSSINFO"); step(m, 1502, "ERROR\r\n");
            step(m, 2502, "", "AT+CGNSSINFO"); step(m, 2503, "ERROR\r\n");
            assert(m.gnssMetrics(2503).gnss_capability == GnssCapability::CGPSINFO_FALLBACK);
            step(m, 4503, "", "AT+CGPSINFO");
            step(m, 4504, "+CGPSINFO: 4057,N,01655,E,131026,152708.000,1,2,3\r\nOK\r\n");
            assert(m.gnssSnapshot().has_fix && m.gnssMetrics(4504).gnss_parse_errors == 0);
            m.next_ = Op::radio_off; m.next_due_ = 5000; m.status_.state = ModemState::recovery;
            step(m, 5000, "", "AT+CFUN=0"); step(m, 5001, confirmed ? "OK\r\n" : "ERROR\r\n");
            assert(m.gnssMetrics(5001).gnss_capability == (confirmed ? GnssCapability::UNKNOWN : GnssCapability::CGPSINFO_FALLBACK));
        }
    }
};
int main() {
    ModemManagerTest::probingNotReadyStatistics();
    ModemManagerTest::gnssRequiresStableState(); ModemManagerTest::gnssStableWindowCancellation();
    ModemManagerTest::gnssInterruptedAndSerialized(); ModemManagerTest::warmBootWithoutExtraDelay();
    ModemManagerTest::coldBootWithGnssAndPendingTimeout(); ModemManagerTest::gnssFallbackAndConfirmedSessionChange();
    puts("TEST STARTUP SUPERATI: QCRDY, quiet window, gate GNSS su rete stabile, ownership e boot");
}
