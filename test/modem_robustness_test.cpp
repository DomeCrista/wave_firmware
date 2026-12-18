#include "modem_manager.h"
#include "modem_config.h"
#include "driver/uart.h"
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

std::string transmitted;
uint32_t test_ticks = 0;
void (*test_delay_hook)(uint32_t) = nullptr;
namespace host_uart {
std::string received;
unsigned flush_count = 0;
}

struct ModemManagerTest {
    using Op = ModemManager::Op;
    static std::vector<std::string> wire;

    static std::string cycle(ModemManager& m, uint32_t now, const char* rx = "") {
        test_ticks = now;
        transmitted.clear(); host_uart::received += rx;
        m.receive(now);
        if (m.active_ != Op::none && modem_protocol::due(now, m.deadline_))
            m.finish(false, true, now, true);
        // Radio scheduling has its own integration suite; isolate exact recovery traces here.
        m.signal_due_ms_ = m.operator_due_ms_ = m.supply_due_ms_ = m.module_temp_due_ms_ = UINT64_MAX;
        m.tick(now); m.publish();
        const auto s = m.snapshot();
        assert(!s.data_service_ready || (s.modem_ready && s.sim_ready && s.network_registered && s.packet_attached));
        assert(!s.backend_connected || s.data_service_ready);
        if (!transmitted.empty()) {
            assert(transmitted.back() == '\r');
            assert(transmitted.find('\r') == transmitted.size() - 1); // Una sola transazione per ciclo.
            wire.push_back(transmitted);
        }
        return transmitted;
    }
    static void expect(ModemManager& m, uint32_t now, const char* rx, const char* tx = "") {
        const std::string expected = *tx ? std::string(tx) + "\r" : "";
        const auto actual = cycle(m, now, rx);
        if (actual != expected) fprintf(stderr, "t=%u RX=%s atteso=%s ricevuto=%s\n", now, rx, tx, actual.c_str());
        assert(actual == expected);
    }
    static unsigned count(const char* command) {
        unsigned n = 0;
        for (const auto& sent : wire) if (sent == std::string(command) + "\r") ++n;
        return n;
    }
    static void bootToNetQuery(ModemManager& m, uint32_t base = 0) {
        wire.clear(); m.startBootstrap(base);
        expect(m, base, "", "AT"); expect(m, base + 1, "OK\r\n", "AT+CMEE=2");
        expect(m, base + 2, "OK\r\n", "AT+CFUN?");
        expect(m, base + 3, "+CFUN: 1\r\nOK\r\n", "AT+CPIN?");
        expect(m, base + 4, "+CPIN: READY\r\nOK\r\n", "AT+CGDCONT?");
        expect(m, base + 5, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n", "AT+CEREG=2");
        expect(m, base + 6, "OK\r\n", "AT+CEREG?");
        expect(m, base + 7, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
        expect(m, base + 8, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
    }
    static void boot(ModemManager& m, bool opened = true, uint32_t base = 0) {
        bootToNetQuery(m, base);
        expect(m, base + 9, opened ? "+NETOPEN: 1\r\nOK\r\n" : "+NETOPEN: 0\r\nOK\r\n",
               opened ? "" : "AT+CSOCKSETPN=1,1");
    }
    static void health(ModemManager& m, uint32_t now, const char* reg, const char* attach, const char* net,
                       const char* following = "") {
        expect(m, now, "", "AT+CEREG?");
        expect(m, now + 1, reg, "AT+CGATT?");
        expect(m, now + 2, attach, "AT+NETOPEN?");
        expect(m, now + 3, net, following);
    }
    static void closedUrcInvalidatesPendingQuery() {
        for (const char* closed : {"+CIPEVENT: NETWORK CLOSED\r\n", "+NETCLOSE: 0\r\n"}) {
            for (Op mode : {Op::net_query, Op::health_net, Op::qcrdy_net}) {
                ModemManager m;
                uint32_t now = 0;
                if (mode == Op::net_query) { bootToNetQuery(m); now = 8; }
                else {
                    boot(m); now = m.next_due_;
                    if (mode == Op::qcrdy_net) {
                        expect(m, 100, "QCRDY\r\n"); now = 2102;
                        expect(m, now - 2, "", "AT");
                        expect(m, now - 1, "OK\r\n", "AT+CPIN?");
                        expect(m, now, "+CPIN: READY\r\nOK\r\n", "AT+CEREG?");
                    } else expect(m, now, "", "AT+CEREG?");
                    expect(m, now + 1, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
                    expect(m, now + 2, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
                }
                expect(m, now + 3, "+NETOPEN: 1\r\n");
                expect(m, now + 4, closed);
                expect(m, now + 5, "OK\r\n");
                assert(!m.snapshot().data_service_ready); // Un OK tardivo non annulla NETWORK CLOSED.
                if (mode == Op::health_net) {
                    assert(m.status_.state == ModemState::data_open && m.next_ == Op::net_query);
                    expect(m, now + 5005, "", "AT+NETOPEN?");
                }
            }
        }
        ModemManager newer; bootToNetQuery(newer);
        expect(newer, 9, "+NETCLOSE: 0\r\n+NETOPEN: 1\r\nOK\r\n");
        assert(newer.snapshot().data_service_ready); // Un nuovo payload completo puo riconfermare lo stato.
        expect(newer, 10, "+NETCLOSE: 0\r\n", "AT+NETOPEN?"); assert(!newer.snapshot().data_service_ready);
    }
    static void simUnavailableAndRecovery() {
        ModemManager missing; boot(missing);
        missing.requests_ = xQueueCreate(8, sizeof(ModemRequest));
        const unsigned report_count = count("AT+CEREG=2");
        expect(missing, 100, "+SIMCARD: NOT AVAILABLE\r\nOK\r\n");
        assert(!missing.snapshot().sim_ready && !missing.snapshot().data_service_ready);
        assert(missing.socketProfileConfigured_ && missing.ceregReportingConfigured_);
        expect(missing, 2100, "", "AT+CFUN?");
        expect(missing, 2101, "+CFUN: 1\r\nOK\r\n", "AT+CPIN?");
        expect(missing, 2102, "+CME ERROR: 10\r\n");
        assert(missing.next_ == Op::sim && missing.next_due_ > 2102);
        assert(missing.request(ModemRequest::gnss_power_query));
        expect(missing, 2103, ""); expect(missing, 2104, ""); expect(missing, 2105, "");
        assert(missing.gnssMetrics(2105).gnss_power_state == GnssPowerState::UNKNOWN);
        uint32_t now = missing.next_due_;
        expect(missing, now, "", "AT+CPIN?");
        expect(missing, now + 1, "+CPIN: READY\r\nOK\r\n", "AT+CGDCONT?");
        expect(missing, now + 2, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n", "AT+CEREG?");
        expect(missing, now + 3, "+CEREG: 2,5\r\nOK\r\n", "AT+CGATT?");
        expect(missing, now + 4, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
        expect(missing, now + 5, "+NETOPEN: 1\r\nOK\r\n");
        expect(missing, now + 1504, "");
        expect(missing, now + 1505, "", "AT+CGNSSPWR?");
        expect(missing, now + 1506, "+CGNSSPWR: 1\r\nOK\r\n", "AT+CGNSSINFO");
        expect(missing, now + 1507, "+CGNSSINFO: ,,,,,,,,,,,,,,,,,\r\nOK\r\n");
        assert(missing.snapshot().data_service_ready && count("AT+CEREG=2") == report_count);
        assert(count("AT+CSOCKSETPN=1,1") == 0 && count("AT+CFUN=0") == 0);
        vQueueDelete(missing.requests_);

        for (const char* response : {"+CPIN: SIM PIN\r\nOK\r\n", "+CPIN: NOT READY\r\nOK\r\n", "+CME ERROR: 10\r\n"}) {
            ModemManager locked; locked.startBootstrap(0); wire.clear();
            expect(locked, 0, "", "AT"); expect(locked, 1, "OK\r\n", "AT+CMEE=2");
            expect(locked, 2, "OK\r\n", "AT+CFUN?");
            expect(locked, 3, "+CFUN: 1\r\nOK\r\n", "AT+CPIN?");
            for (unsigned attempt = 0; attempt < 14; ++attempt) {
                now = attempt ? locked.next_due_ : 4;
                if (attempt) expect(locked, now, "", "AT+CPIN?");
                expect(locked, now + 1, response);
                assert(locked.status_.state == ModemState::sim_wait && !locked.status_.sim_ready);
                assert(locked.next_due_ - (now + 1) <= 300000); // Polling finito e backoff limitato.
            }
            now = locked.next_due_;
            expect(locked, now - 1, ""); expect(locked, now, "", "AT+CPIN?");
            expect(locked, now + 1, "+CPIN: READY\r\nOK\r\n", "AT+CGDCONT?");
            assert(count("AT+CFUN=0") == 0 && locked.status_.error == ModemError::none);
        }
    }
    static void netopenFailureThenRecovery() {
        ModemManager m; boot(m, false);
        expect(m, 10, "OK\r\n", "AT+NETOPEN");
        expect(m, 11, "ERROR\r\n+NETOPEN: 1\r\n");
        assert(!m.snapshot().data_service_ready && m.status_.netopen_failure_count == 1);
        uint32_t now = m.next_due_;
        health(m, now, "+CEREG: 2,1\r\nOK\r\n", "+CGATT: 1\r\nOK\r\n", "+NETOPEN: 0\r\nOK\r\n");
        now = m.next_due_;
        expect(m, now, "", "AT+CEREG?");
        expect(m, now + 1, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
        expect(m, now + 2, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
        expect(m, now + 3, "+NETOPEN: 0\r\nOK\r\n", "AT+NETOPEN");
        expect(m, now + 4, "OK\r\n+NETOPEN: 0\r\n");
        health(m, m.next_due_, "+CEREG: 2,1\r\nOK\r\n", "+CGATT: 1\r\nOK\r\n", "+NETOPEN: 1\r\nOK\r\n");
        assert(m.snapshot().data_service_ready && m.data_open_attempts_ == 0);
        assert(count("AT+NETOPEN") == 2 && count("AT+CSOCKSETPN=1,1") == 1 && count("AT+CEREG=2") == 1);
    }
    static void networkLossAndRecovery() {
        ModemManager m; boot(m);
        m.backend_events_ = xQueueCreate(8, sizeof(ModemRequest));
        assert(m.request(ModemRequest::backend_up)); expect(m, 10, "");
        assert(m.snapshot().backend_connected);
        assert(m.request(ModemRequest::backend_up)); // Arriva insieme alla perdita rete: non puo ripristinare il backend.
        expect(m, 100, "+CEREG: 2,A818,0131CA1F,7\r\n+NETCLOSE: 0\r\n+CMQTTCONNLOST: 0,1\r\n", "AT+CEREG?");
        assert(m.snapshot().state == ModemState::network_wait);
        assert(!m.snapshot().backend_connected && !m.snapshot().data_service_ready);
        assert(m.status_.network_disconnect_count == 1 && m.status_.backend_disconnect_count == 1);
        expect(m, 101, "+CEREG: 2,2\r\nOK\r\n");
        expect(m, 102, "+CEREG: 5,A818,0131CA1F,7\r\n", "AT+CGATT?");
        assert(m.snapshot().state == ModemState::packet_wait);
        expect(m, 103, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
        assert(m.snapshot().state == ModemState::data_open);
        expect(m, 104, "+NETOPEN: 1\r\nOK\r\n");
        assert(m.snapshot().isDataReadyInvariant());
        assert(m.snapshot().data_service_ready && !m.snapshot().backend_connected);
        assert(count("AT+CEREG=2") == 1 && count("AT+CFUN=0") == 0);
        vQueueDelete(m.backend_events_);
    }
    static void unresponsiveModemHasBoundedExit() {
        ModemManager m; boot(m);
        uint32_t now = m.next_due_;
        for (unsigned steps = 0; steps < 256 && m.status_.state != ModemState::offline; ++steps) {
            cycle(m, now);
            now = m.active_ != Op::none ? m.deadline_ : now + 1000;
        }
        assert(m.status_.state == ModemState::offline && m.status_.error == ModemError::bootstrap_timeout);
        assert(!m.snapshot().modem_ready && !m.snapshot().data_service_ready);
        assert(m.socketProfileConfigured_ && m.ceregReportingConfigured_); // Silenzio non prova un power cycle.
        assert(count("AT+CFUN=0") == 0 && count("AT+CEREG=2") == 1);
        now = m.next_due_;
        expect(m, now - 1, "OK\r\n"); assert(!m.snapshot().modem_ready);
        expect(m, now, "", "AT");
        expect(m, now + 1, "OK\r\n", "AT+CMEE=2");
        expect(m, now + 2, "OK\r\n", "AT+CFUN?");
        expect(m, now + 3, "+CFUN: 1\r\nOK\r\n", "AT+CPIN?");
        expect(m, now + 4, "+CPIN: READY\r\nOK\r\n", "AT+CGDCONT?");
        expect(m, now + 5, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n", "AT+CEREG?");
        expect(m, now + 6, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
        expect(m, now + 7, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
        expect(m, now + 8, "+NETOPEN: 1\r\nOK\r\n");
        assert(m.snapshot().data_service_ready && count("AT+CEREG=2") == 1);
    }
    static uint32_t reachRadioOff(ModemManager& m) {
        boot(m);
        expect(m, 100, "+CEREG: 2,A818,0131CA1F,7\r\n", "AT+CEREG?");
        uint32_t now = m.last_command_ms_ + 1;
        // Percorso reale: polling prolungato -> COPS -> polling -> CEER -> CFUN=0.
        for (unsigned step = 0; step < 128 && m.active_ != Op::radio_off; ++step) {
            if (m.active_ == Op::reg) cycle(m, now, "+CEREG: 2,2\r\nOK\r\n");
            else if (m.active_ == Op::cops) cycle(m, now, "OK\r\n");
            else if (m.active_ == Op::ceer_reset) cycle(m, now, "+CEER: no service\r\nOK\r\n");
            else { assert(m.active_ == Op::none); cycle(m, now); }
            now = m.active_ == Op::none ? m.next_due_ : now + 1;
        }
        assert(m.active_ == Op::radio_off && count("AT+COPS=0") == 1 && count("AT+CFUN=0") == 1);
        assert(m.socketProfileConfigured_ && m.ceregReportingConfigured_);
        return now;
    }
    static void sessionFlagsRequireConfirmedChange() {
        for (bool confirmed : {false, true}) {
            ModemManager m; uint32_t now = reachRadioOff(m);
            expect(m, now, confirmed ? "+SIMCARD: NOT AVAILABLE\r\nOK\r\n" : "ERROR\r\n");
            assert(m.socketProfileAttempted_ == !confirmed && m.socketProfileConfigured_ == !confirmed);
            assert(m.ceregReportingConfigured_ == !confirmed);
            now = m.next_due_;
            expect(m, now, "", "AT+CFUN=1");
            expect(m, now + 1, "OK\r\n");
            expect(m, now + 1001, "", "AT+CFUN?");
            expect(m, now + 1002, "+CFUN: 1\r\nOK\r\n");
            now = m.next_due_;
            expect(m, now, "", "AT+CPIN?");
            expect(m, now + 1, "+CPIN: READY\r\nOK\r\n", "AT+CGDCONT?");
            expect(m, now + 2, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n",
                   confirmed ? "AT+CEREG=2" : "AT+CEREG?");
            if (confirmed) expect(m, now + 3, "OK\r\n", "AT+CEREG?");
            expect(m, now + 4, "+CEREG: 2,1\r\nOK\r\n", "AT+CGATT?");
            expect(m, now + 5, "+CGATT: 1\r\nOK\r\n", "AT+NETOPEN?");
            expect(m, now + 6, "+NETOPEN: 0\r\nOK\r\n", confirmed ? "AT+CSOCKSETPN=1,1" : "AT+NETOPEN");
            assert(count("AT+CEREG=2") == (confirmed ? 2U : 1U));
            assert(count("AT+CSOCKSETPN=1,1") == (confirmed ? 1U : 0U));
        }
    }
    static void registrationDeniedHasDiagnosticAndExit() {
        ModemManager m; boot(m);
        expect(m, 100, "+CEREG: 3,A818,0131CA1F,7\r\n", "AT+CEREG?");
        uint32_t now = m.last_command_ms_ + 1;
        for (unsigned step = 0; step < 32 && m.active_ != Op::cops; ++step) {
            if (m.active_ == Op::reg) cycle(m, now, "+CEREG: 2,3\r\nOK\r\n");
            else if (m.active_ == Op::ceer_denied) cycle(m, now, "+CEER: registration denied\r\nOK\r\n");
            else if (m.active_ == Op::apn)
                cycle(m, now, "+CGDCONT: 1,\"IP\",\"internet\"\r\nOK\r\n");
            else { assert(m.active_ == Op::none); cycle(m, now); }
            now = m.active_ == Op::none ? m.next_due_ : now + 1;
        }
        assert(m.active_ == Op::cops && count("AT+CEER") == 1);
        assert(m.status_.registration_denied_count == 1 && !m.status_.data_service_ready);
        assert(count("AT+CEREG=2") == 1 && count("AT+CSOCKSETPN=1,1") == 0);
    }
    static void wraparoundAndFragmentedUrc() {
        ModemManager m; m.startBootstrap(UINT32_MAX - 200);
        expect(m, UINT32_MAX - 200, "", "AT");
        expect(m, UINT32_MAX - 199, "ERROR\r\n");
        expect(m, 199, ""); expect(m, 200, "", "AT");
        expect(m, 201, "OK\r\n", "AT+CMEE=2");
        assert(m.status_.modem_ready && m.at_failures_ == 0);

        ModemManager waiting; boot(waiting);
        expect(waiting, 100, "QCRDY\r\n");
        // La quiet window non puo essere scavalcata da un evento di rete.
        waiting.status_.state = ModemState::network_wait; waiting.next_ = Op::reg; waiting.next_due_ = 5000;
        expect(waiting, 200, "+CER"); expect(waiting, 201, "EG: 5,A818,0131CA1F,7\r\n");
        assert(!waiting.registration_urc_pending_ && !waiting.status_.data_service_ready);
        expect(waiting, 2099, ""); expect(waiting, 2100, "", "AT");
        assert(!waiting.registration_urc_pending_ && waiting.qcrdy_checking_);
    }
    static void netopenVerificationDeadlineCanWrapToZero() {
        ModemManager m;
        const uint32_t base = UINT32_MAX - 30010;
        boot(m, false, base);
        expect(m, base + 10, "OK\r\n", "AT+NETOPEN");
        expect(m, base + 11, "OK\r\n+NETOPEN: 0\r\n");
        assert(m.open_verify_until_ == 0); // Timestamp valido, non significa timer disabilitato.
        uint32_t now = m.next_due_;
        health(m, now, "+CEREG: 2,1\r\nOK\r\n", "+CGATT: 1\r\nOK\r\n", "+NETOPEN: 0\r\nOK\r\n");
        assert(m.next_ == Op::health_reg && m.next_due_ == now + 3 + 3000);
        for (unsigned checks = 0; checks < 16 && m.next_ == Op::health_reg; ++checks)
            health(m, m.next_due_, "+CEREG: 2,1\r\nOK\r\n", "+CGATT: 1\r\nOK\r\n", "+NETOPEN: 0\r\nOK\r\n");
        assert(m.next_ == Op::reg && m.status_.netopen_failure_count == 1);
    }
};
std::vector<std::string> ModemManagerTest::wire;

int main() {
    ModemManagerTest::closedUrcInvalidatesPendingQuery();
    ModemManagerTest::simUnavailableAndRecovery();
    ModemManagerTest::netopenFailureThenRecovery();
    ModemManagerTest::networkLossAndRecovery();
    ModemManagerTest::unresponsiveModemHasBoundedExit();
    ModemManagerTest::sessionFlagsRequireConfirmedChange();
    ModemManagerTest::registrationDeniedHasDiagnosticAndExit();
    ModemManagerTest::wraparoundAndFragmentedUrc();
    ModemManagerTest::netopenVerificationDeadlineCanWrapToZero();
    puts("TEST ROBUSTEZZA SUPERATI: SIM, rete degradata, NETOPEN, modem silenzioso, sessioni e ordine URC/risposte");
}
