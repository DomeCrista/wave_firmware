#include "telemetry_network.h"
#include "device_health.h"
#include "pb_decode.h"
#include "pb_encode.h"
#include "modem_config.h"
#include <cassert>
#include <cstring>
#include <string>
#include <cstdio>

uint32_t test_ticks = 0;
void (*test_delay_hook)(uint32_t) = nullptr;
std::string transmitted;
namespace host_uart { std::string received; unsigned flush_count = 0; }

static void signalAndTechnology() {
    auto v = initialMobileNetwork();
    assert(v.schema_version == 2 && v.has_power && v.has_connection);
    assert(!v.power.observation.has_observation && !v.power.observation.has_attempt);
    assert(v.power.observation.absence_reason == mobile_AbsenceReason_NEVER_OBSERVED);
    observeCsq(v.power, "", mobile_QueryStatus_ERROR, 1);
    assert(!v.power.observation.has_observation && !v.power.has_csq_code);
    assert(v.power.observation.absence_reason == mobile_AbsenceReason_NEVER_OBSERVED);
    for (int csq : {0, 1, 15, 30, 31}) {
        char response[40]; snprintf(response, sizeof(response), "+CSQ: %d,99", csq);
        observeCsq(v.power, response, mobile_QueryStatus_OK, 100);
        assert(v.power.has_csq_code && v.power.csq_code == static_cast<unsigned>(csq));
        assert(v.power.has_rssi_dbm && v.power.rssi_dbm == -113 + 2 * csq);
        assert(v.power.relation == (csq == 0 ? mobile_PowerRelation_AT_MOST : csq == 31 ? mobile_PowerRelation_AT_LEAST : mobile_PowerRelation_EXACT));
        assert(v.power.observation.has_attempt && v.power.observation.has_observation);
        assert(v.power.observation.observed_uptime_ms == 100 && !v.power.observation.invalidated);
        assert(v.power.observation.absence_reason == mobile_AbsenceReason_AVAILABLE);
    }
    for (auto status : {mobile_QueryStatus_ERROR, mobile_QueryStatus_TIMEOUT}) {
        observeCsq(v.power, "", status, 200);
        assert(v.power.observation.attempt_status == status && v.power.observation.attempt_uptime_ms == 200);
        assert(v.power.rssi_dbm == -51 && v.power.observation.observed_uptime_ms == 100);
        assert(!v.power.observation.invalidated);
    }
    observeCsq(v.power, "+CSQ: 32,99", mobile_QueryStatus_OK, 210);
    assert(v.power.observation.attempt_status == mobile_QueryStatus_INVALID_RESPONSE && v.power.csq_code == 31);
    observeCsq(v.power, "+CSQ: 99,99", mobile_QueryStatus_OK, 220);
    assert(v.power.has_csq_code && v.power.csq_code == 99 && !v.power.has_rssi_dbm);
    assert(v.power.observation.attempt_status == mobile_QueryStatus_OK);
    assert(v.power.observation.absence_reason == mobile_AbsenceReason_UNKNOWN_VALUE);
    for (uint32_t act = 0; act <= 8; ++act) {
        char response[64]; snprintf(response, sizeof(response), "+COPS: 0,0,\"Operator, Name\",%lu", static_cast<unsigned long>(act));
        observeCops(v.connection, response, mobile_QueryStatus_OK, 300);
        const auto expected = act == 7 ? mobile_Technology_FOUR_G :
            act == 0 || act == 1 || act == 3 ? mobile_Technology_TWO_G : mobile_Technology_THREE_G;
        assert(v.connection.has_cops_act && v.connection.cops_act == act && v.connection.technology == expected);
    }
    observeCops(v.connection, "+COPS: 0,2,\"22210\",42", mobile_QueryStatus_OK, 310);
    assert(v.connection.has_cops_act && v.connection.technology == mobile_Technology_UNKNOWN);
    observeCops(v.connection, "", mobile_QueryStatus_ERROR, 320);
    assert(v.connection.cops_act == 42 && v.connection.observation.observed_uptime_ms == 310);
    observeCops(v.connection, "", mobile_QueryStatus_TIMEOUT, 321);
    assert(v.connection.observation.attempt_status == mobile_QueryStatus_TIMEOUT && v.connection.cops_act == 42);
    for (const char* response : {"+COPS: 0,2,\"Op\", ", "+COPS: 0,2,\"Op\",-1", "+COPS: 0,2,\"Op\",999999999999999999999"}) {
        observeCops(v.connection, response, mobile_QueryStatus_OK, 322);
        assert(v.connection.observation.attempt_status == mobile_QueryStatus_INVALID_RESPONSE && v.connection.cops_act == 42);
    }
    for (const char* response : {"+COPS: 0,2,\"22210\"", "+COPS: 0"}) {
        observeCops(v.connection, response, mobile_QueryStatus_OK, 330);
        assert(!v.connection.has_cops_act && v.connection.observation.absence_reason == mobile_AbsenceReason_NOT_REPORTED);
    }
    invalidateMobile(v, 400);
    assert(v.power.observation.invalidated && v.connection.observation.invalidated);
    assert(v.power.observation.attempt_status == mobile_QueryStatus_LINK_LOST);
    observeCsq(v.power, "+CSQ: 15,0", mobile_QueryStatus_OK, 500);
    assert(!v.power.observation.invalidated && v.power.rssi_dbm == -83);
    invalidateMobile(v, 600, true);
    assert(v.connection.observation.absence_reason == mobile_AbsenceReason_NO_SERVICE);
}

struct ModemManagerTest {
    using Op = ModemManager::Op;
    static void ready(ModemManager& m) {
        m.status_.state = ModemState::online; m.status_.cereg = 1;
        m.status_.modem_ready = m.status_.sim_ready = m.status_.network_registered = true;
        m.status_.packet_attached = m.status_.data_service_ready = true;
        m.next_ = Op::health_reg; m.next_due_ = 600000;
        m.supply_due_ms_ = m.module_temp_due_ms_ = 100000000; // Module health has its own test below.
    }
    static void moduleHealth() {
        ModemManager m; ready(m);
        m.signal_due_ms_ = m.operator_due_ms_ = 100000000;
        m.supply_due_ms_ = 2000; m.module_temp_due_ms_ = 4500;
        m.tick(1999); assert(m.active_ == Op::none);
        m.tick(2000); assert(m.active_ == Op::supply_query && transmitted == "AT+CBC\r");
        m.line("+CBC: 4.248V", 2010); m.line("OK", 2010);
        assert(m.status_.modem_health.has_supply_mv && m.status_.modem_health.supply_mv == 4248);
        assert(m.status_.action_attempts == 0 && m.status_.action_failures == 0);
        assert(m.supply_due_ms_ == 2000 + modem_config::health_poll_ms);
        m.tick(4499); assert(m.active_ == Op::none);
        transmitted.clear(); m.tick(4500); assert(m.active_ == Op::module_temp_query && transmitted == "AT+CPMUTEMP\r");
        m.line("+CPMUTEMP: 31", 4510); m.line("OK", 4510);
        assert(m.status_.modem_health.has_temperature_c && m.status_.modem_health.temperature_c == 31);
        // A failing read keeps the last good value and records the attempt.
        m.tick(7000); assert(m.active_ == Op::supply_query);
        m.line("ERROR", 7001);
        assert(m.status_.modem_health.supply.attempt_status == mobile_QueryStatus_ERROR);
        assert(m.status_.modem_health.supply_mv == 4248 && m.status_.action_failures == 0);
        // QCRDY invalidates without erasing, and never queries while settling.
        m.line("QCRDY", 7010);
        assert(m.status_.modem_health.supply.invalidated && m.status_.modem_health.temperature.invalidated);
        transmitted.clear(); m.tick(7011); assert(transmitted.empty());
        // Never admitted while MQTT publish owns the AT channel or the modem is not stable.
        ModemManager blocked; ready(blocked);
        blocked.signal_due_ms_ = blocked.operator_due_ms_ = 100000000; blocked.supply_due_ms_ = 0;
        blocked.active_ = Op::health_reg; blocked.tick(10); assert(blocked.active_ == Op::health_reg);
        blocked.active_ = Op::none; blocked.status_.state = ModemState::recovery;
        blocked.tick(20); assert(blocked.active_ == Op::none);
    }
    static void queries() {
        ModemManager m; ready(m);
        m.tick(9999); assert(m.active_ == Op::none);
        m.tick(10000); assert(m.active_ == Op::signal_query && transmitted == "AT+CSQ\r");
        m.line("+CSQ: 18,99", 10010); m.line("OK", 10010);
        assert(m.status_.mobile_network.power.rssi_dbm == -77 && m.status_.action_attempts == 0);
        m.publish();
        ModemSnapshot n; MqttSnapshot mqtt; m.networkSnapshots(n, mqtt);
        assert(n.mobile_network.power.csq_code == 18);
        m.tick(19999); assert(m.active_ == Op::none);
        m.tick(20000); assert(m.active_ == Op::signal_query);
        m.line("ERROR", 20001);
        assert(m.status_.mobile_network.power.observation.attempt_status == mobile_QueryStatus_ERROR);
        assert(m.status_.action_failures == 0);
        assert(m.status_.mobile_network.power.observation.observed_uptime_ms == 10010);
        m.tick(30000); assert(m.active_ == Op::signal_query);
        m.finish(false, true, 33000, true);
        assert(m.status_.mobile_network.power.observation.attempt_status == mobile_QueryStatus_TIMEOUT);
        m.quarantine_ = m.sync_needed_ = false;
        m.signal_due_ms_ = 100000;
        m.tick(60000); assert(m.active_ == Op::operator_query);
        m.line("+COPS: 0,2,\"22210\",7", 60010); m.line("OK", 60010);
        assert(m.status_.mobile_network.connection.technology == mobile_Technology_FOUR_G);
        assert(m.operator_due_ms_ == 120000);
        m.line("QCRDY", 60020);
        assert(m.status_.mobile_network.power.observation.invalidated);
        assert(m.status_.mobile_network.connection.observation.attempt_status == mobile_QueryStatus_LINK_LOST);
        transmitted.clear(); m.tick(60021); assert(transmitted.empty());
        // AT busy and recovery never admit diagnostics.
        ModemManager blocked; ready(blocked); blocked.active_ = Op::health_reg;
        blocked.tick(10000); assert(blocked.active_ == Op::health_reg);
        blocked.active_ = Op::none; blocked.status_.state = ModemState::recovery;
        blocked.tick(20000); assert(blocked.active_ == Op::none);
        ModemManager counters; ready(counters);
        counters.send(Op::health_reg, "AT+CEREG?", "+CEREG:", 5000, 0);
        assert(counters.status_.action_attempts == 1);
        counters.line("ERROR", 1); assert(counters.status_.action_failures == 1);
        for (const char* event : {"QCRDY", "+CEREG: 0", "+SIMCARD: NOT AVAILABLE"}) {
            ModemManager lost; ready(lost);
            observeCsq(lost.status_.mobile_network.power, "+CSQ: 15,99", mobile_QueryStatus_OK, 1);
            lost.tick(10000); assert(lost.active_ == Op::signal_query);
            lost.line(event, 10001);
            lost.line("+CSQ: 31,99", 10002); lost.line("OK", 10002);
            assert(lost.status_.mobile_network.power.observation.invalidated);
            assert(lost.status_.mobile_network.power.observation.attempt_status == mobile_QueryStatus_LINK_LOST);
            assert(lost.status_.mobile_network.power.csq_code == 15);
        }
    }
};

static void mappingAndFreeze() {
    ModemSnapshot n; MqttSnapshot m;
    const telemetry_NetworkState expected[] = {
        telemetry_NetworkState_NETWORK_STATE_INITIALIZE_MODEM, telemetry_NetworkState_NETWORK_STATE_INITIALIZE_MODEM,
        telemetry_NetworkState_NETWORK_STATE_INITIALIZE_MODEM, telemetry_NetworkState_NETWORK_STATE_INITIALIZE_MODEM,
        telemetry_NetworkState_NETWORK_STATE_REGISTER_NETWORK, telemetry_NetworkState_NETWORK_STATE_ACTIVATE_PDP,
        telemetry_NetworkState_NETWORK_STATE_ACTIVATE_PDP, telemetry_NetworkState_NETWORK_STATE_WAIT,
        telemetry_NetworkState_NETWORK_STATE_INITIALIZE_MODEM, telemetry_NetworkState_NETWORK_STATE_INITIALIZE_MODEM};
    for (unsigned i = 0; i < 10; ++i) { n.state = static_cast<ModemState>(i); assert(telemetryNetworkState(n, m) == expected[i]); }
    n.state = ModemState::online; m.state = MqttState::connecting;
    assert(telemetryNetworkState(n, m) == telemetry_NetworkState_NETWORK_STATE_CONNECT_MQTT);
    m.connected = true; m.mqtt_publish_in_progress = true;
    assert(telemetryNetworkState(n, m) == telemetry_NetworkState_NETWORK_STATE_PUBLISH);
    n.gnss_active = true;
    assert(telemetryNetworkState(n, m) == telemetry_NetworkState_NETWORK_STATE_START_GNSS);
    observeCsq(n.mobile_network.power, "+CSQ: 15,99", mobile_QueryStatus_OK, 42);
    telemetry_TelemetryEnvelopeV4 e = telemetry_TelemetryEnvelopeV4_init_zero;
    captureNetwork(e, n, m);
    MqttService service; uint8_t mac[6]{}; service.begin(mac);
    assert(service.publisher().telemetry(service.config(), e));
    assert(service.snapshot().mqtt_publish_attempts == 0 && service.snapshot().mqtt_publish_failures == 0);
    observeCsq(n.mobile_network.power, "+CSQ: 31,99", mobile_QueryStatus_OK, 43);
    n.state = ModemState::offline; m.mqtt_publish_attempts = 100;
    assert(e.mobile_network.power.csq_code == 15 && e.network_health.state == telemetry_NetworkState_NETWORK_STATE_START_GNSS);
    MqttMessage message; assert(service.publisher().peek(message));
    telemetry_TelemetryEnvelopeV4 decoded = telemetry_TelemetryEnvelopeV4_init_zero;
    auto stream = pb_istream_from_buffer(message.payload, message.length);
    assert(pb_decode(&stream, telemetry_TelemetryEnvelopeV4_fields, &decoded));
    assert(decoded.mobile_network.power.csq_code == 15 && decoded.network_health.publish_attempts == 0);
}

static void healthParsingAndEncoding() {
    auto h = initialModemHealth();
    assert(h.has_supply && h.has_temperature && !h.has_supply_mv && !h.has_temperature_c);
    assert(h.supply.absence_reason == mobile_AbsenceReason_NEVER_OBSERVED);
    observeCbc(h, "+CBC: 4.248V", mobile_QueryStatus_OK, 100);
    assert(h.has_supply_mv && h.supply_mv == 4248 && h.supply.has_observation && h.supply.observed_uptime_ms == 100);
    observeCbc(h, "+CBC: 3.7V", mobile_QueryStatus_OK, 110); assert(h.supply_mv == 3700);
    for (const char* bad : {"+CBC: ", "+CBC: abc", "+CBC: 4.2xV", "+CBC: 0.5V", "+CBC: 9.9V", "+CPMUTEMP: 4"}) {
        observeCbc(h, bad, mobile_QueryStatus_OK, 120);
        assert(h.supply.attempt_status == mobile_QueryStatus_INVALID_RESPONSE && h.supply_mv == 3700);
        assert(h.supply.observed_uptime_ms == 110);
    }
    observeCbc(h, "", mobile_QueryStatus_TIMEOUT, 130);
    assert(h.supply.attempt_status == mobile_QueryStatus_TIMEOUT && h.supply_mv == 3700);
    observeCpmutemp(h, "+CPMUTEMP: 31", mobile_QueryStatus_OK, 200); assert(h.has_temperature_c && h.temperature_c == 31);
    observeCpmutemp(h, "+CPMUTEMP: -5", mobile_QueryStatus_OK, 210); assert(h.temperature_c == -5);
    for (const char* bad : {"+CPMUTEMP: ", "+CPMUTEMP: 200", "+CPMUTEMP: 3x", "+CBC: 4.2V"}) {
        observeCpmutemp(h, bad, mobile_QueryStatus_OK, 220);
        assert(h.temperature.attempt_status == mobile_QueryStatus_INVALID_RESPONSE && h.temperature_c == -5);
    }
    invalidateModemHealth(h, 300);
    assert(h.supply.invalidated && h.temperature.invalidated && h.supply_mv == 3700);
    assert(device_health::loadX10(0, 0) == 0 && device_health::loadX10(500, 1000) == 500);
    assert(device_health::loadX10(2000, 1000) == 1000 && device_health::loadX10(1, 1000) == 1);

    // Envelope V5 round trip with the new component and a populated firmware_version.
    static telemetry_TelemetryEnvelopeV5 e, d;
    memset(&e, 0, sizeof(e)); memset(&d, 0, sizeof(d));
    e.schema_version = 5; snprintf(e.firmware_version, sizeof(e.firmware_version), "%s", "a1b2c3d-dirty");
    e.has_device_health = true; e.device_health.schema_version = 1;
    e.device_health.has_esp = e.device_health.has_modem = true;
    e.device_health.modem = h;
    auto& esp = e.device_health.esp;
    esp.cpu_freq_mhz = 240; esp.has_cpu_load_core0_x10 = true; esp.cpu_load_core0_x10 = 123;
    esp.has_temperature_c_x10 = true; esp.temperature_c_x10 = -35; esp.heap_free = 200000; esp.psram_total = 8388608;
    esp.reset_reason = health_ResetReason_RESET_PANIC; esp.app_image_size = 1500000; esp.app_partition_size = 3342336;
    static uint8_t wire[4096];
    pb_ostream_t out = pb_ostream_from_buffer(wire, sizeof(wire));
    assert(pb_encode(&out, telemetry_TelemetryEnvelopeV5_fields, &e));
    pb_istream_t in = pb_istream_from_buffer(wire, out.bytes_written);
    assert(pb_decode(&in, telemetry_TelemetryEnvelopeV5_fields, &d));
    assert(!strcmp(d.firmware_version, "a1b2c3d-dirty") && d.has_device_health);
    assert(d.device_health.esp.cpu_load_core0_x10 == 123 && !d.device_health.esp.has_cpu_load_core1_x10);
    assert(d.device_health.esp.temperature_c_x10 == -35 && d.device_health.esp.reset_reason == health_ResetReason_RESET_PANIC);
    assert(d.device_health.modem.supply_mv == 3700 && d.device_health.modem.temperature_c == -5);
    assert(out.bytes_written < 300); // Per-part overhead is repeated in every part.
}

int main() {
    healthParsingAndEncoding(); ModemManagerTest::moduleHealth();
    signalAndTechnology(); ModemManagerTest::queries(); mappingAndFreeze();
    puts("Mobile/network passed: CSQ boundaries, observations, AcT, scheduler, QCRDY, counters, state mapping, offline/frozen protobuf");
}
