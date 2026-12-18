#define MQTT_USERNAME "esp32"
#define MQTT_PASSWORD "test-secret"
#include "modem_manager.h"
#include "diagnostic_history.h"
#include "esp_heap_caps.h"
#include "pb_decode.h"
#include "v5_host_codec.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

static std::vector<std::string> log_output;
void testLogMessage(const char* tag, const char* text) { log_output.push_back(std::string(tag) + "|" + text); }
static unsigned logCount(const char* text) {
    unsigned count = 0;
    for (const auto& line : log_output) if (line.find(text) != std::string::npos) ++count;
    return count;
}

uint32_t test_ticks = 0;
void (*test_delay_hook)(uint32_t) = nullptr;
std::string transmitted;
namespace host_uart { std::string received; unsigned flush_count = 0; }

struct ModemManagerTest {
    using Op = ModemManager::Op;
    static void ready(ModemManager& m, bool advance_stabilization = true) {
        const uint8_t mac[] = {0x00, 0x01, 0xab, 0xcd, 0xef, 0x23};
        m.mqtt().begin(mac);
        m.status_.state = ModemState::online;
        m.status_.modem_ready = m.status_.sim_ready = m.status_.network_registered = true;
        m.status_.packet_attached = m.status_.data_service_ready = true; m.status_.cereg = 5;
        m.next_ = Op::health_reg; m.next_due_ = 600000;
        m.tick(0);
        assert(m.active_ == Op::none && transmitted.empty());
        if (!advance_stabilization) return;
        m.tick(1999);
        assert(m.active_ == Op::none && transmitted.empty());
        m.tick(2000); // Nonblocking stabilization precedes the operational flow.
        assert(m.active_ == Op::mqtt && transmitted == "ATE0\r");
    }
    static void rx(ModemManager& m, const std::string& data, uint32_t now = 0) {
        host_uart::received += data; m.receive(now + 2000);
    }
    static std::string command(ModemManager& m, uint32_t now = 0) {
        // Isolate exact MQTT traces from the independently tested radio scheduler.
        m.signal_due_ms_ = m.operator_due_ms_ = m.supply_due_ms_ = m.module_temp_due_ms_ = UINT64_MAX;
        m.supply_before_publish_ = false; // Covered by supplyBeforePublish().
        transmitted.clear(); m.tick(now + 2000); return transmitted;
    }
    static void connect(ModemManager& m, bool finish_connect = true) {
        transmitted.clear(); ready(m); rx(m, "OK\r\n");
        assert(command(m) == "AT+CMQTTDISC=0,60\r"); rx(m, "ERROR\r\n");
        assert(command(m) == "AT+CMQTTREL=0\r"); rx(m, "ERROR\r\n");
        assert(command(m) == "AT+CMQTTSTOP\r"); rx(m, "ERROR\r\n");
        assert(command(m) == "AT+CMQTTSTART\r");
        rx(m, "OK\r\n"); assert(m.active_ == Op::mqtt && !m.mqttSnapshot().connected);
        assert(command(m).empty()); // OK alone cannot complete START.
        rx(m, "+CMQTTPUB: 0,0\r\n+CMQTTSTART: 0\r\n"); assert(m.active_ == Op::none);
        assert(command(m) == "AT+CMQTTACCQ=0,\"wavecar-wc-0001abcdef23\",1\r"); rx(m, "OK\r\n");
        { // CA upload: exact-length PEM written only after the '>' prompt.
            assert(command(m) == "AT+CCERTDOWN=\"wave-ca.pem\"," + std::to_string(strlen(MQTT_CA_PEM)) + "\r");
            transmitted.clear(); rx(m, "\r\n>"); assert(transmitted == MQTT_CA_PEM); rx(m, "OK\r\n");
        }
        for (const char* c : {"AT+CSSLCFG=\"sslversion\",0,3", "AT+CSSLCFG=\"authmode\",0,1", "AT+CSSLCFG=\"ignorelocaltime\",0,0",
                              "AT+CSSLCFG=\"negotiatetime\",0,60", "AT+CSSLCFG=\"cacert\",0,\"wave-ca.pem\"",
                              "AT+CSSLCFG=\"enableSNI\",0,1", "AT+CMQTTSSLCFG=0,0"}) {
            assert(command(m) == std::string(c) + "\r"); rx(m, "OK\r\n");
        }
        assert(command(m) == "AT+CMQTTCFG=\"version\",0,4\r"); rx(m, "OK\r\n");
        assert(command(m) == "AT+CMQTTCFG=\"checkUTF8\",0,0\r"); rx(m, "OK\r\n");
        assert(command(m) == "AT+CMQTTCFG=\"optimeout\",0,20\r"); rx(m, "OK\r\n");
        assert(command(m)=="AT+CMQTTPAYLOAD=?\r"); rx(m,"+CMQTTPAYLOAD: (0-1),(1-4096)\r\nOK\r\n");
        assert(command(m).find("AT+CMQTTWILLTOPIC=0,") == 0);
        transmitted.clear(); rx(m, "> "); assert(transmitted == m.mqtt().config().status); rx(m, "\r\nOK\r\n");
        assert(command(m) == "AT+CMQTTWILLMSG=0,7,1\r");
        transmitted.clear(); rx(m, ">"); assert(transmitted == "offline"); rx(m, "\r\nOK\r\n");
        assert(command(m) == "AT+CMQTTCONNECT=0,\"tcp://broker.example.com:8883\",60,1,\"esp32\",\"test-secret\"\r");
        assert(std::string(m.command_) == "AT+CMQTTCONNECT=0,\"tcp://broker.example.com:8883\",60,1,<redacted>"); // Logs never carry the password.
        if (!finish_connect) return;
        rx(m, "OK\r\n+CMQTTCONNECT: 1,0\r\n"); assert(!m.mqttSnapshot().connected);
        rx(m, "+CMQTTCONNECT: 0,0\r\n"); assert(m.mqttSnapshot().connected);
    }
    static std::string publish(ModemManager& m, uint32_t now, unsigned qos, bool retain) {
        assert(command(m, now).find("AT+CMQTTTOPIC=0,") == 0);
        rx(m, "> \r\nOK\r\n", now);
        assert(command(m, now).find("AT+CMQTTPAYLOAD=0,") == 0);
        transmitted.clear(); rx(m, ">", now);
        const std::string bytes = transmitted;
        rx(m, "\r\nOK\r\n", now);
        const std::string expected = "AT+CMQTTPUB=0," + std::to_string(qos) + ",60," + std::to_string(retain) + "\r";
        assert(command(m, now) == expected);
        rx(m, "+CMQTTPUB: 0,0\r\n", now); // URC before OK must also work.
        assert(m.active_ == Op::mqtt);
        rx(m, "OK\r\n", now);
        return bytes;
    }
    static void supplyBeforePublish() {
        ModemManager m; connect(m);
        m.signal_due_ms_ = m.operator_due_ms_ = m.supply_due_ms_ = m.module_temp_due_ms_ = UINT64_MAX;
        m.supply_before_publish_ = true; m.supply_read_for_attempts_ = UINT32_MAX;
        // The retained online status goes out first: its publish is also preceded by one reading.
        transmitted.clear(); m.tick(2100);
        assert(m.active_ == Op::supply_query && transmitted == "AT+CBC\r");
        rx(m, "+CBC: 3.911V\r\nOK\r\n", 100);
        assert(m.status_.modem_health.supply_mv == 3911);
        assert(m.supply_due_ms_ > 2100); // Timed poll postponed.
        transmitted.clear(); m.tick(2101);
        assert(m.active_ == Op::mqtt && transmitted.find("AT+CMQTTTOPIC=0,") == 0); // Publish starts only after the reading.
        rx(m, "> \r\nOK\r\n", 101);
        assert(command(m, 101).find("AT+CMQTTPAYLOAD=0,") == 0); // No AT is ever interleaved inside the transaction.
        rx(m, ">", 101); rx(m, "\r\nOK\r\n", 101);
        m.supply_before_publish_ = true;
        transmitted.clear(); m.tick(2102); assert(transmitted.find("AT+CMQTTPUB=0,") == 0);
        rx(m, "+CMQTTPUB: 0,0\r\n", 102); rx(m, "OK\r\n", 102);
        // Next queued message: a new reading precedes it, then the topic.
        telemetry_TelemetryEnvelopeV5 e = telemetry_TelemetryEnvelopeV5_init_zero;
        e.schema_version = 5; e.boot_id = 9; e.snapshot_id = 1; e.part_count = 1;
        PublishLedMetadata meta; meta.can_valid = true; meta.gnss_valid = true;
        assert(m.mqtt().publisher().telemetry(m.mqtt().config(), e, UINT64_MAX, meta));
        transmitted.clear(); m.tick(2000 + 102 + MqttConfig::publish_interval_ms + 1);
        assert(m.active_ == Op::supply_query && transmitted == "AT+CBC\r");
        // A failed reading never blocks the publish and is not a network failure.
        rx(m, "ERROR\r\n", 1000);
        assert(m.status_.modem_health.supply.attempt_status == mobile_QueryStatus_ERROR && m.status_.modem_health.supply_mv == 3911);
        transmitted.clear(); m.tick(2000 + 102 + MqttConfig::publish_interval_ms + 2);
        assert(m.active_ == Op::mqtt && transmitted.find("AT+CMQTTTOPIC=0,") == 0);
    }
    static void ledFinalResult() {
        ModemManager m; connect(m); publish(m, 0, 1, true);
        auto& led = StatusLedService::instance();
        led.onNetworkState(ModemState::online, ModemError::none, true);
        led.onMqttState(MqttState::connected);
        using O = StatusLedService::Overlay;
        assert(led.snapshot().temporary_overlay == O::NONE); // Online status is not telemetry.
        telemetry_TelemetryEnvelopeV5 e = telemetry_TelemetryEnvelopeV5_init_zero;
        e.schema_version = 5; e.boot_id = 9; e.snapshot_id = 1; e.part_count = 1;
        e.has_gps = true; e.gps.fix_valid = true;
        PublishLedMetadata meta; meta.can_valid = true; meta.gnss_valid = true;
        assert(m.mqtt().publisher().telemetry(m.mqtt().config(), e, UINT64_MAX, meta));
        assert(led.snapshot().temporary_overlay == O::NONE);
        assert(command(m, 100).find("AT+CMQTTTOPIC") == 0); rx(m, ">\r\nOK\r\n", 100);
        assert(command(m, 100).find("AT+CMQTTPAYLOAD") == 0); rx(m, ">\r\nOK\r\n", 100);
        assert(led.snapshot().temporary_overlay == O::NONE);
        assert(command(m, 100).find("AT+CMQTTPUB") == 0);
        rx(m, "OK\r\n+CMQTTPUB: 1,0\r\n", 100);
        assert(led.snapshot().temporary_overlay == O::NONE);
        rx(m, "+CMQTTPUB: 0,0\r\n", 100);
        assert(led.tick(2100) == 0x262626); led.tick(2220);
        ++e.snapshot_id;
        assert(m.mqtt().publisher().telemetry(m.mqtt().config(), e, UINT64_MAX, meta));
        assert(command(m, 300).find("AT+CMQTTTOPIC") == 0); rx(m, ">\r\nOK\r\n", 300);
        assert(command(m, 300).find("AT+CMQTTPAYLOAD") == 0); rx(m, ">\r\nOK\r\n", 300);
        assert(command(m, 300).find("AT+CMQTTPUB") == 0);
        rx(m, "OK\r\n+CMQTTPUB: 0,7\r\n", 300);
        assert(led.snapshot().temporary_overlay == O::NONE);
        rx(m, "+CMQTTPUB: 0,0\r\n", 301); // Stale positive after failed transaction.
        assert(led.snapshot().temporary_overlay == O::NONE);
    }
    static void v5Reconnect() {
        ModemManager m; connect(m); publish(m, 0, 1, true);
        telemetry_TelemetryEnvelopeV5 e = telemetry_TelemetryEnvelopeV5_init_zero;
        e.schema_version = 5; e.boot_id = 7; e.snapshot_id = 8; e.part_count = 2;
        e.snapshot_frame_count = 11;
        std::vector<telemetry_RawCanFrameV5> frames(1,telemetry_RawCanFrameV5_init_zero);
        frames[0].can_id=0x1ABCDEFF; frames[0].extended=true; frames[0].rtr=true;
        frames[0].dlc=8; frames[0].last_seen_uptime_ms=42;
        e.raw_frames.funcs.encode=hostEncodeCan; e.raw_frames.arg=&frames;
        e.uptime_ms = 77;
        assert(m.mqtt().publisher().telemetry(m.mqtt().config(), e, 42));
        MqttMessage frozen; assert(m.mqtt().publisher().peek(frozen));
        // Loss while TOPIC is in flight must retain the exact encoded v5 bytes.
        assert(command(m, 100).find("AT+CMQTTTOPIC") == 0);
        rx(m, "+CMQTTCONNLOST: 0,26\r\n", 101);
        rx(m, "ERROR\r\n", 102);
        MqttMessage retry; assert(m.mqtt().publisher().peek(retry));
        assert(frozen.id == retry.id && frozen.length == retry.length &&
               !memcmp(frozen.payload, retry.payload, frozen.length));
        // Drive the existing reconnect state machine (same UART owner).
        uint32_t now = 1000;
        for (unsigned i = 0; i < 40 && !m.mqttSnapshot().connected; ++i, now += 100) {
            const auto cmd = command(m, now);
            if (cmd.empty()) continue;
            if (cmd.find("WILLTOPIC") != std::string::npos || cmd.find("WILLMSG") != std::string::npos)
                rx(m, ">", now);
            if (cmd.find("AT+CMQTTDISC") == 0 || cmd.find("AT+CMQTTREL") == 0 || cmd.find("AT+CMQTTSTOP") == 0)
                rx(m, "ERROR\r\n", now);
            else if (cmd.find("AT+CMQTTSTART") == 0) rx(m, "OK\r\n+CMQTTSTART: 0\r\n", now);
            else if (cmd.find("AT+CMQTTCONNECT") == 0) rx(m, "OK\r\n+CMQTTCONNECT: 0,0\r\n", now);
            else rx(m, "OK\r\n", now);
        }
        assert(m.mqttSnapshot().connected);
        assert(publish(m, now + 100, 1, true) == "online");
        const auto bytes = publish(m, now + 200, 0, false);
        assert(bytes == std::string(reinterpret_cast<const char*>(frozen.payload), frozen.length));
        const auto decoded = decodeV5(reinterpret_cast<const uint8_t*>(bytes.data()),bytes.size());
        assert(decoded.envelope.snapshot_id==8 && decoded.frames[0].extended && decoded.frames[0].rtr);
        const auto metrics=m.mqttSnapshot();
        assert(metrics.mqtt_can_age_observed && metrics.mqtt_modem_ack_oldest_can_age_ms==metrics.mqtt_last_publish_uptime_ms-42);
        assert(metrics.mqtt_queue_age_ms==metrics.mqtt_last_publish_uptime_ms-77);
    }
    static void maximumBinaryPayload() {
        ModemManager m; connect(m); publish(m,0,1,true);
        std::vector<uint8_t> data(4096); for(size_t i=0;i<data.size();++i) data[i]=i;
        assert(m.mqtt().publisher().radio(m.mqtt().config(),data.data(),data.size(),77));
        const auto wire=publish(m,100,1,false);
        assert(wire==std::string(reinterpret_cast<const char*>(data.data()),4096));
        assert(m.mqttSnapshot().mqtt_last_payload_bytes==4096);
    }
    static void integration() {
        ModemManager m; connect(m);
        assert(publish(m, 0, 1, true) == "online");
        const uint8_t data[] = {0, 0x1a, 0xff, '\r', '\n', 0};
        auto& service = m.mqtt();
        const auto payload_frees = host_heap::frees(MALLOC_CAP_SPIRAM);
        const auto payload_blocks = host_heap::liveBlocks(MALLOC_CAP_SPIRAM);
        assert(service.publisher().radio(service.config(), data, sizeof(data), 42));
        assert(host_heap::liveBlocks(MALLOC_CAP_SPIRAM) == payload_blocks + 1);
        assert(command(m, 99).empty()); // Drain pacing leaves room for GNSS.
        assert(publish(m, 100, 1, false) == std::string(reinterpret_cast<const char*>(data), sizeof(data)));
        assert(service.publisher().metrics().size == 0);
        assert(host_heap::liveBlocks(MALLOC_CAP_SPIRAM) == payload_blocks);
        assert(host_heap::frees(MALLOC_CAP_SPIRAM) == payload_frees + 1);
        assert(m.mqttSnapshot().mqtt_queue_payload_bytes == 0 && m.mqttSnapshot().mqtt_queue_psram_bytes == 0);
        assert(m.mqttSnapshot().mqtt_publish_successes == 2);
        assert(m.mqttSnapshot().mqtt_publish_observed && m.mqttSnapshot().mqtt_last_publish_uptime_ms == 2100);
        // An unrelated MQTT result cannot complete a GNSS/network command.
        m.send(Op::health_net, "AT+NETOPEN?", "+NETOPEN:", 5000, 2200);
        rx(m, "+CMQTTPUB: 0,0\r\n+CMQTTCONNECT: 0,0\r\n", 200);
        assert(m.active_ == Op::health_net && !m.response_seen_);
        rx(m, "+NETOPEN: 1\r\nOK\r\n", 200);
        rx(m, "+CMQTTCONNLOST: 0,26\r\n", 201);
        assert(m.mqttSnapshot().state == MqttState::reconnect_wait);
        assert(m.status_.state == ModemState::online && m.status_.data_service_ready);
        assert(m.status_.radio_restart_count == 0 && m.status_.modem_recovery_count == 0);
    }
    static void drivingQos0Offline() {
        ModemManager m;connect(m);publish(m,0,1,true);
        auto& queue=m.mqtt().publisher();const char* topic="wavecar/v1/devices/test/driving/events";
        const uint8_t payload[]={0,0xff,3,0};
        assert(queue.drivingEvent(topic,payload,sizeof(payload),1,77,true));
        MqttMessage frozen;assert(queue.peek(frozen));
        assert(command(m,100).find("AT+CMQTTTOPIC") == 0);rx(m,">\r\nOK\r\n",100);
        assert(command(m,100)=="AT+CMQTTPAYLOAD=0,4\r");rx(m,">\r\nOK\r\n",100);
        assert(command(m,100)=="AT+CMQTTPUB=0,0,60,0\r");
        rx(m,"QCRDY\r\n",101);m.tick(2101);rx(m,"OK\r\n+CMQTTPUB: 0,0\r\n",102);
        assert(queue.metrics().event_packets==1 && queue.metrics().event_failures==1);
        // New events are accepted while LTE/MQTT is absent, with immutable original payloads.
        for(unsigned i=0;i<5;++i)assert(queue.drivingEvent(topic,payload,sizeof(payload),i+2,80+i));
        assert(queue.metrics().event_packets==6);
        m.mqtt().tick(2200,false);assert(!m.mqtt().next(100000)); // No busy reconnect/publish loop offline.
        MqttMessage retry;assert(queue.peek(retry)&&retry.id==frozen.id && retry.qos==0);
        assert(!memcmp(retry.payload,frozen.payload,frozen.length));
        // A fresh service connection uses the existing AT owner and retires QoS0 only on final result.
        ModemManager online;connect(online);publish(online,0,1,true);
        auto& live=online.mqtt().publisher();assert(live.drivingEvent(topic,payload,sizeof(payload),1,77,true));
        assert(command(online,100).find("AT+CMQTTTOPIC")==0);rx(online,">\r\nOK\r\n",100);
        assert(command(online,100)=="AT+CMQTTPAYLOAD=0,4\r");rx(online,">\r\nOK\r\n",100);
        assert(command(online,100)=="AT+CMQTTPUB=0,0,60,0\r");
        rx(online,"OK\r\n",100);assert(live.metrics().event_packets==1);
        rx(online,"+CMQTTPUB: 0,0\r\n",100);assert(live.metrics().event_packets==0 && live.metrics().event_confirmed==1);
    }
    static void networkLossAndReturn() {
        ModemManager m; connect(m); publish(m, 0, 1, true);
        const uint8_t payload[] = {0, 3, 0, 4};
        assert(m.mqtt().publisher().radio(m.mqtt().config(), payload, sizeof(payload), 77));
        MqttMessage frozen; assert(m.mqtt().publisher().peek(frozen));
        rx(m, "+CEREG: 2\r\n+NETCLOSE: 0\r\n", 100);
        assert(m.status_.state == ModemState::network_wait);
        assert(m.mqttSnapshot().state == MqttState::waiting_network && !m.mqttSnapshot().network_ready);
        assert(command(m, 100) == "AT+CEREG?\r");
        rx(m, "+CEREG: 2,2\r\nOK\r\n", 101);
        rx(m, "+CEREG: 1\r\n", 102);
        assert(m.status_.state == ModemState::packet_wait);
        assert(command(m, 102) == "AT+CGATT?\r" && !m.mqttSnapshot().network_ready);
        rx(m, "+CGATT: 1\r\nOK\r\n", 103);
        assert(m.status_.state == ModemState::data_open);
        assert(command(m, 103) == "AT+NETOPEN?\r" && !m.mqttSnapshot().network_ready);
        rx(m, "+NETOPEN: 1\r\nOK\r\n", 104);
        assert(m.status_.state == ModemState::online && m.status_.isDataReadyInvariant());
        assert(command(m, 104).empty() && m.mqttSnapshot().network_ready);
        assert(command(m, 2103).empty());
        assert(command(m, 2104) == "ATE0\r"); // Reconnection starts after the unchanged 2000 ms window.
        MqttMessage retry; assert(m.mqtt().publisher().peek(retry));
        assert(retry.id == frozen.id && retry.created_uptime_ms == 77);
        assert(retry.length == sizeof(payload) && !memcmp(retry.payload, payload, sizeof(payload)));
    }
    static void interrupted() {
        for (const char* event : {"QCRDY\r\n", "+CIPEVENT: NETWORK CLOSED\r\n", "+CEREG: 0\r\n", "+SIMCARD: NOT AVAILABLE\r\n"}) {
            ModemManager m; connect(m); publish(m, 0, 1, true);
            const uint8_t data[] = {0, 1, 2};
            m.mqtt().publisher().radio(m.mqtt().config(), data, sizeof(data), 77);
            assert(command(m, 100).find("AT+CMQTTTOPIC") == 0); rx(m, ">\r\nOK\r\n", 100);
            assert(command(m, 100) == "AT+CMQTTPAYLOAD=0,3\r");
            rx(m, ">\r\nOK\r\n", 100);
            assert(command(m, 100) == "AT+CMQTTPUB=0,1,60,0\r");
            rx(m, event, 101); m.tick(2101);
            rx(m, "OK\r\n+CMQTTPUB: 0,0\r\n", 102);
            assert(!m.mqttSnapshot().connected);
            assert(m.mqttSnapshot().mqtt_publish_attempts == 2 && m.mqttSnapshot().mqtt_publish_failures == 1);
            assert(m.mqtt().publisher().metrics().size == 1);
            assert(m.mqttSnapshot().state == MqttState::waiting_network);
            assert(m.mqttSnapshot().mqtt_publish_successes == 1 && m.mqttSnapshot().mqtt_last_publish_uptime_ms == 2000);
            m.mqtt().tick(2200, true);
            assert(!m.mqtt().next(4199));
            assert(m.mqtt().next(4200)); // Restart only after a fresh stabilization window.
        }
    }
    static void timeoutDoesNotRecoverLte() {
        ModemManager m; connect(m); publish(m, 0, 1, true);
        m.mqtt().publisher().status(m.mqtt().config(), "test", 0);
        command(m, 100); rx(m, ">\r\nOK\r\n", 100);
        command(m, 100); rx(m, ">\r\nOK\r\n", 100);
        command(m, 100); rx(m, "OK\r\n", 100);
        assert(m.active_ == Op::mqtt);
        m.finish(false, true, 67100, true);
        assert(!m.sync_needed_ && m.quarantine_ && m.status_.data_service_ready);
        assert(m.mqttSnapshot().mqtt_publish_attempts == 2 && m.mqttSnapshot().mqtt_publish_failures == 1);
        assert(m.mqtt().publisher().metrics().size == 1);
    }
    // Log 2026-11-04: a corrupted byte while awaiting the prompt left the modem in input
    // mode; DISC and REL were swallowed as data (70 s lost) and STOP/START answered ERROR.
    static void abortedPromptReleasesModemInput() {
        ModemManager m; connect(m);
        const size_t announced = strlen(m.mqtt().config().status);
        assert(command(m, 100).find("AT+CMQTTTOPIC=0,") == 0);
        log_output.clear();
        rx(m, std::string("AB\x01\r\n", 5), 100);
        assert(m.active_ == Op::none && m.quarantine_ && m.mqtt_input_owed_ == announced);
        assert(logCount("byte=0x01 prefix_len=2 prefix=\"AB\" next=0D 0A  cmd=AT+CMQTTTOPIC") == 1);
        auto history = diagnostics::History::instance().snapshot();
        assert(history.entries[history.count - 1].result == diagnostics::AtResult::corrupted);
        assert(command(m, 2099).empty()); // Nothing is written during the quarantine.
        assert(command(m, 2100) == std::string(announced, 'X') + "\r");
        assert(m.quarantine_ && !m.mqtt_input_owed_);
        rx(m, "OK\r\n", 2200);            // The late answer stays orphan.
        assert(m.active_ == Op::none);
        assert(command(m, 2699).empty());
        assert(command(m, 2700) == "AT+CMQTTDISC=0,60\r"); // Only now, and answered normally.
        rx(m, "OK\r\n+CMQTTDISC: 0,0\r\n", 2700);
        assert(m.active_ == Op::none && command(m, 2700) == "AT+CMQTTREL=0\r");
    }
    static void silentPromptTimeoutReleasesModemInput() {
        ModemManager m; connect(m);
        const size_t announced = strlen(m.mqtt().config().status);
        assert(command(m, 100).find("AT+CMQTTTOPIC=0,") == 0);
        m.finish(false, true, 5100, true);
        assert(m.mqtt_input_owed_ == announced);
        auto history = diagnostics::History::instance().snapshot();
        assert(history.entries[history.count - 1].result == diagnostics::AtResult::timeout);
    }
    static void noReleaseWhenModemIsNotWaiting() {
        { // Input already written: the modem owes the answer, not the firmware.
            ModemManager m; connect(m);
            assert(command(m, 100).find("AT+CMQTTTOPIC=0,") == 0);
            rx(m, ">", 100); rx(m, "\x01\r\n", 100);
            assert(m.quarantine_ && !m.mqtt_input_owed_);
        }
        { // ERROR is terminal: the modem never entered input mode.
            ModemManager m; connect(m);
            assert(command(m, 100).find("AT+CMQTTTOPIC=0,") == 0);
            rx(m, "ERROR\r\n", 100);
            assert(!m.mqtt_input_owed_ && !m.quarantine_);
        }
        { // No input announced at all.
            ModemManager m; connect(m); publish(m, 0, 1, true);
            m.mqtt().publisher().status(m.mqtt().config(), "test", 0);
            command(m, 100); rx(m, ">\r\nOK\r\n", 100);
            command(m, 100); rx(m, ">\r\nOK\r\n", 100);
            assert(command(m, 100).find("AT+CMQTTPUB") == 0);
            rx(m, "\x01\r\n", 100);
            assert(m.quarantine_ && !m.mqtt_input_owed_);
        }
        { // A restarted modem no longer waits for anything.
            ModemManager m; connect(m);
            assert(command(m, 100).find("AT+CMQTTTOPIC=0,") == 0);
            rx(m, "\x01\r\n", 100);
            assert(m.mqtt_input_owed_);
            rx(m, "QCRDY\r\n", 110);
            assert(!m.mqtt_input_owed_ && !m.quarantine_);
        }
    }
    static void qcrdyDuringConnect() {
        ModemManager m; connect(m, false);
        rx(m, "QCRDY\r\nOK\r\n+CMQTTCONNECT: 0,0\r\n", 10);
        assert(m.active_ == Op::none && !m.mqttSnapshot().connected);
        assert(m.qcrdy_pending_ && m.mqttSnapshot().state == MqttState::waiting_network);
    }
    static void prioritiesAndGnss() {
        ModemManager m; connect(m); publish(m, 0, 1, true);
        m.gnss_service_.start();
        std::vector<uint8_t> large(4096,0x1a);
        assert(m.mqtt().publisher().radio(m.mqtt().config(),large.data(),large.size(),1));
        m.next_ = Op::health_reg; m.next_due_ = 3600;
        assert(command(m, 1600) == "AT+CEREG?\r");
        rx(m, "+CEREG: 2,5\r\nOK\r\n", 1600);
        assert(command(m, 1600) == "AT+CGATT?\r");
        rx(m, "+CGATT: 1\r\nOK\r\n", 1600);
        assert(command(m, 1600) == "AT+NETOPEN?\r");
        rx(m, "+NETOPEN: 1\r\nOK\r\n", 1600);
        assert(publish(m,1600,1,false)==std::string(4096,0x1a));
        assert(command(m, 1601) == "AT+CGNSSPWR?\r"); // Cooldown gives GNSS access.
        rx(m, "+CMQTTPUB: 0,0\r\n", 1601); assert(m.active_ == Op::gnss_power);
        rx(m, "+CGNSSPWR: 1\r\nOK\r\n", 1601); assert(m.active_ == Op::none);
    }
    static void stabilizationDoesNotBlockNetworkOrGnss() {
        ModemManager m; transmitted.clear(); ready(m, false);
        m.gnss_service_.start();
        m.tick(1500);
        assert(m.active_ == Op::gnss_power && transmitted == "AT+CGNSSPWR?\r");
        m.line("+CGNSSPWR: 1", 1501); m.line("OK", 1501);
        transmitted.clear(); m.next_due_ = 1501; m.tick(1501);
        assert(m.active_ == Op::health_reg && transmitted == "AT+CEREG?\r");
    }
};

static void stabilizationWindow() {
    MqttService s; uint8_t mac[6]{}; s.begin(mac);
    s.tick(100, true);
    assert(!s.next(100) && !s.next(2099));
    s.tick(2099, false); assert(!s.next(2100)); // Cancel the original deadline.
    s.tick(3000, true);
    assert(!s.next(4999));
    assert(!strcmp(s.next(5000)->text, "ATE0"));
    s.complete(true, false, 5000);
    assert(!strcmp(s.next(5000)->text, "AT+CMQTTDISC=0,60"));
    MqttService wrap; wrap.begin(mac); wrap.tick(UINT32_MAX - 999, true);
    assert(!wrap.next(999));
    assert(wrap.next(1000)); // The same 2000 ms delay across clock wrap.
}

static void driveToConnect(MqttService& s, uint32_t now) {
    s.tick(now, true);
    for (unsigned i = 0; i < 40; ++i) {
        const auto* c = s.next(now); assert(c);
        const std::string text = c->text;
        if (text.find("AT+CMQTTCONNECT=0,") == 0) return;
        if (text=="AT+CMQTTPAYLOAD=?") s.onUrc("+CMQTTPAYLOAD: (0-1),(1-4096)",now);
        if (text == "AT+CMQTTSTART") s.onUrc("+CMQTTSTART: 0", now);
        if (text == "AT+CMQTTSTOP") s.onUrc("+CMQTTSTOP: 0", now);
        if (text.find("AT+CMQTTDISC=0,") == 0) s.onUrc("+CMQTTDISC: 0,0", now);
        s.complete(true, false, now);
    }
    assert(false);
}
static void finishConnect(MqttService& s, uint32_t now) {
    driveToConnect(s, now);
    s.onUrc("+CMQTTCONNECT: 0,0", now); s.complete(true, false, now);
    assert(s.snapshot().connected);
}
static void publishQueuedOrOnline(MqttService& s, uint32_t now) {
    s.tick(now, true);
    const char* prefixes[] = {"AT+CMQTTTOPIC=", "AT+CMQTTPAYLOAD=", "AT+CMQTTPUB="};
    for (const auto* prefix : prefixes) {
        const auto* c = s.next(now); assert(c);
        assert(std::string(c->text).find(prefix) == 0);
        if (s.asynchronous()) s.onUrc("+CMQTTPUB: 0,0", now);
        s.complete(true, false, now);
    }
}
static void payloadCapabilityAndLimits() {
    const char* replies[] = {"+CMQTTPAYLOAD: (0-1),(1-512)", "+CMQTTPAYLOAD: (0-1),(1-4096)",
                            "+CMQTTPAYLOAD: (0-1),(1-8192)", "+CMQTTPAYLOAD: (1-1),(1-4096)",
                            "+CMQTTPAYLOAD: (0-1),(0-4096)", "+CMQTTPAYLOAD: malformed", "", "ERROR", "TIMEOUT", "+CMQTTPAYLOAD: (0-1),(1-4294971392)"};
    for (unsigned test=0;test<10;++test) {
        MqttService s; uint8_t mac[6]{}; s.begin(mac); s.tick(0,true);
        assert(s.publisher().payloadLimit()==1203 && !s.snapshot().mqtt_payload_limit_verified);
        for(unsigned step=0;step<20;++step) {
            const auto* c=s.next(2000); assert(c);
            if (!strcmp(c->text,"AT+CMQTTPAYLOAD=?")) {
                if (*replies[test] && test!=7 && test!=8) s.onUrc(replies[test],2000);
                s.complete(test!=7 && test!=8,test==8,2001);
                const bool valid=test<3;
                assert(s.snapshot().mqtt_payload_limit_verified==valid);
                assert(s.publisher().payloadLimit()==(test==0?512u:valid?4096u:1203u));
                assert(s.snapshot().mqtt_payload_probe_failures==(valid?0u:1u));
                assert(std::string(s.next(2002)->text).find("AT+CMQTTWILLTOPIC=")==0);
                break;
            }
            if(s.asynchronous()) {
                if(!strcmp(c->text,"AT+CMQTTSTART")) s.onUrc("+CMQTTSTART: 0",2000);
                else if(!strcmp(c->text,"AT+CMQTTSTOP")) s.onUrc("+CMQTTSTOP: 0",2000);
                else s.onUrc("+CMQTTDISC: 0,0",2000);
            }
            s.complete(true,false,2000); assert(step<19);
        }
    }
    MqttService s; uint8_t mac[6]{}; s.begin(mac); s.tick(0,true); finishConnect(s,2000);
    publishQueuedOrOnline(s,2000);
    std::vector<uint8_t> bytes(4096); for(size_t i=0;i<bytes.size();++i) bytes[i]=i;
    assert(s.publisher().radio(s.config(),bytes.data(),bytes.size(),2000));
    MqttMessage frozen; assert(s.publisher().peek(frozen));
    s.invalidate(2100,true);
    assert(s.publisher().payloadLimit()==1203 && !s.snapshot().mqtt_payload_limit_verified);
    MqttMessage still; assert(s.publisher().peek(still) && still.id==frozen.id && !memcmp(still.payload,frozen.payload,4096));
    s.tick(2101,true); finishConnect(s,4101); publishQueuedOrOnline(s,4101);
    assert(s.publisher().payloadLimit()==4096);
    publishQueuedOrOnline(s,4201); assert(s.publisher().metrics().size==0);
    assert(s.publisher().radio(s.config(),bytes.data(),4096,4300));
    s.publisher().setPayloadLimit(512); // Equivalent to a later confirmed lower firmware capability.
    assert(!s.next(4401)); assert(s.snapshot().mqtt_oversize_dropped==1 && s.publisher().metrics().size==0);
}
static void publishMetrics() {
    MqttService s; uint8_t mac[6]{}; s.begin(mac);
    assert(s.publisher().status(s.config(), "offline enqueue", 10));
    assert(s.snapshot().mqtt_publish_attempts == 0);
    s.tick(0, true); finishConnect(s, 2000);
    assert(s.next(2010));
    assert(s.snapshot().mqtt_publish_attempts == 1);
    s.complete(true, false, 2020);
    assert(s.next(2030)); s.inputWritten(5000); s.complete(true, false, 2040);
    assert(s.next(2050)); s.onUrc("+CMQTTPUB: 0,0", 2060); s.complete(true, false, 2070);
    assert(s.snapshot().mqtt_last_publish_uptime_ms == 2070);
    assert(s.snapshot().mqtt_last_publish_latency_ms == 60);
    assert(s.snapshot().mqtt_payload_input_ms==10 && s.snapshot().mqtt_pub_result_ms==10);
    assert(s.snapshot().mqtt_payload_uart_us==5000);
    assert(s.snapshot().mqtt_publish_failures == 0);
    assert(s.next(2170)); assert(s.snapshot().mqtt_publish_attempts == 2);
    s.complete(false, false, 2180);
    assert(s.snapshot().mqtt_publish_failures == 1);
    assert(s.snapshot().mqtt_last_publish_uptime_ms == 2070 && s.snapshot().mqtt_last_publish_latency_ms == 60);
}
static void backlogDrainDiagnostics() {
    const uint8_t mac[6]{}, bytes[] = {0x00, 0xff, 0x00};
    for (unsigned queued : {0U, 1U}) {
        log_output.clear(); MqttService s; s.begin(mac); s.tick(0, true);
        if (queued) assert(s.publisher().radio(s.config(), bytes, sizeof(bytes), 0));
        finishConnect(s, 2000); publishQueuedOrOnline(s, 2000);
        if (queued) publishQueuedOrOnline(s, 2100);
        assert(!s.snapshot().mqtt_backlog_draining && s.snapshot().mqtt_backlog_drain_count == 0);
        assert(logCount("backlog drain") == 0);
    }
    log_output.clear();
    MqttService s; s.begin(mac); s.tick(0, true);
    finishConnect(s, 2000); publishQueuedOrOnline(s, 2000);
    s.invalidate(3000);
    for (unsigned i = 0; i < 50; ++i) assert(s.publisher().radio(s.config(), bytes, sizeof(bytes), 3000 + i));
    s.tick(4000, true); finishConnect(s, 6000);
    auto snapshot = s.snapshot();
    assert(snapshot.mqtt_backlog_draining && snapshot.mqtt_backlog_drain_count == 1);
    assert(snapshot.mqtt_backlog_drain_start_ms == 6000 && snapshot.mqtt_backlog_drain_initial_messages == 50);
    assert(snapshot.mqtt_backlog_drain_drained_messages == 0 && snapshot.mqtt_backlog_drain_remaining_messages == 50);
    assert(logCount("backlog drain started queued=50") == 1);
    publishQueuedOrOnline(s, 6000); // Retained online is not backlog or live telemetry.
    assert(s.snapshot().mqtt_backlog_drain_total_published == 0);
    publishQueuedOrOnline(s, 6100);
    for (unsigned i = 0; i < 5; ++i) assert(s.publisher().radio(s.config(), bytes, sizeof(bytes), 1));
    // Deliberately old producer timestamps: membership must follow enqueue IDs.
    for (uint32_t t = 6101; t < 11000; ++t) s.tick(t, true);
    snapshot = s.snapshot();
    assert(snapshot.mqtt_backlog_drain_initial_messages == 50 && snapshot.mqtt_backlog_drain_live_messages == 5);
    assert(snapshot.mqtt_backlog_drain_remaining_messages == 49 && snapshot.mqtt_queue_size == 54);
    assert(logCount("backlog drain progress") == 0);
    s.tick(11000, true);
    assert(logCount("backlog drain progress remaining=49 drained=1 rate_hz=0.200") == 1);
    for (unsigned i = 1; i < 50; ++i) publishQueuedOrOnline(s, 11100 + (i - 1) * 100);
    snapshot = s.snapshot();
    assert(!snapshot.mqtt_backlog_draining && snapshot.mqtt_queue_size == 5);
    assert(snapshot.mqtt_backlog_drain_remaining_messages == 0 && snapshot.mqtt_last_drain_messages == 50);
    assert(snapshot.mqtt_last_drain_duration_ms == 9900 && snapshot.mqtt_backlog_drain_drained_messages == 50);
    assert(snapshot.mqtt_backlog_drain_live_messages == 5 && snapshot.mqtt_backlog_drain_total_published == 50);
    assert(logCount("backlog drain completed initial=50 drained=50 live_during_drain=5 duration_ms=9900") == 1);
    assert(logCount("backlog drain progress") == 1 && logCount("backlog drain") == 3);
    for (unsigned i = 0; i < 5; ++i) publishQueuedOrOnline(s, 16000 + i * 100);
    assert(s.snapshot().mqtt_queue_size == 0 && logCount("backlog drain") == 3);
    for (uint32_t t = 17000; t <= 41000; t += 1000) {
        assert(s.publisher().radio(s.config(), bytes, sizeof(bytes), t));
        publishQueuedOrOnline(s, t);
        assert(!s.snapshot().mqtt_backlog_draining && s.snapshot().mqtt_backlog_drain_count == 1);
    }
    assert(logCount("backlog drain") == 3); // Normal live 1 Hz publishes never start episodes.
    s.invalidate(42000);
    for (unsigned i = 0; i < 2; ++i) assert(s.publisher().radio(s.config(), bytes, sizeof(bytes), 42000));
    s.tick(43000, true); finishConnect(s, 45000); publishQueuedOrOnline(s, 45000);
    publishQueuedOrOnline(s, 45100);
    assert(s.snapshot().mqtt_backlog_draining && s.snapshot().mqtt_backlog_drain_count == 2);
    assert(s.snapshot().mqtt_backlog_drain_initial_messages == 2 && s.snapshot().mqtt_last_drain_messages == 50);
    publishQueuedOrOnline(s, 45200);
    assert(s.snapshot().mqtt_last_drain_messages == 2 && s.snapshot().mqtt_last_drain_duration_ms == 200);
    assert(logCount("backlog drain started") == 2 && logCount("backlog drain completed") == 2);
}
static void backlogPauseAndClockWrap() {
    log_output.clear();
    MqttService s; const uint8_t mac[6]{}; s.begin(mac); s.tick(0, true);
    assert(s.publisher().status(s.config(), "one", 0));
    assert(s.publisher().status(s.config(), "two", 0));
    finishConnect(s, 2000); publishQueuedOrOnline(s, 2000);
    s.tick(2100, true); assert(s.next(2100));
    s.complete(false, false, 2100);
    assert(!s.snapshot().mqtt_backlog_draining && s.snapshot().mqtt_backlog_drain_drained_messages == 0);
    assert(s.snapshot().mqtt_queue_size == 2 && logCount("backlog drain completed") == 0);
    assert(s.publisher().status(s.config(), "new while disconnected", 3000));
    for (uint32_t now = 2101; now < 10000; ++now) s.tick(now, true);
    assert(logCount("backlog drain progress") == 0);
    finishConnect(s, 10000); publishQueuedOrOnline(s, 10000);
    publishQueuedOrOnline(s, 10100); publishQueuedOrOnline(s, 10200);
    assert(s.snapshot().mqtt_backlog_drain_count == 1 && s.snapshot().mqtt_last_drain_messages == 2);
    assert(s.snapshot().mqtt_last_drain_duration_ms == 8200 && s.snapshot().mqtt_queue_size == 1);
    assert(s.snapshot().mqtt_backlog_drain_initial_messages == 2 && s.snapshot().mqtt_backlog_drain_live_messages == 1);
    assert(logCount("backlog drain started") == 1 && logCount("backlog drain completed") == 1);

    log_output.clear();
    MqttService wrap; wrap.begin(mac); wrap.tick(UINT32_MAX - 3999, true);
    assert(wrap.publisher().status(wrap.config(), "wrap one", 0));
    assert(wrap.publisher().status(wrap.config(), "wrap two", 0));
    finishConnect(wrap, UINT32_MAX - 1999); publishQueuedOrOnline(wrap, UINT32_MAX - 1999);
    publishQueuedOrOnline(wrap, UINT32_MAX - 999);
    wrap.tick(UINT32_MAX - 99, true); assert(wrap.next(UINT32_MAX - 99));
    wrap.complete(true, false, UINT32_MAX - 99);
    wrap.tick(100, true); assert(wrap.next(100)); wrap.complete(true, false, 100);
    assert(wrap.next(100)); wrap.onUrc("+CMQTTPUB: 0,0", 100); wrap.complete(true, false, 100);
    assert(wrap.snapshot().mqtt_backlog_drain_start_ms == UINT32_MAX - 1999ULL);
    assert(wrap.snapshot().mqtt_last_drain_duration_ms == 2100 && wrap.snapshot().mqtt_last_drain_messages == 2);
}
static void backlogDroppedEntries() {
    log_output.clear(); MqttService s; const uint8_t mac[6]{}; s.begin(mac); s.tick(0, true);
    assert(s.publisher().status(s.config(), "initial one", 0));
    assert(s.publisher().status(s.config(), "initial two", 0));
    finishConnect(s, 2000); publishQueuedOrOnline(s, 2000);
    s.tick(2100, true); assert(s.next(2100)); s.complete(true, false, 2100);
    // DROP OLDEST removes both initial queue entries; the first in-flight copy is still publishable.
    for (unsigned i = 0; i < 200; ++i) assert(s.publisher().status(s.config(), "live", 0));
    s.tick(2101, true);
    assert(s.snapshot().mqtt_backlog_draining && s.snapshot().mqtt_backlog_drain_remaining_messages == 1);
    assert(s.next(2101)); s.complete(true, false, 2101);
    assert(s.next(2101)); s.onUrc("+CMQTTPUB: 0,0", 2101); s.complete(true, false, 2101);
    assert(!s.snapshot().mqtt_backlog_draining && s.snapshot().mqtt_queue_size == 200);
    assert(s.snapshot().mqtt_backlog_drain_drained_messages == 1 && s.snapshot().mqtt_backlog_drain_dropped_messages == 1);
    assert(s.snapshot().mqtt_backlog_drain_live_messages == 200 && s.snapshot().mqtt_last_drain_messages == 1);
    assert(logCount("backlog drain completed initial=2 drained=1") == 1);
}
static void diagnosticPublishClockWrap() {
    MqttService s; uint8_t mac[6]{}; s.begin(mac);
    s.tick(UINT32_MAX - 3999, true);
    const uint32_t before_wrap = UINT32_MAX - 1999;
    driveToConnect(s, before_wrap);
    s.onUrc("+CMQTTCONNECT: 0,0", before_wrap); s.complete(true, false, before_wrap);
    auto publish = [&](uint32_t now) {
        for (unsigned step = 0; step < 3; ++step) {
            const auto* command = s.next(now); assert(command);
            if (s.asynchronous()) s.onUrc("+CMQTTPUB: 0,0", now);
            s.complete(true, false, now);
        }
    };
    publish(before_wrap);
    assert(s.snapshot().mqtt_last_publish_uptime_ms == before_wrap);
    s.tick(1000, true); s.publisher().status(s.config(), "test", 0);
    publish(1000);
    assert(s.snapshot().mqtt_publish_successes == 2 && s.snapshot().mqtt_publish_observed);
    assert(s.snapshot().mqtt_last_publish_uptime_ms == static_cast<uint64_t>(UINT32_MAX) + 1001);
}
static void reconnectFailures() {
    MqttService s; uint8_t mac[6]{}; s.begin(mac);
    s.tick(0, true);
    uint32_t now = 2000;
    const unsigned delays[] = {0, 2000, 5000, 10000, 30000, 30000};
    const int errors[] = {3, 25, 17, 29, 3, 25}; // Broker unreachable, DNS, timeout, refused.
    for (unsigned i = 0; i < 6; ++i) {
        driveToConnect(s, now);
        char urc[48]; snprintf(urc, sizeof(urc), "+CMQTTCONNECT: 0,%d", errors[i]);
        s.onUrc(urc, now); s.complete(true, false, now);
        assert(s.snapshot().mqtt_last_error == errors[i]);
        assert(s.snapshot().mqtt_reconnect_delay_ms == delays[i]);
        assert(s.snapshot().state == MqttState::reconnect_wait);
        if (delays[i]) assert(!s.next(now + delays[i] - 1));
        now += delays[i];
    }
    driveToConnect(s, now); s.onUrc("+CMQTTCONNECT: 0,0", now); s.complete(true, false, now);
    assert(s.snapshot().connected && s.snapshot().mqtt_reconnect_delay_ms == 0);
    s.onUrc("+CMQTTCONNLOST: 0,26", now);
    assert(s.snapshot().mqtt_reconnect_delay_ms == 0);
    MqttService silent; silent.begin(mac); silent.tick(0, true);
    silent.next(2000); silent.complete(false, true, 7000);
    assert(silent.snapshot().state == MqttState::reconnect_wait);
}

static void queueAndFrozenProtobuf() {
    MqttConfig cfg; uint8_t mac[6]{}; cfg.initialize(mac);
    assert(!strcmp(cfg.device_id, "wc-000000000000"));
    MqttPublisher p;
    telemetry_TelemetryEnvelopeV4 e = telemetry_TelemetryEnvelopeV4_init_zero;
    e.schema_version = 4; e.uptime_ms = 12345; e.sequence_number = 88;
    e.has_gps = true; e.gps.fix_valid = true; e.gps.latitude = 45.0f;
    assert(p.telemetry(cfg, e));
    e.uptime_ms = 98765; e.gps.latitude = 0;
    MqttMessage original; assert(p.peek(original));
    auto stream = pb_istream_from_buffer(original.payload, original.length);
    telemetry_TelemetryEnvelopeV4 decoded = telemetry_TelemetryEnvelopeV4_init_zero;
    assert(pb_decode(&stream, telemetry_TelemetryEnvelopeV4_fields, &decoded));
    assert(decoded.uptime_ms == 12345 && decoded.gps.latitude == 45 && original.qos == 0 && !original.retain);
    for (unsigned i = 0; i < 200; ++i) assert(p.status(cfg, "test", i));
    assert(p.metrics().size == 200 && p.metrics().dropped == 1);
    MqttMessage next; assert(p.peek(next));
    p.acknowledge(original.id); // Old in-flight ACK cannot delete a newer message.
    assert(p.metrics().size == 200);
    p.acknowledge(next.id); assert(p.metrics().size == 199);
    // Producers and modem consumer may race without corrupting messages/queue accounting.
    std::thread producer([&] { for (unsigned i = 0; i < 1000; ++i) assert(p.status(cfg, "concurrent", i)); });
    for (unsigned i = 0; i < 1000; ++i) {
        MqttMessage item; if (p.peek(item)) p.acknowledge(item.id);
    }
    producer.join(); assert(p.metrics().size <= 200);
}
static void drivingSessionRetry() {
    MqttService service;const uint8_t mac[6]{};service.begin(mac);
    const uint8_t bytes[]={1,0,2};
    for(unsigned i=0;i<6;++i)assert(service.publisher().drivingEvent("wavecar/v1/devices/test/driving/events",bytes,sizeof(bytes),i+1,0,i==0));
    for(uint32_t t=0;t<60000;t+=1000){service.tick(t,false);assert(!service.next(t));}
    assert(service.publisher().metrics().event_packets==6);
    bool interrupted=false,returned=false;uint64_t first_id=0;
    uint32_t now=60000;
    for(unsigned iteration=0;iteration<1000 && service.publisher().metrics().event_confirmed<6;++iteration,now+=100){
        service.tick(now,true);const auto* command=service.next(now);if(!command)continue;
        const std::string text=command->text,prefix=command->result_prefix;
        if(text=="AT+CMQTTPUB=0,0,60,0"){
            MqttMessage message;assert(service.publisher().peek(message));
            if(!interrupted){
                interrupted=true;first_id=message.id;service.complete(false,true,now);
                for(unsigned n=0;n<20;++n){now+=1000;service.tick(now,false);assert(!service.next(now));}
                assert(service.publisher().metrics().event_packets==6);continue;
            }
            if(!returned){assert(message.id==first_id);returned=true;}
            assert(message.length==sizeof(bytes)&&!memcmp(message.payload,bytes,sizeof(bytes)));
        }
        if(text=="AT+CMQTTPAYLOAD=?")service.onUrc("+CMQTTPAYLOAD: (0-1),(1-1203)",now);
        if(!prefix.empty()){
            const std::string result=prefix+(prefix=="+CMQTTSTART:" || prefix=="+CMQTTSTOP:"?" 0":" 0,0");
            service.onUrc(result.c_str(),now);
        }
        service.complete(true,false,now);
    }
    const auto metrics=service.publisher().metrics();
    assert(interrupted && returned && metrics.event_packets==0 && metrics.event_confirmed==6 && metrics.event_failures==1);
}
static void queueMetricsSnapshot() {
    MqttService service; uint8_t mac[6]{}; service.begin(mac);
    const uint8_t bytes[] = {0, 1, 2, 0};
    assert(service.publisher().radio(service.config(), bytes, sizeof(bytes), 0));
    service.tick(0, false);
    auto snapshot = service.snapshot();
    assert(snapshot.mqtt_queue_size == 1 && snapshot.mqtt_queue_payload_bytes == sizeof(bytes));
    assert(snapshot.mqtt_queue_psram_bytes == service.publisher().metrics().psram_bytes);
    host_heap::failNext(MALLOC_CAP_SPIRAM);
    assert(!service.publisher().radio(service.config(), bytes, sizeof(bytes), 1));
    service.tick(1, false); snapshot = service.snapshot();
    assert(snapshot.mqtt_queue_alloc_failures == 1 && snapshot.mqtt_queue_rejected == 1);
    assert(snapshot.mqtt_queue_size == 1 && snapshot.state == MqttState::waiting_network);
    MqttMessage message; assert(service.publisher().peek(message));
    service.publisher().acknowledge(message.id);
    service.tick(2, false); snapshot = service.snapshot();
    assert(snapshot.mqtt_queue_size == 0 && snapshot.mqtt_queue_payload_bytes == 0 && snapshot.mqtt_queue_psram_bytes == 0);
}
int main() {
    drivingSessionRetry();
    ModemManagerTest::drivingQos0Offline();
    ModemManagerTest::supplyBeforePublish();
    ModemManagerTest::ledFinalResult();
    ModemManagerTest::v5Reconnect();
    ModemManagerTest::maximumBinaryPayload();
    payloadCapabilityAndLimits();
    publishMetrics();
    backlogDrainDiagnostics();
    backlogPauseAndClockWrap();
    backlogDroppedEntries();
    queueAndFrozenProtobuf();
    queueMetricsSnapshot();
    ModemManagerTest::integration();
    ModemManagerTest::networkLossAndReturn();
    ModemManagerTest::interrupted();
    ModemManagerTest::timeoutDoesNotRecoverLte();
    ModemManagerTest::abortedPromptReleasesModemInput();
    ModemManagerTest::silentPromptTimeoutReleasesModemInput();
    ModemManagerTest::noReleaseWhenModemIsNotWaiting();
    ModemManagerTest::qcrdyDuringConnect();
    ModemManagerTest::prioritiesAndGnss();
    ModemManagerTest::stabilizationDoesNotBlockNetworkOrGnss();
    stabilizationWindow();
    reconnectFailures();
    diagnosticPublishClockWrap();
    assert(host_heap::liveBlocks(MALLOC_CAP_SPIRAM) == 0 && host_heap::liveBlocks(MALLOC_CAP_INTERNAL) == 0);
    puts("MQTT tests passed: stabilization, operational flow, async URCs, binary prompts, queue/drop races, frozen protobuf, pacing, QCRDY/LTE loss and isolated recovery");
}
