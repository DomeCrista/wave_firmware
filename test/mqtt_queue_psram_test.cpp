#include "mqtt_publisher.h"
#include "modem_manager.h"
#include <limits>
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "pb_decode.h"
#include "pb_encode.h"
#include <cassert>
#include <cstring>
#include <cstdio>
#include <string>
#include <vector>

static std::vector<std::string> logs;
void testLogMessage(const char*, const char* text) { logs.emplace_back(text); }
static size_t warnings() {
    size_t count = 0;
    for (const auto& line : logs) if (line.find("Queue allocation failed") != std::string::npos) ++count;
    return count;
}
static void emptyHeap() {
    assert(host_heap::liveBlocks(MALLOC_CAP_SPIRAM) == 0);
    assert(host_heap::liveBlocks(MALLOC_CAP_INTERNAL) == 0);
}
static void binaryAndAck(const MqttConfig& cfg) {
    MqttPublisher queue;
    uint8_t bytes[] = {0, 0xff, 0, 0x80, 1};
    assert(queue.radio(cfg, bytes, sizeof(bytes), 123));
    const auto metrics = queue.metrics();
    assert(metrics.size == 1 && metrics.payload_bytes == sizeof(bytes));
    assert(metrics.psram_bytes == host_heap::liveBytes(MALLOC_CAP_SPIRAM));
    assert(metrics.psram_bytes > metrics.payload_bytes);
    assert(host_heap::liveBlocks(MALLOC_CAP_INTERNAL) == 0);
    bytes[1] = 0; // Queue must own a frozen copy, not the producer buffer.
    MqttMessage message;
    assert(queue.peek(message) && message.length == 5 && message.payload[1] == 0xff);
    assert(message.payload[0] == 0 && message.payload[2] == 0 && message.created_uptime_ms == 123);
    auto frees = host_heap::frees(MALLOC_CAP_SPIRAM);
    queue.acknowledge(message.id + 1);
    assert(queue.metrics().size == 1 && host_heap::frees(MALLOC_CAP_SPIRAM) == frees);
    queue.acknowledge(message.id);
    assert(queue.metrics().size == 0 && queue.metrics().payload_bytes == 0 && queue.metrics().psram_bytes == 0);
    assert(host_heap::frees(MALLOC_CAP_SPIRAM) == frees + 1);
    emptyHeap();
    assert(message.payload[1] == 0xff); // In-flight copy survives dequeue.
}
static void dropAndFailure(const MqttConfig& cfg) {
    MqttPublisher queue;
    uint8_t bytes[] = {0, 2, 0, 4, 5};
    for (size_t i = 0; i < 200; ++i) assert(queue.radio(cfg, bytes, sizeof(bytes), i));
    MqttMessage old; assert(queue.peek(old));
    auto frees = host_heap::frees(MALLOC_CAP_SPIRAM);
    uint8_t replacement[] = {0, 7, 0, 9, 1, 2, 3};
    assert(queue.radio(cfg, replacement, sizeof(replacement), 200));
    assert(queue.metrics().size == 200 && queue.metrics().dropped == 1);
    assert(queue.metrics().payload_bytes == 199 * 5 + 7);
    assert(host_heap::frees(MALLOC_CAP_SPIRAM) == frees + 1);
    queue.acknowledge(old.id); // DROP OLDEST already freed this ID.
    assert(queue.metrics().size == 200 && host_heap::frees(MALLOC_CAP_SPIRAM) == frees + 1);
    assert(old.payload[1] == 2);
    const auto before = queue.metrics();
    const auto internal_before = host_heap::liveBytes(MALLOC_CAP_INTERNAL);
    host_timer::setMs(0); logs.clear();
    host_heap::failNext(MALLOC_CAP_SPIRAM, 3);
    for (unsigned i = 0; i < 3; ++i) assert(!queue.radio(cfg, bytes, sizeof(bytes), i));
    assert(warnings() == 1 && queue.metrics().alloc_failures == 3);
    assert(queue.metrics().rejected == 3);
    assert(queue.metrics().size == before.size && queue.metrics().dropped == before.dropped);
    assert(queue.metrics().payload_bytes == before.payload_bytes && queue.metrics().psram_bytes == before.psram_bytes);
    assert(host_heap::liveBytes(MALLOC_CAP_INTERNAL) == internal_before); // Partial allocation freed.
    assert(host_heap::liveBytes(MALLOC_CAP_SPIRAM) == before.psram_bytes);
    host_timer::setMs(9999); host_heap::failNext(MALLOC_CAP_SPIRAM);
    assert(!queue.radio(cfg, bytes, sizeof(bytes), 9999) && warnings() == 1);
    host_timer::setMs(10000); host_heap::failNext(MALLOC_CAP_SPIRAM);
    assert(!queue.radio(cfg, bytes, sizeof(bytes), 10000) && warnings() == 2);
    assert(queue.metrics().alloc_failures == 5 && queue.metrics().rejected == 5);
    assert(!queue.radio(cfg, bytes, 0, 10001));
    assert(!queue.radio(cfg, nullptr, sizeof(bytes), 10001));
    assert(queue.metrics().alloc_failures == 5 && queue.metrics().rejected == 7);
    size_t delivered = 0;
    MqttMessage message;
    while (queue.peek(message)) {
        assert(message.created_uptime_ms == delivered + 1);
        if (delivered == 199) assert(message.length == sizeof(replacement) && !memcmp(message.payload, replacement, sizeof(replacement)));
        queue.acknowledge(message.id); ++delivered;
    }
    assert(delivered == 200 && queue.metrics().payload_bytes == 0 && queue.metrics().psram_bytes == 0);
    emptyHeap();
}
static void frozenAndDestruction(const MqttConfig& cfg) {
    {
        MqttPublisher queue;
        telemetry_TelemetryEnvelopeV4 envelope = telemetry_TelemetryEnvelopeV4_init_zero;
        envelope.schema_version = 4; envelope.uptime_ms = 12345; envelope.sequence_number = 99;
        envelope.has_gps = true; envelope.gps.fix_valid = true; envelope.gps.latitude = 45;
        assert(queue.telemetry(cfg, envelope));
        envelope.uptime_ms = 54321; envelope.gps.latitude = 0;
        MqttMessage first, retry;
        assert(queue.peek(first) && queue.peek(retry));
        assert(first.id == retry.id && first.length == retry.length && !memcmp(first.payload, retry.payload, first.length));
        auto stream = pb_istream_from_buffer(first.payload, first.length);
        telemetry_TelemetryEnvelopeV4 decoded = telemetry_TelemetryEnvelopeV4_init_zero;
        assert(pb_decode(&stream, telemetry_TelemetryEnvelopeV4_fields, &decoded));
        assert(decoded.uptime_ms == 12345 && decoded.sequence_number == 99 && decoded.gps.latitude == 45);
        assert(queue.status(cfg, "offline", 200));
        assert(host_heap::liveBlocks(MALLOC_CAP_SPIRAM) == 2);
    }
    emptyHeap(); // Destructor frees all retained payloads and internal metadata.
}
static void fixedMetadataAndDropWarning(const MqttConfig& cfg) {
    const size_t attempts = host_heap::internalAttempts();
    MqttPublisher queue;
    const uint8_t payload[] = {0, 1, 0, 2};
    host_timer::setMs(0); logs.clear();
    for (unsigned i = 0; i < 650; ++i) {
        assert(queue.radio(cfg, payload, sizeof(payload), i));
        assert(queue.metrics().size == (i < 200 ? i + 1 : 200));
        assert(host_heap::internalAttempts() == attempts);
        assert(host_heap::liveBlocks(MALLOC_CAP_INTERNAL) == 0);
        assert(host_heap::liveBlocks(MALLOC_CAP_SPIRAM) == queue.metrics().size);
    }
    const auto dropWarnings = [] {
        size_t count = 0;
        for (const auto& line : logs) if (line.find("(DROP OLDEST)") != std::string::npos) ++count;
        return count;
    };
    assert(queue.metrics().dropped == 450 && dropWarnings() == 1);
    host_timer::setMs(9999); assert(queue.radio(cfg, payload, sizeof(payload), 650));
    assert(queue.metrics().dropped == 451 && dropWarnings() == 1);
    host_timer::setMs(10000); assert(queue.radio(cfg, payload, sizeof(payload), 651));
    assert(queue.metrics().dropped == 452 && dropWarnings() == 2);
    // Model an older timestamp sampled by a concurrent producer before the lock.
    host_timer::setMs(9998); assert(queue.radio(cfg, payload, sizeof(payload), 652));
    assert(queue.metrics().dropped == 453 && dropWarnings() == 2);
    MqttMessage message; unsigned expected = 453;
    while (queue.peek(message)) {
        assert(message.created_uptime_ms == expected++);
        queue.acknowledge(message.id);
    }
    assert(expected == 653 && queue.metrics().size == 0);
    assert(queue.metrics().payload_bytes == 0 && queue.metrics().psram_bytes == 0);
    assert(host_heap::internalAttempts() == attempts); emptyHeap();
}
static void maximumPayloadQueue(const MqttConfig& cfg) {
    MqttPublisher queue; std::vector<uint8_t> data(4096);
    for(size_t i=0;i<data.size();++i) data[i]=i;
    assert(!queue.radio(cfg,data.data(),data.size(),0)); // No unverified increase.
    queue.setPayloadLimit(4096);
    for(unsigned i=0;i<200;++i) assert(queue.radio(cfg,data.data(),data.size(),i));
    assert(queue.metrics().payload_bytes==200u*4096 && queue.metrics().size==200);
    MqttMessage inflight; assert(queue.peek(inflight));
    data[0]=42; assert(queue.radio(cfg,data.data(),data.size(),201));
    assert(queue.metrics().dropped==1 && inflight.payload[0]==0);
    queue.acknowledge(inflight.id); assert(queue.metrics().size==200);
    assert(!queue.radio(cfg,data.data(),4097,0));
    host_heap::failNext(MALLOC_CAP_SPIRAM); assert(!queue.radio(cfg,data.data(),4096,0));
    assert(queue.metrics().size==200 && queue.metrics().payload_bytes==819200);
}
static void ledSnapshots(const MqttConfig& cfg) {
    auto& led = StatusLedService::instance();
    led.setError(false);
    led.onNetworkState(ModemState::online, ModemError::none, true);
    led.onMqttState(MqttState::connected);
    using O = StatusLedService::Overlay;
    MqttPublisher q;
    telemetry_TelemetryEnvelopeV5 e = telemetry_TelemetryEnvelopeV5_init_zero;
    e.schema_version = 5; e.boot_id = 77; e.snapshot_id = 1; e.part_count = 1;
    e.uptime_ms = 10000; e.has_gps = true; e.gps.fix_valid = true;
    e.gps.fix_uptime_ms = 9000; e.gps.age_ms = 1000;
    PublishLedMetadata meta; meta.can_valid = true; meta.gnss_valid = true;
    auto enqueue = [&]() { assert(q.telemetry(cfg, e, 9000, meta)); };
    auto complete = [&](uint32_t now) {
        MqttMessage m; assert(q.peek(m)); q.confirmed(m, now); q.acknowledge(m.id, now); return m;
    };
    enqueue();
    assert(led.snapshot().temporary_overlay == O::NONE); // enqueue is never a publish.
    e.gps.fix_valid = false; meta.can_valid = false; // Live state changes while old bytes wait.
    MqttMessage old; assert(q.peek(old));
    assert(old.led.can_valid && old.led.gnss_valid && old.led.snapshot_id == 1);
    auto published = complete(1000);
    assert(led.tick(1000) == 0x262626); led.tick(1120);
    q.confirmed(published, 1200); // Late duplicate does not create a second flash.
    assert(led.snapshot().temporary_overlay == O::NONE);
    meta.can_valid = true; e.snapshot_id = 2; enqueue(); complete(1300);
    assert(led.tick(1300) == 0x261300); led.tick(1420);
    meta.can_valid = false; e.snapshot_id = 3; enqueue(); complete(1500);
    assert(led.tick(1500) == 0x260000); led.tick(1620);
    // All three parts confirmed in order: exactly one overlay after the final part.
    e.snapshot_id = 4; e.part_count = 3; meta.can_valid = true;
    for (e.part_index = 0; e.part_index < 3; ++e.part_index) enqueue();
    complete(1700); complete(1710); assert(led.snapshot().temporary_overlay == O::NONE);
    complete(1720); assert(led.tick(1720) == 0x261300); led.tick(1840);
    // A missing first part, missing middle, failed part and retried failed first part.
    for (unsigned scenario = 0; scenario < 4; ++scenario) {
        ++e.snapshot_id;
        for (e.part_index = 0; e.part_index < 3; ++e.part_index) enqueue();
        if (scenario == 0) { MqttMessage m; assert(q.peek(m)); q.acknowledge(m.id); }
        else if (scenario == 3) { MqttMessage m; assert(q.peek(m)); q.failed(m); }
        else { complete(1900); MqttMessage m; assert(q.peek(m));
            if (scenario == 1) q.discardOversize(m.id); else q.failed(m); }
        while (q.metrics().size) complete(1910);
        assert(led.snapshot().temporary_overlay == O::NONE);
    }
    // Invalid GNSS is classified at serialization using existing freshness limits.
    e.part_count = 1; e.part_index = 0; e.gps.fix_valid = true;
    for (unsigned scenario = 0; scenario < 6; ++scenario) {
        ++e.snapshot_id; meta.gnss_valid = true; e.gps.stale = false; e.gps.age_ms = 1000;
        e.gps.fix_uptime_ms = 9000; e.gps.latitude = 0;
        if (scenario == 0) e.gps.stale = true;
        if (scenario == 1) e.gps.fix_uptime_ms = 1;
        if (scenario == 2) e.gps.fix_uptime_ms = 10001;
        if (scenario == 3) e.gps.latitude = 91;
        if (scenario == 4) e.gps.latitude = std::numeric_limits<float>::quiet_NaN();
        if (scenario == 5) meta.gnss_valid = false; // Explicit no-fix/off despite cached fresh coordinates.
        enqueue(); MqttMessage m; assert(q.peek(m)); assert(!m.led.gnss_valid);
        complete(2000 + scenario * 200); led.tick(2120 + scenario * 200);
    }
    // DROP OLDEST while the first part is in flight: no completion flash.
    ++e.snapshot_id; enqueue(); assert(q.peek(old));
    for (unsigned i = 0; i < MqttConfig::queue_capacity; ++i) assert(q.status(cfg, "x", 0));
    q.confirmed(old, 4000);
    assert(led.snapshot().temporary_overlay == O::NONE);
}

static void drivingPriority(const MqttConfig& cfg) {
    MqttPublisher q;
    const uint8_t data[]={1,0,2,0,3};
    const char* topic="wavecar/v1/devices/test/driving/events";
    for(unsigned i=0;i<4;++i)assert(q.drivingEvent(topic,data,sizeof(data),71+i,100));
    for(unsigned i=0;i<MqttConfig::queue_capacity+10;++i)assert(q.status(cfg,"normal",100));
    MqttMessage m;assert(q.peek(m));const auto first=m.id;assert(m.id&(1ULL<<63));assert(m.qos==0&&!m.retain);
    assert(m.length==sizeof(data)&&!memcmp(m.payload,data,sizeof(data)));
    q.failed(m);MqttMessage retry;assert(q.peek(retry));assert(retry.id==m.id);
    q.setPayloadLimit(4);assert(q.peek(retry)&&!(retry.id&(1ULL<<63)));
    q.setPayloadLimit(MqttConfig::unverified_payload_capacity);assert(q.peek(retry)&&retry.id==m.id);
    q.acknowledge(m.id);assert(q.metrics().event_confirmed==1);
    assert(q.peek(m)&&(m.id&(1ULL<<63)));q.acknowledge(m.id);
    assert(q.peek(m)&&!(m.id&(1ULL<<63))); // Two events then one normal message.
    q.acknowledge(m.id);assert(q.peek(m)&&(m.id&(1ULL<<63)));const auto third=m.id;
    q.acknowledge(first);assert(q.peek(m)&&m.id==third);q.acknowledge(m.id);
    assert(q.metrics().event_packets==1 && q.metrics().event_failures==1);
}

static bool changingPayload(pb_ostream_t* stream,const pb_field_t*,void* const*) {
    const uint8_t bytes[32]{};
    return pb_write(stream,bytes,stream->callback?sizeof(bytes):1);
}
static void v5OwnedEncoding(const MqttConfig& cfg) {
    MqttPublisher q;
    telemetry_TelemetryEnvelopeV5 e=telemetry_TelemetryEnvelopeV5_init_zero;
    e.schema_version=5;e.uptime_ms=987;
    const auto internal=host_heap::internalAttempts();
    assert(q.telemetry(cfg,e));
    assert(host_heap::liveBlocks(MALLOC_CAP_SPIRAM)==1); // Encoded block IS the FIFO payload.
    assert(q.metrics().psram_bytes==host_heap::liveBytes(MALLOC_CAP_SPIRAM));
    MqttMessage message;assert(q.peek(message));
    auto in=pb_istream_from_buffer(message.payload,message.length);
    telemetry_TelemetryEnvelopeV5 decoded=telemetry_TelemetryEnvelopeV5_init_zero;
    assert(pb_decode(&in,telemetry_TelemetryEnvelopeV5_fields,&decoded) && decoded.uptime_ms==987);
    q.acknowledge(message.id);emptyHeap();
    host_heap::failNext(MALLOC_CAP_SPIRAM);assert(!q.telemetry(cfg,e));
    assert(q.metrics().alloc_failures==1 && q.metrics().size==0);emptyHeap();
    // A callback changing its size between passes must fail within the allocated
    // stream bound and free the block, rather than writing beyond its end.
    e.raw_frames.funcs.encode=changingPayload;
    assert(!q.telemetry(cfg,e));assert(q.metrics().size==0);emptyHeap();
    assert(host_heap::internalAttempts()==internal);
}

int main() {
    MqttConfig cfg; uint8_t mac[6]{}; cfg.initialize(mac);
    v5OwnedEncoding(cfg);
    drivingPriority(cfg);
    ledSnapshots(cfg);
    emptyHeap(); maximumPayloadQueue(cfg); emptyHeap(); binaryAndAck(cfg); emptyHeap();
    dropAndFailure(cfg); emptyHeap(); frozenAndDestruction(cfg);
    fixedMetadataAndDropWarning(cfg);
    puts("PSRAM queue passed: explicit pools, binary/frozen payload, FIFO/drop, stale ACK, byte counters, free on ACK/drop/destruction, allocation failure and warning rate limit");
}
