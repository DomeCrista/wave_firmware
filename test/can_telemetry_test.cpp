#include "can_raw_store.h"
#include "telemetry_can.h"
#include "telemetry_gnss.h"
#include "telemetry_network.h"
#include "mqtt_publisher.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "pb_encode.h"
#include "pb_decode.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <thread>
#include <atomic>
#include <vector>
#include <set>
#include <fstream>
#include "v5_host_codec.h"
#include <algorithm>
void testLogMessage(const char*, const char*) {}

static void storeCases() {
    CanRawStore store; CanRxFrame f; f.can_id = 0x123;
    for (unsigned dlc = 0; dlc <= 8; ++dlc) {
        f.dlc = dlc; memset(f.data, dlc + 1, 8); assert(store.receive(f, dlc));
        const auto s = store.snapshot(); assert(s.count == 1 && s.frames[0].dlc == dlc);
        for (unsigned b = 0; b < 8; ++b) assert(s.frames[0].data[b] == (b < dlc ? dlc + 1 : 0));
    }
    f.extended = true; assert(store.receive(f, 9));
    auto s = store.snapshot(); assert(s.count == 2 && !s.frames[0].extended && s.frames[1].extended);
    f.rtr = true; assert(store.receive(f, 10));
    s = store.snapshot(); assert(s.count == 2 && s.frames[1].rtr && s.frames[1].dlc == 8);
    for (auto b : s.frames[1].data) assert(b == 0);
    f.extended = false; assert(store.receive(f, 11));
    s = store.snapshot(); assert(s.frames[0].rtr && s.statistics.frames_updated == 10);
    f.dlc = 9; assert(!store.receive(f, 12)); f.dlc = 8; f.can_id = 0x800;
    assert(!store.receive(f, 12)); f.extended = true; f.can_id = 0x20000000;
    assert(!store.receive(f, 12));
    store.overflow(true, true); assert(store.statistics().read_errors == 3 && store.statistics().controller_overflows == 2);
    store.reset(); f = CanRxFrame{}; f.extended = true;
    for (size_t i = 0; i < CAN_STORE_CAPACITY; ++i) { f.can_id = i; assert(store.receive(f, i)); }
    f.can_id = CAN_STORE_CAPACITY; assert(!store.receive(f, 99999)); assert(!store.receive(f, 99999));
    f.can_id = 0; f.dlc = 1; f.data[0] = 42; assert(store.receive(f, 99999));
    s = store.snapshot(); assert(s.count == CAN_STORE_CAPACITY && s.frames[0].data[0] == 42);
    assert(s.statistics.capacity_rejected_frames == 2 && s.statistics.frames_updated == 1);
    assert(s.statistics.observed_ids == CAN_STORE_CAPACITY);
    assert(s.statistics.capacity_rejected_ids_estimate == 1 && s.statistics.distinct_ids_estimate == CAN_STORE_CAPACITY + 1);
}
static void concurrency() {
    CanRawStore store; std::atomic<bool> done{false};
    std::thread writer([&] {
        CanRxFrame f; f.dlc = 8;
        for (uint64_t i = 1; i <= 20000; ++i) {
            f.can_id = i % 8; memset(f.data, uint8_t(i), 8); store.receive(f, i);
        }
        done.store(true);
    });
    do {
        const auto s = store.snapshot();
        assert(s.statistics.frames_received == s.statistics.frames_stored);
        if (s.count) {
            const uint64_t total = s.statistics.frames_received;
            assert(s.count == (total < 8 ? total : 8));
            assert(s.statistics.frames_updated + s.count == total);
            for (size_t j = 0; j < s.count; ++j) {
                const auto& f = s.frames[j];
                assert(f.last_seen_uptime_ms == total - ((total - f.can_id) % 8));
                for (auto b : f.data) assert(b == uint8_t(f.last_seen_uptime_ms));
            }
        }
    } while (!done.load());
    writer.join(); assert(store.statistics().frames_received == 20000);
}
static telemetry_TelemetryEnvelopeV5 context(uint64_t now) {
    telemetry_TelemetryEnvelopeV5 e = telemetry_TelemetryEnvelopeV5_init_zero;
    e.schema_version = 5; strcpy(e.device_id, "test-device"); e.boot_id = 123; e.uptime_ms = now;
    GnssSnapshot fix; fix.has_fix = true; fix.latitude = 45; fix.longitude = 9;
    fix.fix_uptime_ms = now >= 500 ? now-500 : 0; fix.speed_valid = true; fix.speed_knots = 10;
    captureGnss(e, fix, now);
    ModemSnapshot network; MqttSnapshot mqtt; captureNetwork(e, network, mqtt);
    return e;
}
static void ledCanFreshness() {
    CanRawStore store; CanSnapshotBatcher batcher;
    batcher.begin(store, 1000); assert(!batcher.hasRecentData(1000, 3000));
    CanRxFrame f; f.can_id = 1; f.rtr = true;
    assert(store.receive(f, 1000));
    batcher.begin(store, 1000); assert(!batcher.hasRecentData(1000, 3000));
    f.rtr = false; // A data frame with DLC zero is valid.
    assert(store.receive(f, 1000));
    batcher.begin(store, 1000);
    assert(batcher.hasRecentData(4000, 3000));
    assert(!batcher.hasRecentData(4001, 3000));
    assert(!batcher.hasRecentData(999, 3000));
    assert(store.receive(f, 5000));
    assert(!batcher.hasRecentData(5000, 3000)); // Frozen snapshot, live cache has changed.
}
static void batchingAndQueue() {
    CanRawStore store; CanSnapshotBatcher batcher; MqttConfig cfg; uint8_t mac[6]{}; cfg.initialize(mac);
    MqttPublisher publisher; publisher.setPayloadLimit(4096);
    auto e = context(2000);
    batcher.begin(store, 0); assert(batcher.plan(e, 4096));
    assert(publisher.telemetry(cfg, e)); MqttMessage m; assert(publisher.peek(m));
    assert(decodeV5(m.payload,m.length).frames.empty() && e.part_count == 1);
    publisher.acknowledge(m.id); batcher.advance(); assert(!batcher.active());
    CanRxFrame f; f.dlc = 8;
    for (unsigned i = 0; i < 27; ++i) {
        f.can_id = i; f.extended = i % 2; f.rtr = i % 3 == 0; memset(f.data, i, 8);
        assert(store.receive(f,1000+i));
    }
    e = context(2000); batcher.begin(store, 999); assert(batcher.plan(e, 4096));
    assert(e.part_count == 1 && e.snapshot_frame_count == 27 && e.snapshot_uptime_ms == 1026);
    host_heap::failNext(MALLOC_CAP_SPIRAM); assert(!publisher.telemetry(cfg,e));
    batcher.capture(e); assert(e.part_index == 0);
    assert(publisher.telemetry(cfg,e,batcher.oldestSampleUptime()));
    f.can_id = 0; f.extended = false; f.rtr = false; f.data[0] = 0xFE; assert(store.receive(f,99999));
    assert(publisher.peek(m)); const auto decoded = decodeV5(m.payload,m.length);
    assert(decoded.frames.size() == 27 && decoded.frames[0].rtr && decoded.frames[0].data.size == 0);
    assert(decoded.envelope.gps.speed_valid && decoded.envelope.gps.age_ms == 500 && decoded.envelope.has_mobile_network);
    assert(m.oldest_can_sample_ms == 1000);
    MqttMessage retry; assert(publisher.peek(retry)); assert(retry.id == m.id && !memcmp(retry.payload,m.payload,m.length));
    publisher.acknowledge(m.id); batcher.advance();
    e = context(100000); batcher.begin(store,100000); assert(batcher.plan(e,4096));
    assert(publisher.telemetry(cfg,e)); assert(publisher.peek(m));
    assert(decodeV5(m.payload,m.length).frames[0].last_seen_uptime_ms == 99999);
    publisher.acknowledge(m.id);
    e=context(480000);batcher.begin(store,480000);assert(batcher.plan(e,4096));
    assert(publisher.telemetry(cfg,e,batcher.oldestSampleUptime()));assert(publisher.peek(m));
    assert(m.created_uptime_ms==480000 && m.oldest_can_sample_ms==1001);
    assert(m.created_uptime_ms-m.oldest_can_sample_ms>400000 && publisher.metrics().size==1);
    publisher.acknowledge(m.id); // Old source timestamps are not MQTT queue latency.
    telemetry_TelemetryEnvelopeV4 legacy = telemetry_TelemetryEnvelopeV4_init_zero;
    legacy.schema_version=4; assert(publisher.telemetry(cfg,legacy));
}
static void sizesAndSnapshots() {
    if (CAN_STORE_CAPACITY < 2304) return;
    std::ofstream report(".pio/can_size_budget.csv");
    report << "ids,worst_metadata,limit,parts,max_payload\n";
    CanRawStore store; CanSnapshotBatcher batcher; MqttConfig cfg; uint8_t mac[6]{}; cfg.initialize(mac);
    for (bool worst : {false,true}) {
        for (unsigned count : {20u,72u,100u,150u,200u,2304u}) {
            for (size_t limit : {size_t(1203),size_t(4096)}) {
                store.reset(); CanRxFrame f; f.dlc=8;
                const uint64_t time = worst ? UINT64_MAX : 1000;
                for (unsigned i=0;i<count;++i) {
                    f.can_id=0x1FFFFFFF-i; f.extended=true; memset(f.data,uint8_t(i),8);
                    assert(store.receive(f,time));
                }
                auto e = worst ? maxMetadata() : context(time);
                e.uptime_ms=time;
                batcher.begin(store,time); assert(batcher.plan(e,limit));
                const auto parts=e.part_count;
                if (count==72 && limit==4096) assert(parts==1);
                MqttPublisher publisher; publisher.setPayloadLimit(limit);
                size_t total=0,maximum=0;
                std::set<uint32_t> keys;
                while (batcher.active()) {
                    batcher.capture(e); e.sequence_number=e.part_index;
                    size_t actual=0; assert(pb_get_encoded_size(&actual,telemetry_TelemetryEnvelopeV5_fields,&e));
                    assert(actual<=limit-MqttConfig::payload_safety_margin);
                    assert(publisher.telemetry(cfg,e,batcher.oldestSampleUptime()));
                    MqttMessage message; assert(publisher.peek(message));
                    assert(message.length==actual); maximum=std::max(maximum,actual);
                    auto decoded=decodeV5(message.payload,message.length);
                    assert(!decoded.frames.empty()); total+=decoded.frames.size();
                    for (const auto& r: decoded.frames) {
                        assert(keys.insert(r.can_id).second && r.extended && r.dlc==8 && r.data.size==8);
                        assert(r.last_seen_uptime_ms==time && r.data.bytes[7]==uint8_t(0x1FFFFFFF-r.can_id));
                    }
                    // Wire fixtures for cross-language/backend tests, one complete 72-ID snapshot.
                    if (!worst && count==72 && limit==4096) {
                        std::ofstream fixture(".pio/can_v5_full72.pb",std::ios::binary);
                        fixture.write(reinterpret_cast<const char*>(message.payload),message.length);
                    }
                    if (!worst && count==200 && limit==1203) {
                        std::ofstream fixture(".pio/can_v5_dynamic_part"+std::to_string(e.part_index)+".pb",std::ios::binary);
                        fixture.write(reinterpret_cast<const char*>(message.payload),message.length);
                    }
                    publisher.acknowledge(message.id); batcher.advance();
                }
                assert(total==count && keys.size()==count);
                report<<count<<","<<worst<<","<<limit<<","<<parts<<","<<maximum<<"\n";
                printf("CAN size ids=%u worst=%u limit=%u parts=%u max=%u\n",count,worst,unsigned(limit),parts,unsigned(maximum));
            }
        }
    }
    // Small samples are not constrained by an arbitrary frame-array capacity.
    store.reset();
    for(unsigned i=0;i<2304;++i) {
        CanRxFrame f; f.extended=i>=2048; f.can_id=i<2048?i:i-2048;
        assert(store.receive(f,0));
    }
    auto sparse=context(1000); batcher.begin(store,1000); assert(batcher.plan(sparse,4096));
    MqttPublisher sparse_queue; sparse_queue.setPayloadLimit(4096);
    assert(sparse_queue.telemetry(cfg,sparse)); MqttMessage sparse_message; assert(sparse_queue.peek(sparse_message));
    const auto sparse_decoded=decodeV5(sparse_message.payload,sparse_message.length);
    assert(sparse_decoded.frames.size()>150 && sparse_decoded.frames[0].can_id==0 && sparse_decoded.frames[0].dlc==0);
    printf("CAN zero-DLC first part: %u IDs, %u bytes, %u parts for 2304 IDs\n",unsigned(sparse_decoded.frames.size()),unsigned(sparse_message.length),sparse.part_count);
    // Exact schema upper-width synthetic envelope (not a physically valid network observation).
    auto e=maxMetadata(); std::vector<telemetry_RawCanFrameV5> frames;
    telemetry_RawCanFrameV5 r=telemetry_RawCanFrameV5_init_zero;
    r.can_id=0x1FFFFFFF; r.extended=true; r.dlc=8; r.data.size=8; r.last_seen_uptime_ms=UINT64_MAX;
    for(unsigned i=0;i<72;++i) { r.can_id=0x1FFFFFFF-i; frames.push_back(r); }
    e.raw_frames.funcs.encode=hostEncodeCan; e.raw_frames.arg=&frames;
    size_t encoded=0; assert(pb_get_encoded_size(&encoded,telemetry_TelemetryEnvelopeV5_fields,&e));
    assert(encoded<=4096-64); printf("CAN 72 schema-max metadata and valid CAN fields: %u bytes\n",unsigned(encoded));
    std::vector<uint8_t> bytes(encoded); auto stream=pb_ostream_from_buffer(bytes.data(),bytes.size());
    assert(pb_encode(&stream,telemetry_TelemetryEnvelopeV5_fields,&e) && stream.bytes_written==encoded);
    // Crossing 4096 is rejected by the actual encoder, not only by a size estimate.
    while (encoded<=4096) { frames.push_back(r); assert(pb_get_encoded_size(&encoded,telemetry_TelemetryEnvelopeV5_fields,&e)); }
    uint8_t bounded[4096]; auto overflow=pb_ostream_from_buffer(bounded,sizeof(bounded));
    assert(!pb_encode(&overflow,telemetry_TelemetryEnvelopeV5_fields,&e));
    printf("CAN max valid 8-byte extended frames with schema-max metadata: %u within 4096, %u with 64-byte margin\n",unsigned(frames.size()-1),unsigned((4096-64-(encoded-frames.size()*34))/34));
    // Pure protobuf upper bound, including combinations the CAN validator rejects
    // (e.g. uint32-max DLC and RTR with bytes). It is never queued as telemetry.
    report << "schema_ids,encoded_unsegmented\n";
    for (unsigned count : {20u,72u,100u,150u,200u,2304u}) {
        e=maxMetadata(); e.schema_version=UINT32_MAX;
        r.can_id=UINT32_MAX; r.dlc=UINT32_MAX; r.rtr=true;
        frames.assign(count,r); e.raw_frames.funcs.encode=hostEncodeCan; e.raw_frames.arg=&frames;
        size_t full=0; assert(pb_get_encoded_size(&full,telemetry_TelemetryEnvelopeV5_fields,&e));
        report << count << "," << full << "\n";
        printf("CAN schema scalar worst ids=%u unsegmented_bytes=%u\n",count,unsigned(full));
        std::vector<uint8_t> buffer(full); auto out=pb_ostream_from_buffer(buffer.data(),buffer.size());
        assert(pb_encode(&out,telemetry_TelemetryEnvelopeV5_fields,&e) && out.bytes_written==full);
        if(count==72) assert(full<=4096-64);
    }

}
static void partialSnapshots() {
    CanRawStore store; CanSnapshotBatcher batcher; MqttConfig cfg; uint8_t mac[6]{}; cfg.initialize(mac);
    MqttPublisher publisher; publisher.setPayloadLimit(4096);
    CanRxFrame f; f.dlc = 8;
    auto feed = [&](uint32_t id, uint8_t value, uint64_t at, bool extended = false) {
        f.can_id = id; f.extended = extended; memset(f.data, value, 8); assert(store.receive(f, at));
    };
    feed(0x208, 1, 100); feed(0x38D, 1, 100);                       // always sent
    for (uint32_t id = 0x700; id < 0x708; ++id) feed(id, 1, 100);    // sent only on change
    feed(0x208, 7, 100, true);                                       // extended: not the 0x208 of the policy
    auto sent = [&](bool force = false) {
        auto e = context(2000); batcher.begin(store, 200, force); assert(batcher.plan(e, 4096));
        std::set<uint32_t> ids; unsigned parts = 0;
        do {
            assert(publisher.telemetry(cfg, e)); MqttMessage m; assert(publisher.peek(m));
            const auto d = decodeV5(m.payload, m.length);
            assert(d.envelope.snapshot_frame_count == batcher.selectedCount());
            assert(d.envelope.store_health.stored_ids == 11);
            assert(d.envelope.can_snapshot_mode == (batcher.partial() ? telemetry_CanSnapshotMode_CAN_SNAPSHOT_PARTIAL
                                                                      : telemetry_CanSnapshotMode_CAN_SNAPSHOT_FULL));
            for (const auto& fr : d.frames) ids.insert(fr.can_id | (fr.extended ? 0x80000000u : 0));
            publisher.acknowledge(m.id); ++parts; batcher.advance();
            if (batcher.active()) batcher.capture(e);
        } while (batcher.active());
        (void)parts; return ids;
    };
    // First epoch of a boot is full and nothing is recorded until commit().
    auto ids = sent(); assert(ids.size() == 11 && !batcher.partial());
    ids = sent(); assert(ids.size() == 11 && !batcher.partial());     // no commit => still full
    batcher.begin(store, 200); assert(batcher.selectedCount() == 11); batcher.commit();
    // Nothing changed: only the always-sent IDs travel (not the extended 0x208).
    ids = sent(); assert(batcher.partial() && ids == (std::set<uint32_t>{0x208, 0x38D}));
    batcher.commit();
    // A change in an unused ID travels exactly once.
    feed(0x703, 9, 300);
    ids = sent(); assert(ids == (std::set<uint32_t>{0x208, 0x38D, 0x703})); batcher.commit();
    ids = sent(); assert(ids == (std::set<uint32_t>{0x208, 0x38D})); batcher.commit();
    // Same data received again (new timestamp) is not a change; a different DLC or extended flag is.
    feed(0x703, 9, 400); ids = sent(); assert(ids.size() == 2); batcher.commit();
    f.dlc = 4; feed(0x704, 1, 500); f.dlc = 8;
    ids = sent(); assert(ids.count(0x704) == 1 && ids.size() == 3); batcher.commit();
    // A failed epoch is never committed: the change is sent again, and force_full resends everything.
    feed(0x705, 5, 600);
    ids = sent(); assert(ids.count(0x705) == 1);                      // not committed (enqueue failure in main)
    ids = sent(); assert(ids.count(0x705) == 1);
    ids = sent(true); assert(ids.size() == 11 && !batcher.partial()); batcher.commit();
    // Periodic full snapshot after 40 partial epochs.
    for (unsigned i = 0; i < can_policy::full_snapshot_every_epochs; ++i) { ids = sent(); assert(batcher.partial()); batcher.commit(); }
    ids = sent(); assert(ids.size() == 11 && !batcher.partial()); batcher.commit();
    ids = sent(); assert(batcher.partial() && ids.size() == 2); batcher.commit();
    // Partial epoch with nothing at all on the bus still plans a valid single empty part.
    CanRawStore empty; CanSnapshotBatcher quiet; auto e = context(2000);
    quiet.begin(empty, 0); assert(quiet.plan(e, 4096) && quiet.selectedCount() == 0 && e.part_count == 1); quiet.commit();
    // The policy list is the documented 26 distinct standard IDs.
    assert(can_policy::always_count == 26 && can_policy::always(false, 0x612) && !can_policy::always(true, 0x612));
    for (unsigned i = 0; i < can_policy::always_count; ++i)
        for (unsigned j = i + 1; j < can_policy::always_count; ++j) assert(can_policy::always_ids[i] != can_policy::always_ids[j]);
}
int main() {
    partialSnapshots();
    ledCanFreshness(); storeCases(); concurrency(); batchingAndQueue(); sizesAndSnapshots();
    puts("CAN v5 byte-sized snapshots passed: partial/full snapshots, flags/RTR, store, concurrency, bounded encode, queue freeze, GNSS/network, v4");
}
