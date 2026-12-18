#pragma once
#include "can_raw_store.h"
#include "telemetry.pb.h"
#include "mqtt_config.h"
#include "can_telemetry_policy.h"

// One epoch per 660 ms (~1.5/s). At 500 ms the modem queue grew (KNOWN_ISSUES A12).
static constexpr uint32_t CAN_SNAPSHOT_INTERVAL_MS = 660;
// Producer-owned coherent copy. Callback streams samples without a large nanopb array.
class CanSnapshotBatcher {
public:
    // force_full: send every ID (boot, after a failed/dropped epoch). Otherwise see can_telemetry_policy.h.
    void begin(const CanRawStore&, uint64_t now_uptime_ms, bool force_full = false);
    // Call only after every part of the epoch was enqueued: it records what the backend now knows.
    void commit();
    size_t selectedCount() const { return selected_count_; }
    bool partial() const { return partial_; }
    bool plan(telemetry_TelemetryEnvelopeV5& context, size_t payload_limit);
    bool active() const { return active_; }
    void capture(telemetry_TelemetryEnvelopeV5&);
    void advance();
    uint64_t oldestSampleUptime() const;
    bool hasRecentData(uint64_t now, uint32_t threshold_ms) const;
    static telemetry_RawCanFrameV5 rawFrame(const RawCanSnapshot&);
private:
    struct Range { const CanSnapshotBatcher* batcher; size_t first, end; } range_{};
    const RawCanSnapshot& selectedFrame(size_t k) const { return snapshot_.frames[selected_[k]]; }
    static uint32_t contentHash(const RawCanSnapshot&);
    static bool encodeFrames(pb_ostream_t*, const pb_field_t*, void* const*);
    void metadata(telemetry_TelemetryEnvelopeV5&) const;
    CanRawSnapshot snapshot_{};
    uint16_t boundaries_[CAN_STORE_CAPACITY + 1]{};
    uint16_t selected_[CAN_STORE_CAPACITY]{};   // store slots sent in this epoch
    uint32_t sent_hash_[CAN_STORE_CAPACITY]{};  // content last committed per store slot; 0 = never sent
    size_t selected_count_ = 0;
    // Zero-initialised on purpose: a non-zero initializer would move this whole object (~70 KB) from .bss to .data (flash).
    uint32_t epochs_since_full_ = 0;
    bool have_full_ = false;                    // first epoch of a boot is always full
    bool partial_ = false;
    uint64_t snapshot_id_ = 0, snapshot_uptime_ms_ = 0;
    uint32_t part_index_ = 0, part_count_ = 0;
    bool active_ = false, planned_ = false;
};
