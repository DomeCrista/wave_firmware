#include "telemetry_can.h"
#include "pb_encode.h"
#include <cstring>
#include <algorithm>

telemetry_RawCanFrameV5 CanSnapshotBatcher::rawFrame(const RawCanSnapshot& input) {
    telemetry_RawCanFrameV5 out = telemetry_RawCanFrameV5_init_zero;
    out.can_id = input.can_id; out.dlc = input.dlc;
    out.extended = input.extended; out.rtr = input.rtr;
    out.last_seen_uptime_ms = input.last_seen_uptime_ms;
    out.data.size = input.rtr ? 0 : input.dlc;
    memcpy(out.data.bytes, input.data, out.data.size);
    return out;
}
bool CanSnapshotBatcher::encodeFrames(pb_ostream_t* stream, const pb_field_t* field, void* const* arg) {
    const auto& range = *static_cast<const Range*>(*arg);
    for (size_t i = range.first; i < range.end; ++i) {
        const auto out = rawFrame(range.batcher->selectedFrame(i));
        if (!pb_encode_tag_for_field(stream, field) ||
            !pb_encode_submessage(stream, telemetry_RawCanFrameV5_fields, &out)) return false;
    }
    return true;
}
uint32_t CanSnapshotBatcher::contentHash(const RawCanSnapshot& f) {
    uint32_t h = 2166136261u;  // FNV-1a over everything that is sent except the timestamp
    auto mix = [&h](uint8_t b) { h = (h ^ b) * 16777619u; };
    mix(f.extended); mix(f.rtr); mix(f.dlc);
    for (int s = 0; s < 32; s += 8) mix(uint8_t(f.can_id >> s));
    for (unsigned i = 0; i < f.dlc && i < 8; ++i) mix(f.data[i]);
    return h | 1u;  // never 0, which marks a slot that was not sent yet
}
void CanSnapshotBatcher::begin(const CanRawStore& store, uint64_t now, bool force_full) {
    store.snapshot(snapshot_);
    snapshot_uptime_ms_ = now;
    for (size_t i = 0; i < snapshot_.count; ++i)
        snapshot_uptime_ms_ = std::max(snapshot_uptime_ms_, snapshot_.frames[i].last_seen_uptime_ms);
    const bool full = force_full || !have_full_ || epochs_since_full_ >= can_policy::full_snapshot_every_epochs;
    selected_count_ = 0;
    for (size_t i = 0; i < snapshot_.count; ++i) {
        const auto& f = snapshot_.frames[i];
        if (full || can_policy::always(f.extended, f.can_id) || sent_hash_[i] != contentHash(f))
            selected_[selected_count_++] = uint16_t(i);
    }
    partial_ = !full;
    ++snapshot_id_;
    part_index_ = part_count_ = 0;
    active_ = true; planned_ = false;
}
void CanSnapshotBatcher::metadata(telemetry_TelemetryEnvelopeV5& e) const {
    e.snapshot_id = snapshot_id_; e.snapshot_uptime_ms = snapshot_uptime_ms_;
    e.snapshot_frame_count = selected_count_;
    e.can_snapshot_mode = partial_ ? telemetry_CanSnapshotMode_CAN_SNAPSHOT_PARTIAL : telemetry_CanSnapshotMode_CAN_SNAPSHOT_FULL;
    e.has_can_health = true; e.can_health = telemetry_CanHealth_init_zero;
    const auto& s = snapshot_.statistics;
    e.can_health.frames_received = s.frames_received;
    e.can_health.read_errors = s.read_errors;
    e.can_health.controller_overflows = s.controller_overflows;
    e.has_store_health = true; e.store_health = telemetry_CanStoreHealth_init_zero;
    e.store_health.capacity = CAN_STORE_CAPACITY;
    e.store_health.stored_ids = s.observed_ids;
    e.store_health.frames_stored = s.frames_stored;
    e.store_health.frames_updated = s.frames_updated;
    e.store_health.capacity_rejected_frames = s.capacity_rejected_frames;
    e.store_health.capacity_rejected_ids_estimate = s.capacity_rejected_ids_estimate;
    e.store_health.distinct_ids_estimate = s.distinct_ids_estimate;
}
bool CanSnapshotBatcher::plan(telemetry_TelemetryEnvelopeV5& e, size_t limit) {
    if (!active_ || planned_) return false;
    metadata(e);
    // Bound variable part/sequence overhead before partitioning. Context is frozen
    // for this epoch; only sequence and the bounded part fields change afterwards.
    const auto sequence = e.sequence_number;
    e.sequence_number = UINT32_MAX;
    e.part_count = std::max(size_t(1), selected_count_);
    e.part_index = e.part_count - 1;
    e.raw_frames = pb_callback_t{};
    size_t base = 0;
    const bool valid = pb_get_encoded_size(&base, telemetry_TelemetryEnvelopeV5_fields, &e);
    e.sequence_number = sequence;
    limit = limit < MqttConfig::payload_capacity ? limit : MqttConfig::payload_capacity;
    if (!valid || limit <= MqttConfig::payload_safety_margin ||
        base > limit - MqttConfig::payload_safety_margin) { active_ = false; return false; }
    const size_t budget = limit - MqttConfig::payload_safety_margin;
    static_assert(telemetry_RawCanFrameV5_size < 128, "Planner assumes one raw-message length byte");
    size_t used = base;
    part_count_ = 1; boundaries_[0] = 0;
    for (size_t i = 0; i < selected_count_; ++i) {
        const auto frame = rawFrame(selectedFrame(i));
        size_t size = 0;
        if (!pb_get_encoded_size(&size, telemetry_RawCanFrameV5_fields, &frame)) { active_ = false; return false; }
        // Field 20 uses two tag bytes; RawCanFrameV5 <= 37 bytes => one length byte.
        size += 3;
        if (base + size > budget) { active_ = false; return false; }
        if (used + size > budget) { boundaries_[part_count_++] = i; used = base; }
        used += size;
    }
    boundaries_[part_count_] = selected_count_;
    planned_ = true; capture(e); return true;
}
void CanSnapshotBatcher::capture(telemetry_TelemetryEnvelopeV5& e) {
    e.raw_frames = pb_callback_t{};
    if (!active_ || !planned_) return;
    metadata(e);
    e.part_index = part_index_; e.part_count = part_count_;
    range_ = Range{this, boundaries_[part_index_], boundaries_[part_index_ + 1]};
    e.raw_frames.funcs.encode = encodeFrames; e.raw_frames.arg = &range_;
}
uint64_t CanSnapshotBatcher::oldestSampleUptime() const {
    uint64_t oldest = UINT64_MAX;
    for (size_t i = range_.first; i < range_.end; ++i)
        oldest = std::min(oldest, range_.batcher->selectedFrame(i).last_seen_uptime_ms);
    return oldest;
}
void CanSnapshotBatcher::commit() {
    for (size_t k = 0; k < selected_count_; ++k) sent_hash_[selected_[k]] = contentHash(snapshot_.frames[selected_[k]]);
    if (partial_) ++epochs_since_full_;
    else { epochs_since_full_ = 0; have_full_ = true; }
}
void CanSnapshotBatcher::advance() {
    if (active_ && ++part_index_ == part_count_) active_ = false;
}

bool CanSnapshotBatcher::hasRecentData(uint64_t now, uint32_t threshold) const {
    for (size_t i = 0; i < snapshot_.count; ++i) {
        const auto& f = snapshot_.frames[i];
        if (f.observed && !f.rtr && now >= f.last_seen_uptime_ms && now - f.last_seen_uptime_ms <= threshold)
            return true;
    }
    return false;
}
