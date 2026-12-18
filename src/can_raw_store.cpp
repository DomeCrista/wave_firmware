#include "can_raw_store.h"
#include <cstring>
#include <cmath>
namespace {
uint32_t rejectedEstimate(const uint8_t (&registers)[256]) {
    double sum = 0; unsigned empty = 0;
    for (auto rank : registers) { sum += std::ldexp(1.0, -int(rank)); if (!rank) ++empty; }
    double count = 0.7182725932495458 * 256 * 256 / sum;
    if (count <= 640 && empty) count = 256 * std::log(256.0 / empty);
    return count >= UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(count + 0.5);
}
void cardinality(CanRxStatistics& stats, const uint8_t (&registers)[256]) {
    stats.capacity_rejected_ids_estimate = rejectedEstimate(registers);
    const uint64_t total = uint64_t(stats.observed_ids) + stats.capacity_rejected_ids_estimate;
    stats.distinct_ids_estimate = total > UINT32_MAX ? UINT32_MAX : total;
}
}

CanRawStore::CanRawStore() { reset(); }
void CanRawStore::reset() {
    // Startup only; avoid a large temporary on the 4KB RX task stack.
    state_.count = 0; state_.statistics = CanRxStatistics{};
    memset(buckets_, 0, sizeof(buckets_));
    memset(rejected_cardinality_, 0, sizeof(rejected_cardinality_));
}
CanRawStore& canRawStore() { static CanRawStore store; return store; }
bool CanRawStore::receive(const CanRxFrame& frame, uint64_t uptime_ms) {
    if (frame.dlc > 8 || frame.can_id > (frame.extended ? 0x1FFFFFFFu : 0x7FFu)) {
        readError(); return false;
    }
    uint32_t key = frame.can_id | (frame.extended ? 0x80000000u : 0);
    key ^= key >> 16; key *= 0x7feb352du; key ^= key >> 15;
    key *= 0x846ca68bu; key ^= key >> 16;
    size_t bucket = key & (CAN_RAW_HASH_BUCKETS - 1);
    portENTER_CRITICAL(&lock_);
    auto& stats = state_.statistics;
    ++stats.frames_received;
    if (frame.extended) ++stats.extended;
    if (frame.rtr) ++stats.rtr;
    while (buckets_[bucket]) {
        const auto& slot = state_.frames[buckets_[bucket] - 1];
        if (slot.can_id == frame.can_id && slot.extended == frame.extended) break;
        bucket = (bucket + 1) & (CAN_RAW_HASH_BUCKETS - 1);
    }
    if (!buckets_[bucket]) {
        if (state_.count == CAN_STORE_CAPACITY) {
            ++stats.capacity_rejected_frames;
            const unsigned index = key & 255;
            uint32_t bits = key >> 8;
            uint8_t rank = 1;
            while (rank < 25 && !(bits & 1)) { ++rank; bits >>= 1; }
            if (rank > rejected_cardinality_[index]) rejected_cardinality_[index] = rank;
            portEXIT_CRITICAL(&lock_);
            return false; // KEEP EXISTING: known keys still update when full.
        }
        buckets_[bucket] = ++state_.count;
        ++stats.observed_ids;
    } else ++stats.frames_updated;
    auto& slot = state_.frames[buckets_[bucket] - 1];
    slot.can_id = frame.can_id; slot.extended = frame.extended; slot.rtr = frame.rtr;
    slot.dlc = frame.dlc;
    memset(slot.data, 0, sizeof(slot.data));
    if (!frame.rtr) memcpy(slot.data, frame.data, frame.dlc);
    slot.observed = true; slot.last_seen_uptime_ms = uptime_ms;
    ++stats.frames_stored;
    portEXIT_CRITICAL(&lock_);
    return true;
}
void CanRawStore::readError() {
    portENTER_CRITICAL(&lock_); ++state_.statistics.read_errors; portEXIT_CRITICAL(&lock_);
}
void CanRawStore::overflow(bool rx0, bool rx1) {
    portENTER_CRITICAL(&lock_);
    state_.statistics.controller_overflows += unsigned(rx0) + unsigned(rx1);
    portEXIT_CRITICAL(&lock_);
}
void CanRawStore::snapshot(CanRawSnapshot& out) const {
    uint8_t registers[256];
    portENTER_CRITICAL(&lock_);
    out.count = state_.count; out.statistics = state_.statistics;
    memcpy(out.frames, state_.frames, out.count * sizeof(out.frames[0]));
    memcpy(registers, rejected_cardinality_, sizeof(registers));
    portEXIT_CRITICAL(&lock_);
    cardinality(out.statistics, registers);
}
CanRawSnapshot CanRawStore::snapshot() const { CanRawSnapshot copy; snapshot(copy); return copy; }
CanRxStatistics CanRawStore::statistics() const {
    uint8_t registers[256];
    portENTER_CRITICAL(&lock_);
    auto copy = state_.statistics;
    memcpy(registers, rejected_cardinality_, sizeof(registers));
    portEXIT_CRITICAL(&lock_);
    cardinality(copy, registers); return copy;
}
