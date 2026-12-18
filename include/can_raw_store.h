#pragma once
#include <stddef.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"

#ifndef CAN_RAW_CAPACITY
#define CAN_RAW_CAPACITY 2304
#endif
#ifndef CAN_RAW_HASH_BUCKETS
#define CAN_RAW_HASH_BUCKETS 8192
#endif
static constexpr size_t CAN_STORE_CAPACITY = CAN_RAW_CAPACITY;
static_assert(CAN_RAW_CAPACITY > 0 && CAN_RAW_CAPACITY < 65535, "16-bit indices");
static_assert((CAN_RAW_HASH_BUCKETS & (CAN_RAW_HASH_BUCKETS - 1)) == 0 &&
              CAN_RAW_HASH_BUCKETS >= 2 * CAN_RAW_CAPACITY, "Hash load <= 50%");
struct CanRxFrame {
    uint32_t can_id = 0;
    uint8_t data[8]{};
    uint8_t dlc = 0;
    bool extended = false, rtr = false;
};
struct RawCanSnapshot {
    uint64_t last_seen_uptime_ms = 0;
    uint32_t can_id = 0;
    uint8_t data[8]{};
    uint8_t dlc = 0;
    bool observed = false, extended = false, rtr = false;
};
struct CanRxStatistics {
    uint64_t frames_received = 0, read_errors = 0, controller_overflows = 0;
    uint64_t frames_stored = 0, frames_updated = 0, capacity_rejected_frames = 0;
    uint64_t extended = 0, rtr = 0;
    uint32_t observed_ids = 0; // Exact admitted distinct keys.
    uint32_t capacity_rejected_ids_estimate = 0; // HLL256; ~6.5% standard error.
    uint32_t distinct_ids_estimate = 0; // Exact admitted + estimated rejected keys.
};
struct CanRawSnapshot {
    RawCanSnapshot frames[CAN_STORE_CAPACITY];
    CanRxStatistics statistics;
    size_t count = 0;
};
// Fixed internal RAM, no allocation on RX. No SPI/encoding/network under this lock.
class CanRawStore {
public:
    CanRawStore();
    void reset(); // Initialization only, before RX starts.
    bool receive(const CanRxFrame&, uint64_t uptime_ms);
    void readError();
    void overflow(bool rx0, bool rx1);
    void snapshot(CanRawSnapshot&) const;
    CanRawSnapshot snapshot() const; // Host convenience; firmware uses static destination.
    CanRxStatistics statistics() const;
private:
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    CanRawSnapshot state_{};
    uint8_t rejected_cardinality_[256]{}; // Bounded distinct-key estimator after saturation.
    uint16_t buckets_[CAN_RAW_HASH_BUCKETS]{}; // slot + 1; zero = empty.
};
CanRawStore& canRawStore();
