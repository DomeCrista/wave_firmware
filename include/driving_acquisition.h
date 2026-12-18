#pragma once
#include "driving/types.h"
#include "freertos/FreeRTOS.h"
namespace driving {
struct IdHealth {
    uint32_t id = 0;
    uint64_t count = 0, last_us = 0, interval_us = 0, max_gap_us = 0;
};
struct AcquisitionHealth {
    uint64_t received = 0, dropped = 0, sequence = 0;
    unsigned occupancy = 0, high_watermark = 0;
    IdHealth ids[16]{};
};
class ObservationQueue {
public:
    static constexpr unsigned capacity = 256;
    void push(Observation o) {
        portENTER_CRITICAL(&lock_);
        o.sequence = ++health_.sequence; ++health_.received;
        for (auto& h : health_.ids) {
            if (!h.count || h.id == o.id) {
                h.id = o.id;
                if (h.count && o.time_us >= h.last_us) {
                    h.interval_us = o.time_us - h.last_us;
                    if (h.interval_us > h.max_gap_us) h.max_gap_us = h.interval_us;
                }
                ++h.count; h.last_us = o.time_us; break;
            }
        }
        if (health_.occupancy == capacity) ++health_.dropped; // DROP NEWEST; keep queued order.
        else {
            data_[(head_ + health_.occupancy++) % capacity] = o;
            if (health_.occupancy > health_.high_watermark) health_.high_watermark = health_.occupancy;
        }
        portEXIT_CRITICAL(&lock_);
    }
    bool pop(Observation& o) {
        portENTER_CRITICAL(&lock_);
        if (!health_.occupancy) { portEXIT_CRITICAL(&lock_); return false; }
        o = data_[head_]; head_ = (head_ + 1) % capacity; --health_.occupancy;
        portEXIT_CRITICAL(&lock_); return true;
    }
    AcquisitionHealth health() const {
        portENTER_CRITICAL(&lock_); auto h = health_; portEXIT_CRITICAL(&lock_); return h;
    }
    unsigned occupancy() const {
        portENTER_CRITICAL(&lock_); const auto n=health_.occupancy; portEXIT_CRITICAL(&lock_); return n;
    }
    uint64_t dropped() const {
        portENTER_CRITICAL(&lock_); const auto n=health_.dropped; portEXIT_CRITICAL(&lock_); return n;
    }
private:
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    Observation data_[capacity]{};
    unsigned head_ = 0;
    AcquisitionHealth health_{};
};
inline ObservationQueue& acquisition() { static ObservationQueue q; return q; }
// The 6 IDs decoded by Driving v3 (driving::SignalBank). CanRawStore/telemetry v5 receive every
// frame independently of this list.
inline bool acquisitionId(uint32_t id) {
    switch (id) {
    case 0x208: case 0x305: case 0x348: case 0x38D: case 0x3CD: case 0x56E: return true;
    default: return false;
    }
}
inline void receive(const Observation& o) { if (acquisitionId(o.id)) acquisition().push(o); }
}
