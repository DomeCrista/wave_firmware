#pragma once
#include "driving/detector.h"
#include "driving/signal_bank.h"
#include "driving/tick_history.h"

namespace driving {

// The arbiter (docs/driving-v3/01_REQUISITI_E_LOGICA.md §4): merges overlapping or close
// components into one maneuver. Runs in the single Driving task, once per tick, after all
// detectors, in fixed order: no shared state, no locks.
class Aggregator {
public:
    Aggregator(const Config&, const TickHistory&, const SignalBank&);
    void step(uint64_t tick_us, const DetectorReport (&reports)[type_count], uint64_t queue_drops, Environment&);
    bool pop(Maneuver& out);
    bool open() const { return open_; }
    uint32_t closed = 0, dropped = 0;

    static constexpr unsigned closed_capacity = 4;

private:
    void openManeuver(uint64_t start_us, uint64_t tick_us, uint64_t queue_drops, Environment&, const uint64_t* continues);
    void addComponent(ManeuverType, uint64_t start_us, float peak, uint64_t peak_us);
    void close(uint64_t tick_us, uint64_t queue_drops, Environment&);
    void choosePrimary();
    void foldPeaks();

    const Config& config_;
    const TickHistory& history_;
    const SignalBank& bank_;
    bool open_ = false;
    Maneuver current_;
    int slot_[type_count];
    uint32_t used_channels_ = 0;
    uint64_t drops_at_open_ = 0, last_activity_us_ = 0, next_id_ = 0;
    bool utc_valid_ = false;
    uint64_t utc_ms_ = 0, utc_mono_us_ = 0;
    Maneuver closed_[closed_capacity];
    unsigned closed_head_ = 0, closed_count_ = 0;
};

}
