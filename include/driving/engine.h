#pragma once
#include "driving/aggregator.h"

namespace driving {

// Host-testable composition: observations in, closed maneuvers out. Owned by one task.
// Tick order (docs/driving-v3/02_ARCHITETTURA.md §4): apply observations <= tick, sample,
// history, detectors in enum order, aggregator.
class Engine {
public:
    static constexpr unsigned pending_capacity = 512;
    static constexpr unsigned max_ticks_per_advance = 200;

    explicit Engine(const Config&);
    bool enabled() const { return enabled_; }
    void observe(const Observation&);
    // Processes every tick <= now_us - process_lag (bounded per call).
    void advance(uint64_t now_us, uint64_t queue_drops, Environment&);
    bool popClosed(Maneuver& out) { return aggregator_.pop(out); }

    const Config& config() const { return config_; }
    const TickHistory& history() const { return history_; }
    const SignalBank& signals() const { return bank_; }
    uint32_t rejected(ManeuverType t) const { return detectors_[typeIndex(t)].rejected; }
    uint32_t maneuversClosed() const { return aggregator_.closed; }
    uint32_t maneuversDropped() const { return aggregator_.dropped; }
    bool maneuverOpen() const { return aggregator_.open(); }

    uint64_t rx_frames = 0, ticks = 0;
    uint32_t late_observations = 0, tick_backlogs = 0, pending_overflows = 0;

private:
    void runTick(uint64_t tick_us, uint64_t queue_drops, Environment&);
    void applyHead();

    const Config config_;
    const bool enabled_;
    SignalBank bank_;
    TickHistory history_;
    Detector detectors_[type_count];
    Aggregator aggregator_;
    Observation pending_[pending_capacity];
    unsigned pending_head_ = 0, pending_count_ = 0;
    bool started_ = false;
    uint64_t next_tick_us_ = 0, last_tick_us_ = 0;
    TickSample sample_;
};

}
