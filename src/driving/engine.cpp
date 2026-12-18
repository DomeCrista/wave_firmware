#include "driving/engine.h"

namespace driving {

Engine::Engine(const Config& config)
    : config_(config), enabled_(config.valid(TickHistory::capacity)), bank_(config_),
      aggregator_(config_, history_, bank_) {
    for (unsigned i = 0; i < type_count; ++i)
        detectors_[i].configure(typeAt(i), config_.family[i], config_.release_ms);
}

void Engine::observe(const Observation& o) {
    if (!enabled_) return;
    ++rx_frames;
    if (started_ && o.time_us <= last_tick_us_) ++late_observations; // applied at the next tick
    if (pending_count_ == pending_capacity) {
        // Should not happen (150 ms of traffic is ~60 frames). Apply the oldest early rather than lose it.
        ++pending_overflows;
        applyHead();
    }
    pending_[(pending_head_ + pending_count_) % pending_capacity] = o;
    ++pending_count_;
}

void Engine::advance(uint64_t now_us, uint64_t queue_drops, Environment& env) {
    if (!enabled_) return;
    const uint64_t tick_us = uint64_t(config_.tick_ms) * 1000;
    const uint64_t lag_us = uint64_t(config_.process_lag_ms) * 1000;
    if (!started_) {
        if (!pending_count_) return;
        next_tick_us_ = pending_[pending_head_].time_us / tick_us * tick_us + tick_us;
        started_ = true;
    }
    if (now_us < lag_us) return;
    const uint64_t limit = now_us - lag_us;
    unsigned budget = max_ticks_per_advance;
    while (next_tick_us_ <= limit && budget) {
        runTick(next_tick_us_, queue_drops, env);
        next_tick_us_ += tick_us;
        --budget;
    }
    if (next_tick_us_ <= limit) ++tick_backlogs; // caught up in the next calls; history stays contiguous
}

void Engine::applyHead() {
    const Observation& o = pending_[pending_head_];
    // Lookahead: later frames of the same ID still pending bound this frame's real time.
    uint64_t following[SignalBank::max_lookahead];
    unsigned found = 0;
    for (unsigned k = 1; k < pending_count_ && found < SignalBank::max_lookahead; ++k) {
        const Observation& next = pending_[(pending_head_ + k) % pending_capacity];
        if (next.id == o.id && !next.flags) following[found++] = next.time_us;
    }
    bank_.apply(o, following, found);
    pending_head_ = (pending_head_ + 1) % pending_capacity;
    --pending_count_;
}

void Engine::runTick(uint64_t t, uint64_t queue_drops, Environment& env) {
    while (pending_count_ && pending_[pending_head_].time_us <= t) applyHead();
    bank_.sample(t, sample_);
    history_.push(sample_);
    DetectorReport reports[type_count];
    for (unsigned i = 0; i < type_count; ++i) reports[i] = detectors_[i].step(sample_);
    aggregator_.step(t, reports, queue_drops, env);
    last_tick_us_ = t;
    ++ticks;
}

}
