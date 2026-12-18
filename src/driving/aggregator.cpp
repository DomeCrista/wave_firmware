#include "driving/aggregator.h"
#include <algorithm>
#include <cmath>

namespace driving {
namespace {

// Tie-break between non-JERK types of equal severity.
int priority(ManeuverType t) {
    switch (t) {
    case ManeuverType::Braking: return 3;
    case ManeuverType::Steering: return 2;
    case ManeuverType::Acceleration: return 1;
    case ManeuverType::Jerk: return 0;
    }
    return 0;
}

float normalized(const Component& c) { return c.entry > 0 ? c.peak / c.entry : 0; }

bool better(const Component& a, const Component& b) {
    if (a.severity != b.severity) return a.severity > b.severity;
    if (priority(a.type) != priority(b.type)) return priority(a.type) > priority(b.type);
    return normalized(a) > normalized(b);
}

}

Aggregator::Aggregator(const Config& config, const TickHistory& history, const SignalBank& bank)
    : config_(config), history_(history), bank_(bank) {
    for (auto& s : slot_) s = -1;
}

void Aggregator::step(uint64_t t, const DetectorReport (&reports)[type_count], uint64_t queue_drops, Environment& env) {
    for (unsigned i = 0; i < type_count; ++i) {
        const auto& r = reports[i];
        if (r.transition != Transition::Qualified) continue;
        if (!open_) openManeuver(r.start_us, t, queue_drops, env, nullptr);
        addComponent(typeAt(i), r.start_us, r.peak, r.peak_us);
    }
    if (!open_) return;

    bool active = false;
    for (unsigned i = 0; i < type_count; ++i) {
        const auto& r = reports[i];
        if (r.transition == Transition::Ended && r.signal_gap) current_.flags |= SignalGap;
        if (slot_[i] >= 0) {
            auto& c = current_.components[slot_[i]];
            if (r.active && r.metric > c.peak) { c.peak = r.metric; c.peak_us = t; }
            if (r.transition == Transition::Ended) {
                c.end_us = std::max(c.start_us, r.end_us);
                c.signal_gap = r.signal_gap;
                slot_[i] = -1;
            }
        }
        active = active || r.active;
    }
    if (active) last_activity_us_ = t;

    const uint64_t merge_us = uint64_t(config_.merge_gap_ms) * 1000;
    if (t - current_.start_us >= uint64_t(config_.max_maneuver_ms) * 1000) {
        // Forced close. Components still active continue in a linked maneuver.
        float metric[type_count]{};
        bool carry[type_count]{};
        for (unsigned i = 0; i < type_count; ++i) {
            if (!reports[i].active) continue;
            carry[i] = true;
            metric[i] = reports[i].metric;
            if (slot_[i] >= 0) { current_.components[slot_[i]].end_us = t; slot_[i] = -1; }
        }
        current_.flags |= Truncated;
        const uint64_t previous = current_.id;
        close(t, queue_drops, env);
        bool any = false;
        for (bool c : carry) any = any || c;
        if (!any) return;
        openManeuver(t, t, queue_drops, env, &previous);
        for (unsigned i = 0; i < type_count; ++i) if (carry[i]) addComponent(typeAt(i), t, metric[i], t);
        return;
    }
    // A component that started inside the merge window keeps the maneuver open until it
    // qualifies or is rejected: a pause shorter than merge_gap never splits a maneuver.
    bool waiting = false;
    for (const auto& r : reports) waiting = waiting || (r.pending && r.start_us < last_activity_us_ + merge_us);
    if (!active && !waiting && t - last_activity_us_ >= merge_us) close(t, queue_drops, env);
}

void Aggregator::openManeuver(uint64_t start_us, uint64_t t, uint64_t queue_drops, Environment& env,
                              const uint64_t* continues) {
    static const Maneuver empty; // no ~600 B temporary on the task stack
    current_ = empty;
    current_.id = ++next_id_;
    current_.start_us = start_us;
    if (continues) { current_.has_continues = true; current_.continues_id = *continues; }
    for (auto& s : slot_) s = -1;
    used_channels_ = 0;
    drops_at_open_ = queue_drops;
    last_activity_us_ = t;
    open_ = true;
    Position p;
    if (env.position(p) && p.valid && p.fix_age_ms <= config_.position_max_age_ms) current_.start_position = p;
    else current_.flags |= NoPosition;
    utc_valid_ = env.utcReference(utc_ms_, utc_mono_us_);
}

void Aggregator::addComponent(ManeuverType type, uint64_t start_us, float peak, uint64_t peak_us) {
    used_channels_ |= Detector::channels(type);
    if (current_.has_continues) start_us = std::max(start_us, current_.start_us);
    else current_.start_us = std::min(current_.start_us, start_us);
    if (current_.component_count >= max_components) { current_.flags |= ComponentsOverflow; return; }
    const unsigned index = current_.component_count++;
    auto& c = current_.components[index];
    c = Component{};
    c.type = type;
    c.start_us = c.end_us = start_us;
    c.peak = peak;
    c.peak_us = std::max(peak_us, start_us);
    c.entry = config_.of(type).entry;
    slot_[typeIndex(type)] = int(index);
}

void Aggregator::close(uint64_t t, uint64_t queue_drops, Environment& env) {
    auto& m = current_;
    for (auto& s : slot_) s = -1;
    std::sort(m.components, m.components + m.component_count,
              [](const Component& a, const Component& b) { return a.start_us < b.start_us; });
    m.end_us = m.start_us;
    for (unsigned i = 0; i < m.component_count; ++i) {
        auto& c = m.components[i];
        c.severity = Detector::severity(config_.of(c.type), c.peak);
        if (c.severity == Severity::None) c.severity = Severity::Low; // qualified at entry by definition
        m.end_us = std::max(m.end_us, c.end_us);
        if (c.severity > m.severity) m.severity = c.severity;
    }
    choosePrimary();
    foldPeaks();
    m.missed_samples = bank_.missedBetween(m.start_us, m.end_us, used_channels_);
    if (queue_drops > drops_at_open_) m.flags |= QueueLoss;
    Position p;
    if (env.position(p) && p.valid && p.fix_age_ms <= config_.position_max_age_ms) m.end_position = p;
    const uint64_t utc_age_us = m.start_us > utc_mono_us_ ? m.start_us - utc_mono_us_ : utc_mono_us_ - m.start_us;
    if (utc_valid_ && utc_age_us <= uint64_t(config_.utc_max_age_ms) * 1000) {
        m.has_utc = true;
        m.start_utc_ms = uint64_t(int64_t(utc_ms_) + (int64_t(m.start_us) - int64_t(utc_mono_us_)) / 1000);
    } else {
        m.flags |= NoUtc;
    }
    const uint64_t pre_us = uint64_t(config_.trace_pre_ms) * 1000;
    m.trace_from_us = m.start_us > pre_us ? m.start_us - pre_us : 0;
    m.trace_to_us = std::min(m.end_us + uint64_t(config_.trace_post_ms) * 1000, t);
    if (history_.end() == history_.begin() || history_.at(history_.begin()).time_us > m.trace_from_us)
        m.flags |= TracePartial;
    open_ = false;
    ++closed;
    if (closed_count_ == closed_capacity) { ++dropped; return; }
    closed_[(closed_head_ + closed_count_) % closed_capacity] = m;
    ++closed_count_;
}

bool Aggregator::pop(Maneuver& out) {
    if (!closed_count_) return false;
    out = closed_[closed_head_];
    closed_head_ = (closed_head_ + 1) % closed_capacity;
    --closed_count_;
    return true;
}

void Aggregator::choosePrimary() {
    auto& m = current_;
    int best = -1;
    for (int pass = 0; pass < 2 && best < 0; ++pass) {      // pass 0: non-JERK; pass 1: JERK only
        for (unsigned i = 0; i < m.component_count; ++i) {
            const auto& c = m.components[i];
            if ((c.type == ManeuverType::Jerk) != (pass == 1)) continue;
            if (best < 0 || better(c, m.components[best])) best = int(i);
        }
    }
    m.primary = best >= 0 ? m.components[best].type : ManeuverType::Jerk;
}

void Aggregator::foldPeaks() {
    auto& m = current_;
    Peaks p;
    bool speed_seen = false, steering_seen = false;
    float steering_min = 0, steering_max = 0, pivot = 0, extreme = 0;
    int direction = 0;
    uint32_t last_gear = 0;
    uint64_t last_shift_us = 0;
    constexpr float reversal_deg = 3.0f;
    for (uint64_t i = history_.lowerBound(m.start_us); i < history_.end(); ++i) {
        const auto& s = history_.at(i);
        if (s.time_us > m.end_us) break;
        if (s.has(Channel::Speed)) {
            const float v = s.get(Channel::Speed);
            if (!speed_seen) { p.speed_start_kmh = v; speed_seen = true; }
            p.speed_end_kmh = v;
            p.speed_max_kmh = std::max(p.speed_max_kmh, v);
        }
        if (s.hasDerived(DerivedAx)) {
            p.max_decel = std::max(p.max_decel, -s.ax);
            p.max_accel = std::max(p.max_accel, s.ax);
        }
        if (s.has(Channel::LatAccel)) p.max_lat_accel = std::max(p.max_lat_accel, std::fabs(s.get(Channel::LatAccel)));
        if (s.hasDerived(DerivedJx)) p.max_long_jerk = std::max(p.max_long_jerk, std::fabs(s.jx));
        if (s.hasDerived(DerivedJy)) p.max_lat_jerk = std::max(p.max_lat_jerk, std::fabs(s.jy));
        if (s.hasDerived(DerivedSteeringRate))
            p.max_steering_rate_dps = std::max(p.max_steering_rate_dps, std::fabs(s.steering_rate));
        if (s.has(Channel::Steering)) {
            const float d = s.get(Channel::Steering);
            if (!steering_seen) { steering_seen = true; steering_min = steering_max = pivot = extreme = d; }
            steering_min = std::min(steering_min, d);
            steering_max = std::max(steering_max, d);
            // Zig-zag with 3 deg hysteresis: counts direction reversals after the first movement.
            if (direction == 0) {
                if (d - pivot >= reversal_deg) { direction = 1; extreme = d; }
                else if (pivot - d >= reversal_deg) { direction = -1; extreme = d; }
            } else if (direction > 0) {
                if (d > extreme) extreme = d;
                else if (extreme - d >= reversal_deg) { ++p.steering_reversals; direction = -1; extreme = d; }
            } else {
                if (d < extreme) extreme = d;
                else if (d - extreme >= reversal_deg) { ++p.steering_reversals; direction = 1; extreme = d; }
            }
        }
        if (s.has(Channel::BrakePressure)) p.max_brake_pressure_bar = std::max(p.max_brake_pressure_bar, s.get(Channel::BrakePressure));
        if (s.has(Channel::Pedal)) p.max_pedal_pct = std::max(p.max_pedal_pct, s.get(Channel::Pedal));
        if (s.has(Channel::Rpm)) p.max_rpm = std::max(p.max_rpm, s.get(Channel::Rpm));
        if (s.has(Channel::Gear)) {
            // 0 (neutral, also shown during a shift) is ignored: 2 -> 0 -> 3 is one change.
            const uint32_t g = uint32_t(std::lround(s.get(Channel::Gear)));
            if (g) {
                if (!p.gear_start) p.gear_start = g;
                if (last_gear && g != last_gear) {
                    ++p.gear_changes;
                    if (last_shift_us) {
                        const uint32_t interval = uint32_t((s.time_us - last_shift_us) / 1000);
                        p.min_shift_interval_ms = p.has_min_shift_interval ? std::min(p.min_shift_interval_ms, interval) : interval;
                        p.has_min_shift_interval = true;
                    }
                    last_shift_us = s.time_us;
                }
                last_gear = g;
                p.gear_end = g;
            }
        }
    }
    if (steering_seen) p.steering_amplitude_deg = steering_max - steering_min;
    p.came_to_stop = speed_seen && p.speed_end_kmh < 2.0f;
    p.launch = speed_seen && p.speed_start_kmh < 5.0f && m.primary == ManeuverType::Acceleration;
    m.peaks = p;
}

}
