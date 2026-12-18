#include "driving/detector.h"
#include <cmath>

namespace driving {

void Detector::configure(ManeuverType type, const FamilyConfig& family, uint32_t release_ms) {
    type_ = type;
    family_ = family;
    release_us_ = uint64_t(release_ms) * 1000;
    state_ = State::Idle;
}

uint32_t Detector::channels(ManeuverType t) {
    switch (t) {
    case ManeuverType::Braking: return channelBit(Channel::Speed) | channelBit(Channel::BrakePressure) | channelBit(Channel::BrakePedal);
    case ManeuverType::Acceleration: return channelBit(Channel::Speed) | channelBit(Channel::Pedal);
    case ManeuverType::Steering: return channelBit(Channel::LatAccel) | channelBit(Channel::Speed) | channelBit(Channel::Steering);
    case ManeuverType::Jerk: return channelBit(Channel::LongAccel) | channelBit(Channel::LatAccel) | channelBit(Channel::Speed);
    }
    return 0;
}

Severity Detector::severity(const FamilyConfig& f, float peak) {
    if (peak >= f.high) return Severity::High;
    if (peak >= f.medium) return Severity::Medium;
    if (peak >= f.entry) return Severity::Low;
    return Severity::None;
}

Detector::Evaluation Detector::evaluate(const TickSample& s) const {
    Evaluation e;
    const float speed = s.get(Channel::Speed);
    switch (type_) {
    case ManeuverType::Braking:
        e.available = s.hasDerived(DerivedAx);
        e.metric = -s.ax;
        e.gate = speed >= family_.min_speed_kmh;
        e.confirm = (s.has(Channel::BrakePressure) && s.get(Channel::BrakePressure) >= family_.confirm) ||
                    (s.has(Channel::BrakePedal) && s.get(Channel::BrakePedal) >= 0.5f);
        break;
    case ManeuverType::Acceleration:
        e.available = s.hasDerived(DerivedAx);
        e.metric = s.ax;
        e.gate = speed >= family_.min_speed_kmh;
        e.confirm = s.has(Channel::Pedal) && s.get(Channel::Pedal) >= family_.confirm;
        break;
    case ManeuverType::Steering:
        e.available = s.hasDerived(DerivedJy) && s.has(Channel::Speed);
        e.metric = std::fabs(s.jy);
        e.gate = speed >= family_.min_speed_kmh;
        e.confirm = s.hasDerived(DerivedSteeringRate) && std::fabs(s.steering_rate) >= family_.confirm;
        break;
    case ManeuverType::Jerk:
        e.available = s.hasDerived(DerivedJx) && s.hasDerived(DerivedJy) && s.has(Channel::Speed);
        e.metric = std::sqrt(s.jx * s.jx + s.jy * s.jy);
        e.gate = speed >= family_.min_speed_kmh;
        e.confirm = true;
        break;
    }
    if (!(e.metric > 0)) e.metric = 0; // also clears NaN
    return e;
}

DetectorReport Detector::step(const TickSample& s) {
    DetectorReport r;
    const Evaluation e = evaluate(s);
    const uint64_t t = s.time_us;
    r.available = e.available;
    r.metric = e.available ? e.metric : 0;

    if (!e.available) {
        if (state_ == State::Pending) ++rejected;
        if (state_ == State::Active) {
            r.transition = Transition::Ended;
            r.start_us = start_us_;
            r.end_us = above_exit_us_;
            r.signal_gap = true;
        }
        state_ = State::Idle;
        return r;
    }

    switch (state_) {
    case State::Idle:
        if (e.metric >= family_.entry && e.gate) {
            state_ = State::Pending;
            start_us_ = peak_us_ = above_exit_us_ = t;
            peak_ = e.metric;
            confirmed_ = e.confirm;
            below_ = false;
        }
        break;
    case State::Pending:
        if (e.metric < family_.entry) { ++rejected; state_ = State::Idle; break; }
        if (e.metric > peak_) { peak_ = e.metric; peak_us_ = t; }
        confirmed_ = confirmed_ || e.confirm;
        above_exit_us_ = t;
        break;
    case State::Active:
        if (e.metric > peak_) { peak_ = e.metric; peak_us_ = t; }
        if (e.metric >= family_.exit) { above_exit_us_ = t; below_ = false; break; }
        if (!below_) { below_ = true; below_since_us_ = t; }
        if (t - below_since_us_ >= release_us_) {
            r.transition = Transition::Ended;
            r.start_us = start_us_;
            r.end_us = above_exit_us_;
            state_ = State::Idle;
            return r;
        }
        break;
    }

    if (state_ == State::Pending && confirmed_ &&
        t - start_us_ >= uint64_t(family_.min_duration_ms) * 1000) {
        state_ = State::Active;
        r.transition = Transition::Qualified;
        r.peak = peak_;
        r.peak_us = peak_us_;
    }
    r.active = state_ == State::Active;
    r.pending = state_ == State::Pending;
    r.start_us = start_us_;
    return r;
}

}
