#include "driving/config.h"
#include <cstring>

namespace driving {

Config Config::defaults() {
    Config c;
    std::memset(&c, 0, sizeof(c));
    c.tick_ms = 10;
    c.process_lag_ms = 150;      // log 2026-11-04: latency_max_us=110563 between SPI read and processing
    c.trace_period_ms = 50;
    c.trace_pre_ms = 2000;
    c.trace_post_ms = 1000;
    c.merge_gap_ms = 1000;
    c.max_maneuver_ms = 20000;
    c.release_ms = 50;
    c.stale_periods = 3;
    c.position_max_age_ms = 3000;
    c.utc_max_age_ms = 600000;
    c.health_period_ms = 60000;
    c.tau_ax_ms = 50;
    c.tau_jerk_ms = 40;
    c.tau_steering_ms = 30;
    //                                          entry exit medium high  min_ms min_kmh confirm
    // Tarate sui 14 viaggi del 2026-11 (1231 manovre, 80 % JERK, 76 % dei STEERING in HIGH con le soglie precedenti).
    c.family[typeIndex(ManeuverType::Braking)]      = {3.0f, 1.8f, 4.0f, 5.5f, 200, 5.0f, 5.0f};
    c.family[typeIndex(ManeuverType::Acceleration)] = {2.0f, 1.2f, 3.0f, 4.0f, 300, 0.0f, 20.0f};
    c.family[typeIndex(ManeuverType::Steering)]     = {10.0f, 6.0f, 15.0f, 22.0f, 200, 15.0f, 60.0f};
    c.family[typeIndex(ManeuverType::Jerk)]         = {25.0f, 15.0f, 35.0f, 50.0f, 150, 15.0f, 0.0f};
    c.max_rate[unsigned(Channel::Speed)] = 90;          // km/h per s
    c.max_rate[unsigned(Channel::LongAccel)] = 150;     // m/s3
    c.max_rate[unsigned(Channel::LatAccel)] = 150;      // m/s3
    c.max_rate[unsigned(Channel::Steering)] = 1800;     // deg/s
    c.max_rate[unsigned(Channel::BrakePressure)] = 3000; // bar/s
    c.max_rate[unsigned(Channel::Pedal)] = 3000;        // %/s
    c.max_rate[unsigned(Channel::Rpm)] = 20000;         // rpm/s
    // Periods not measured yet: 20 ms initial estimate, refined per ID at runtime.
    const uint32_t ids[id_count] = {0x208, 0x305, 0x348, 0x38D, 0x3CD, 0x56E};
    for (unsigned i = 0; i < id_count; ++i) c.ids[i] = {ids[i], 20000};
    return c;
}

bool Config::valid(unsigned history_ticks) const {
    if (!tick_ms || !trace_period_ms || trace_period_ms % tick_ms) return false;
    if (stale_periods < 2 || !release_ms || release_ms >= merge_gap_ms) return false;
    if (trace_post_ms > merge_gap_ms || max_maneuver_ms <= merge_gap_ms) return false;
    if (!(tau_ax_ms > 0) || !(tau_jerk_ms > 0) || !(tau_steering_ms > 0)) return false;
    if (!health_period_ms || !position_max_age_ms) return false;
    // Window read at close: [start - pre, close], close <= start + max + merge.
    // 256 ticks of margin cover the ticks processed after a close in the same advance().
    const uint64_t window = (uint64_t(trace_pre_ms) + max_maneuver_ms + merge_gap_ms) / tick_ms;
    if (window + 256 > history_ticks) return false;
    for (const auto& f : family) {
        if (!(f.exit > 0) || !(f.exit < f.entry) || !(f.entry < f.medium) || !(f.medium < f.high)) return false;
        if (!f.min_duration_ms || f.min_speed_kmh < 0 || f.confirm < 0) return false;
    }
    for (float r : max_rate) if (r < 0) return false;
    for (const auto& id : ids) if (!id.id || !id.nominal_period_us) return false;
    return true;
}

namespace {
struct Fnv {
    uint32_t h = 2166136261u;
    void word(uint32_t v) {
        for (unsigned i = 0; i < 4; ++i) { h ^= (v >> (8 * i)) & 0xFF; h *= 16777619u; }
    }
    void real(float f) { uint32_t v; std::memcpy(&v, &f, sizeof(v)); word(v); }
};
}

// Canonical field order; any change of order or content changes the hash.
uint32_t Config::hash() const {
    Fnv f;
    const uint32_t words[] = {tick_ms, process_lag_ms, trace_period_ms, trace_pre_ms, trace_post_ms,
        merge_gap_ms, max_maneuver_ms, release_ms, stale_periods, position_max_age_ms, utc_max_age_ms,
        health_period_ms};
    for (uint32_t w : words) f.word(w);
    f.real(tau_ax_ms); f.real(tau_jerk_ms); f.real(tau_steering_ms);
    for (const auto& c : family) {
        f.real(c.entry); f.real(c.exit); f.real(c.medium); f.real(c.high);
        f.word(c.min_duration_ms); f.real(c.min_speed_kmh); f.real(c.confirm);
    }
    for (float r : max_rate) f.real(r);
    for (const auto& id : ids) { f.word(id.id); f.word(id.nominal_period_us); }
    f.word(detector_version);
    return f.h;
}

}
