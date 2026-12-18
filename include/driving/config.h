#pragma once
#include "driving/types.h"

// Single detector configuration, physical units. Defaults are starting points to tune on
// real drives (docs/driving-v3/01_REQUISITI_E_LOGICA.md §3, §8).
namespace driving {

constexpr uint32_t detector_version = 3;
constexpr uint32_t schema_version = 3;
constexpr unsigned id_count = 6;

struct FamilyConfig {
    float entry, exit, medium, high; // metric thresholds; entry = LOW severity
    uint32_t min_duration_ms;        // above entry before qualification
    float min_speed_kmh;             // gate checked at component start
    float confirm;                   // BRAKING bar, ACCELERATION %, STEERING deg/s, JERK unused
};

struct IdConfig {
    uint32_t id;
    uint32_t nominal_period_us; // initial estimate; refined at runtime
};

struct Config {
    uint32_t tick_ms, process_lag_ms, trace_period_ms, trace_pre_ms, trace_post_ms;
    uint32_t merge_gap_ms, max_maneuver_ms, release_ms, stale_periods;
    uint32_t position_max_age_ms, utc_max_age_ms, health_period_ms;
    float tau_ax_ms, tau_jerk_ms, tau_steering_ms;
    FamilyConfig family[type_count];   // index = typeIndex()
    float max_rate[channel_count];     // plausibility limit per second, 0 = unchecked
    IdConfig ids[id_count];

    static Config defaults();
    // history_ticks = TickHistory capacity: the whole trace window must fit.
    bool valid(unsigned history_ticks) const;
    uint32_t hash() const;
    const FamilyConfig& of(ManeuverType t) const { return family[typeIndex(t)]; }
};

}
