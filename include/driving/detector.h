#pragma once
#include "driving/config.h"

namespace driving {

enum class Transition : uint8_t { None, Qualified, Ended };

// Per-tick output of one detector, consumed by the Aggregator.
struct DetectorReport {
    Transition transition = Transition::None;
    bool active = false;     // ACTIVE after this tick (Ended => false)
    bool pending = false;    // PENDING after this tick
    bool available = false;  // metric computable this tick
    float metric = 0;
    uint64_t start_us = 0;   // component start (PENDING entry), valid while pending/active/qualified
    float peak = 0;          // peak since start (valid with Qualified)
    uint64_t peak_us = 0;
    uint64_t end_us = 0;     // last tick with metric >= exit (valid with Ended)
    bool signal_gap = false; // Ended because a required signal was lost
};

// One component state machine (docs/driving-v3/01_REQUISITI_E_LOGICA.md §3.1), same for all types:
// IDLE -> PENDING (metric >= entry, gate) -> ACTIVE (min duration + confirmation) -> IDLE
// (metric < exit for release_ms, or required signal lost => signal_gap).
class Detector {
public:
    void configure(ManeuverType type, const FamilyConfig& family, uint32_t release_ms);
    DetectorReport step(const TickSample&);
    ManeuverType type() const { return type_; }
    uint32_t rejected = 0; // PENDING that never qualified

    // Channels a type depends on (metric, gate, confirmation): scope of its quality.
    static uint32_t channels(ManeuverType);
    static Severity severity(const FamilyConfig&, float peak);

private:
    enum class State : uint8_t { Idle, Pending, Active };
    struct Evaluation { bool available = false, gate = false, confirm = false; float metric = 0; };
    Evaluation evaluate(const TickSample&) const;

    ManeuverType type_ = ManeuverType::Braking;
    FamilyConfig family_{};
    uint64_t release_us_ = 50000;
    State state_ = State::Idle;
    uint64_t start_us_ = 0, peak_us_ = 0, above_exit_us_ = 0, below_since_us_ = 0;
    float peak_ = 0;
    bool confirmed_ = false, below_ = false;
};

}
