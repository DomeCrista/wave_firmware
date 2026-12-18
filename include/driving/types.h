#pragma once
#include <stdint.h>
#include <stddef.h>

// Driving Maneuvers v3 — shared runtime types. Specification: docs/driving-v3/.
// Host-portable: no FreeRTOS, MQTT or GNSS dependency.
namespace driving {

// Raw CAN frame copied by CanRx. time_us is esp_timer at SPI read, NOT bus arrival:
// frames drained in one burst can be microseconds apart (see SignalBank).
struct Observation {
    uint64_t time_us = 0, sequence = 0;
    uint32_t id = 0;
    uint8_t data[8]{};
    uint8_t dlc = 0, flags = 0; // bit0 extended, bit1 RTR
};

// Order is the trace channel order (TraceChunk tags 6..14); BrakePedal is not traced.
enum class Channel : uint8_t { Speed, LongAccel, LatAccel, Yaw, Steering, BrakePressure, Pedal, Rpm, Gear, BrakePedal };
constexpr unsigned channel_count = 10;
constexpr unsigned trace_channel_count = 9;
constexpr uint32_t channelBit(Channel c) { return 1u << unsigned(c); }

enum class Quality : uint8_t { Missing, Valid, Stale, Invalid };

// Values equal the wire enum driving_v3_ManeuverType.
enum class ManeuverType : uint8_t { Braking = 1, Acceleration = 2, Steering = 3, Jerk = 4 };
constexpr unsigned type_count = 4;
constexpr unsigned typeIndex(ManeuverType t) { return unsigned(t) - 1; }
constexpr ManeuverType typeAt(unsigned index) { return ManeuverType(index + 1); }

enum class Severity : uint8_t { None = 0, Low = 1, Medium = 2, High = 3 };

enum QualityFlag : uint32_t {
    SignalGap = 1, QueueLoss = 2, Truncated = 4, TracePartial = 8,
    TraceDropped = 16, NoPosition = 32, NoUtc = 64, ComponentsOverflow = 128
};

enum DerivedBit : uint8_t { DerivedAx = 1, DerivedJx = 2, DerivedJy = 4, DerivedSteeringRate = 8 };

// Every signal at one tick. value[] keeps the last accepted value even when not valid.
struct TickSample {
    uint64_t time_us = 0;
    float value[channel_count]{};
    float ax = 0;            // m/s2, d(speed)/dt
    float jx = 0, jy = 0;    // m/s3, d(LongAccel)/dt, d(LatAccel)/dt
    float steering_rate = 0; // deg/s, signed
    uint16_t valid = 0;      // channelBit(Channel)
    uint8_t derived = 0;     // DerivedBit
    bool has(Channel c) const { return (valid & channelBit(c)) != 0; }
    bool hasDerived(DerivedBit d) const { return (derived & d) != 0; }
    float get(Channel c) const { return value[unsigned(c)]; }
};

struct Position {
    bool valid = false;
    int32_t lat_e7 = 0, lon_e7 = 0;
    uint32_t fix_age_ms = 0;
    bool hdop_valid = false;
    uint32_t hdop_x10 = 0;
};

constexpr unsigned max_components = 8;

struct Component {
    ManeuverType type = ManeuverType::Braking;
    Severity severity = Severity::None;
    uint64_t start_us = 0, end_us = 0, peak_us = 0;
    float peak = 0, entry = 0;
    bool signal_gap = false;
};

struct Peaks {
    float speed_start_kmh = 0, speed_end_kmh = 0, speed_max_kmh = 0;
    bool came_to_stop = false, launch = false;
    float max_decel = 0, max_accel = 0, max_lat_accel = 0;
    float max_long_jerk = 0, max_lat_jerk = 0;
    float max_steering_rate_dps = 0, steering_amplitude_deg = 0;
    uint32_t steering_reversals = 0;
    float max_brake_pressure_bar = 0, max_pedal_pct = 0, max_rpm = 0;
    uint32_t gear_start = 0, gear_end = 0, gear_changes = 0;
    bool has_min_shift_interval = false;
    uint32_t min_shift_interval_ms = 0;
};

struct Maneuver {
    uint64_t id = 0, start_us = 0, end_us = 0;
    bool has_continues = false;
    uint64_t continues_id = 0;
    ManeuverType primary = ManeuverType::Braking;
    Severity severity = Severity::None;
    uint32_t flags = 0;
    bool has_utc = false;
    uint64_t start_utc_ms = 0;
    Position start_position, end_position;
    Component components[max_components];
    unsigned component_count = 0;
    Peaks peaks;
    uint32_t missed_samples = 0;
    uint64_t trace_from_us = 0, trace_to_us = 0; // window to read from TickHistory
};

// GNSS/UTC provider. Implemented by the runtime (ModemManager) and by host fakes.
class Environment {
public:
    virtual ~Environment() {}
    virtual bool position(Position& out) = 0;                         // with fix age
    virtual bool utcReference(uint64_t& utc_ms, uint64_t& mono_us) = 0; // UTC of a fix and its monotonic time
};

}
