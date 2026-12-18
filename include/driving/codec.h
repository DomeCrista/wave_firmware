#pragma once
#include "driving/engine.h"
#include "driving_v3.pb.h"

// nanopb encoding of proto/driving_v3.proto. The caller owns one scratch DrivingPacket
// (~7 KiB): never place it on a task stack.
namespace driving {

constexpr unsigned max_trace_chunks = 16;
constexpr unsigned chunk_max_samples = 120; // TraceChunk max_count

struct PacketHeader {
    char device_id[16]{};
    uint64_t boot_id = 0;
    uint64_t sequence = 0;   // last used packet_sequence; each encode uses ++sequence
    uint32_t config_hash = 0;
};

struct TracePlan {
    uint64_t first_index = 0;   // TickHistory index of trace sample 0
    uint32_t step = 1;          // ticks between trace samples
    uint32_t sample_count = 0;
    uint32_t chunk_count = 0;
    uint32_t pre_ms = 0;        // effective pre-roll
    bool partial = false;       // samples beyond max_trace_chunks were dropped
    uint32_t first[max_trace_chunks]{}, count[max_trace_chunks]{}, bytes[max_trace_chunks]{};
    int32_t held[max_trace_chunks][trace_channel_count]{}; // last valid value before each chunk
};

struct HealthData {
    uint32_t interval_ms = 0;
    uint64_t rx_frames = 0, queue_drops = 0, controller_overflows = 0;
    uint32_t late_observations = 0, tick_backlogs = 0;
    uint32_t maneuvers_closed = 0, maneuvers_dropped = 0, traces_dropped = 0, encode_failures = 0;
    uint32_t rejected[type_count]{};
    SignalBank::ChannelStats channels[channel_count];
    uint32_t period_us[channel_count]{}, max_gap_us[channel_count]{};
    bool config_invalid = false;
    void collect(const Engine&); // engine-owned counters
};

// Trace integer unit per channel (proto comment): value = round(physical / unit).
float traceUnit(Channel);

bool planTrace(const Maneuver&, const TickHistory&, const Config&, size_t capacity,
               driving_v3_DrivingPacket& scratch, TracePlan& plan);
bool encodeSummary(const Maneuver&, const TracePlan&, bool trace_dropped, const Config&, PacketHeader&,
                   driving_v3_DrivingPacket& scratch, uint8_t* out, size_t capacity, size_t& length);
bool encodeChunk(const Maneuver&, const TickHistory&, const TracePlan&, unsigned chunk, PacketHeader&,
                 driving_v3_DrivingPacket& scratch, uint8_t* out, size_t capacity, size_t& length);
bool encodeHealth(const HealthData&, const Config&, PacketHeader&,
                  driving_v3_DrivingPacket& scratch, uint8_t* out, size_t capacity, size_t& length);

}
