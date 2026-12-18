#pragma once
#include "driving/codec.h"

namespace driving {

// Transport seen by the send policy. Implemented over MqttPublisher's driving queue in the
// runtime and by fakes in host tests.
class PacketSink {
public:
    virtual ~PacketSink() {}
    // Room for `packets` evidence packets totalling `bytes` (allocation bound) right now.
    virtual bool admits(size_t packets, size_t bytes) const = 0;
    virtual bool send(const uint8_t* data, size_t length, bool summary) = 0;
};

struct SendResult {
    bool summary_sent = false;
    bool trace_dropped = false;   // whole trace not sent for lack of capacity
    bool trace_incomplete = false; // some chunks failed after the summary
    bool encode_failed = false;
    uint32_t chunks_sent = 0;
};

// Allocation bound used for admission (heap rounding margin included).
inline size_t allocationBound(size_t length) { return ((length + 15) & ~size_t(15)) + 16; }

// docs/driving-v3/02_ARCHITETTURA.md §6: summary first, then chunks 0..n-1; if the whole
// trace does not fit, the summary goes alone with TRACE_DROPPED.
class Outbox {
public:
    Outbox(const Config& config, PacketHeader& header, size_t capacity) : config_(config), header_(header), capacity_(capacity) {}
    SendResult sendManeuver(const Maneuver&, const TickHistory&, PacketSink&);
    bool sendHealth(const HealthData&, PacketSink&, bool& encode_failed);
private:
    const Config& config_;
    PacketHeader& header_;
    const size_t capacity_;
    driving_v3_DrivingPacket packet_{};
    TracePlan plan_;
    uint8_t bytes_[1100]{};
};

}
