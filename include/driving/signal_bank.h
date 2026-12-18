#pragma once
#include "driving/config.h"

namespace driving {

// Decodes the 6 CAN IDs into 10 channels, computes filtered derivatives and quality.
//
// Time model (docs/driving-v3/02_ARCHITETTURA.md §3): Observation.time_us is taken at SPI
// read, so it is late by the drain delay, and a frame held by the controller can be read
// together with the next one of the same ID. Derivatives therefore never use the measured
// interval directly:
//  1. P = median of the last 16 acquired intervals of the ID (robust to sporadic bursts/loss);
//  2. if the next queued frame of the same ID was read < P/2 later (burst evidence), effective
//     time e = min(acquired, following_j - (j+1) * P) (Engine lookahead); otherwise e = acquired;
//  3. dt = n * P, n = max(1, round((e - e_prev) / P)).
// n > 1 means n - 1 frames were lost ("missed"); n > stale_periods restarts derivatives.
class SignalBank {
public:
    struct ChannelStats { uint32_t stale_ticks = 0, invalid = 0, implausible = 0, missed = 0; };
    struct IdStats { uint32_t id = 0; float period_us = 0; uint32_t max_gap_us = 0; uint64_t frames = 0; };
    static constexpr unsigned max_lookahead = 4;

    explicit SignalBank(const Config&);
    // following: acquisition times of the next frames with the same CAN ID (ascending), if known.
    void apply(const Observation&, const uint64_t* following = nullptr, unsigned following_count = 0);
    uint32_t idIndexOf(uint32_t can_id) const; // id_count if not decoded
    // Lost or rejected samples in [from_us, to_us] on the channels of `mask` (sum per channel).
    // Exact while the events are still in the ring (256 events: minutes at real loss rates).
    uint32_t missedBetween(uint64_t from_us, uint64_t to_us, uint32_t mask) const;
    void sample(uint64_t tick_us, TickSample& out);
    const ChannelStats& stats(Channel c) const { return channels_[unsigned(c)].stats; }
    const IdStats& idStats(unsigned index) const { return ids_[index].stats; }
    uint32_t sourceIndex(Channel c) const; // index into idStats()

    // Bit extraction compatible with the validated v2 DBC table (Intel/Motorola).
    static bool extract(const Observation&, uint8_t start, uint8_t bits, bool little, bool sign, int32_t& out);

private:
    struct Filter { bool ready = false, rate_valid = false; float y = 0, rate = 0; };
    struct ChannelState {
        bool has_value = false, decode_invalid = false;
        float value = 0;
        uint64_t time_us = 0;
        unsigned rejects = 0;
        float skipped_s = 0; // time spanned by rejected (implausible) samples
        Filter filter;
        ChannelStats stats;
    };
    struct IdState {
        bool has_last = false;
        uint64_t last_us = 0, last_acquired_us = 0; // effective / acquired time of the last frame
        float nominal_us = 0;                        // used until 5 intervals are known
        static constexpr unsigned window = 16;
        uint32_t intervals[window]{};
        unsigned interval_count = 0, interval_next = 0;
        IdStats stats;
    };
    const Config& config_;
    ChannelState channels_[channel_count];
    IdState ids_[id_count];
    uint8_t source_[channel_count]{};
    struct MissEvent { uint64_t time_us; uint16_t channels; uint16_t count; };
    static constexpr unsigned miss_capacity = 256;
    MissEvent misses_[miss_capacity]{};
    uint64_t miss_written_ = 0;
    void recordMiss(uint64_t time_us, uint32_t channels, uint32_t count);
    void accept(Channel, float value, uint64_t time_us, float dt_s, bool restart);
};

}
