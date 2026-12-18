#include "driving/signal_bank.h"
#include <cmath>
#include <algorithm>

namespace driving {
namespace {

struct Definition {
    Channel channel;
    uint32_t id;
    uint8_t start, bits, dlc;
    bool little, sign;
    float factor, offset, minimum, maximum;
    uint32_t sentinel; // all-ones raw value checked before signed conversion
};

// Subset of the validated v2 table (DBC d281a178 + PSA-RE 67f7581e, zero-based bytes).
const Definition definitions[] = {
    {Channel::Speed,         0x38D,  7, 16, 8, false, false, 0.01f,  0.0f,   0.0f,   300.0f,   65535},
    {Channel::LongAccel,     0x38D, 32,  8, 8, true,  false, 0.08f, -14.0f, -14.0f,   6.32f,   255},
    {Channel::LatAccel,      0x3CD,  7, 16, 8, false, true,  0.05f,  0.0f,  -15.0f,  15.0f,    32767},
    {Channel::Yaw,           0x3CD, 23, 16, 8, false, true,  0.1f,   0.0f, -100.0f, 100.0f,    32767},
    {Channel::BrakePressure, 0x3CD, 47, 12, 8, false, false, 0.1f, -55.0f, -55.0f,  354.4f,   4095},
    {Channel::BrakePedal,    0x3CD, 38,  1, 8, true,  false, 1.0f,   0.0f,   0.0f,    1.0f,    UINT32_MAX},
    {Channel::Steering,      0x305,  7, 16, 7, false, true,  0.1f,   0.0f, -780.0f, 780.0f,    32767},
    {Channel::Pedal,         0x56E, 24,  8, 6, true,  false, 0.5f,   0.0f,   0.0f,  100.0f,    255},
    {Channel::Rpm,           0x208,  7, 16, 8, false, false, 0.125f, 0.0f,   0.0f, 8191.75f,   65535},
    {Channel::Gear,          0x348,  4,  4, 8, true,  false, 1.0f,   0.0f,   0.0f,    6.0f,    15},
};

// Signal-specific validity bits from the v2 table.
bool statusValid(Channel c, const Observation& o) {
    switch (c) {
    case Channel::Steering: return !(o.data[3] & 0x78) && (o.data[3] & 1) && !(o.data[6] & 0xC0);
    case Channel::Speed: return ((o.data[6] >> 2) & 3) == 1;
    case Channel::BrakePedal: return !(o.data[4] & 0x20);
    default: return true;
    }
}

bool derivative(Channel c, float& tau_ms, const Config& cfg) {
    switch (c) {
    case Channel::Speed: tau_ms = cfg.tau_ax_ms; return true;
    case Channel::LongAccel: case Channel::LatAccel: tau_ms = cfg.tau_jerk_ms; return true;
    case Channel::Steering: tau_ms = cfg.tau_steering_ms; return true;
    default: return false;
    }
}

int idIndex(const Config& cfg, uint32_t id) {
    for (unsigned i = 0; i < id_count; ++i) if (cfg.ids[i].id == id) return int(i);
    return -1;
}

}

SignalBank::SignalBank(const Config& config) : config_(config) {
    for (unsigned i = 0; i < id_count; ++i) {
        ids_[i].stats.id = config.ids[i].id;
        ids_[i].nominal_us = float(config.ids[i].nominal_period_us);
        ids_[i].stats.period_us = ids_[i].nominal_us;
    }
    for (const auto& d : definitions) {
        const int index = idIndex(config, d.id);
        source_[unsigned(d.channel)] = uint8_t(index < 0 ? 0 : index);
    }
}

uint32_t SignalBank::sourceIndex(Channel c) const { return source_[unsigned(c)]; }

bool SignalBank::extract(const Observation& o, uint8_t start, uint8_t bits, bool little, bool sign, int32_t& result) {
    if (!bits || bits > 31 || o.dlc > 8 || o.flags) return false;
    uint32_t raw = 0; int bit_index = start;
    for (unsigned i = 0; i < bits; ++i) {
        if (bit_index < 0 || bit_index >= o.dlc * 8) return false;
        const uint32_t v = (o.data[bit_index / 8] >> (bit_index % 8)) & 1;
        if (little) { raw |= v << i; ++bit_index; }
        else { raw = (raw << 1) | v; bit_index = bit_index % 8 ? bit_index - 1 : bit_index + 15; }
    }
    result = sign && (raw & (1u << (bits - 1))) ? int32_t(raw | (~0u << bits)) : int32_t(raw);
    return true;
}

uint32_t SignalBank::idIndexOf(uint32_t can_id) const {
    const int index = idIndex(config_, can_id);
    return index < 0 ? id_count : uint32_t(index);
}

void SignalBank::apply(const Observation& o, const uint64_t* following, unsigned following_count) {
    if (o.flags) return; // extended/RTR frames never carry these signals
    const int index = idIndex(config_, o.id);
    if (index < 0) return;
    auto& id = ids_[index];
    ++id.stats.frames;
    const float period = id.stats.period_us;
    // Timestamps are only ever late (SPI read after bus arrival) and frames of one ID are about P
    // apart on the bus. A following frame of the same ID read less than P/2 later is evidence that
    // this frame was held by the controller: its real time is bounded by following[j] - (j+1) * P.
    // Without that evidence the acquisition time is used as is (no dependency on P).
    uint64_t effective = o.time_us;
    if (following_count && following[0] >= o.time_us && float(following[0] - o.time_us) < period / 2) {
        for (unsigned j = 0; j < following_count; ++j) {
            const uint64_t shift = uint64_t((j + 1) * period);
            if (following[j] > shift && following[j] - shift < effective) effective = following[j] - shift;
        }
    }
    if (id.has_last && effective < id.last_us) effective = id.last_us;
    uint32_t n = 1;
    bool restart = !id.has_last;
    if (id.has_last) {
        if (o.time_us >= id.last_acquired_us) {
            const uint64_t acquired = o.time_us - id.last_acquired_us;
            id.stats.max_gap_us = std::max(id.stats.max_gap_us, uint32_t(std::min<uint64_t>(acquired, UINT32_MAX)));
            // Period = median of the last acquired intervals: robust to sporadic bursts (~0, ~2P),
            // loss (2P) and gaps; cannot lock onto a sub-multiple; nominal only for the first frames.
            id.intervals[id.interval_next] = uint32_t(std::min<uint64_t>(acquired, 1000000));
            id.interval_next = (id.interval_next + 1) % IdState::window;
            if (id.interval_count < IdState::window) ++id.interval_count;
            if (id.interval_count >= 5) {
                uint32_t sorted[IdState::window];
                std::copy(id.intervals, id.intervals + id.interval_count, sorted);
                std::nth_element(sorted, sorted + id.interval_count / 2, sorted + id.interval_count);
                id.stats.period_us = std::max(1000.0f, float(sorted[id.interval_count / 2]));
            }
        }
        const uint64_t raw = effective - id.last_us;
        n = uint32_t(std::max(1L, std::lround(double(raw) / period)));
        if (n > config_.stale_periods) restart = true;
    }
    id.has_last = true;
    id.last_us = effective;
    id.last_acquired_us = o.time_us;
    const float dt_s = n * period * 1e-6f;

    uint32_t id_channels = 0;
    for (const auto& d : definitions) {
        if (d.id != o.id) continue;
        id_channels |= channelBit(d.channel);
        if (!restart && n > 1) channels_[unsigned(d.channel)].stats.missed += n - 1;
    }
    if (!restart && n > 1) recordMiss(effective, id_channels, n - 1);

    for (const auto& d : definitions) {
        if (d.id != o.id) continue;
        auto& c = channels_[unsigned(d.channel)];
        int32_t raw = 0, value = 0;
        const bool decoded = o.dlc >= d.dlc && extract(o, d.start, d.bits, d.little, false, raw) &&
            uint32_t(raw) != d.sentinel && extract(o, d.start, d.bits, d.little, d.sign, value);
        const float physical = value * d.factor + d.offset;
        if (!decoded || !std::isfinite(physical) || physical < d.minimum || physical > d.maximum ||
            !statusValid(d.channel, o)) {
            c.decode_invalid = true;
            c.filter = Filter{};
            c.skipped_s = 0;
            ++c.stats.invalid;
            continue;
        }
        accept(d.channel, physical, o.time_us, dt_s, restart);
    }
}

void SignalBank::recordMiss(uint64_t time_us, uint32_t channels, uint32_t count) {
    misses_[miss_written_ % miss_capacity] = MissEvent{time_us, uint16_t(channels), uint16_t(std::min<uint32_t>(count, UINT16_MAX))};
    ++miss_written_;
}

uint32_t SignalBank::missedBetween(uint64_t from_us, uint64_t to_us, uint32_t mask) const {
    uint32_t total = 0;
    const uint64_t first = miss_written_ > miss_capacity ? miss_written_ - miss_capacity : 0;
    for (uint64_t i = first; i < miss_written_; ++i) {
        const auto& e = misses_[i % miss_capacity];
        if (e.time_us < from_us || e.time_us > to_us) continue;
        uint32_t channels = e.channels & mask, used = 0;
        for (; channels; channels &= channels - 1) ++used;
        total += used * e.count;
    }
    return total;
}

void SignalBank::accept(Channel channel, float value, uint64_t time_us, float dt_s, bool restart) {
    auto& c = channels_[unsigned(channel)];
    if (c.decode_invalid || !c.has_value) restart = true;
    const float dt = dt_s + c.skipped_s;
    const float limit = config_.max_rate[unsigned(channel)];
    if (!restart && limit > 0 && std::fabs(value - c.value) > limit * dt) {
        ++c.stats.implausible;
        ++c.stats.missed;
        recordMiss(time_us, channelBit(channel), 1);
        if (++c.rejects < 2) { c.skipped_s = dt; return; } // keep the previous value; its age grows
        restart = true;                                       // two in a row: realign to the new level
    }
    c.rejects = 0;
    c.skipped_s = 0;
    c.has_value = true;
    c.decode_invalid = false;
    c.value = value;
    c.time_us = time_us;
    float tau_ms = 0;
    if (!derivative(channel, tau_ms, config_)) return;
    const float x = channel == Channel::Speed ? value / 3.6f : value;
    auto& f = c.filter;
    if (restart || !f.ready) { f.ready = true; f.rate_valid = false; f.y = x; return; }
    const float alpha = dt / (tau_ms * 1e-3f + dt);
    const float y = f.y + alpha * (x - f.y);
    f.rate = (y - f.y) / dt;
    f.y = y;
    f.rate_valid = true;
}

void SignalBank::sample(uint64_t tick_us, TickSample& out) {
    out = TickSample{};
    out.time_us = tick_us;
    for (unsigned i = 0; i < channel_count; ++i) {
        auto& c = channels_[i];
        out.value[i] = c.value;
        if (!c.has_value || c.decode_invalid) continue;
        const float limit = config_.stale_periods * ids_[source_[i]].stats.period_us;
        if (tick_us > c.time_us && float(tick_us - c.time_us) > limit) { ++c.stats.stale_ticks; continue; }
        out.valid |= uint16_t(1u << i);
    }
    const auto rate = [&](Channel ch, float& target, DerivedBit flag) {
        const auto& f = channels_[unsigned(ch)].filter;
        if (out.has(ch) && f.rate_valid) { target = f.rate; out.derived |= flag; }
    };
    rate(Channel::Speed, out.ax, DerivedAx);
    rate(Channel::LongAccel, out.jx, DerivedJx);
    rate(Channel::LatAccel, out.jy, DerivedJy);
    rate(Channel::Steering, out.steering_rate, DerivedSteeringRate);
}

}
