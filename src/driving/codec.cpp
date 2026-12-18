#include "driving/codec.h"
#include "pb_encode.h"
#include <cmath>
#include <cstring>
#include <algorithm>

namespace driving {
namespace {

void header(driving_v3_DrivingPacket& p, PacketHeader& h, pb_size_t body) {
    std::memset(&p, 0, sizeof(p));
    p.schema_version = schema_version;
    std::strncpy(p.device_id, h.device_id, sizeof(p.device_id) - 1);
    p.boot_id = h.boot_id;
    p.packet_sequence = ++h.sequence;
    p.detector_version = detector_version;
    p.config_hash = h.config_hash;
    p.which_body = body;
}

bool encode(const driving_v3_DrivingPacket& p, uint8_t* out, size_t capacity, size_t& length) {
    auto stream = pb_ostream_from_buffer(out, capacity);
    if (!pb_encode(&stream, driving_v3_DrivingPacket_fields, &p)) return false;
    length = stream.bytes_written;
    return true;
}

size_t encodedSize(const driving_v3_DrivingPacket& p) {
    size_t size = 0;
    return pb_get_encoded_size(&size, driving_v3_DrivingPacket_fields, &p) ? size : SIZE_MAX;
}

uint32_t ms(uint64_t from_us, uint64_t to_us) { return to_us > from_us ? uint32_t((to_us - from_us) / 1000) : 0; }

// Fills one TraceChunk; held[] is updated to the last value of the chunk.
void fillChunk(driving_v3_TraceChunk& t, const TickHistory& history, const TracePlan& plan,
               uint32_t first, uint32_t count, int32_t (&held)[trace_channel_count]) {
    int32_t* values[trace_channel_count] = {t.speed, t.long_accel, t.lat_accel, t.yaw, t.steering,
                                            t.brake_pressure, t.pedal, t.rpm, t.gear};
    pb_size_t* counts[trace_channel_count] = {&t.speed_count, &t.long_accel_count, &t.lat_accel_count,
        &t.yaw_count, &t.steering_count, &t.brake_pressure_count, &t.pedal_count, &t.rpm_count, &t.gear_count};
    t.first_sample = first;
    t.sample_count = count;
    bool invalid = false;
    int32_t previous[trace_channel_count]{};
    for (uint32_t j = 0; j < count; ++j) {
        const auto& s = history.at(plan.first_index + uint64_t(first + j) * plan.step);
        uint32_t mask = 0;
        for (unsigned c = 0; c < trace_channel_count; ++c) {
            int32_t q = held[c];
            if (s.has(Channel(c))) q = int32_t(std::lround(s.value[c] / traceUnit(Channel(c))));
            else mask |= 1u << c;
            held[c] = q;
            values[c][j] = j ? q - previous[c] : q;
            previous[c] = q;
        }
        t.invalid_mask[j] = mask;
        invalid = invalid || mask;
    }
    for (auto* n : counts) *n = pb_size_t(count);
    t.invalid_mask_count = invalid ? pb_size_t(count) : 0;
}

void position(const Position& in, bool& has, driving_v3_Position& out) {
    has = in.valid;
    if (!in.valid) return;
    out.lat_e7 = in.lat_e7;
    out.lon_e7 = in.lon_e7;
    out.fix_age_ms = in.fix_age_ms;
    out.has_hdop_x10 = in.hdop_valid;
    out.hdop_x10 = in.hdop_x10;
}

}

float traceUnit(Channel c) {
    switch (c) {
    case Channel::Speed: return 0.1f;
    case Channel::LongAccel: case Channel::LatAccel: return 0.01f;
    case Channel::Yaw: case Channel::Steering: case Channel::BrakePressure: return 0.1f;
    case Channel::Pedal: return 0.5f;
    default: return 1.0f; // Rpm, Gear
    }
}

bool planTrace(const Maneuver& m, const TickHistory& history, const Config& config, size_t capacity,
               driving_v3_DrivingPacket& scratch, TracePlan& plan) {
    static const TracePlan empty; // no ~800 B temporary on the task stack
    plan = empty;
    plan.step = config.trace_period_ms / config.tick_ms;
    plan.first_index = history.lowerBound(m.trace_from_us);
    if (plan.first_index >= history.end()) return true;
    uint32_t total = 0;
    for (uint64_t i = plan.first_index; i < history.end() && history.at(i).time_us <= m.trace_to_us; i += plan.step) ++total;
    const uint64_t first_time = history.at(plan.first_index).time_us;
    plan.pre_ms = ms(first_time, m.start_us);

    // Sizing uses the worst-case header: longest device_id, largest varints.
    PacketHeader sizing;
    std::memset(sizing.device_id, 'x', sizeof(sizing.device_id) - 1);
    sizing.sequence = UINT64_MAX - 1;
    sizing.boot_id = UINT64_MAX;
    sizing.config_hash = UINT32_MAX;
    int32_t held[trace_channel_count]{};
    uint32_t k = 0;
    while (k < total && plan.chunk_count < max_trace_chunks) {
        uint32_t n = std::min<uint32_t>(chunk_max_samples, total - k);
        int32_t after[trace_channel_count];
        for (;;) {
            header(scratch, sizing, driving_v3_DrivingPacket_trace_tag);
            auto& t = scratch.body.trace;
            t.maneuver_id = m.id;
            t.chunk_index = t.chunk_count = UINT32_MAX;
            std::memcpy(after, held, sizeof(after));
            fillChunk(t, history, plan, k, n, after);
            const size_t size = encodedSize(scratch);
            if (size <= capacity) { plan.bytes[plan.chunk_count] = uint32_t(size); break; }
            if (n == 1) return false; // a single sample can never exceed the payload
            const uint32_t scaled = uint32_t(uint64_t(n) * capacity / size);
            n = std::max<uint32_t>(1, std::min(n - 1, scaled));
        }
        plan.first[plan.chunk_count] = k;
        plan.count[plan.chunk_count] = n;
        std::memcpy(plan.held[plan.chunk_count], held, sizeof(held));
        std::memcpy(held, after, sizeof(held));
        ++plan.chunk_count;
        k += n;
    }
    plan.sample_count = k;
    plan.partial = k < total;
    return true;
}

bool encodeSummary(const Maneuver& m, const TracePlan& plan, bool trace_dropped, const Config& config,
                   PacketHeader& h, driving_v3_DrivingPacket& p, uint8_t* out, size_t capacity, size_t& length) {
    header(p, h, driving_v3_DrivingPacket_maneuver_tag);
    auto& s = p.body.maneuver;
    s.maneuver_id = m.id;
    s.start_us = m.start_us;
    s.duration_ms = ms(m.start_us, m.end_us);
    s.primary_type = driving_v3_ManeuverType(unsigned(m.primary));
    s.severity = driving_v3_Severity(unsigned(m.severity));
    s.quality_flags = m.flags | (plan.partial ? uint32_t(TracePartial) : 0u) | (trace_dropped ? uint32_t(TraceDropped) : 0u);
    s.has_start_utc_ms = m.has_utc;
    s.start_utc_ms = m.start_utc_ms;
    position(m.start_position, s.has_start_position, s.start_position);
    position(m.end_position, s.has_end_position, s.end_position);
    s.components_count = pb_size_t(std::min(m.component_count, max_components));
    for (unsigned i = 0; i < s.components_count; ++i) {
        const auto& c = m.components[i];
        auto& o = s.components[i];
        o.type = driving_v3_ManeuverType(unsigned(c.type));
        o.severity = driving_v3_Severity(unsigned(c.severity));
        o.start_offset_ms = ms(m.start_us, c.start_us);
        o.duration_ms = ms(c.start_us, c.end_us);
        o.peak_offset_ms = ms(m.start_us, c.peak_us);
        o.peak = c.peak;
        o.entry_threshold = c.entry;
        o.signal_gap = c.signal_gap;
    }
    const auto& k = m.peaks;
    s.has_peaks = true;
    auto& q = s.peaks;
    q.speed_start_kmh = k.speed_start_kmh; q.speed_end_kmh = k.speed_end_kmh; q.speed_max_kmh = k.speed_max_kmh;
    q.came_to_stop = k.came_to_stop; q.launch = k.launch;
    q.max_decel = k.max_decel; q.max_accel = k.max_accel; q.max_lat_accel = k.max_lat_accel;
    q.max_long_jerk = k.max_long_jerk; q.max_lat_jerk = k.max_lat_jerk;
    q.max_steering_rate_dps = k.max_steering_rate_dps; q.steering_amplitude_deg = k.steering_amplitude_deg;
    q.steering_reversals = k.steering_reversals;
    q.max_brake_pressure_bar = k.max_brake_pressure_bar; q.max_pedal_pct = k.max_pedal_pct; q.max_rpm = k.max_rpm;
    q.gear_start = k.gear_start; q.gear_end = k.gear_end; q.gear_changes = k.gear_changes;
    q.has_min_shift_interval_ms = k.has_min_shift_interval; q.min_shift_interval_ms = k.min_shift_interval_ms;
    s.trace_chunk_count = trace_dropped ? 0 : plan.chunk_count;
    s.trace_sample_count = trace_dropped ? 0 : plan.sample_count;
    s.trace_period_ms = config.trace_period_ms;
    s.trace_pre_ms = plan.pre_ms;
    s.has_continues_maneuver_id = m.has_continues;
    s.continues_maneuver_id = m.continues_id;
    s.missed_samples = m.missed_samples;
    return encode(p, out, capacity, length);
}

bool encodeChunk(const Maneuver& m, const TickHistory& history, const TracePlan& plan, unsigned chunk,
                 PacketHeader& h, driving_v3_DrivingPacket& p, uint8_t* out, size_t capacity, size_t& length) {
    if (chunk >= plan.chunk_count) return false;
    header(p, h, driving_v3_DrivingPacket_trace_tag);
    auto& t = p.body.trace;
    t.maneuver_id = m.id;
    t.chunk_index = chunk;
    t.chunk_count = plan.chunk_count;
    int32_t held[trace_channel_count];
    std::memcpy(held, plan.held[chunk], sizeof(held));
    fillChunk(t, history, plan, plan.first[chunk], plan.count[chunk], held);
    return encode(p, out, capacity, length);
}

void HealthData::collect(const Engine& e) {
    rx_frames = e.rx_frames;
    late_observations = e.late_observations;
    tick_backlogs = e.tick_backlogs;
    maneuvers_closed = e.maneuversClosed();
    for (unsigned i = 0; i < type_count; ++i) rejected[i] = e.rejected(typeAt(i));
    for (unsigned c = 0; c < channel_count; ++c) {
        channels[c] = e.signals().stats(Channel(c));
        const auto& id = e.signals().idStats(e.signals().sourceIndex(Channel(c)));
        period_us[c] = uint32_t(id.period_us);
        max_gap_us[c] = id.max_gap_us;
    }
    config_invalid = !e.enabled();
}

bool encodeHealth(const HealthData& d, const Config& config, PacketHeader& h,
                  driving_v3_DrivingPacket& p, uint8_t* out, size_t capacity, size_t& length) {
    header(p, h, driving_v3_DrivingPacket_health_tag);
    auto& o = p.body.health;
    o.interval_ms = d.interval_ms;
    o.rx_frames = d.rx_frames;
    o.queue_drops = d.queue_drops;
    o.controller_overflows = d.controller_overflows;
    o.late_observations = d.late_observations;
    o.tick_backlogs = d.tick_backlogs;
    o.maneuvers_closed = d.maneuvers_closed;
    o.maneuvers_dropped = d.maneuvers_dropped;
    o.traces_dropped = d.traces_dropped;
    o.encode_failures = d.encode_failures;
    o.rejected_components_count = type_count;
    for (unsigned i = 0; i < type_count; ++i) o.rejected_components[i] = d.rejected[i];
    o.signals_count = channel_count;
    for (unsigned c = 0; c < channel_count; ++c) {
        auto& s = o.signals[c];
        s.channel = c;
        s.stale_ticks = d.channels[c].stale_ticks;
        s.invalid = d.channels[c].invalid;
        s.implausible = d.channels[c].implausible;
        s.missed = d.channels[c].missed;
        s.period_us = d.period_us[c];
        s.max_gap_us = d.max_gap_us[c];
    }
    o.has_config = true;
    auto& c = o.config;
    c.tick_ms = config.tick_ms;
    c.trace_period_ms = config.trace_period_ms;
    c.trace_pre_ms = config.trace_pre_ms;
    c.trace_post_ms = config.trace_post_ms;
    c.merge_gap_ms = config.merge_gap_ms;
    c.max_maneuver_ms = config.max_maneuver_ms;
    c.release_ms = config.release_ms;
    c.stale_periods = config.stale_periods;
    c.process_lag_ms = config.process_lag_ms;
    c.families_count = type_count;
    for (unsigned i = 0; i < type_count; ++i) {
        const auto& f = config.family[i];
        auto& w = c.families[i];
        w.type = driving_v3_ManeuverType(i + 1);
        w.entry = f.entry; w.exit = f.exit; w.medium = f.medium; w.high = f.high;
        w.min_duration_ms = f.min_duration_ms; w.min_speed_kmh = f.min_speed_kmh; w.confirm = f.confirm;
    }
    o.config_invalid = d.config_invalid;
    return encode(p, out, capacity, length);
}

}
