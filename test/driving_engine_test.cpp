// Driving Maneuvers v3 host tests: SignalBank, Detector, Aggregator, Engine, codec, outbox.
// Synthetic CAN frames are built with the inverse of SignalBank::extract on the real DBC layout.
#include "driving/outbox.h"
#include "pb_decode.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <vector>

using namespace driving;

namespace {

void put(Observation& o, int start, unsigned bits, bool little, uint32_t raw) {
    int b = start;
    for (unsigned i = 0; i < bits; ++i) {
        const unsigned value = little ? (raw >> i) & 1 : (raw >> (bits - 1 - i)) & 1;
        if (value) o.data[b / 8] |= uint8_t(1u << (b % 8)); else o.data[b / 8] &= uint8_t(~(1u << (b % 8)));
        if (little) ++b; else b = b % 8 ? b - 1 : b + 15;
    }
}
uint32_t scaled(float value, float factor, float offset) { return uint32_t(int32_t(std::lround((value - offset) / factor))); }

struct Vehicle {
    float speed = 0, long_accel = 0, lat_accel = 0, yaw = 0, steering = 0;
    float brake = 0, pedal = 0, rpm = 800;
    unsigned brake_pedal = 0, gear = 1;
    bool speed_valid = true, lat_valid = true;
};

Observation frame(uint32_t id, const Vehicle& v, uint64_t t) {
    Observation o; o.id = id; o.time_us = t; o.dlc = 8;
    switch (id) {
    case 0x38D:
        put(o, 7, 16, false, v.speed_valid ? scaled(v.speed, 0.01f, 0) : 65535);
        put(o, 32, 8, true, scaled(v.long_accel, 0.08f, -14));
        o.data[6] |= 1 << 2; // speed status = 1 (valid)
        break;
    case 0x3CD:
        put(o, 7, 16, false, v.lat_valid ? scaled(v.lat_accel, 0.05f, 0) & 0xFFFF : 32767);
        put(o, 23, 16, false, scaled(v.yaw, 0.1f, 0) & 0xFFFF);
        put(o, 47, 12, false, scaled(v.brake, 0.1f, -55));
        put(o, 38, 1, true, v.brake_pedal);
        break;
    case 0x305:
        o.dlc = 7;
        put(o, 7, 16, false, scaled(v.steering, 0.1f, 0) & 0xFFFF);
        o.data[3] = 1; // sensor ok
        break;
    case 0x208: put(o, 7, 16, false, scaled(v.rpm, 0.125f, 0)); break;
    case 0x348: put(o, 4, 4, true, v.gear); break;
    case 0x56E: o.dlc = 6; put(o, 24, 8, true, scaled(v.pedal, 0.5f, 0)); break;
    }
    return o;
}

struct FakeEnv : Environment {
    bool fix = true;
    bool position(Position& p) override {
        if (!fix) return false;
        p = Position{}; p.valid = true; p.lat_e7 = 409611430; p.lon_e7 = 169186880; p.fix_age_ms = 400;
        return true;
    }
    bool utcReference(uint64_t& utc, uint64_t& mono) override { utc = 1762200000000ULL; mono = 1000000; return fix; }
};

const uint32_t ids[] = {0x208, 0x305, 0x348, 0x38D, 0x3CD, 0x56E};

// 10 ms per step: every ID once per step (period 10 ms), speed integrated from long_accel.
struct Sim {
    Config config = Config::defaults();
    std::unique_ptr<Engine> engine;
    FakeEnv env;
    Vehicle v;
    uint64_t t = 1000000, drops = 0;
    std::vector<Maneuver> out;
    bool burst = false;                 // every 10th step: frames held one period, read with the next step
    std::function<bool(uint32_t, unsigned)> drop; // (id, step) -> lose this frame
    unsigned step = 0;
    std::vector<Observation> held;

    explicit Sim(const Config* c = nullptr) { if (c) config = *c; engine.reset(new Engine(config)); }
    void emit() {
        std::vector<Observation> now;
        for (unsigned i = 0; i < 6; ++i) {
            if (drop && drop(ids[i], step)) continue;
            now.push_back(frame(ids[i], v, t + i * 300));
        }
        if (!burst || step % 10 > 1) { for (auto& o : now) engine->observe(o); }
        else if (step % 10 == 0) { held = now; } // CanRx stalled: frames stay in the controller
        else { // drained together with the next step, 5 us apart
            uint64_t stamp = t + 2000;
            for (auto o : held) { o.time_us = stamp; stamp += 5; engine->observe(o); }
            for (auto o : now) { o.time_us = stamp; stamp += 5; engine->observe(o); }
        }
    }
    void run(unsigned ms, const std::function<void(Vehicle&, unsigned)>& profile = nullptr) {
        for (unsigned k = 0; k < ms / 10; ++k) {
            if (profile) profile(v, k * 10);
            v.speed = std::max(0.0f, v.speed + v.long_accel * 0.01f * 3.6f);
            emit();
            t += 10000; ++step;
            engine->advance(t, drops, env);
            Maneuver m;
            while (engine->popClosed(m)) out.push_back(m);
        }
    }
    void idle(unsigned ms) { run(ms, [](Vehicle& x, unsigned) { x.long_accel = 0; x.lat_accel = 0; x.brake = 0; x.pedal = 0; x.brake_pedal = 0; }); }
};

void dump(const Sim& sim, const char* name) {
    std::fprintf(stderr, "[%s] maneuvers=%u rejected=%u/%u/%u/%u\n", name, unsigned(sim.out.size()),
        sim.engine->rejected(ManeuverType::Braking), sim.engine->rejected(ManeuverType::Acceleration),
        sim.engine->rejected(ManeuverType::Steering), sim.engine->rejected(ManeuverType::Jerk));
    for (const auto& m : sim.out) {
        std::fprintf(stderr, "  id=%llu primary=%u sev=%u dur_ms=%llu flags=0x%x missed=%u comps=%u decel=%.2f accel=%.2f jx=%.1f jy=%.1f\n",
            (unsigned long long)m.id, unsigned(m.primary), unsigned(m.severity), (unsigned long long)((m.end_us - m.start_us) / 1000),
            unsigned(m.flags), unsigned(m.missed_samples), m.component_count, m.peaks.max_decel, m.peaks.max_accel,
            m.peaks.max_long_jerk, m.peaks.max_lat_jerk);
        for (unsigned i = 0; i < m.component_count; ++i)
            std::fprintf(stderr, "    type=%u sev=%u start=+%llums dur=%llums peak=%.2f gap=%u\n", unsigned(m.components[i].type),
                unsigned(m.components[i].severity), (unsigned long long)((m.components[i].start_us - m.start_us) / 1000),
                (unsigned long long)((m.components[i].end_us - m.components[i].start_us) / 1000), m.components[i].peak,
                unsigned(m.components[i].signal_gap));
    }
}

// Linear ramp helper: value at time ms for a trapezoid 0 -> peak (rise) -> hold -> 0 (fall).
float trapezoid(unsigned ms, float peak, unsigned rise, unsigned hold, unsigned fall) {
    if (ms < rise) return peak * ms / rise;
    if (ms < rise + hold) return peak;
    if (ms < rise + hold + fall) return peak * (1.0f - float(ms - rise - hold) / fall);
    return 0;
}

void braking(Vehicle& x, unsigned ms, float decel = 5.0f, unsigned hold = 1200) {
    x.long_accel = -trapezoid(ms, decel, 1000, hold, 1000); // slow ramps: no jerk component
    x.brake = x.long_accel < -0.5f ? 30.0f : 0.0f;
    x.brake_pedal = x.brake > 0;
}

// ---------------------------------------------------------------------------------------------

void testConfig() {
    const auto c = Config::defaults();
    assert(c.valid(TickHistory::capacity));
    assert(c.hash() == Config::defaults().hash());
    auto bad = c; bad.family[0].exit = bad.family[0].entry; assert(!bad.valid(TickHistory::capacity));
    bad = c; bad.trace_post_ms = bad.merge_gap_ms + 10; assert(!bad.valid(TickHistory::capacity));
    bad = c; bad.max_maneuver_ms = 40000; assert(!bad.valid(TickHistory::capacity));
    bad = c; bad.family[2].entry = 4.5f; assert(bad.hash() != c.hash());
}

void testDecode() {
    Config c = Config::defaults();
    SignalBank bank(c);
    Vehicle v; v.speed = 63.21f; v.long_accel = -2.4f; v.lat_accel = -3.15f; v.steering = -12.3f;
    v.brake = 22.5f; v.pedal = 37.5f; v.rpm = 2500; v.gear = 3; v.brake_pedal = 1; v.yaw = 4.2f;
    for (auto id : ids) bank.apply(frame(id, v, 1000));
    TickSample s; bank.sample(1000, s);
    for (unsigned i = 0; i < channel_count; ++i) assert(s.has(Channel(i)));
    assert(std::fabs(s.get(Channel::Speed) - 63.21f) < 0.01f);
    assert(std::fabs(s.get(Channel::LongAccel) + 2.4f) < 0.05f);
    assert(std::fabs(s.get(Channel::LatAccel) + 3.15f) < 0.03f);
    assert(std::fabs(s.get(Channel::Steering) + 12.3f) < 0.06f);
    assert(std::fabs(s.get(Channel::BrakePressure) - 22.5f) < 0.06f);
    assert(s.get(Channel::Gear) == 3 && s.get(Channel::BrakePedal) == 1 && s.get(Channel::Pedal) == 37.5f);
    // Status bits: speed invalid, steering fault.
    auto o = frame(0x38D, v, 2000); o.data[6] = 0; bank.apply(o);
    auto st = frame(0x305, v, 2000); st.data[3] = 0x09; bank.apply(st);
    bank.sample(2000, s);
    assert(!s.has(Channel::Speed) && !s.has(Channel::Steering) && s.has(Channel::LatAccel));
    assert(bank.stats(Channel::Speed).invalid == 1);
}

// dt = n * P: a burst-drained sequence produces the same derivative as a regular one.
void testBurstAndLoss() {
    Config c = Config::defaults();
    for (auto& id : c.ids) id.nominal_period_us = 10000;
    SignalBank regular(c), burst(c), lossy(c);
    Vehicle v; v.speed = 50;
    std::vector<Observation> late;
    for (unsigned k = 0; k < 400; ++k) {
        v.speed += 3.0f * 0.01f * 3.6f; // +3 m/s2
        const uint64_t t = 1000000 + k * 10000;
        regular.apply(frame(0x38D, v, t));
        // Every 10th frame is held one period and read together with the next one.
        late.push_back(frame(0x38D, v, k % 10 == 5 ? t + 10300 : k % 10 == 6 ? t + 310 : t));
        if (k % 7 != 3) lossy.apply(frame(0x38D, v, t));
    }
    for (size_t k = 0; k < late.size(); ++k) {
        uint64_t following[SignalBank::max_lookahead]; unsigned n = 0;
        for (size_t j = k + 1; j < late.size() && n < SignalBank::max_lookahead; ++j) following[n++] = late[j].time_us;
        burst.apply(late[k], following, n);

    }
    TickSample a, b, l;
    regular.sample(5000000, a); burst.sample(5000000, b); lossy.sample(5000000, l);
    assert(a.hasDerived(DerivedAx) && b.hasDerived(DerivedAx) && l.hasDerived(DerivedAx));
    assert(std::fabs(a.ax - 3.0f) < 0.15f);
    assert(std::fabs(b.ax - 3.0f) < 0.3f);    // v2 produced Discontinuous/Gap here
    assert(std::fabs(l.ax - 3.0f) < 0.3f);    // single lost frames: dt = 2P
    assert(regular.stats(Channel::Speed).missed == 0 && burst.stats(Channel::Speed).implausible == 0);
    assert(burst.stats(Channel::Speed).missed == 0); // late reads are not losses

    assert(lossy.stats(Channel::Speed).missed >= 55 && lossy.stats(Channel::Speed).missed <= 58);
    assert(std::fabs(burst.idStats(3).period_us - 10000) < 1500);
}

void testImplausibleAndStale() {
    Config c = Config::defaults();
    for (auto& id : c.ids) id.nominal_period_us = 10000;
    SignalBank bank(c);
    Vehicle v; v.speed = 50;
    uint64_t t = 1000000;
    for (unsigned k = 0; k < 50; ++k, t += 10000) bank.apply(frame(0x38D, v, t));
    v.speed = 150; bank.apply(frame(0x38D, v, t)); t += 10000; // +100 km/h in 10 ms
    TickSample s; bank.sample(t, s);
    assert(s.has(Channel::Speed) && std::fabs(s.get(Channel::Speed) - 50) < 0.01f);
    assert(bank.stats(Channel::Speed).implausible == 1);
    bank.apply(frame(0x38D, v, t)); t += 10000; // second in a row: realign
    bank.sample(t, s);
    assert(std::fabs(s.get(Channel::Speed) - 150) < 0.01f && !s.hasDerived(DerivedAx));
    // Last frame was read at t - 10 ms: valid up to 3 periods (30 ms) of age.
    bank.sample(t + 15000, s); assert(s.has(Channel::Speed));
    bank.sample(t + 25000, s); assert(!s.has(Channel::Speed));
    assert(bank.stats(Channel::Speed).stale_ticks == 1);
}

void testBraking() {
    Sim sim;
    sim.v.speed = 60;
    sim.idle(3000);
    sim.run(4000, [](Vehicle& x, unsigned ms) { braking(x, ms); });
    sim.idle(3000);
    if (std::getenv("DRIVING_TEST_DUMP")) dump(sim, "braking");
    assert(sim.out.size() == 1);
    const auto& m = sim.out[0];
    assert(m.primary == ManeuverType::Braking && m.severity == Severity::Medium);
    assert(m.component_count == 1 && m.flags == 0 && m.missed_samples == 0);
    assert(std::fabs(m.peaks.max_decel - 5.0f) < 0.3f);
    assert(m.peaks.max_brake_pressure_bar > 29 && m.peaks.speed_start_kmh > m.peaks.speed_end_kmh);
    assert(!m.peaks.came_to_stop && m.start_position.valid && m.end_position.valid && m.has_utc);
    const uint64_t duration = m.end_us - m.start_us;
    assert(duration > 1500000 && duration < 2700000);
    assert(m.trace_from_us == m.start_us - 2000000 && m.trace_to_us == m.end_us + 1000000);
}

void testNoBrakeConfirmation() {
    Sim sim; sim.v.speed = 60; sim.idle(3000);
    sim.run(4000, [](Vehicle& x, unsigned ms) { braking(x, ms); x.brake = 0; x.brake_pedal = 0; });
    sim.idle(3000);
    assert(sim.out.empty() && sim.engine->rejected(ManeuverType::Braking) >= 1);
}

void testShortSpikeRejected() {
    Sim sim; sim.v.speed = 60; sim.idle(3000);
    // ~3.5 m/s2 deceleration for ~100 ms only (min 200 ms).
    sim.run(600, [](Vehicle& x, unsigned ms) { x.long_accel = ms >= 100 && ms < 250 ? -4.0f : 0; x.brake = 20; });
    sim.idle(3000);
    assert(sim.out.empty());
}

// C1: launch, gear change dip, acceleration again = one maneuver.
void testSportyLaunch() {
    Sim sim; sim.idle(3000);
    // 3.2 m/s2 in first gear, shift (accel below entry ~0.8 s), 3.2 m/s2 in second gear.
    // Ramps of 500 ms keep jerk below the JERK entry: only ACCELERATION components.
    sim.run(5500, [](Vehicle& x, unsigned ms) {
        x.pedal = 90;
        if (ms < 500) x.long_accel = 3.2f * ms / 500;
        else if (ms < 2000) x.long_accel = 3.2f;
        else if (ms < 2500) x.long_accel = 3.2f * (1 - (ms - 2000) / 500.0f);
        else if (ms < 2700) x.long_accel = 0;
        else if (ms < 3200) x.long_accel = 3.2f * (ms - 2700) / 500;
        else if (ms < 4500) x.long_accel = 3.2f;
        else x.long_accel = 3.2f * (1 - (ms - 4500) / 1000.0f);
        x.gear = ms < 2600 ? 1 : 2;
        x.rpm = 2000 + ms;
    });
    sim.idle(3000);
    if (std::getenv("DRIVING_TEST_DUMP")) dump(sim, "launch");
    assert(sim.out.size() == 1);
    const auto& m = sim.out[0];
    assert(m.primary == ManeuverType::Acceleration && m.component_count == 2);
    assert(m.peaks.launch && m.peaks.gear_changes == 1 && m.peaks.gear_start == 1 && m.peaks.gear_end == 2);
    assert(m.peaks.max_rpm > 4000 && m.peaks.max_pedal_pct == 90);
}

void testMergeWindow() {
    // 1 s brake pulses: the time between the first falling below exit and the second
    // rising above entry is pause + ~0.3 s; merge_gap = 1 s.
    const auto pulse = [](Vehicle& x, unsigned ms) {
        x.long_accel = -trapezoid(ms, 4.0f, 300, 400, 300);
        x.brake = x.long_accel < -0.5f ? 30.0f : 0.0f;
    };
    for (unsigned pause : {500u, 1500u}) {
        Sim sim; sim.v.speed = 90; sim.idle(3000);
        sim.run(1000, pulse);
        sim.idle(pause);
        sim.run(1000, pulse);
        sim.idle(3000);
        if (std::getenv("DRIVING_TEST_DUMP")) dump(sim, pause == 500 ? "merge-500" : "merge-1500");
        assert(sim.out.size() == (pause == 500 ? 1u : 2u));
        unsigned brakes = 0;
        for (unsigned i = 0; i < sim.out[0].component_count; ++i) brakes += sim.out[0].components[i].type == ManeuverType::Braking;
        assert(brakes == (pause == 500 ? 2u : 1u));
        assert(sim.out[0].primary == ManeuverType::Braking);
    }
}

// C5: evasive steering while braking; primary by severity, then priority.
void testPrimarySelection() {
    // |jy| ~ lateral * pi / half-period: ~17 (MEDIUM, tie with braking -> priority) vs ~63 (HIGH).
    // The MEDIUM case uses a slower wave: its peaks must stay above the STEERING entry for >= 200 ms.
    const float lateral_cases[2][2] = {{2.2f, 400.0f}, {6.0f, 300.0f}};
    for (const auto& lc : lateral_cases) {
        const float lateral = lc[0], half = lc[1];
        Sim sim; sim.v.speed = 80; sim.idle(3000);
        sim.run(4000, [lateral, half](Vehicle& x, unsigned ms) {
            braking(x, ms, 4.8f, 1000);                       // MEDIUM braking
            const float s = ms >= 1200 && ms < 1200 + 2 * half ? std::sin((ms - 1200) * 3.14159f / half) : 0;
            x.steering = 25 * s;                              // two quick reversals
            x.lat_accel = lateral * s;
        });
        sim.idle(3000);
        if (std::getenv("DRIVING_TEST_DUMP")) dump(sim, "primary");
        assert(sim.out.size() == 1);
        const auto& m = sim.out[0];
        bool steering = false;
        for (unsigned i = 0; i < m.component_count; ++i) steering = steering || m.components[i].type == ManeuverType::Steering;
        assert(steering && m.peaks.steering_reversals >= 1 && m.peaks.max_steering_rate_dps > 60);
        if (lateral > 5) assert(m.primary == ManeuverType::Steering && m.severity == Severity::High);
        else assert(m.primary == ManeuverType::Braking);
    }
}

// C7: an isolated jolt is a JERK maneuver; inside a braking it is only a component.
void testJerk() {
    Sim sim; sim.v.speed = 50; sim.idle(3000);
    // 45 m/s3 for 200 ms (JERK min duration 150 ms).
    sim.run(600, [](Vehicle& x, unsigned ms) { x.long_accel = ms >= 100 && ms < 300 ? -4.5f * (ms - 100) / 100.0f : 0; });
    sim.idle(3000);
    assert(sim.out.size() == 1 && sim.out[0].primary == ManeuverType::Jerk);
    assert(sim.out[0].component_count == 1);

    Sim both; both.v.speed = 60; both.idle(3000);
    both.run(4000, [](Vehicle& x, unsigned ms) {
        braking(x, ms, 3.5f, 1200);
        if (ms >= 1500 && ms < 1700) x.long_accel -= 4.5f * (ms - 1500) / 100.0f;
    });
    both.idle(3000);
    assert(both.out.size() == 1);
    const auto& m = both.out[0];
    assert(m.primary == ManeuverType::Braking && m.component_count >= 2);
    assert(m.severity > Severity::Low); // severity is the maximum, JERK included
}

// v2 regression: a lost signal the maneuver does not use never flags it.
void testGapScope() {
    for (bool speed_lost : {false, true}) {
        Sim sim; sim.v.speed = 60; sim.idle(3000);
        sim.drop = [speed_lost](uint32_t id, unsigned step) {
            const bool window = step >= 300 + 150 && step < 300 + 190;
            return window && id == (speed_lost ? 0x38Du : 0x56Eu);
        };
        sim.run(4000, [](Vehicle& x, unsigned ms) { braking(x, ms); });
        sim.idle(3000);
        assert(!sim.out.empty());
        if (speed_lost) assert(sim.out[0].flags & SignalGap);
        else assert(sim.out.size() == 1 && !(sim.out[0].flags & SignalGap));
    }
}

void testMissedAndQueueLoss() {
    Sim sim; sim.v.speed = 60; sim.idle(3000);
    sim.drop = [](uint32_t id, unsigned step) { return id == 0x38D && step > 320 && step < 520 && step % 10 == 0; };
    sim.run(4000, [&sim](Vehicle& x, unsigned ms) { braking(x, ms); if (ms == 1500) sim.drops += 3; });
    sim.idle(3000);
    assert(sim.out.size() == 1);
    assert(sim.out[0].missed_samples >= 5 && !(sim.out[0].flags & SignalGap));
    assert(sim.out[0].flags & QueueLoss);
}

void testBurstTimestampsSameResult() {
    Sim a, b; b.burst = true;
    for (Sim* s : {&a, &b}) {
        s->v.speed = 80; s->idle(3000);
        s->run(4000, [](Vehicle& x, unsigned ms) {
            braking(x, ms, 5.2f, 800);
            const float k = ms >= 1200 && ms < 1800 ? std::sin((ms - 1200) * 3.14159f / 300) : 0;
            x.steering = 25 * k; x.lat_accel = 5 * k;
        });
        s->idle(3000);
    }
    if (std::getenv("DRIVING_TEST_DUMP")) { dump(a, "regular"); dump(b, "burst"); }
    assert(a.out.size() == 1 && b.out.size() == 1);
    assert(a.out[0].primary == b.out[0].primary && a.out[0].severity == b.out[0].severity);
    assert(a.out[0].component_count == b.out[0].component_count);
    assert(std::fabs(a.out[0].peaks.max_decel - b.out[0].peaks.max_decel) < 0.4f);
    assert(b.engine->signals().stats(Channel::Speed).implausible == 0);
}

void testTruncationAndOverflow() {
    Sim sim; sim.idle(3000);
    sim.run(23000, [](Vehicle& x, unsigned) { x.long_accel = 2.6f; x.pedal = 50; });
    sim.idle(3000);
    assert(sim.out.size() == 2);
    assert(sim.out[0].flags & Truncated);
    assert(sim.out[1].has_continues && sim.out[1].continues_id == sim.out[0].id);
    assert(sim.out[0].trace_to_us == sim.out[0].end_us); // no post-roll on a forced close

    Sim pulses; pulses.v.speed = 120; pulses.idle(3000);
    pulses.run(9 * 700, [](Vehicle& x, unsigned ms) {
        const unsigned p = ms % 700;
        x.long_accel = p < 500 ? -trapezoid(p, 4.0f, 150, 200, 150) : 0; // ~275 ms above entry (min 200 ms)
        x.brake = 25; x.brake_pedal = 1;
    });
    pulses.idle(3000);
    assert(pulses.out.size() == 1);
    assert(pulses.out[0].component_count == max_components && (pulses.out[0].flags & ComponentsOverflow));
}

void testLateObservations() {
    Sim sim; sim.v.speed = 60; sim.idle(3000);
    // Advance as if processing ran 110 ms behind acquisition: no late observation with lag 150 ms.
    for (unsigned k = 0; k < 100; ++k) {
        for (auto id : ids) sim.engine->observe(frame(id, sim.v, sim.t));
        sim.t += 10000;
        if (k % 11 == 10) sim.engine->advance(sim.t, 0, sim.env);
    }
    assert(sim.engine->late_observations == 0);
}

// --- codec ----------------------------------------------------------------------------------

std::unique_ptr<driving_v3_DrivingPacket> decode(const uint8_t* data, size_t n) {
    std::unique_ptr<driving_v3_DrivingPacket> p(new driving_v3_DrivingPacket());
    auto in = pb_istream_from_buffer(data, n);
    assert(pb_decode(&in, driving_v3_DrivingPacket_fields, p.get()));
    return p;
}

struct FakeSink : PacketSink {
    size_t room_packets = 1000;
    bool refuse_summary = false;
    std::vector<std::vector<uint8_t>> packets;
    std::vector<bool> summaries;
    bool admits(size_t packets_needed, size_t) const override { return packets_needed <= room_packets; }
    bool send(const uint8_t* d, size_t n, bool summary) override {
        assert(n <= 1100);
        if (summary && refuse_summary) return false;
        packets.emplace_back(d, d + n); summaries.push_back(summary); return true;
    }
};

void testCodecRoundTrip() {
    Sim sim; sim.v.speed = 80; sim.idle(3000);
    sim.drop = [](uint32_t id, unsigned step) { return id == 0x56E && step >= 350 && step < 400; };
    sim.run(4000, [](Vehicle& x, unsigned ms) {
        braking(x, ms, 5.0f, 1500);
        const float k = ms >= 1200 && ms < 1800 ? std::sin((ms - 1200) * 3.14159f / 300) : 0;
        x.steering = 25 * k; x.lat_accel = 5 * k; x.rpm = 1500 + ms / 2; x.gear = 4;
    });
    // Keep the history intact: encode right after close.
    sim.idle(1300);
    assert(sim.out.size() == 1);
    const auto& m = sim.out[0];
    PacketHeader header; std::strcpy(header.device_id, "wc-0123456789ab"); header.boot_id = 77;
    header.config_hash = sim.config.hash();
    std::unique_ptr<Outbox> outbox(new Outbox(sim.config, header, 1100));
    FakeSink sink;
    const auto r = outbox->sendManeuver(m, sim.engine->history(), sink);
    if (std::getenv("DRIVING_TEST_DUMP")) std::fprintf(stderr, "codec: sent=%u dropped=%u incomplete=%u encode=%u chunks=%u packets=%u\n", r.summary_sent, r.trace_dropped, r.trace_incomplete, r.encode_failed, r.chunks_sent, unsigned(sink.packets.size()));
    assert(r.summary_sent && !r.trace_dropped && !r.encode_failed && r.chunks_sent >= 2);
    assert(sink.summaries[0] && !sink.summaries[1]);

    auto s = decode(sink.packets[0].data(), sink.packets[0].size());
    assert(s->schema_version == 3 && s->detector_version == 3 && s->boot_id == 77 && s->packet_sequence == 1);
    assert(!std::strcmp(s->device_id, "wc-0123456789ab") && s->config_hash == sim.config.hash());
    assert(s->which_body == driving_v3_DrivingPacket_maneuver_tag);
    const auto& sum = s->body.maneuver;
    assert(sum.maneuver_id == m.id && sum.primary_type == driving_v3_ManeuverType(unsigned(m.primary)));
    assert(sum.trace_chunk_count == r.chunks_sent && sum.trace_period_ms == 50);
    assert(sum.trace_pre_ms >= 1990 && sum.trace_pre_ms <= 2000);
    assert(sum.has_start_position && sum.start_position.lat_e7 == 409611430 && sum.has_start_utc_ms);
    assert(sum.components_count == m.component_count && sum.has_peaks);

    // Rebuild the trace from the chunks and compare with the history at 20 Hz.
    std::vector<int32_t> speed, pedal; std::vector<uint32_t> masks;
    uint32_t expected_first = 0;
    for (size_t i = 1; i < sink.packets.size(); ++i) {
        auto p = decode(sink.packets[i].data(), sink.packets[i].size());
        assert(p->which_body == driving_v3_DrivingPacket_trace_tag && p->packet_sequence == i + 1);
        const auto& t = p->body.trace;
        assert(t.maneuver_id == m.id && t.chunk_index == i - 1 && t.chunk_count == r.chunks_sent);
        assert(t.first_sample == expected_first && t.speed_count == t.sample_count);
        int32_t sv = 0, pv = 0;
        for (unsigned j = 0; j < t.sample_count; ++j) {
            sv = j ? sv + t.speed[j] : t.speed[0]; speed.push_back(sv);
            pv = j ? pv + t.pedal[j] : t.pedal[0]; pedal.push_back(pv);
            masks.push_back(t.invalid_mask_count ? t.invalid_mask[j] : 0);
        }
        expected_first += t.sample_count;
    }
    assert(speed.size() == sum.trace_sample_count);
    const auto& h = sim.engine->history();
    const uint64_t first = h.lowerBound(m.trace_from_us);
    bool pedal_invalid_seen = false;
    for (size_t k = 0; k < speed.size(); ++k) {
        const auto& tick = h.at(first + k * 5);
        assert(speed[k] == std::lround(tick.get(Channel::Speed) / 0.1f));
        const bool pedal_invalid = (masks[k] >> unsigned(Channel::Pedal)) & 1;
        assert(pedal_invalid == !tick.has(Channel::Pedal));
        pedal_invalid_seen = pedal_invalid_seen || pedal_invalid;
        if (!pedal_invalid) assert(pedal[k] == std::lround(tick.get(Channel::Pedal) / 0.5f));
    }
    assert(pedal_invalid_seen);
}

void testWorstCaseSizes() {
    Config c = Config::defaults();
    Maneuver m;
    m.id = UINT64_MAX; m.start_us = UINT64_MAX / 2; m.end_us = m.start_us + 20000000; m.flags = 0xFF;
    m.has_continues = true; m.continues_id = UINT64_MAX; m.has_utc = true; m.start_utc_ms = UINT64_MAX;
    m.start_position.valid = m.end_position.valid = true;
    m.start_position.lat_e7 = m.end_position.lat_e7 = -900000000; m.start_position.lon_e7 = m.end_position.lon_e7 = -1800000000;
    m.start_position.fix_age_ms = m.end_position.fix_age_ms = UINT32_MAX;
    m.start_position.hdop_valid = m.end_position.hdop_valid = true; m.start_position.hdop_x10 = UINT32_MAX;
    m.component_count = max_components;
    for (auto& k : m.components) { k.start_us = m.start_us; k.end_us = m.end_us; k.peak_us = m.end_us; k.peak = 1e30f; k.entry = 1e30f; k.severity = Severity::High; k.signal_gap = true; }
    m.missed_samples = UINT32_MAX; m.peaks.steering_reversals = m.peaks.gear_changes = UINT32_MAX;
    m.peaks.has_min_shift_interval = true; m.peaks.min_shift_interval_ms = UINT32_MAX; m.peaks.max_rpm = 1e30f;
    m.peaks.gear_start = m.peaks.gear_end = UINT32_MAX;
    TracePlan plan; plan.chunk_count = UINT32_MAX; plan.sample_count = UINT32_MAX; plan.pre_ms = UINT32_MAX;
    PacketHeader h; std::memset(h.device_id, 'x', 15); h.sequence = UINT64_MAX - 1; h.config_hash = UINT32_MAX; h.boot_id = UINT64_MAX;
    std::unique_ptr<driving_v3_DrivingPacket> p(new driving_v3_DrivingPacket());
    uint8_t out[1100]; size_t n = 0;
    assert(encodeSummary(m, plan, false, c, h, *p, out, sizeof(out), n) && n <= 1100);
    HealthData d; d.rx_frames = d.queue_drops = d.controller_overflows = UINT64_MAX;
    d.interval_ms = d.late_observations = d.tick_backlogs = d.maneuvers_closed = UINT32_MAX;
    d.maneuvers_dropped = d.traces_dropped = d.encode_failures = UINT32_MAX;
    for (auto& x : d.rejected) x = UINT32_MAX;
    for (auto& x : d.channels) x.stale_ticks = x.invalid = x.implausible = x.missed = UINT32_MAX;
    for (auto& x : d.period_us) x = UINT32_MAX;
    for (auto& x : d.max_gap_us) x = UINT32_MAX;
    h.sequence = UINT64_MAX - 1;
    assert(encodeHealth(d, c, h, *p, out, sizeof(out), n) && n <= 1100);
    std::printf("worst case: summary/health <= 1100 B (health %u B)\n", unsigned(n));
}

// Noisy, invalid-heavy trace still splits into chunks <= 1100 B.
void testNoisyTraceChunks() {
    Sim sim; sim.v.speed = 120; sim.idle(3000);
    unsigned seed = 1;
    auto noise = [&seed]() { seed = seed * 1103515245u + 12345u; return float((seed >> 16) % 2000) / 1000.0f - 1.0f; };
    sim.run(6000, [&](Vehicle& x, unsigned ms) {
        braking(x, ms, 5.5f, 3000);
        x.steering = 300 * noise(); x.lat_accel = 0.3f * noise(); x.rpm = 3000 + 2000 * noise();
        x.yaw = 60 * noise(); x.pedal = 50 + 50 * noise(); x.brake = 150 + 100 * noise();
        x.lat_valid = (ms / 50) % 3 != 0;
    });
    sim.idle(1300);
    assert(!sim.out.empty());
    PacketHeader header;
    std::unique_ptr<Outbox> outbox(new Outbox(sim.config, header, 1100));
    FakeSink sink;
    const auto r = outbox->sendManeuver(sim.out[0], sim.engine->history(), sink);
    assert(r.summary_sent && r.chunks_sent >= 2 && !r.encode_failed);
}

void testOutboxCapacity() {
    Sim sim; sim.v.speed = 60; sim.idle(3000);
    sim.run(4000, [](Vehicle& x, unsigned ms) { braking(x, ms); });
    sim.idle(1300);
    assert(sim.out.size() == 1);
    PacketHeader header;
    std::unique_ptr<Outbox> outbox(new Outbox(sim.config, header, 1100));
    FakeSink full; full.room_packets = 1;
    auto r = outbox->sendManeuver(sim.out[0], sim.engine->history(), full);
    assert(r.summary_sent && r.trace_dropped && full.packets.size() == 1);
    auto p = decode(full.packets[0].data(), full.packets[0].size());
    assert((p->body.maneuver.quality_flags & TraceDropped) && p->body.maneuver.trace_chunk_count == 0);
    FakeSink refusing; refusing.refuse_summary = true;
    r = outbox->sendManeuver(sim.out[0], sim.engine->history(), refusing);
    assert(!r.summary_sent && refusing.packets.empty());
}

void testInvalidConfigDisables() {
    Config c = Config::defaults(); c.tick_ms = 0;
    Sim sim(&c);
    assert(!sim.engine->enabled());
    sim.run(500);
    assert(sim.out.empty() && sim.engine->ticks == 0);
}

}

int main() {
    testConfig();
    testDecode();
    testBurstAndLoss();
    testImplausibleAndStale();
    testBraking();
    testNoBrakeConfirmation();
    testShortSpikeRejected();
    testSportyLaunch();
    testMergeWindow();
    testPrimarySelection();
    testJerk();
    testGapScope();
    testMissedAndQueueLoss();
    testBurstTimestampsSameResult();
    testTruncationAndOverflow();
    testLateObservations();
    testCodecRoundTrip();
    testWorstCaseSizes();
    testNoisyTraceChunks();
    testOutboxCapacity();
    testInvalidConfigDisables();
    std::puts("Driving v3 engine: decode, dt quantization, loss/burst, detectors, arbiter, quality scope, codec, outbox passed");
    return 0;
}
