#pragma once
#include "device_health.pb.h"
#include <cstdint>

#ifndef WAVECAR_FW_VERSION
#define WAVECAR_FW_VERSION "unknown"
#endif
static_assert(sizeof(WAVECAR_FW_VERSION) <= 24, "firmware_version must fit telemetry max_size 24");

namespace device_health {
// Busy time = sum of gaps between idle-hook calls longer than this (the idle loop spins in microseconds).
constexpr uint32_t idle_gap_threshold_us = 100;
constexpr uint32_t min_window_us = 500000;
constexpr uint32_t temperature_refresh_ms = 5000;

// Pure helper (host-tested): load in 0.1 % units, clamped to 0..1000.
inline uint32_t loadX10(uint32_t busy_us, uint32_t total_us) {
    if (!total_us) return 0;
    const uint64_t v = static_cast<uint64_t>(busy_us) * 1000u / total_us;
    return v > 1000 ? 1000 : static_cast<uint32_t>(v);
}

// Registers per-core idle hooks. Idempotent; call once from setup().
void begin();
// Owner: loopTask only (keeps the load window and the die-temperature cache). Fills `out` in place.
void capture(health_EspHealth& out, uint64_t now_ms);
}
