#pragma once
#include <stdint.h>

// Which CAN frames travel in every telemetry epoch (scenario B of the payload analysis, 2026-11-08).
// Frames the backend reads in real time are ALWAYS sent. Every other ID is sent only when its content
// changed since the last epoch that was successfully enqueued, plus a periodic full snapshot that heals
// lost messages. The list below mirrors wave_backend/docs/telemetry/backend-can-ids-in-use.md and
// backend/can_policy.py: keep the three in step.
namespace can_policy {
constexpr uint16_t always_ids[] = {
    0x208, 0x2F5, 0x305, 0x30D, 0x348, 0x34D, 0x38D, 0x3AD, 0x3CD, 0x3F2, 0x40B, 0x412, 0x42B,
    0x44B, 0x452, 0x468, 0x50D, 0x52E, 0x54E, 0x552, 0x56E, 0x572, 0x588, 0x5B2, 0x5F8, 0x612};
constexpr unsigned always_count = sizeof(always_ids) / sizeof(always_ids[0]);
// One epoch is 660 ms: 40 epochs ~ 26 s between full snapshots.
constexpr uint32_t full_snapshot_every_epochs = 40;

inline bool always(bool extended, uint32_t id) {
    if (extended) return false;
    for (unsigned i = 0; i < always_count; ++i) if (always_ids[i] == id) return true;
    return false;
}
}
