#pragma once
#include <stdint.h>

namespace driving {
// Allocates the Driving v3 runtime in PSRAM and starts task "Driving" (priority 2).
// Failures are logged; CAN, modem and telemetry continue without Driving.
void begin(uint64_t boot_id);
}
