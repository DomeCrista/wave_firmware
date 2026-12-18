#pragma once
#include <stdint.h>

namespace can_int {
// Digital input register evidence, not an oscilloscope measurement. Reads are
// ordered but not simultaneous; a short pulse may end between them.
struct Sample {
    uint32_t input_before = 0, pending = 0, cpu_pending = 0;
    uint32_t pin_config = 0, iomux = 0, output_config = 0, input_after = 0, uptime_us = 0;
    uint8_t api_level = 0, core = 0;
};
struct Evidence {
    Sample first{}, last{};
    uint32_t calls = 0, raw_low = 0, raw_high = 0;
    uint32_t api_low = 0, api_high = 0, stable_disagreement = 0;
    uint32_t pending = 0, no_pending = 0;
};
}
