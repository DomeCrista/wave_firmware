#pragma once
#include <cstdint>
#include "can_int_pin.h"
namespace can_host { void writeStatusW1ts(uint32_t value); }
struct CanTestGpio {
    uint32_t enable = 0;
    uint32_t in = can_int::mask, status = 0, pcpu_int = 0;
    struct StatusSet {
        uint32_t value = 0;
        void operator=(uint32_t data) { value = data; can_host::writeStatusW1ts(data); }
    } status_w1ts;
    uint32_t iomux = (1U<<9) | (1U<<8) | (1U<<12);
    union Pin {
        struct { unsigned sync2:2, pad_driver:1, sync1:2, reserved:2, int_type:3, wakeup:1, config:2, int_ena:5, unused:14; };
        uint32_t val;
        Pin() : val(0) {}
    } pin[49];
    struct Input { unsigned func_sel = 0, sig_in_sel = 0; } func_in_sel_cfg[256];
    union Output {
        struct { unsigned func_sel:9, invert:1, oen_sel:1, oen_invert:1, reserved:20; };
        uint32_t val;
        Output() : val(256) {}
    } func_out_sel_cfg[49];
};
extern CanTestGpio GPIO;
