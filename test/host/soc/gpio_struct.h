#pragma once
#include <cstdint>
struct TestGpio {
    uint32_t enable = 0;
    struct Input { unsigned func_sel = 0, sig_in_sel = 0; } func_in_sel_cfg[256];
    struct Output { unsigned func_sel = 256; } func_out_sel_cfg[54];
};
extern TestGpio GPIO;
