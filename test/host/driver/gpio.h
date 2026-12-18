#pragma once
using gpio_num_t = int;
namespace host_i2c { extern unsigned gpio_reads; extern int levels[54]; }
inline int gpio_get_level(gpio_num_t pin) { ++host_i2c::gpio_reads; return host_i2c::levels[pin]; }
