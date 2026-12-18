#pragma once
#include <stdint.h>
#include "hal/gpio_types.h"

// The sole MCP2515 INT assignment. Override at build time only after rewiring.
#ifndef WAVECAR_CAN_INT_GPIO
#define WAVECAR_CAN_INT_GPIO GPIO_NUM_9
#endif
namespace can_int {
constexpr gpio_num_t pin = static_cast<gpio_num_t>(WAVECAR_CAN_INT_GPIO);
static_assert(pin >= 0 && pin < 32, "CAN INT probe requires a GPIO in bank 0");
constexpr uint32_t mask = uint32_t(1) << unsigned(pin);
}
