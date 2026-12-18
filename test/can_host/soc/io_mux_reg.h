#pragma once
#include "soc/gpio_struct.h"
constexpr uint32_t FUN_IE = 1U<<9, FUN_PU = 1U<<8, FUN_PD = 1U<<7;
constexpr unsigned MCU_SEL_S = 12;
constexpr uint32_t MCU_SEL_M = 7U<<MCU_SEL_S;
inline uint32_t READ_PERI_REG(unsigned reg) { assert(reg==unsigned(can_int::pin)); return GPIO.iomux; }
