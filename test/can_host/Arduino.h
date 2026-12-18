#pragma once
#include <stdint.h>
#include <cassert>
#include "can_int_pin.h"
#define IRAM_ATTR
constexpr int HIGH = 1, LOW = 0, OUTPUT = 1, INPUT = 0, INPUT_PULLUP = 4;
#define FALLING 0x02
namespace can_host {
extern uint32_t now;
extern int irq_pin, irq_mode;
extern int int_level;
extern unsigned gpio_reads;
extern void (*isr)(void*);
void chipSelect(int level);
void assertIntInitOrder();
}
inline uint32_t millis() { return can_host::now; }
inline void delay(uint32_t ms) { can_host::now += ms; }
inline void digitalWrite(int pin, int value) { if (pin == 7) can_host::chipSelect(value); }
inline void pinMode(int pin, int mode) {
    if (pin == can_int::pin) {
        can_host::assertIntInitOrder();
        can_host::irq_pin = pin; can_host::irq_mode = mode;
    }
}
inline int digitalRead(int pin) {
    assert(pin==can_int::pin); ++can_host::gpio_reads; return can_host::int_level;
}
inline int digitalPinToInterrupt(int pin) { return pin; }
