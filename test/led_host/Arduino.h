#pragma once
// Only used to compile the actual NeoPixel library's color packing on the host.
// Hardware waveform generation is validated on the device, not emulated here.
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <cctype>
using boolean = bool;
#define ESP_IDF_VERSION_VAL(major, minor, patch) (((major) << 16) | ((minor) << 8) | (patch))
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(4, 4, 7)
constexpr int INPUT = 0, OUTPUT = 1, LOW = 0, HIGH = 1;
#define PROGMEM
inline uint8_t pgm_read_byte(const uint8_t* value) { return *value; }
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline void noInterrupts() {}
inline void interrupts() {}
inline uint32_t micros() { static uint32_t time = 0; return time += 1000; }
extern "C" inline void espInit() {}
extern "C" inline void espShow(uint16_t, uint8_t*, uint32_t, uint8_t) {}
