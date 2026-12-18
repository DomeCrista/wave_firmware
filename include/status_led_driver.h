#pragma once
#include <Adafruit_NeoPixel.h>

#ifndef STATUS_LED_COLOR_TEST
#define STATUS_LED_COLOR_TEST 0
#endif
#if STATUS_LED_COLOR_TEST != 0 && STATUS_LED_COLOR_TEST != 1
#error "STATUS_LED_COLOR_TEST must be 0 or 1"
#endif

namespace status_led_driver {
// Board-specific wire order. The reported V2 swaps R/G with NEO_GRB;
// use RGB on the wire. Confirm the fitted LED with the six-color boot test.
// Application colors always remain semantic RGB / 0xRRGGBB.
constexpr neoPixelType pixel_type = NEO_RGB + NEO_KHZ800;
inline void setColor(Adafruit_NeoPixel& pixel, uint8_t r, uint8_t g, uint8_t b) {
    // NeoPixel performs the ONLY wire-order conversion using pixel_type offsets.
    pixel.setPixelColor(0, r, g, b);
}
inline void setColor(Adafruit_NeoPixel& pixel, uint32_t rgb) {
    setColor(pixel, static_cast<uint8_t>(rgb >> 16), static_cast<uint8_t>(rgb >> 8), static_cast<uint8_t>(rgb));
}

// Optional one-shot diagnostic. No delay, heap allocation, or system-state writes.
class ColorTest {
public:
    void start(uint32_t now) { started_ms_ = now; active_ = true; }
    bool sample(uint32_t now, uint32_t& rgb) {
        if (!active_) return false;
        const uint32_t elapsed = now - started_ms_;
        if (elapsed >= 6000) { active_ = false; return false; }
        index_ = elapsed / 1000;
        static const uint32_t colors[] = {0x260000, 0x002600, 0x000026, 0x262600, 0x002626, 0x262626};
        rgb = colors[index_]; return true;
    }
    const char* name() const {
        static const char* const names[] = {"RED", "GREEN", "BLUE", "YELLOW", "CYAN", "WHITE"};
        return names[index_];
    }
private:
    bool active_ = false;
    uint32_t started_ms_ = 0, index_ = 0;
};
}
