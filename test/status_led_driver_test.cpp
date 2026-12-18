#include "status_led_driver.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>

static void expectBytes(const Adafruit_NeoPixel& pixel, uint8_t a, uint8_t b, uint8_t c) {
    const auto* bytes = pixel.getPixels();
    assert(bytes[0] == a && bytes[1] == b && bytes[2] == c);
}
int main() {
    Adafruit_NeoPixel pixel(1, 38, status_led_driver::pixel_type);
    assert(pixel.begin());
    status_led_driver::setColor(pixel, 0x12, 0x34, 0x56);
    expectBytes(pixel, 0x12, 0x34, 0x56); // R,G,B on this board; no extra manual swap.
    status_led_driver::setColor(pixel, 0x002600);
    expectBytes(pixel, 0, 0x26, 0);
    Adafruit_NeoPixel old_driver(1, 38, NEO_GRB + NEO_KHZ800);
    status_led_driver::setColor(old_driver, 0x002600);
    expectBytes(old_driver, 0x26, 0, 0); // Explains red on hardware interpreting RGB.
    status_led_driver::ColorTest test;
    uint32_t color = 0xabcdef;
    assert(!test.sample(0, color) && color == 0xabcdef); // Opt-in only.
    const uint32_t colors[] = {0x260000, 0x002600, 0x000026, 0x262600, 0x002626, 0x262626};
    const char* names[] = {"RED", "GREEN", "BLUE", "YELLOW", "CYAN", "WHITE"};
    for (uint32_t start : {100U, UINT32_MAX - 499U}) {
        test.start(start);
        for (unsigned i = 0; i < 6; ++i) {
            assert(test.sample(start + i * 1000, color) && color == colors[i]);
            assert(!strcmp(test.name(), names[i]));
            status_led_driver::setColor(pixel, color);
            expectBytes(pixel, color >> 16, color >> 8, color);
            assert(test.sample(start + i * 1000 + 999, color) && color == colors[i]);
        }
        color = 0x002600;
        assert(!test.sample(start + 6000, color) && color == 0x002600);
        assert(!test.sample(start + 7000, color));
    }
    puts("LED driver passed: real NeoPixel RGB/GRB bytes, six colors, one-second steps, opt-in, automatic return and clock wrap");
}
