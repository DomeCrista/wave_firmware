#include "status_led_service.h"
#include "status_led_driver.h"
#include "app_log.h"
#include "board_pins.h"
#include "freertos/task.h"

namespace {
Adafruit_NeoPixel pixel(1, board_pins::status_led, status_led_driver::pixel_type);
TaskHandle_t led_task = nullptr;
void ledTask(void*) {
    uint32_t previous = UINT32_MAX;
    TickType_t wake = xTaskGetTickCount();
#if STATUS_LED_COLOR_TEST
    status_led_driver::ColorTest color_test;
    color_test.start(wake * portTICK_PERIOD_MS);
    bool testing = true;
#endif
    for (;;) {
        const uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
        auto color = StatusLedService::instance().tick(now);
#if STATUS_LED_COLOR_TEST
        // Keep base-state/overlay clocks current while the diagnostic owns the pixel.
        const bool active = color_test.sample(now, color);
        if (active && color != previous) APP_LOG_INFO("SYS", "LED color test: %s", color_test.name());
        if (testing && !active) APP_LOG_INFO("SYS", "LED color test complete; normal status resumed");
        testing = active;
#endif
        if (color != previous) {
            status_led_driver::setColor(pixel, color);
            pixel.show();
            previous = color;
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
    }
}
}
bool StatusLedService::begin() {
    if (led_task) return true;
    if (!pixel.begin()) return false;
    // RGB values already include brightness; no repeated lossy setBrightness().
    pixel.clear(); pixel.show();
    return xTaskCreate(ledTask, "StatusLed", 2048, nullptr, 0, &led_task) == pdPASS;
}
