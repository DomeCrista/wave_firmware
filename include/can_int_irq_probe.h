#pragma once
#include "can_int_irq_evidence.h"
#include "can_int_pin.h"
#include <Arduino.h>
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "soc/io_mux_reg.h"
#include "soc/gpio_periph.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace can_int {
static_assert(GPIO_INTR_NEGEDGE == 2 && FALLING == 2, "FALLING SDK semantics changed");
class Probe {
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    Evidence evidence_{};
public:
    // The FIRST operation samples GPIO_IN, before counters, mask, flag clear,
    // notification or logging. Both production and isolated firmware use this.
    bool IRAM_ATTR capture() {
        Sample sample;
        sample.input_before = GPIO.in;
        sample.pending = GPIO.status;
        sample.cpu_pending = GPIO.pcpu_int;
        sample.pin_config = GPIO.pin[pin].val;
        sample.iomux = READ_PERI_REG(GPIO_PIN_MUX_REG[pin]);
        sample.output_config = GPIO.func_out_sel_cfg[pin].val;
        sample.api_level = gpio_get_level(pin) ? 1 : 0;
        sample.input_after = GPIO.in;
        sample.uptime_us = uint32_t(esp_timer_get_time());
        sample.core = xPortGetCoreID();
        const bool before = (sample.input_before & mask) != 0;
        const bool after = (sample.input_after & mask) != 0;
        portENTER_CRITICAL_ISR(&lock_);
        if (!evidence_.calls) evidence_.first = sample;
        evidence_.last = sample;
        ++evidence_.calls;
        if (before) ++evidence_.raw_high; else ++evidence_.raw_low;
        if (sample.api_level) ++evidence_.api_high; else ++evidence_.api_low;
        if (before == after && before != bool(sample.api_level)) ++evidence_.stable_disagreement;
        if (sample.pending & mask) ++evidence_.pending; else ++evidence_.no_pending;
        portEXIT_CRITICAL_ISR(&lock_);
        return sample.api_level != 0;
    }
    Evidence snapshot() {
        portENTER_CRITICAL(&lock_);
        const auto copy = evidence_;
        portEXIT_CRITICAL(&lock_);
        return copy;
    }
    void reset() {
        portENTER_CRITICAL(&lock_); evidence_ = Evidence{}; portEXIT_CRITICAL(&lock_);
    }
};
}
