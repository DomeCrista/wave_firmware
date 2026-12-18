#pragma once
#include "Arduino.h"
#include <cassert>
#include "soc/gpio_struct.h"
using esp_err_t = int;
using gpio_isr_t = void (*)(void*);
constexpr int ESP_OK = 0, ESP_ERR_INVALID_STATE = 0x103, ESP_ERR_NO_MEM = 0x101;
#ifdef HOST_CAN_INT_DIAGNOSTIC
constexpr int GPIO_MODE_INPUT = 1, GPIO_PULLUP_ENABLE = 1, GPIO_PULLDOWN_DISABLE = 0, GPIO_INTR_DISABLE = 0;
struct gpio_config_t { uint64_t pin_bit_mask = 0; int mode = 0, pull_up_en = 0, pull_down_en = 0, intr_type = 0; };
inline esp_err_t gpio_config(const gpio_config_t* config) {
    assert(config->pin_bit_mask == (can_int::mask) && config->mode == GPIO_MODE_INPUT);
    assert(config->pull_up_en == 1 && config->pull_down_en == 0 && config->intr_type == 0);
    GPIO.iomux=(1U<<9)|(1U<<8)|(1U<<12);GPIO.enable &= ~(can_int::mask);
    return ESP_OK;
}
#endif
namespace can_host {
extern bool service_installed, fake_handler_registered;
extern int install_result, add_result, intr_type;
extern unsigned install_calls, add_calls, remove_calls;
extern bool irq_enabled;
extern int int_level;
extern int api_level_override;
extern void (*on_enable)();
}
inline int gpio_get_level(gpio_num_t pin) { assert(pin == can_int::pin); return can_host::api_level_override < 0 ? can_host::int_level : can_host::api_level_override; }
inline esp_err_t gpio_intr_disable(gpio_num_t pin) {
    assert(pin == can_int::pin); can_host::irq_enabled = false; GPIO.pin[can_int::pin].int_ena = 0;
    // ESP-IDF 4.4.7 HAL also clears this pin's status on disable/enable.
    GPIO.status &= ~(can_int::mask); GPIO.pcpu_int &= ~(can_int::mask); return ESP_OK;
}
inline esp_err_t gpio_intr_enable(gpio_num_t pin) {
    assert(pin == can_int::pin);
    GPIO.status &= ~(can_int::mask); GPIO.pcpu_int &= ~(can_int::mask);
    if (can_host::on_enable) { can_host::irq_enabled = false; can_host::on_enable(); }
    can_host::irq_enabled = true; GPIO.pin[can_int::pin].int_ena = 1; return ESP_OK;
}
inline esp_err_t gpio_install_isr_service(int) {
    ++can_host::install_calls;
    if (can_host::service_installed) return ESP_ERR_INVALID_STATE;
    if (can_host::install_result != ESP_OK) return can_host::install_result;
    can_host::service_installed = true;
    return ESP_OK;
}
inline esp_err_t gpio_set_intr_type(gpio_num_t pin, int type) {
    assert(pin == can_int::pin && type == GPIO_INTR_NEGEDGE);
    can_host::intr_type = type;
    GPIO.pin[can_int::pin].int_type = type;
    return ESP_OK;
}
inline esp_err_t gpio_isr_handler_add(gpio_num_t pin, gpio_isr_t handler, void*) {
    assert(pin == can_int::pin && can_host::service_installed && !can_host::fake_handler_registered);
    assert(can_host::intr_type == GPIO_INTR_NEGEDGE);
    ++can_host::add_calls;
    if (can_host::add_result != ESP_OK) return can_host::add_result;
    can_host::fake_handler_registered = true;
    can_host::isr = handler;
    gpio_intr_enable(pin);
    return ESP_OK;
}
inline esp_err_t gpio_isr_handler_remove(gpio_num_t pin) {
    assert(pin == can_int::pin && can_host::service_installed && can_host::fake_handler_registered);
    ++can_host::remove_calls;
    can_host::fake_handler_registered = false;
    can_host::isr = nullptr;
    gpio_intr_disable(pin);
    return ESP_OK;
}
