#include "i2c_diagnostics.h"
#include "board_pins.h"
#include "app_log.h"

#if I2C_DIAG_ENABLED
#include <initializer_list>
#include <Wire.h>
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "soc/gpio_sig_map.h"
namespace {
constexpr uint32_t frequency_hz = 100000, sample_ms = 100;
constexpr uint16_t transaction_timeout_ms = 20;
constexpr uint8_t stuck_samples = 5;
struct PinUse { int pin; const char* owner; };
const PinUse project_pins[] = {
    {board_pins::modem_tx, "MODEM TX"}, {board_pins::modem_rx, "MODEM RX"},
    {board_pins::status_led, "LED RGB"}
};
}
#endif

I2cDiagnostics& I2cDiagnostics::instance() { static I2cDiagnostics diagnostics; return diagnostics; }
const char* I2cDiagnostics::lineName(I2cLineState state) {
    return state == I2cLineState::high ? "HIGH" : state == I2cLineState::low ? "LOW" : "UNKNOWN";
}
void I2cDiagnostics::publish() {
    portENTER_CRITICAL(&lock_); published_ = status_; portEXIT_CRITICAL(&lock_);
}
I2cDiagSnapshot I2cDiagnostics::snapshot() const {
    portENTER_CRITICAL(&lock_); const auto copy = published_; portEXIT_CRITICAL(&lock_); return copy;
}
void I2cDiagnostics::begin() {
    if (begun_) return;
    begun_ = true;
#if I2C_DIAG_ENABLED
    for (int pin : {board_pins::i2c_sda, board_pins::i2c_scl}) {
        for (const auto& use : project_pins) if (use.pin == pin) {
            ++status_.gpio_conflicts;
            APP_LOG_ERROR("I2C", "GPIO conflict: GPIO%d assigned to %s", pin, use.owner);
        }
        // Read registers only. Do not steal a pin already driven or routed by another peripheral.
        if ((GPIO.enable & (1U << pin)) || GPIO.func_out_sel_cfg[pin].func_sel != SIG_GPIO_OUT_IDX) {
            ++status_.gpio_conflicts;
            APP_LOG_ERROR("I2C", "GPIO conflict: GPIO%d already output-enabled or routed", pin);
        }
        for (unsigned signal = 0; signal < 256; ++signal) {
            if (GPIO.func_in_sel_cfg[signal].sig_in_sel && GPIO.func_in_sel_cfg[signal].func_sel == unsigned(pin)) {
                ++status_.gpio_conflicts;
                APP_LOG_ERROR("I2C", "GPIO conflict: GPIO%d already routed to input signal %u", pin, signal);
            }
        }
    }
    if (status_.gpio_conflicts) {
        ++status_.i2c_errors;
        APP_LOG_ERROR("I2C", "I2C scan skipped: GPIO conflict; existing assignments preserved");
    } else {
        APP_LOG_INFO("I2C", "GPIO audit: no conflicts in project assignments/routing; SDA=GPIO%d SCL=GPIO%d",
                     board_pins::i2c_sda, board_pins::i2c_scl);
        status_.initialized = Wire.begin(board_pins::i2c_sda, board_pins::i2c_scl, frequency_hz);
        if (status_.initialized) {
            Wire.setTimeOut(transaction_timeout_ms);
            APP_LOG_INFO("I2C", "I2C diagnostic scan 0x01..0x7E; 100 kHz, timeout 20 ms, one probe per loop");
        } else {
            ++status_.i2c_errors;
            APP_LOG_ERROR("I2C", "I2C initialization failed; scan unavailable, no automatic retry/reset");
        }
    }
#else
    APP_LOG_INFO("I2C", "I2C diagnostics disabled; no Wire initialization or transactions");
#endif
    publish();
}
void I2cDiagnostics::tick(uint32_t now) {
#if I2C_DIAG_ENABLED
    if (!status_.initialized) return;
    if (!status_.scan_complete) {
        const uint8_t address = next_address_++;
        Wire.beginTransmission(address);
        const uint8_t result = Wire.endTransmission(true); // Address + STOP only, no register/data writes.
        if (result == 0) {
            ++status_.i2c_scan_devices;
            APP_LOG_INFO("I2C", "I2C device ACK at 0x%02X", address);
            if (address == 0x36) status_.max17048_found = true;
        } else if (result != 2) { // Address NACK is normal during a scan, not a bus error.
            ++status_.i2c_errors;
            if (result == 5) ++status_.i2c_timeouts;
            APP_LOG_TRACE("I2C", "I2C probe 0x%02X failed: code=%u", address, result);
        }
        if (address == 0x7E) {
            status_.scan_complete = true;
            if (status_.max17048_found) APP_LOG_INFO("I2C", "MAX17048 FOUND at 0x36");
            else APP_LOG_WARNING("I2C", "MAX17048 NOT FOUND");
            APP_LOG_INFO("I2C", "I2C scan: devices=%lu errors=%lu timeouts=%lu",
                         static_cast<unsigned long>(status_.i2c_scan_devices),
                         static_cast<unsigned long>(status_.i2c_errors), static_cast<unsigned long>(status_.i2c_timeouts));
            sampleLines(now);
        }
        publish(); return;
    }
    if (static_cast<int32_t>(now - next_sample_ms_) < 0) return;
    sampleLines(now); publish();
#else
    (void)now;
#endif
}
void I2cDiagnostics::sampleLines(uint32_t now) {
#if I2C_DIAG_ENABLED
    // I2C has already enabled GPIO inputs. Do not call pinMode/digitalWrite or change pulls/routing.
    const auto sda = gpio_get_level(static_cast<gpio_num_t>(board_pins::i2c_sda)) ? I2cLineState::high : I2cLineState::low;
    const auto scl = gpio_get_level(static_cast<gpio_num_t>(board_pins::i2c_scl)) ? I2cLineState::high : I2cLineState::low;
    if (sda != status_.sda_state || scl != status_.scl_state)
        APP_LOG_TRACE("I2C", "I2C lines: SDA=%s SCL=%s", lineName(sda), lineName(scl));
    status_.sda_state = sda; status_.scl_state = scl; status_.sampled_ms = now;
    next_sample_ms_ = now + sample_ms;
    sda_low_ = sda == I2cLineState::low ? (sda_low_ < stuck_samples ? sda_low_ + 1 : stuck_samples) : 0;
    scl_low_ = scl == I2cLineState::low ? (scl_low_ < stuck_samples ? scl_low_ + 1 : stuck_samples) : 0;
    const bool stuck = sda_low_ >= stuck_samples || scl_low_ >= stuck_samples;
    if (stuck && !stuck_) {
        ++status_.i2c_bus_stuck_events;
        APP_LOG_WARNING("I2C", "I2C BUS POSSIBLY STUCK; SDA=%s SCL=%s", lineName(sda), lineName(scl));
    }
    stuck_ = stuck;
#else
    (void)now;
#endif
}
