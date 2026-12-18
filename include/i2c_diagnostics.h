#pragma once
#include <cstdint>
#include "freertos/FreeRTOS.h"

#ifndef I2C_DIAG_ENABLED
#define I2C_DIAG_ENABLED false
#endif
static_assert(I2C_DIAG_ENABLED == false || I2C_DIAG_ENABLED == true, "I2C_DIAG_ENABLED must be true/false or 1/0");

enum class I2cLineState { unknown, low, high };
struct I2cDiagSnapshot {
    bool enabled = I2C_DIAG_ENABLED, initialized = false, scan_complete = false, max17048_found = false;
    uint32_t i2c_scan_devices = 0, i2c_errors = 0, i2c_timeouts = 0, i2c_bus_stuck_events = 0;
    uint32_t gpio_conflicts = 0, sampled_ms = 0;
    I2cLineState sda_state = I2cLineState::unknown, scl_state = I2cLineState::unknown;
};

class I2cDiagnostics {
public:
    static I2cDiagnostics& instance();
    // begin/tick have a single owner: setup/loop. snapshot is read-only from ModemTask.
    void begin();
    void tick(uint32_t now);
    I2cDiagSnapshot snapshot() const;
    static const char* lineName(I2cLineState state);
private:
    friend struct I2cDiagnosticsTest;
    I2cDiagnostics() = default;
    void publish();
    void sampleLines(uint32_t now);
    I2cDiagSnapshot status_{}, published_{};
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    bool begun_ = false, stuck_ = false;
    uint8_t next_address_ = 1, sda_low_ = 0, scl_low_ = 0;
    uint32_t next_sample_ms_ = 0;
};
