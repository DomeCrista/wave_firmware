#pragma once

// Shared assignments: new project peripherals must also be listed in the I2C audit.
#ifndef BOARD_MODEM_TX_PIN
#define BOARD_MODEM_TX_PIN 18
#endif
#ifndef BOARD_MODEM_RX_PIN
#define BOARD_MODEM_RX_PIN 17
#endif
#ifndef BOARD_STATUS_LED_PIN
#define BOARD_STATUS_LED_PIN 38
#endif
namespace board_pins {
constexpr int modem_tx = BOARD_MODEM_TX_PIN, modem_rx = BOARD_MODEM_RX_PIN;
constexpr int status_led = BOARD_STATUS_LED_PIN;
constexpr int i2c_sda = 15, i2c_scl = 16;
}
