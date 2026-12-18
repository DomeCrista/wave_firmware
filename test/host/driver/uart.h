#pragma once
#include "freertos/queue.h"
#include <string>
#include <cstring>
using esp_err_t = int;
using uart_port_t = int;
constexpr int UART_NUM_1 = 1, ESP_OK = 0, UART_DATA_8_BITS = 8;
constexpr int UART_PARITY_DISABLE = 0, UART_STOP_BITS_1 = 1, UART_HW_FLOWCTRL_DISABLE = 0;
constexpr int UART_SCLK_APB = 1, UART_PIN_NO_CHANGE = -1;
constexpr int UART_FIFO_OVF = 1, UART_BUFFER_FULL = 2, UART_PARITY_ERR = 3, UART_FRAME_ERR = 4;
struct uart_config_t { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, source_clk; };
struct uart_event_t { int type; };
extern std::string transmitted;
namespace host_uart {
extern std::string received;
extern unsigned flush_count;
}
inline int uart_driver_install(int, int, int, int, QueueHandle_t*, int) { return 0; }
inline int uart_driver_delete(int) { return 0; }
inline int uart_param_config(int, uart_config_t*) { return 0; }
inline int uart_set_pin(int, int, int, int, int) { return 0; }
inline int uart_flush_input(int) {
    host_uart::received.clear(); ++host_uart::flush_count; return 0;
}
inline int uart_read_bytes(int, void* data, unsigned size, unsigned) {
    unsigned count = host_uart::received.size() < size ? host_uart::received.size() : size;
    std::memcpy(data, host_uart::received.data(), count);
    host_uart::received.erase(0, count); return static_cast<int>(count);
}
inline int uart_write_bytes(int, const char* s, int n) { transmitted.append(s, n); return n; }
inline const char* esp_err_to_name(int) { return "stub"; }
