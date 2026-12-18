#include "mcp2515_spi_test.h"
#include "app_log.h"
#include <Arduino.h>
#include <SPI.h>
#include <atomic>
#include <cstdio>
#include <cstring>
#include "can_raw_store.h"
#include "esp_timer.h"
#include "driving_acquisition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_freertos_hooks.h"
#include "cooperative_task_budget.h"
#include "board_pins.h"
#include "can_int_pin.h"
#if CAN_USE_INTERRUPT
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "soc/io_mux_reg.h"
#include "can_int_irq_probe.h"
#endif
#ifndef CAN_RX_LOG_FRAMES
#define CAN_RX_LOG_FRAMES false
#endif

namespace {
constexpr int sck = 4, mosi = 5, miso = 6, cs = 7;
// 8 MHz (APB/10): 20% below the MCP2515 10 MHz limit for margin against noise
// from the LTE modem. A 500 us drain of a full frame needs ~20 bytes = 20 us.
constexpr uint32_t clock_hz = 8000000;
constexpr uint8_t reset_command = 0xC0, read_command = 0x03, write_command = 0x02;
constexpr uint8_t canstat = 0x0E, canctrl = 0x0F;
constexpr uint8_t cnf1 = 0x2A, cnf2 = 0x29, cnf3 = 0x28;
constexpr uint8_t caninte = 0x2B, canintf = 0x2C, tec = 0x1C, rec = 0x1D, eflg = 0x2D;
constexpr uint8_t rxb0ctrl = 0x60, rxb1ctrl = 0x70;
constexpr uint8_t mode_mask = 0xE0, configuration_mode = 0x80, listen_only = 0x60;
constexpr gpio_num_t interrupt_pin = can_int::pin;
static_assert(interrupt_pin != sck && interrupt_pin != mosi && interrupt_pin != miso && interrupt_pin != cs,
              "MCP2515 INT must not overlap SPI");
static_assert(interrupt_pin != board_pins::i2c_sda && interrupt_pin != board_pins::i2c_scl &&
    interrupt_pin != board_pins::modem_tx && interrupt_pin != board_pins::modem_rx &&
    interrupt_pin != board_pins::status_led, "MCP2515 INT GPIO ownership conflict");
constexpr uint32_t mode_timeout_ms = 50, summary_interval_ms = 60000;
constexpr TickType_t rx_poll_ticks = pdMS_TO_TICKS(1) ? pdMS_TO_TICKS(1) : 1;
constexpr uint32_t rx_batch_budget_us = 500;
// A single bad SPI read must not disable CAN: re-read before declaring a fault.
constexpr unsigned status_confirm_reads = 2, invalid_status_limit = 3;
// Policy (not datasheet) delays between recovery attempts; the last one repeats.
constexpr uint32_t recovery_backoff_ms[] = {100, 250, 500, 1000, 2000, 5000};
uint32_t recovery_streak = 0;
// Two ticks ensure at least one FULL tick of blocked time even immediately
// before a tick boundary. Notifications cannot cancel a vTaskDelay.
constexpr TickType_t rx_fairness_ticks = 2;
// MCP2515 DS20001801K, section 5: Fosc=8 MHz, bitrate=500000 bit/s.
// TQ = 2 * (BRP + 1) / Fosc = 2 * (0 + 1) / 8000000 = 250 ns.
// BRP=0, SJW=1 TQ, SyncSeg=1, PropSeg=2, PS1=3, PS2=2 TQ.
// Total=1+2+3+2=8 TQ/bit; bit time=2 us; bitrate=500000 bit/s.
// Sample point=(1+2+3)/8=75%. PS2 >= 2 TQ (IPT), PS2 >= SJW,
// PropSeg+PS1 >= PS2. Single sampling; longest sample point with PS2 >= 2.
// CNF1=((SJW-1)<<6)|BRP; CNF2=BTLMODE|((PS1-1)<<3)|(PropSeg-1);
// CNF3=PS2-1. These values are specifically for 8 MHz, not 16 MHz.
constexpr uint8_t timing1 = 0x00, timing2 = 0x80 | (2 << 3) | 1, timing3 = 0x01;
SPIClass spi(FSPI);
Mcp2515Status status;
Mcp2515Status published_status;
portMUX_TYPE status_lock = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t rx_task = nullptr;
std::atomic<bool> receiver_ready{false};
uint32_t last_summary_ms = 0;
bool int_configured = false;
uint8_t last_edge_level = HIGH;
bool low_reported = false;
std::atomic<uint32_t> irq_isr_calls{0};
std::atomic<uint32_t> irq_isr_high{0}, irq_isr_low{0}, irq_isr_coalesced{0};
std::atomic<bool> irq_masked{false};
std::atomic<uint32_t> idle0_passes{0}, idle0_last_tick{0};
bool idle0_probe_registered = false;
uint32_t startup_report_ms = 0, startup_started_ms = 0;
uint64_t logged_low = 0, logged_electrical = 0, logged_overflows = 0, logged_frame_us = 0;
uint32_t logged_overflow_ms = 0;
uint32_t logged_low_ms = 0;

bool idle0Probe() {
    // Observability only: no watchdog reset/reconfiguration, logging, allocation,
    // SPI or blocking calls. Return true preserves normal idle wait behavior.
    idle0_last_tick.store(xTaskGetTickCount(), std::memory_order_relaxed);
    idle0_passes.fetch_add(1, std::memory_order_relaxed);
    return true;
}

void installIdle0Probe() {
    if (!idle0_probe_registered)
        idle0_probe_registered = esp_register_freertos_idle_hook_for_cpu(idle0Probe, 0) == ESP_OK;
    status.idle0_probe = idle0_probe_registered;
    if (!idle0_probe_registered) APP_LOG_WARNING("CAN", "IDLE0 probe unavailable; bounded scheduling remains enabled");
}
#if CAN_USE_INTERRUPT
TaskHandle_t int_task = nullptr;
bool isr_service_ready = false, handler_registered = false;
can_int::Probe irq_probe;
esp_timer_handle_t recovery_timer = nullptr;
std::atomic<uint32_t> irq_pending_wakes{0}, recovery_timer_calls{0};
bool missed_irq_guard = false, irq_recovering = false;
constexpr uint64_t recovery_check_us = 250, active_bus_us = 100000;
void recoveryWake(void*) {
    recovery_timer_calls.fetch_add(1,std::memory_order_relaxed);
    if(rx_task)xTaskNotifyGive(rx_task); // Existing ESP timer task: no SPI/UART, no new task.
}
bool needsRecoveryCheck(uint64_t now) {
    return status.last_rx_activity_us && now>=status.last_rx_activity_us &&
        now-status.last_rx_activity_us<active_bus_us && (irq_recovering || missed_irq_guard);
}
void prepareRecoveryWait(bool waiting) {
    if(!recovery_timer)return;
    esp_timer_stop(recovery_timer);
    if(waiting && needsRecoveryCheck(esp_timer_get_time())) {
        if(esp_timer_start_once(recovery_timer,recovery_check_us)==ESP_OK)++status.recovery_checks_armed;
        else ++status.recovery_timer_failures;
    }
}
TickType_t irq_recovery_tick = 0;
// This is a polling recovery interval, NOT a CAN frame debounce. Both hardware
// RX flags continue to be drained every poll and immediately while backlogged.
constexpr TickType_t irq_recovery_ticks = 8 * rx_poll_ticks;
// One notification per arm. Mask only this GPIO, never the shared ISR service.
// No SPI, logging, allocation or decoding in ISR. MCP flags remain untouched.
void IRAM_ATTR onCanInterrupt(void*) {
    const bool input_high = irq_probe.capture();
    irq_isr_calls.fetch_add(1, std::memory_order_relaxed);
    if (input_high) irq_isr_high.fetch_add(1, std::memory_order_relaxed);
    else irq_isr_low.fetch_add(1, std::memory_order_relaxed);
    if (irq_masked.exchange(true, std::memory_order_acq_rel)) {
        irq_isr_coalesced.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    gpio_intr_disable(can_int::pin);
    irq_pending_wakes.fetch_add(1,std::memory_order_relaxed);
    BaseType_t higher_priority_woken = pdFALSE;
    vTaskNotifyGiveFromISR(int_task, &higher_priority_woken);
    if (higher_priority_woken) portYIELD_FROM_ISR();
}

bool ensureIsrService() {
    if (isr_service_ready) return true;
    // IDF 4.4 has no public service-state query and logs an error for the
    // already-installed result. Silence only this probe, restore immediately,
    // and report unexpected failures through our own CAN diagnostic.
    const auto previous_level = esp_log_level_get("gpio");
    esp_log_level_set("gpio", ESP_LOG_NONE);
    const esp_err_t result = gpio_install_isr_service(0);
    esp_log_level_set("gpio", previous_level);
    isr_service_ready = result == ESP_OK || result == ESP_ERR_INVALID_STATE;
    if (!isr_service_ready)
        APP_LOG_WARNING("CAN", "INT ISR service unavailable error=%d; polling only", result);
    return isr_service_ready;
}

void removeIntHandler() {
    if (handler_registered && isr_service_ready) {
        const auto result = gpio_isr_handler_remove(can_int::pin);
        if (result != ESP_OK) APP_LOG_WARNING("CAN", "INT handler removal failed error=%d", result);
        handler_registered = false;
    }
    status.int_enabled = false;
    if(recovery_timer)esp_timer_stop(recovery_timer);
    missed_irq_guard=false;irq_pending_wakes.store(0,std::memory_order_relaxed);
    irq_masked.store(false, std::memory_order_relaxed);
    irq_recovering = false;
}
#endif

void publishStatus() {
    portENTER_CRITICAL(&status_lock); published_status = status; portEXIT_CRITICAL(&status_lock);
}

void select() {
    spi.beginTransaction(SPISettings(clock_hz, MSBFIRST, SPI_MODE0));
    digitalWrite(cs, LOW);
}

void deselect() {
    digitalWrite(cs, HIGH);
    spi.endTransaction();
}

uint8_t readRegister(uint8_t address) {
    select();
    spi.transfer(read_command);
    spi.transfer(address);
    const uint8_t value = spi.transfer(0x00);
    deselect();
    return value;
}

void readRegisters(uint8_t address, uint8_t* bytes, size_t length) {
    select(); spi.transfer(read_command); spi.transfer(address);
    spi.transferBytes(nullptr, bytes, length); deselect();
}

void inspectInt(bool falling_event = false) {
    if (status.int_level != LOW) low_reported = false;
    if (!falling_event && (status.int_level != LOW || low_reported)) return;
    // Always task context. A raw falling edge is not proof of a CAN interrupt.
    status.canintf = readRegister(canintf);
    status.canintf_valid = true;
    const uint8_t enabled = readRegister(caninte);
    if (status.int_level == LOW && !(status.canintf & enabled) && !low_reported) {
        ++status.unexpected_low;
        if (status.canintf == 0) ++status.electrical_low;
        low_reported = true;
    }
}

#if CAN_USE_INTERRUPT
void auditInputRoutes() {
    status.gpio_input_routes = 0; status.gpio_first_input_route = -1;
    for (unsigned signal = 0; signal < 256; ++signal) {
        if (GPIO.func_in_sel_cfg[signal].sig_in_sel && GPIO.func_in_sel_cfg[signal].func_sel == unsigned(interrupt_pin)) {
            if (!status.gpio_input_routes) status.gpio_first_input_route = signal;
            ++status.gpio_input_routes;
        }
    }
}
#endif

void configureInt() {
    pinMode(interrupt_pin, INPUT_PULLUP); // External divider values require physical verification.
#if CAN_USE_INTERRUPT
    int_task = rx_task;
    if (ensureIsrService()) {
        gpio_intr_disable(can_int::pin);
        esp_err_t result = gpio_set_intr_type(can_int::pin, GPIO_INTR_NEGEDGE);
        if (result == ESP_OK) result = gpio_isr_handler_add(can_int::pin, onCanInterrupt, nullptr);
        handler_registered = result == ESP_OK;
        status.int_enabled = handler_registered;
        if (!handler_registered)
            APP_LOG_WARNING("CAN", "INT handler unavailable error=%d; polling only", result);
    }
#endif
    // Read only after the controller, pending flags, CANINTE and ISR are ready.
    status.int_initial_level = digitalRead(interrupt_pin) == HIGH ? HIGH : LOW;
    status.int_level = last_edge_level = status.int_initial_level;
    int_configured = true;
    low_reported = false;
    APP_LOG_INFO("CAN", "INT configured GPIO%d active_low=1 pullup=1", int(interrupt_pin));
    APP_LOG_INFO("CAN", "Waveshare V2: GPIO9 shares CAM Y4; keep camera disconnected and CAM DIP OFF");
    APP_LOG_INFO("CAN", "INT initial_level=%s", status.int_initial_level == HIGH ? "HIGH" : "LOW");
    inspectInt();
#if CAN_USE_INTERRUPT
    // Read-only matrix audit once at setup; routing an input does not drive the
    // pad. Do not disconnect a peripheral to make the diagnostic look clean.
    auditInputRoutes();
    APP_LOG_INFO("CAN-IRQ", "GPIO%d input_matrix_routes=%u first_signal=%d", int(interrupt_pin), status.gpio_input_routes, status.gpio_first_input_route);
#endif
    if (status.electrical_low) {
        APP_LOG_WARNING("CAN", "INT electrical/wiring anomaly: line LOW with no pending MCP2515 interrupt");
        logged_electrical = status.electrical_low;
    }
}

// Task-only completion. Qualify notifications against chip evidence, not frame
// count: ERRIF and overflow are legitimate work too. A HIGH sample in the ISR
// alone cannot prove a false edge (the pulse may already have ended).
bool finishRxInterrupt(uint32_t edges, bool more, bool source_seen, bool rx_seen) {
    if (edges) {
        if (source_seen) ++status.irq_valid_wakes;
        else ++status.irq_unbacked_wakes;
    } else if (rx_seen) ++status.polled_rx_batches;
#if CAN_USE_INTERRUPT
    if(edges && source_seen)missed_irq_guard=false;
    else if(rx_seen && !edges)missed_irq_guard=true;
    if (handler_registered) {
        status.irq_type = GPIO.pin[interrupt_pin].int_type;
        status.irq_cpu_mask = GPIO.pin[interrupt_pin].int_ena;
        status.gpio_output = (GPIO.enable & (1U << interrupt_pin)) != 0;
        status.gpio_route = GPIO.func_out_sel_cfg[interrupt_pin].func_sel;
        const uint32_t mux = READ_PERI_REG(GPIO_PIN_MUX_REG[can_int::pin]);
        status.gpio_input = (mux & FUN_IE) != 0;
        status.gpio_pullup = (mux & FUN_PU) != 0;
        status.gpio_pulldown = (mux & FUN_PD) != 0;
        status.gpio_function = (mux & MCU_SEL_M) >> MCU_SEL_S;
        if (status.irq_type != GPIO_INTR_NEGEDGE) {
            gpio_set_intr_type(can_int::pin, GPIO_INTR_NEGEDGE);
            ++status.irq_config_repairs;
        }
        if (edges && !source_seen) {
            irq_recovering = true; irq_recovery_tick = xTaskGetTickCount();
            ++status.irq_recovery_entries;
        }
        if (source_seen || (irq_recovering &&
            TickType_t(xTaskGetTickCount() - irq_recovery_tick) >= irq_recovery_ticks)) irq_recovering = false;
        if (!more && !irq_recovering && irq_masked.load(std::memory_order_acquire)) {
            // Publish the armed state BEFORE enabling; an immediate edge can
            // then safely mask again. Never overwrite the ISR state afterwards.
            irq_masked.store(false, std::memory_order_release);
            status.rearm_input_before = GPIO.in;
            status.rearm_pending_before = GPIO.status;
            gpio_intr_enable(can_int::pin);
            status.rearm_input_after = GPIO.in;
            status.rearm_pending_after = GPIO.status;
            ++status.irq_rearms;
            // An RX arrival during the masked window may have no new edge.
            // Recheck after enabling, so it is serviced without a poll delay.
            more = (readRegister(canintf) & 0x23) != 0;
        }
        status.irq_masked = irq_masked.load(std::memory_order_acquire);
        status.irq_cpu_mask = GPIO.pin[interrupt_pin].int_ena;
    }
#endif
    publishStatus();
    return more;
}

void monitorInt(uint32_t falling_edges) {
    if (!int_configured) return;
    status.int_level = digitalRead(interrupt_pin) == HIGH ? HIGH : LOW;
    if (!status.int_enabled && last_edge_level == HIGH && status.int_level == LOW) falling_edges = 1;
    status.int_falling += falling_edges;
    // Rising edges are diagnostic observations in the loop, never ISR events.
    // A full pulse between samples contributes only to the falling counter.
    if (last_edge_level == LOW && status.int_level == HIGH) ++status.int_rising;
    last_edge_level = status.int_level;
}

bool writeRegister(uint8_t address, uint8_t value) {
    // Fail closed: no TX buffers/TXREQ, filters, or arbitrary register writes.
    // In particular no request for NORMAL, LOOPBACK or SLEEP can reach SPI.
    const uint8_t mode = value & mode_mask;
    const bool allowed = address == cnf1 || address == cnf2 || address == cnf3 ||
        (address == canctrl && (mode == configuration_mode || mode == listen_only) && (value & 0x18) == 0) ||
        (address == canintf && value == 0) || // Initialization clear only; no arbitrary flag writes.
        (address == caninte && (value & ~0x23) == 0) ||
        (address == rxb0ctrl && value == 0x64) || // Receive all, RXB0 -> RXB1 rollover.
        (address == rxb1ctrl && value == 0x60);   // Receive all, software whitelist.
    if (!allowed) return false;
    select();
    spi.transfer(write_command);
    spi.transfer(address);
    spi.transfer(value);
    deselect();
    return true;
}

bool clearBits(uint8_t address, uint8_t mask) {
    // Runtime BIT MODIFY allowlist: only RX overflows and ERRIF, never TX or
    // a whole CANINTF write that could erase a concurrently arriving RX flag.
    if (!((address == eflg && mask && !(mask & ~0xC0)) || (address == canintf && mask == 0x20)))
        return false;
    select();
    spi.transfer(0x05); spi.transfer(address); spi.transfer(mask); spi.transfer(0);
    deselect();
    return true;
}

void reset() {
    select();
    spi.transfer(reset_command);
    deselect();
    delay(10);
}

void debugRegisters() {
#if APP_LOG_LEVEL >= 1
    APP_LOG_DEBUG("CAN", "CANSTAT=0x%02X CANCTRL=0x%02X CNF1=0x%02X CNF2=0x%02X CNF3=0x%02X TEC=0x%02X REC=0x%02X EFLG=0x%02X",
        readRegister(canstat), readRegister(canctrl), readRegister(cnf1), readRegister(cnf2),
        readRegister(cnf3), readRegister(tec), readRegister(rec), readRegister(eflg));
#endif
}

bool failed(const char* reason) {
    status.healthy = false;
    status.listen_only = false;
    // The RX task retries (recoverController); without it the failure is final.
    if (!status.recovering) {
        ++status.controller_faults;
        status.fault_rx_age_ms = status.last_rx_activity_us
            ? uint32_t((esp_timer_get_time() - status.last_rx_activity_us) / 1000) : 0;
    }
    status.recovering = rx_task != nullptr;
    status.last_failure = reason;
    // RESET returns to Configuration Mode, never NORMAL. Also disables chip IRQs.
    reset();
#if CAN_USE_INTERRUPT
    removeIntHandler();
#endif
    int_configured = false;
    status.int_enabled = false;
    debugRegisters();
    APP_LOG_WARNING("CAN", "CAN disabled: %s; no NORMAL fallback%s", reason,
        status.recovering ? " (recovery scheduled)" : "");
    publishStatus();
    return false;
}

bool modeIsPassive() {
    uint8_t modes[2]; readRegisters(canstat, modes, sizeof(modes));
    return (modes[0] & mode_mask) == listen_only && (modes[1] & mode_mask) == listen_only;
}

// Also the controller heartbeat: a silent bus still proves the MCP2515 answers.
// A persistent mismatch (chip reset by a brown-out, stuck or floating MISO)
// survives the re-reads and is reported as a fault.
bool modeIsPassiveConfirmed() {
    if (modeIsPassive()) return true;
    for (unsigned i = 0; i < status_confirm_reads; ++i)
        if (modeIsPassive()) { ++status.transient_faults; return true; }
    return false;
}

struct ReceivedFrame { CanRxFrame frame; uint64_t acquired_us = 0; };
bool readRxBuffer(unsigned buffer, ReceivedFrame& received) {
    if (buffer > 1) return false;
    uint8_t bytes[5]; // SIDH, SIDL, EID8, EID0, DLC. Stack only.
    select();
    spi.transfer(buffer == 0 ? 0x90 : 0x94);
    spi.transferBytes(nullptr, bytes, sizeof(bytes));
    if ((bytes[1] & 0x04) || (bytes[4] & 0x80)) {
        deselect();
        canRawStore().readError(); // Impossible reserved bits / corrupted controller read.
        return false;
    }
    auto& frame = received.frame;
    frame.extended = (bytes[1] & 0x08) != 0;
    const uint32_t sid = (uint32_t(bytes[0]) << 3) | (bytes[1] >> 5);
    frame.can_id = frame.extended ? (sid << 18) | (uint32_t(bytes[1] & 3) << 16) |
                                   (uint32_t(bytes[2]) << 8) | bytes[3] : sid;
    frame.rtr = frame.extended ? (bytes[4] & 0x40) != 0 : (bytes[1] & 0x10) != 0;
    // Classical CAN DLC codes 9..15 still carry at most 8 data bytes.
    const uint8_t dlc = bytes[4] & 0x0F;
    frame.dlc = dlc > 8 ? 8 : dlc;
    // Read every data frame; RTR preserves its DLC but has no payload.
    if (!frame.rtr)
        spi.transferBytes(nullptr, frame.data, frame.dlc);
    // READ RX BUFFER clears ONLY this buffer's RXnIF when CS rises. Do NOT
    // clear RXnIF again afterwards: a new frame could already own the buffer.
    // MCP2515 DS20001801K section 12.4, also for a header-only discard.
    deselect();
    received.acquired_us = esp_timer_get_time();
    return true;
}

void storeReceived(const ReceivedFrame& received) {
    const auto& frame = received.frame;
    const uint64_t acquired_us = received.acquired_us;
    const uint64_t now = acquired_us / 1000;
    driving::Observation observation;
    observation.time_us = acquired_us; observation.id = frame.can_id;
    observation.dlc = frame.dlc;
    observation.flags = (frame.extended ? 1 : 0) | (frame.rtr ? 2 : 0);
    memcpy(observation.data, frame.data, sizeof(observation.data));
    driving::receive(observation);
    const bool selected_id = canRawStore().receive(frame, now);
    ++status.frames_received;
    status.last_rx_activity_us=acquired_us;
#if APP_LOG_LEVEL >= 1 && CAN_RX_LOG_FRAMES
    if (selected_id && acquired_us - status.debug_frame_us >= 1000000) {
        status.debug_frame_us = acquired_us; status.debug_frame_id = frame.can_id;
        status.debug_frame_dlc = frame.dlc; status.debug_frame_rtr = frame.rtr;
        memcpy(status.debug_frame_data, frame.data, sizeof(frame.data));
    }
#else
    (void)selected_id;
#endif
}

// Bounded by pass count AND time at complete-pass boundaries (never mid-SPI).
// true preserves pending work without needing another GPIO edge.
bool serviceRx(uint32_t falling_edges = 0) {
    if (!status.healthy) return false;
    const uint64_t batch_started_us = esp_timer_get_time();
    bool source_seen = false, rx_seen = false;
    monitorInt(falling_edges);
    if (!modeIsPassiveConfirmed()) {
        canRawStore().readError(); return failed("LISTEN_ONLY mode lost or controller read failed");
    }
    status.last_controller_ok_us = batch_started_us;
    unsigned invalid_status = 0;
    for (unsigned pass = 0; pass < 32; ++pass) {
        if (pass && pass % 8 == 0) {
            if (!modeIsPassiveConfirmed()) {
                canRawStore().readError(); return failed("LISTEN_ONLY mode lost while draining RX");
            }
            status.last_controller_ok_us = uint64_t(esp_timer_get_time());
        }
        uint8_t interrupts[3]; readRegisters(caninte, interrupts, sizeof(interrupts));
        status.caninte = interrupts[0];
        uint8_t flags = interrupts[1];
        const uint8_t errors = interrupts[2];
        status.canintf = flags; status.canintf_valid = true;
        status.eflg = errors; status.eflg_valid = true;
        status.canintf_seen |= flags; status.eflg_seen |= errors;
        source_seen |= (flags & status.caninte) != 0 || (errors & 0xC0) != 0;
        rx_seen |= (flags & 3) != 0;
        if ((flags & 0x1C) || errors == 0xFF) {
            // Impossible in LISTEN_ONLY (TX flags / all-ones EFLG): a corrupted read.
            canRawStore().readError();
            if (++invalid_status >= invalid_status_limit) return failed("invalid controller interrupt/error status");
            ++status.transient_faults;
            continue;
        }
        invalid_status = 0;
        const uint8_t overflows = errors & 0xC0;
        if (overflows) {
            status.last_overflow_flags = overflows;
            status.controller_overflows += unsigned(bool(overflows & 0x40)) + unsigned(bool(overflows & 0x80));
            status.rx0_overflow_observations += bool(overflows & 0x40);
            status.rx1_overflow_observations += bool(overflows & 0x80);
        }
        const bool error_pending=flags & 0x20;
        if (error_pending) ++status.error_interrupts;
        ReceivedFrame received[2]; unsigned received_count = 0;
        const uint64_t drain_started = esp_timer_get_time();
        if (flags & 0x01) {
            if (readRxBuffer(0, received[received_count])) ++received_count;
            // RXB1 may have filled while RXB0 was being read. Drain that older
            // rollover frame before a freshly refilled RXB0 on the next pass,
            // so an older same-ID payload cannot overwrite the newer one.
            flags = readRegister(canintf);
        }
        if (flags & 0x02) if (readRxBuffer(1, received[received_count])) ++received_count;
        if (received_count) {
            const uint64_t drain_us = uint64_t(esp_timer_get_time()) - drain_started;
            if (drain_us > status.max_hardware_drain_us) status.max_hardware_drain_us = drain_us;
        }
        if (overflows) {
            canRawStore().overflow(overflows & 0x40, overflows & 0x80);
            clearBits(eflg, overflows);
        }
        if (error_pending) clearBits(canintf, 0x20);
        // Release BOTH hardware buffers before taking software store/analytics
        // locks. Timestamps and original RX0/RX1 ordering are preserved.
        for (unsigned i = 0; i < received_count; ++i) storeReceived(received[i]);
        // A single falling edge may cover many frames. Re-read both RX flags
        // after releasing each buffer; never return to sleep after just one.
        const uint8_t pending = readRegister(canintf);
        status.canintf = pending;
        if (pending & 0x23) {
            if (uint64_t(esp_timer_get_time()) - batch_started_us >= rx_batch_budget_us) break;
            continue;
        }
        status.int_level = digitalRead(interrupt_pin) == HIGH ? HIGH : LOW;
        if (status.int_level == LOW) {
            // Stable-state check even without a new edge (missed-edge/race safety).
            if ((readRegister(canintf) & 0x23) || (readRegister(eflg) & 0xC0)) {
                if (uint64_t(esp_timer_get_time()) - batch_started_us >= rx_batch_budget_us) break;
                continue;
            }
            inspectInt();
        } else low_reported = false;
        return finishRxInterrupt(falling_edges, false, source_seen, rx_seen);
    }
    return finishRxInterrupt(falling_edges, true, source_seen, rx_seen);
}

// RESET + detection + timing + LISTEN_ONLY + interrupt enables. Shared by the
// boot path and by recovery; never requests NORMAL and never transmits.
// Returns nullptr on success, otherwise the failure reason (caller runs failed()).
const char* configureController() {
    reset();
    APP_LOG_INFO("CAN", "MCP2515 RESET sent");

    const uint8_t stat = readRegister(canstat);
    const uint8_t ctrl = readRegister(canctrl);
    const uint8_t config1 = readRegister(cnf1);
    const uint8_t config2 = readRegister(cnf2);
    const uint8_t config3 = readRegister(cnf3);
    APP_LOG_DEBUG("CAN", "CANSTAT=0x%02X CANCTRL=0x%02X CNF1=0x%02X CNF2=0x%02X CNF3=0x%02X",
                  stat, ctrl, config1, config2, config3);

    const bool all_zero = (stat | ctrl | config1 | config2 | config3) == 0x00;
    const bool all_ones = (stat & ctrl & config1 & config2 & config3) == 0xFF;
    if (all_zero || all_ones || (stat & mode_mask) != configuration_mode ||
        (ctrl & mode_mask) != configuration_mode)
        return "MCP2515 not detected or not in Configuration Mode";

    status.detected = true;
    APP_LOG_INFO("CAN", "MCP2515 detected CANSTAT=0x%02X CANCTRL=0x%02X", stat, ctrl);

    // CNF1 is fully writable in Configuration Mode. No CAN operation is started.
    // Toggle known bits so a stale read of the original value cannot pass.
    const uint8_t test_value = config1 ^ 0x55;
    writeRegister(cnf1, test_value);
    const uint8_t read_back = readRegister(cnf1);
    // Always restore, including when the test write/read failed.
    writeRegister(cnf1, config1);
    const uint8_t restored = readRegister(cnf1);
    if (read_back != test_value || restored != config1) {
        APP_LOG_DEBUG("CAN", "CNF1 test expected=0x%02X read=0x%02X original=0x%02X restored=0x%02X",
                      test_value, read_back, config1, restored);
        return "register read/write test failed";
    }

    APP_LOG_INFO("CAN", "register read/write test OK");
    APP_LOG_INFO("CAN", "MCP2515 health check PASSED");
    writeRegister(cnf1, timing1);
    writeRegister(cnf2, timing2);
    writeRegister(cnf3, timing3);
    if (readRegister(cnf1) != timing1 || readRegister(cnf2) != timing2 || readRegister(cnf3) != timing3)
        return "bit timing read-back failed";
    writeRegister(rxb0ctrl, 0x64);
    writeRegister(rxb1ctrl, 0x60);
    if ((readRegister(rxb0ctrl) & 0x64) != 0x64 || (readRegister(rxb1ctrl) & 0x60) != 0x60)
        return "RX buffer configuration read-back failed";
    APP_LOG_INFO("CAN", "configured oscillator=8MHz bitrate=500000");

    writeRegister(canctrl, (ctrl & 0x07) | listen_only);
    const uint32_t started_ms = millis();
    while ((readRegister(canstat) & mode_mask) != listen_only) {
        if (static_cast<uint32_t>(millis() - started_ms) >= mode_timeout_ms)
            return "LISTEN_ONLY OPMOD timeout";
        delay(1);
    }
    if ((readRegister(canctrl) & mode_mask) != listen_only)
        return "LISTEN_ONLY REQOP read-back failed";
    APP_LOG_INFO("CAN", "mode=LISTEN_ONLY");

    // Complete controller setup before touching INT/ISR. RX interrupts only.
    writeRegister(canintf, 0x00);
    status.canintf = readRegister(canintf);
    status.canintf_valid = true;
    constexpr uint8_t interrupt_mask = CAN_USE_INTERRUPT ? 0x23 : 0x00;
    writeRegister(caninte, interrupt_mask);
    if (readRegister(caninte) != interrupt_mask) return "RX interrupt enable read-back failed";
    return nullptr;
}

// Runs in CanRx (the SPI owner) while !healthy. One attempt per call: wait with
// backoff, re-run the full configuration, re-arm INT. Final failure never
// happens by design: a bus-off vehicle must not leave CAN dead after it returns.
void recoverController() {
    status.recovering = true;
    publishStatus();
    const size_t last = sizeof(recovery_backoff_ms) / sizeof(recovery_backoff_ms[0]) - 1;
    vTaskDelay(pdMS_TO_TICKS(recovery_backoff_ms[recovery_streak < last ? recovery_streak : last]));
    ++recovery_streak; ++status.recovery_attempts;
    if (const char* reason = configureController()) {
        // Throttle the console: first attempts, then roughly once a minute.
        if (recovery_streak <= 5 || recovery_streak % 12 == 0)
            APP_LOG_WARNING("CAN", "recovery attempt %lu failed: %s", static_cast<unsigned long>(recovery_streak), reason);
        failed(reason);
        return;
    }
    configureInt();
    status.healthy = true;
    status.listen_only = true;
    status.recovering = false;
    status.last_controller_ok_us = uint64_t(esp_timer_get_time());
    ++status.recoveries;
    APP_LOG_INFO("CAN", "MCP2515 recovered after %lu attempt(s), recoveries=%lu",
        static_cast<unsigned long>(recovery_streak), static_cast<unsigned long>(status.recoveries));
    recovery_streak = 0;
    publishStatus();
}

void rxTask(void*) {
    // Initialization owns SPI until all configuration/ISR work is complete.
    while (!receiver_ready.load(std::memory_order_acquire)) vTaskDelay(1);
    CooperativeTaskBudget budget(esp_timer_get_time());
    uint64_t ready_since_us = esp_timer_get_time();
    uint64_t next_stack_sample_us = 0;
    bool more = false;
    for (;;) {
        if (!status.healthy) {
            recoverController();
            more = false;
            ready_since_us = esp_timer_get_time(); // The backoff delay already yielded the CPU.
            budget.blocked(ready_since_us);
            continue;
        }
        const TickType_t wait_ticks = more ? 0 : rx_poll_ticks;
        const uint64_t waiting_us = esp_timer_get_time();
        const uint32_t idle_before = idle0_passes.load(std::memory_order_relaxed);
#if CAN_USE_INTERRUPT
        prepareRecoveryWait(wait_ticks!=0);
#endif
        const uint32_t notifications = ulTaskNotifyTake(pdTRUE, wait_ticks);
#if CAN_USE_INTERRUPT
        if(recovery_timer)esp_timer_stop(recovery_timer);
        const uint32_t edges=irq_pending_wakes.exchange(0,std::memory_order_acq_rel);
#else
        const uint32_t edges=notifications;
#endif
        const uint64_t started_us = esp_timer_get_time();
        status.notify_wait_us += started_us - waiting_us;
        status.rx_core = xPortGetCoreID();
        const bool idle_observed = status.idle0_probe && status.rx_core == 0 &&
            idle0_passes.load(std::memory_order_relaxed) != idle_before;
        if (wait_ticks && (!notifications || idle_observed)) {
            // A positive timeout or observed idle progress proves suspension.
            // Ordinary real IRQ wakeups need not pay an extra fairness pause.
            budget.blocked(started_us); ready_since_us = started_us;
        }
        ++status.cycles; status.notification_edges += edges;
        if (edges) ++status.notified_wakes;
        else if (wait_ticks) ++status.poll_wakes;
        else ++status.immediate_drains;
        status.tick_period_ms = portTICK_PERIOD_MS;
        status.cycle_active = true; status.cycle_started_us = started_us;
        publishStatus(); // Exposes an unfinished service call if hardware stalls.
        const uint64_t frames_before = status.frames_received;
        more = serviceRx(edges);
        const uint64_t completed_us = esp_timer_get_time();
        status.cycle_active = false; status.last_cycle_us = completed_us - waiting_us;
        if (status.last_cycle_us > status.max_cycle_us) status.max_cycle_us = status.last_cycle_us;
        const uint64_t service_us = completed_us - started_us;
        if (service_us > status.max_service_us) status.max_service_us = service_us;
        if (edges && status.frames_received == frames_before) ++status.empty_notified_wakes;
        // Scanning the whole stack on every frame would add avoidable RX load.
        if (completed_us >= next_stack_sample_us) {
            status.stack_watermark = uxTaskGetStackHighWaterMark(nullptr);
#if CAN_USE_INTERRUPT
            auditInputRoutes(); // Once/s, read-only; includes peripherals started after CAN.
#endif
            next_stack_sample_us = completed_us + 1000000;
        }
        const uint64_t pause_check_us = esp_timer_get_time();
        if (pause_check_us - ready_since_us > status.max_ready_us) status.max_ready_us = pause_check_us - ready_since_us;
        if (budget.exhausted(pause_check_us)) {
            // Applies to short/empty/notified batches too. taskYIELD and a
            // nonzero notification timeout do not guarantee this suspension.
            ++status.forced_blocks; publishStatus();
            vTaskDelay(rx_fairness_ticks);
            const uint64_t resumed_us = esp_timer_get_time();
            status.forced_block_us += resumed_us - pause_check_us;
            budget.blocked(resumed_us); ready_since_us = resumed_us;
        }
        publishStatus();
    }
}
}

bool runMcp2515SpiTest() {
    // Never reinitialize/reset SPI underneath the dedicated receiver.
    if (rx_task) return mcp2515Status().healthy;
    receiver_ready.store(false, std::memory_order_relaxed);
    canRawStore().reset();
    status = Mcp2515Status{};
    recovery_streak = 0;
    status.tick_period_ms = portTICK_PERIOD_MS;
    installIdle0Probe();
    startup_started_ms = millis(); startup_report_ms = startup_started_ms;
    logged_low = logged_electrical = logged_overflows = logged_frame_us = 0;
    logged_overflow_ms = 0;
    logged_low_ms = 0;
    last_summary_ms = millis();
#if CAN_USE_INTERRUPT
    removeIntHandler();
    irq_probe.reset();
#endif
    int_configured = false;
    // Preload HIGH before enabling the output; CS stays idle HIGH between commands.
    digitalWrite(cs, HIGH);
    pinMode(cs, OUTPUT);
    spi.begin(sck, miso, mosi, cs);
    digitalWrite(cs, HIGH);
    APP_LOG_INFO("CAN", "SPI initialized SCK=4 MOSI=5 MISO=6 CS=7 clock=%lu", static_cast<unsigned long>(clock_hz));

    if (const char* reason = configureController()) return failed(reason);
    if (xTaskCreate(rxTask, "CanRx", 4096, nullptr, 3, &rx_task) != pdPASS) {
        rx_task = nullptr;
        return failed("RX task unavailable");
    }
#if CAN_USE_INTERRUPT
    if(!recovery_timer) {
        esp_timer_create_args_t timer_args{};timer_args.callback=recoveryWake;timer_args.name="can-rx-recovery";
        if(esp_timer_create(&timer_args,&recovery_timer)!=ESP_OK) {
            ++status.recovery_timer_failures;
            APP_LOG_WARNING("CAN","Recovery timer unavailable; tick polling remains active");
        }
    }
#endif
    configureInt();
    status.healthy = true;
    status.listen_only = true;
    status.bitrate = 500000;
    last_summary_ms = millis();
    debugRegisters();
    APP_LOG_INFO("CAN", "configuration PASSED");
    APP_LOG_INFO("CAN", "initialization complete");
    publishStatus();
    receiver_ready.store(true, std::memory_order_release);
    return true;
}

Mcp2515Status mcp2515Status() {
    portENTER_CRITICAL(&status_lock); auto copy = published_status; portEXIT_CRITICAL(&status_lock);
    copy.idle0_passes = idle0_passes.load(std::memory_order_relaxed);
    copy.isr_calls = irq_isr_calls.load(std::memory_order_relaxed);
#if CAN_USE_INTERRUPT
    copy.recovery_timer_calls=recovery_timer_calls.load(std::memory_order_relaxed);
#endif
    copy.isr_high = irq_isr_high.load(std::memory_order_relaxed);
    copy.isr_low = irq_isr_low.load(std::memory_order_relaxed);
    copy.isr_coalesced = irq_isr_coalesced.load(std::memory_order_relaxed);
    copy.irq_masked = irq_masked.load(std::memory_order_acquire);
#if CAN_USE_INTERRUPT
    copy.irq_evidence = irq_probe.snapshot();
#endif
    copy.idle0_gap_ms = uint32_t(xTaskGetTickCount() - idle0_last_tick.load(std::memory_order_relaxed)) * portTICK_PERIOD_MS;
    return copy;
}

CanLinkState canLinkState(const Mcp2515Status& s, uint64_t now_us, uint32_t bus_timeout_ms) {
    if (!s.detected || !s.healthy || !s.listen_only) return CanLinkState::ControllerFault;
    const bool recent = s.last_rx_activity_us && now_us >= s.last_rx_activity_us &&
        now_us - s.last_rx_activity_us <= uint64_t(bus_timeout_ms) * 1000;
    return recent ? CanLinkState::Receiving : CanLinkState::BusSilent;
}

const char* canLinkStateName(CanLinkState state) {
    switch (state) {
        case CanLinkState::ControllerFault: return "CONTROLLER_FAULT";
        case CanLinkState::BusSilent: return "BUS_SILENT";
        default: return "RECEIVING";
    }
}

void tickMcp2515(uint32_t now_ms) {
    // Diagnostics/Arduino owner reads RAM only. Never log healthy RX work from
    // CanRx: the console can block for much longer than a hardware RX window.
    const auto sample = mcp2515Status();
#if APP_LOG_LEVEL >= 1 && CAN_RX_LOG_FRAMES
    if (sample.debug_frame_us != logged_frame_us) {
        logged_frame_us = sample.debug_frame_us;
        char payload[25]{};
        for (unsigned i = 0; !sample.debug_frame_rtr && i < sample.debug_frame_dlc; ++i)
            snprintf(payload + 3 * i, 4, "%02X ", sample.debug_frame_data[i]);
        APP_LOG_DEBUG("CAN", "RX id=0x%03lX dlc=%u data=%s", static_cast<unsigned long>(sample.debug_frame_id), sample.debug_frame_dlc, payload);
    }
#endif
    if (sample.unexpected_low != logged_low && uint32_t(now_ms - logged_low_ms) >= 1000) {
        logged_low = sample.unexpected_low; logged_low_ms = now_ms;
        APP_LOG_WARNING("CAN", "INT unexpected LOW CANINTF=0x%02X occurrences=%llu", sample.canintf,
            static_cast<unsigned long long>(sample.unexpected_low));
        if (sample.electrical_low != logged_electrical) {
            logged_electrical = sample.electrical_low;
            APP_LOG_WARNING("CAN", "INT electrical/wiring anomaly: line LOW with no pending MCP2515 interrupt");
        }
    }
    if (sample.controller_overflows != logged_overflows &&
        (!logged_overflows || uint32_t(now_ms - logged_overflow_ms) >= 10000)) {
        logged_overflows = sample.controller_overflows; logged_overflow_ms = now_ms;
        APP_LOG_WARNING("CAN", "RX overflow rx0=%u rx1=%u total=%llu", unsigned(bool(sample.last_overflow_flags & 0x40)),
            unsigned(bool(sample.last_overflow_flags & 0x80)), static_cast<unsigned long long>(sample.controller_overflows));
    }
    const bool startup_due = uint32_t(now_ms - startup_started_ms) <= 10000 &&
                             uint32_t(now_ms - startup_report_ms) >= 1000;
    if (startup_due || uint32_t(now_ms - last_summary_ms) >= summary_interval_ms) {
        startup_report_ms = now_ms;
        const uint64_t now_us = esp_timer_get_time();
        const uint64_t active_us = sample.cycle_active && now_us >= sample.cycle_started_us ? now_us - sample.cycle_started_us : 0;
        APP_LOG_INFO("CAN-SCHED", "int_gpio=%d cycles=%llu wakes=%llu edges=%llu polls=%llu immediate=%llu empty_wakes=%llu frames=%llu INT=%u CANINTF=0x%02X EFLG=0x%02X registers_valid=%u core=%u tick_ms=%lu cycle_us=%llu cycle_max_us=%llu service_max_us=%llu ready_max_us=%llu active_us=%llu forced_blocks=%llu block_us=%llu wait_us=%llu stack=%lu idle0_probe=%u idle0=%lu idle0_gap_ms=%lu",
            int(interrupt_pin), sample.cycles, sample.notified_wakes, sample.notification_edges, sample.poll_wakes, sample.immediate_drains,
            sample.empty_notified_wakes, sample.frames_received, sample.int_level, sample.canintf, sample.eflg,
            unsigned(sample.canintf_valid && sample.eflg_valid), sample.rx_core, static_cast<unsigned long>(sample.tick_period_ms),
            sample.last_cycle_us, sample.max_cycle_us, sample.max_service_us, sample.max_ready_us, active_us,
            sample.forced_blocks, sample.forced_block_us, sample.notify_wait_us, static_cast<unsigned long>(sample.stack_watermark),
            unsigned(sample.idle0_probe), static_cast<unsigned long>(sample.idle0_passes), static_cast<unsigned long>(sample.idle0_gap_ms));
        APP_LOG_INFO("CAN-SCHED", "isr_calls=%lu CANINTF_seen=0x%02X EFLG_seen=0x%02X error_interrupts=%llu overflows=%llu",
            static_cast<unsigned long>(sample.isr_calls), sample.canintf_seen, sample.eflg_seen,
            sample.error_interrupts, sample.controller_overflows);
        APP_LOG_INFO("CAN-SCHED","rx0_overflow_observations=%llu rx1_overflow_observations=%llu hardware_drain_max_us=%llu overflow_unit=sticky_buffer_flags",
            sample.rx0_overflow_observations,sample.rx1_overflow_observations,sample.max_hardware_drain_us);
        APP_LOG_INFO("CAN-SCHED","recovery_checks_armed=%llu recovery_timer_calls=%lu recovery_timer_failures=%llu active_guard_us=%llu recovery_check_us=%llu",
            sample.recovery_checks_armed,static_cast<unsigned long>(sample.recovery_timer_calls),sample.recovery_timer_failures,
            static_cast<unsigned long long>(100000),static_cast<unsigned long long>(250));
        APP_LOG_INFO("CAN-IRQ", "gpio=%d INT=%u CANINTF=0x%02X CANINTE=0x%02X EFLG=0x%02X isr_low=%lu isr_high=%lu coalesced=%lu valid=%llu unbacked=%llu polled_rx=%llu masked=%u rearms=%llu recovery=%llu type=%u cpu_mask=0x%02X output=%u route=%u input=%u pullup=%u pulldown=%u function=%u config_repairs=%llu",
            int(interrupt_pin), sample.int_level, sample.canintf, sample.caninte, sample.eflg,
            static_cast<unsigned long>(sample.isr_low), static_cast<unsigned long>(sample.isr_high),
            static_cast<unsigned long>(sample.isr_coalesced), sample.irq_valid_wakes, sample.irq_unbacked_wakes,
            sample.polled_rx_batches, unsigned(sample.irq_masked), sample.irq_rearms, sample.irq_recovery_entries,
            sample.irq_type, sample.irq_cpu_mask, unsigned(sample.gpio_output), sample.gpio_route,
            unsigned(sample.gpio_input), unsigned(sample.gpio_pullup), unsigned(sample.gpio_pulldown), sample.gpio_function,
            sample.irq_config_repairs);
        const auto& probe = sample.irq_evidence;
        const auto& raw = probe.last;
        APP_LOG_INFO("CAN-IRQ", "raw_calls=%lu raw_low=%lu raw_high=%lu stable_api_disagreement=%lu pending=%lu no_pending=%lu input_before=0x%08lX input_after=0x%08lX status=0x%08lX cpu_status=0x%08lX pin_cfg=0x%08lX iomux=0x%08lX out_cfg=0x%08lX api=%u isr_core=%u at_us32=%lu first_in=0x%08lX first_status=0x%08lX rearm_in_before=0x%08lX rearm_status_before=0x%08lX rearm_in_after=0x%08lX rearm_status_after=0x%08lX input_routes=%u first_route=%d",
            static_cast<unsigned long>(probe.calls), static_cast<unsigned long>(probe.raw_low), static_cast<unsigned long>(probe.raw_high),
            static_cast<unsigned long>(probe.stable_disagreement), static_cast<unsigned long>(probe.pending), static_cast<unsigned long>(probe.no_pending),
            static_cast<unsigned long>(raw.input_before), static_cast<unsigned long>(raw.input_after), static_cast<unsigned long>(raw.pending),
            static_cast<unsigned long>(raw.cpu_pending), static_cast<unsigned long>(raw.pin_config), static_cast<unsigned long>(raw.iomux),
            static_cast<unsigned long>(raw.output_config),
            raw.api_level, raw.core, static_cast<unsigned long>(raw.uptime_us),
            static_cast<unsigned long>(probe.first.input_before), static_cast<unsigned long>(probe.first.pending),
            static_cast<unsigned long>(sample.rearm_input_before), static_cast<unsigned long>(sample.rearm_pending_before),
            static_cast<unsigned long>(sample.rearm_input_after), static_cast<unsigned long>(sample.rearm_pending_after),
            sample.gpio_input_routes, sample.gpio_first_input_route);
    }
    if (static_cast<uint32_t>(now_ms - last_summary_ms) < summary_interval_ms) return;
    const uint32_t summary_elapsed_ms = now_ms - last_summary_ms;
    static uint64_t previous_rx_frames = 0;
    last_summary_ms = now_ms;
    const auto current = mcp2515Status();
    const auto stats = canRawStore().statistics();
    APP_LOG_INFO("CAN", "rx_hz=%.2f", (stats.frames_received - previous_rx_frames) * 1000.0 / summary_elapsed_ms);
    previous_rx_frames = stats.frames_received;
    const auto driving_queue = driving::acquisition().health();
    APP_LOG_INFO("CAN", "driving_queue=%u driving_high=%u driving_drops=%llu",
        driving_queue.occupancy, driving_queue.high_watermark,
        static_cast<unsigned long long>(driving_queue.dropped));
    APP_LOG_INFO("CAN", "link=%s recovering=%u faults=%lu transient=%lu recovery_attempts=%lu recoveries=%lu last_failure=%s",
        canLinkStateName(canLinkState(current, esp_timer_get_time(), 3000)), current.recovering,
        static_cast<unsigned long>(current.controller_faults), static_cast<unsigned long>(current.transient_faults),
        static_cast<unsigned long>(current.recovery_attempts), static_cast<unsigned long>(current.recoveries),
        current.last_failure ? current.last_failure : "none");
    APP_LOG_INFO("CAN", "detected=%u healthy=%u mode=%s bitrate=%lu spi_hz=%lu rx_total=%llu rx_stored=%llu capacity_rejected_frames=%llu rx_extended=%llu rx_rtr=%llu read_errors=%llu overflows=%llu observed_ids=%lu int_count=%lu int_level=%u int_falling=%lu int_rising=%lu int_enabled=%u",
        current.detected, current.healthy, current.healthy ? "LISTEN_ONLY" : "DISABLED",
        static_cast<unsigned long>(current.bitrate), static_cast<unsigned long>(clock_hz),
        static_cast<unsigned long long>(stats.frames_received), static_cast<unsigned long long>(stats.frames_stored),
        static_cast<unsigned long long>(stats.capacity_rejected_frames), static_cast<unsigned long long>(stats.extended),
        static_cast<unsigned long long>(stats.rtr), static_cast<unsigned long long>(stats.read_errors),
        static_cast<unsigned long long>(stats.controller_overflows), static_cast<unsigned long>(stats.observed_ids),
        static_cast<unsigned long>(current.int_falling), current.int_level, static_cast<unsigned long>(current.int_falling),
        static_cast<unsigned long>(current.int_rising), current.int_enabled);
}
