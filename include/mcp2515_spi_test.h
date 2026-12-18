#pragma once
#include <stdint.h>
#include "can_int_irq_evidence.h"

#ifndef CAN_USE_INTERRUPT
// INT wakes the dedicated RX task; false retains fast polling in that task.
#define CAN_USE_INTERRUPT true
#endif

// Passive service: deliberately no TX API or public raw register access.
struct Mcp2515Status {
    bool detected = false;
    bool healthy = false;
    bool listen_only = false; // Last hardware mode verification, updated only by SPI owner.
    bool int_enabled = false;
    uint32_t bitrate = 0;
    uint8_t int_initial_level = 1;
    uint8_t int_level = 1;
    uint32_t int_falling = 0;
    uint32_t int_rising = 0;
    bool canintf_valid = false;
    uint8_t canintf = 0;
    uint8_t eflg = 0;
    uint8_t canintf_seen = 0, eflg_seen = 0;
    uint64_t error_interrupts = 0;
    uint32_t isr_calls = 0;
    uint32_t isr_high = 0, isr_low = 0, isr_coalesced = 0;
    can_int::Evidence irq_evidence{};
    uint32_t rearm_input_before = 0, rearm_pending_before = 0;
    uint32_t rearm_input_after = 0, rearm_pending_after = 0;
    uint16_t gpio_input_routes = 0;
    int16_t gpio_first_input_route = -1;
    uint8_t caninte = 0, irq_type = 0, irq_cpu_mask = 0;
    bool irq_masked = false, gpio_output = false;
    bool gpio_input = false, gpio_pullup = false, gpio_pulldown = false;
    uint8_t gpio_function = 0;
    uint16_t gpio_route = 0;
    uint64_t irq_valid_wakes = 0, irq_unbacked_wakes = 0, polled_rx_batches = 0;
    uint64_t irq_rearms = 0, irq_recovery_entries = 0, irq_config_repairs = 0;
    uint8_t last_overflow_flags = 0;
    uint64_t controller_overflows = 0;
    uint64_t rx0_overflow_observations = 0, rx1_overflow_observations = 0, max_hardware_drain_us = 0;
    uint64_t last_rx_activity_us = 0, recovery_checks_armed = 0, recovery_timer_failures = 0;
    uint32_t recovery_timer_calls = 0;
    bool eflg_valid = false, cycle_active = false, idle0_probe = false;
    uint8_t rx_core = 0;
    uint64_t cycles = 0, notified_wakes = 0, notification_edges = 0, poll_wakes = 0;
    uint64_t immediate_drains = 0, empty_notified_wakes = 0, forced_blocks = 0;
    uint64_t notify_wait_us = 0, forced_block_us = 0;
    uint64_t cycle_started_us = 0, last_cycle_us = 0, max_cycle_us = 0;
    uint64_t max_service_us = 0, max_ready_us = 0;
    uint64_t unexpected_low = 0, electrical_low = 0, frames_received = 0;
    uint32_t stack_watermark = 0, tick_period_ms = 0;
    uint32_t idle0_passes = 0, idle0_gap_ms = 0;
    uint64_t debug_frame_us = 0;
    uint32_t debug_frame_id = 0;
    uint8_t debug_frame_dlc = 0, debug_frame_data[8]{};
    bool debug_frame_rtr = false;
    // Controller health, independent of bus traffic. last_controller_ok_us is a
    // heartbeat refreshed every RX cycle by a successful CANSTAT/CANCTRL read;
    // last_rx_activity_us only moves when a CAN frame arrives.
    uint64_t last_controller_ok_us = 0;
    bool recovering = false;                 // Fault declared, recovery retries running.
    uint32_t controller_faults = 0;          // Faults that survived the re-reads.
    uint32_t transient_faults = 0;           // Bad reads absorbed by a re-read.
    uint32_t recovery_attempts = 0, recoveries = 0;
    uint32_t fault_rx_age_ms = 0;            // Time since last frame when the fault hit (0: none yet).
    const char* last_failure = nullptr;      // String literal, valid forever.
};

// What the status means for the vehicle link, so a silent bus (ignition off,
// harness unplugged) is not confused with a dead MCP2515.
enum class CanLinkState : uint8_t {
    ControllerFault, // MCP2515 not answering / not in LISTEN_ONLY (recovery may be running).
    BusSilent,       // MCP2515 answers, but no frame within bus_timeout_ms.
    Receiving        // MCP2515 answers and frames are arriving.
};
CanLinkState canLinkState(const Mcp2515Status& status, uint64_t now_us, uint32_t bus_timeout_ms);
const char* canLinkStateName(CanLinkState state);

// One-shot SPI diagnostic + LISTEN_ONLY RX task startup. Failure is nonfatal.
bool runMcp2515SpiTest();
// Existing 60 s summary, RAM only: never competes with the RX task for SPI.
void tickMcp2515(uint32_t now_ms);
// Thread-safe RAM copy. SPI has exactly one owner after initialization: CanRx.
Mcp2515Status mcp2515Status();
