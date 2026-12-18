#include <array>
#include <deque>
#include <vector>
#include <string>
#include <cassert>
#include <cstdio>
#include <cstring>
#include "Arduino.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "freertos/task.h"
CanTestGpio GPIO;

namespace can_host {
constexpr uint32_t previous_int_mask = 1U << 8; // Old pin is an unrelated sentinel now.
uint32_t now = 0, notifications = 0;
int irq_pin = -1, irq_mode = -1, int_level = HIGH, forced_level = -1;
int api_level_override = -1;
unsigned gpio_reads = 0, task_creates = 0;
int create_result = 1;
void (*created_task)(void*) = nullptr;
void (*isr)(void*) = nullptr;
bool service_installed = false, fake_handler_registered = false;
bool irq_enabled = false;
void (*on_enable)() = nullptr;
int install_result = 0, add_result = 0, intr_type = 0;
unsigned install_calls = 0, add_calls = 0, remove_calls = 0;
std::array<uint8_t, 256> registers;
std::array<uint8_t, 13> buffers[2];
std::deque<std::array<uint8_t, 13>> refill[2];
std::deque<std::array<uint8_t, 13>> rx1_during_rx0;
std::vector<uint8_t> transaction;
std::vector<std::vector<uint8_t>> commands;
std::vector<std::string> logs;
bool selected = false, mode_stuck = false, timing_fault = false, rw_fault = false, restore_fault = false;
bool ctrl_fault = false, flags_cleared = false;
uint32_t spi_api_us=0;uint64_t spi_api_calls=0;
struct LoadBus { bool running=false,noise=false;uint64_t next=0,next_noise=0,offered=0,lost=0; } load_bus;
int absent = -1, stat_reads = 0, glitch_reads = 0;
void syncInt() {
    const auto old = int_level;
    int_level = forced_level >= 0 ? forced_level : ((registers[0x2C] & registers[0x2B]) ? LOW : HIGH);
    if (int_level) GPIO.in |= can_int::mask; else GPIO.in &= ~(can_int::mask);
    if (old == HIGH && int_level == LOW) GPIO.status |= can_int::mask;
    if (old == HIGH && int_level == LOW && isr && irq_enabled) {
        GPIO.pcpu_int |= can_int::mask;
        const auto spi = commands.size(), log = logs.size();
        const auto gpio = gpio_reads;
        isr(nullptr);
        GPIO.status &= ~(can_int::mask); GPIO.pcpu_int &= ~(can_int::mask);
        assert(commands.size() == spi && logs.size() == log && gpio_reads == gpio);
    }
}
void assertIntInitOrder() {
    assert(flags_cleared && registers[0x0E] == 0x60 && registers[0x0F] == 0x67);
    assert(registers[0x2A] == 0x00 && registers[0x29] == 0x91 && registers[0x28] == 0x01);
    assert(registers[0x60] == 0x64 && registers[0x70] == 0x60);
    assert(task_creates > 0 && created_task);
    assert(commands.back()[0] == 0x03 && commands.back()[1] == 0x2B);
}
void chipSelect(int level) {
    if (level == LOW) { assert(!selected); selected = true; transaction.clear(); return; }
    if (!selected) return;
    selected = false;
    commands.push_back(transaction);
    assert(!transaction.empty());
    const auto op = transaction[0];
    // Every SPI instruction is audited. No LOAD TX BUFFER, RTS or TX registers.
    assert(op == 0xC0 || op == 0x03 || op == 0x02 || op == 0x05 || op == 0x90 || op == 0x94);
    if (op == 0xC0) { registers.fill(0); registers[0x0E] = 0x80; registers[0x0F] = 0x87; }
    if (op == 0x02) {
        assert(transaction.size() == 3);
        const auto address = transaction[1], value = transaction[2];
        assert(address == 0x2A || address == 0x29 || address == 0x28 || address == 0x0F ||
               address == 0x2B || address == 0x2C || address == 0x60 || address == 0x70);
        if (address == 0x0F) assert((value & 0xE0) == 0x60 || (value & 0xE0) == 0x80);
        if (address == 0x2C) { assert(value == 0 && registers[0x0E] == 0x60); flags_cleared = true; }
        if ((timing_fault && address == 0x29) || (rw_fault && address == 0x2A && value == 0x55) ||
            (restore_fault && address == 0x2A && value == 0)) return;
        registers[address] = value;
        if (address == 0x0F && (value & 0xE0) == 0x60) stat_reads = 0;
    }
    if (op == 0x05) {
        assert(transaction.size() == 4);
        const auto address = transaction[1], mask = transaction[2], data = transaction[3];
        assert(data == 0 && ((address == 0x2D && !(mask & ~0xC0)) || (address == 0x2C && mask == 0x20)));
        registers[address] &= ~mask;
    }
    if (op == 0x90 || op == 0x94) {
        assert(transaction.size() >= 6 && transaction.size() <= 14);
        const unsigned buffer = op == 0x90 ? 0 : 1;
        assert(registers[0x2C] & (1 << buffer));
        if (buffer == 0 && !rx1_during_rx0.empty()) {
            assert(!(registers[0x2C] & 2));
            buffers[1] = rx1_during_rx0.front(); rx1_during_rx0.pop_front();
            registers[0x2C] |= 2; // Older rollover arrived before RXB0 was released.
        }
        registers[0x2C] &= ~(1 << buffer); // Controller's automatic CS-high RXnIF clear.
        if (!refill[buffer].empty()) {
            buffers[buffer] = refill[buffer].front(); refill[buffer].pop_front();
            registers[0x2C] |= 1 << buffer; // New frame immediately after release, no extra edge if other RX is full.
        }
    }
    syncInt();
}
void updateLoadBus() {
    if(!load_bus.running)return;
    const auto time=uint64_t(esp_timer_get_time());now=time/1000;
    while(load_bus.next<=time){
        const auto id=uint32_t(0x100+load_bus.offered%76);++load_bus.offered;
        const unsigned slot=!(registers[0x2C]&1)?0:!(registers[0x2C]&2)?1:2;
        if(slot==2){++load_bus.lost;registers[0x2D]|=0x40;registers[0x2C]|=0x20;}
        else {buffers[slot].fill(0);buffers[slot][0]=id>>3;buffers[slot][1]=(id&7)<<5;buffers[slot][4]=8;registers[0x2C]|=1<<slot;}
        syncInt();
        // 4 frames 250 us apart, repeated every 4.5 ms: 889 frames/s.
        load_bus.next+=(load_bus.offered%4)?250:3750;
    }
    if(load_bus.noise && load_bus.next_noise<=time){
        load_bus.next_noise=time+700;
        if(irq_enabled && isr){
            const auto level=int_level;const auto input=GPIO.in;
            int_level=LOW;GPIO.in &= ~(can_int::mask);GPIO.status|=can_int::mask;GPIO.pcpu_int|=can_int::mask;
            isr(nullptr);int_level=level;GPIO.in=input;GPIO.status &= ~(can_int::mask);GPIO.pcpu_int &= ~(can_int::mask);
        }
    }
}
void spiApiCall() {
    ++spi_api_calls;if(load_bus.running)host_timer::nowUs().fetch_add(spi_api_us);
    updateLoadBus();
}
uint8_t transfer(uint8_t value) {
    if(scheduler().running)host_timer::nowUs().fetch_add(scheduler().spi_byte_us);
    updateLoadBus();
    assert(selected); transaction.push_back(value);
    const auto op = transaction[0];
    if ((op == 0x90 || op == 0x94) && transaction.size() > 1)
        return buffers[op == 0x90 ? 0 : 1][transaction.size() - 2];
    if (op != 0x03 || transaction.size() < 3) return 0;
    if (absent >= 0) return static_cast<uint8_t>(absent);
    const auto address = uint8_t(transaction[1] + transaction.size() - 3);
    if (address == 0x0E && glitch_reads > 0) { --glitch_reads; return 0; } // One corrupted CANSTAT read.
    if (address == 0x0E && (registers[0x0F] & 0xE0) == 0x60 && !mode_stuck && ++stat_reads >= 3)
        registers[0x0E] = 0x60;
    if (address == 0x0F && ctrl_fault && stat_reads >= 3) return 0x87;
    return registers[address];
}
bool logged(const char* text) {
    for (const auto& log : logs) if (log.find(text) != std::string::npos) return true;
    return false;
}
unsigned countCommand(uint8_t op, int address = -1) {
    unsigned count = 0;
    for (const auto& command : commands)
        if (command[0] == op && (address < 0 || command[1] == address)) ++count;
    return count;
}
std::array<uint8_t, 13> frame(uint32_t id, uint8_t dlc = 8, uint8_t value = 0x11, bool extended = false, bool rtr = false) {
    std::array<uint8_t, 13> bytes{};
    const auto sid = extended ? id >> 18 : id;
    bytes[0] = sid >> 3; bytes[1] = (sid & 7) << 5;
    if (extended) { bytes[1] |= 0x08 | ((id >> 16) & 3); bytes[2] = id >> 8; bytes[3] = id; }
    if (rtr && !extended) bytes[1] |= 0x10;
    bytes[4] = dlc | (rtr && extended ? 0x40 : 0);
    for (unsigned i = 5; i < bytes.size(); ++i) bytes[i] = value;
    return bytes;
}
void load(unsigned buffer, const std::array<uint8_t, 13>& bytes) {
    assert(!(registers[0x2C] & (1 << buffer)));
    buffers[buffer] = bytes; registers[0x2C] |= 1 << buffer; syncInt();
}
}
void testLogMessage(const char*, const char* message) { can_host::logs.emplace_back(message); }

// The real service is compiled here to test private guards and individual RX
// task batches deterministically. The mock records task creation, not scheduling.
#include "../src/mcp2515_spi_test.cpp"

namespace can_host {
void resetFake() {
#if CAN_USE_INTERRUPT
    removeIntHandler();
#endif
    // No real worker runs in this host fixture; retire the mock task between cases.
    rx_task = nullptr; receiver_ready.store(false);
    now = 0; host_timer::setMs(0); notifications = 0;
    irq_pin = irq_mode = -1; int_level = HIGH; forced_level = -1;
    api_level_override = -1;
    gpio_reads = 0; task_creates = 0; created_task = nullptr; create_result = pdPASS;
    selected = mode_stuck = timing_fault = rw_fault = restore_fault = ctrl_fault = flags_cleared = false;
    absent = -1; stat_reads = 0; glitch_reads = 0;
    scheduler()=SchedulerModel{};
    load_bus=LoadBus{};spi_api_us=0;spi_api_calls=0;
    idle0_passes.store(0);idle0_last_tick.store(0);
    irq_isr_calls.store(0);
    irq_isr_high.store(0); irq_isr_low.store(0); irq_isr_coalesced.store(0);
#if CAN_USE_INTERRUPT
    recovery_timer_calls.store(0);
#endif
    GPIO = CanTestGpio{};
    on_enable=nullptr;
    refill[0].clear(); refill[1].clear(); rx1_during_rx0.clear(); commands.clear(); transaction.clear(); logs.clear(); registers.fill(0);
    install_result = add_result = ESP_OK;
}
void drain() {
    const uint32_t edges = notifications; notifications = 0;
    bool more = serviceRx(edges);
    unsigned batches = 0;
    while (more) { assert(++batches < 100); more = serviceRx(); }
}
void assertPassive() {
    assert(mcp2515Status().healthy && mcp2515Status().listen_only && (registers[0x0F] & 0xE0) == 0x60 && (registers[0x0E] & 0xE0) == 0x60);
}
enum class Scenario { Quiet, NotificationStorm, ShortTraffic, Saturated, StuckLow, ErrorInterrupts };
Scenario scenario=Scenario::Quiet;
uint32_t last_app_tick=0;
void fakeApplication() {
    if(uint32_t(now-last_app_tick)<100)return;
    last_app_tick=now;
    const auto before=commands.size();tickMcp2515(now);assert(commands.size()==before);
}
void taskWake() {
    if(scenario==Scenario::NotificationStorm){
#if CAN_USE_INTERRUPT
        for(unsigned i=0;i<100;++i)if(irq_enabled)isr(nullptr);
#else
        notifications=100;
#endif
    }
    if(scenario==Scenario::ShortTraffic){load(0,frame(0x208));notifications=1;}
    if(scenario==Scenario::ErrorInterrupts){registers[0x2C]|=0x20;syncInt();notifications=1;}
}
void taskSchedulingTests() {
    // The old loop never delayed for short/empty batches with a notification
    // ready on every take. SPI time advances but simulated IDLE gets no turn.
    resetFake();assert(runMcp2515SpiTest());host_timer::setMs(now);
    scheduler().running=true;scheduler().spi_byte_us=20;
    scheduler().before_take=[]{notifications=1;};
    for(unsigned i=0;i<64;++i){const auto edges=ulTaskNotifyTake(pdTRUE,1);assert(!serviceRx(edges));}
    assert(scheduler().idle_runs==0 && scheduler().blocked_us==0);
    assert(uint64_t(esp_timer_get_time())>10000); // Reproducible starvation without one CAN frame.

    for(auto mode:{Scenario::Quiet,Scenario::NotificationStorm,Scenario::ShortTraffic,
                   Scenario::Saturated,Scenario::StuckLow,Scenario::ErrorInterrupts}) {
        resetFake();scenario=mode;
        if(mode==Scenario::StuckLow){forced_level=LOW;syncInt();}
        assert(runMcp2515SpiTest());host_timer::setMs(now);
        scheduler().running=true;scheduler().max_takes=mode==Scenario::Quiet?12000:256;
        scheduler().spi_byte_us=mode==Scenario::Quiet?0:2;
        scheduler().before_take=taskWake;
        if(mode==Scenario::Quiet){scheduler().after_block=fakeApplication;last_app_tick=now;}
        if(mode==Scenario::Saturated){load(0,frame(0x208));for(unsigned i=0;i<5000;++i)refill[0].push_back(frame(0x208));}
        try{created_task(nullptr);}catch(const SchedulerStop&){}
        const auto health=mcp2515Status();
        assert(scheduler().idle_runs>0 && health.idle0_passes>0 && scheduler().zero_delays==0);
        assert(health.stack_watermark==3072 && !health.cycle_active && health.rx_core==0);
        assert(health.max_ready_us<=6000 && health.max_service_us<=1200);
        assertPassive();
        if(mode==Scenario::Quiet){
            assert(health.frames_received==0 && health.poll_wakes==12000 && health.notified_wakes==0);
            assert(health.forced_blocks==0 && uint64_t(esp_timer_get_time())>=12000000);
            assert(logged("CANINTF=0x00 EFLG=0x00") && logged("idle0_probe=1"));
            assert(health.recovery_timer_calls==0 && health.recovery_checks_armed==0);
        }
        if(mode==Scenario::NotificationStorm && CAN_USE_INTERRUPT){
            assert(health.irq_unbacked_wakes>0 && health.irq_recovery_entries>0);
            assert(health.isr_calls<=33 && health.isr_high==health.isr_calls && health.isr_low==0);
            assert(health.poll_wakes>200 && scheduler().blocked_waits>200 && health.idle0_passes>200);
        } else if(mode==Scenario::NotificationStorm || mode==Scenario::ErrorInterrupts){
            assert(health.frames_received==0 && health.empty_notified_wakes==256 && health.forced_blocks>0);
            assert(scheduler().blocked_waits==0 && scheduler().delays>0);
            assert(scheduler().stack_scans==1); // Stack diagnostics never run per frame/notification.
        }
        if(mode==Scenario::ShortTraffic)assert(health.frames_received==256 && health.empty_notified_wakes==0 && health.forced_blocks>0);
        if(mode==Scenario::Saturated)assert(health.frames_received>256 && health.immediate_drains>0 && health.forced_blocks>0);
        if(mode==Scenario::StuckLow)assert(health.frames_received==0 && health.poll_wakes>0 && health.electrical_low>0);
        if(mode==Scenario::ErrorInterrupts)assert(health.error_interrupts==256 && (health.canintf_seen&0x20));
    }
    // Genuine waits interrupted by fresh frames already allow IDLE0 progress:
    // preserve low latency instead of adding a periodic pause unnecessarily.
    resetFake();assert(runMcp2515SpiTest());host_timer::setMs(now);
    scheduler().running=true;scheduler().max_takes=256;scheduler().spi_byte_us=2;
    scheduler().after_notify_wait=[]{load(0,frame(0x208));notifications=1;};
    try{created_task(nullptr);}catch(const SchedulerStop&){}
    assert(mcp2515Status().frames_received==256 && mcp2515Status().forced_blocks==0 && mcp2515Status().idle0_passes>0);
    // Lost observer slots affect observability, never the scheduling fix.
    resetFake();idle0_probe_registered=false;idleCallback()=nullptr;idleRegistrationResult()=ESP_ERR_NO_MEM;
    assert(runMcp2515SpiTest() && !mcp2515Status().idle0_probe);host_timer::setMs(now);
    scheduler().running=true;scheduler().max_takes=128;
    scheduler().before_take=[]{notifications=1;};
    try{created_task(nullptr);}catch(const SchedulerStop&){}
    assert(mcp2515Status().forced_blocks>=4 && scheduler().idle_runs>0);
    idleRegistrationResult()=ESP_OK;
    // Tick wrap does not wrap the 64-bit work budget. No watchdog API is used.
    CooperativeTaskBudget work(UINT32_MAX-1000ULL);
    assert(!work.exhausted(UINT32_MAX+1000ULL));assert(work.exhausted(UINT32_MAX+4000ULL));
    resetFake();assert(runMcp2515SpiTest());receiver_ready.store(false);
    const auto before=commands.size();scheduler().running=true;scheduler().max_takes=8;
    try{created_task(nullptr);}catch(const SchedulerStop&){}
    assert(commands.size()==before && scheduler().idle_runs>=8); // Startup ownership barrier really blocks.
    scheduler().running=false;
    puts("CAN scheduling passed: legacy empty-notification starvation reproduced, idle >12s, storms, short/saturated traffic, stuck LOW, real pauses, IDLE0 progress and tick wrap");
}

void brownOut() { registers.fill(0); registers[0x0E] = 0x80; registers[0x0F] = 0x87; } // MCP2515 lost power: back in Configuration.

void recoveryTests() {
    host_timer::setMs(5000);
    // A corrupted read is absorbed by the re-read: no fault, no reset, no recovery.
    resetFake(); assert(runMcp2515SpiTest()); host_timer::setMs(5000);
    const auto resets = countCommand(0xC0);
    glitch_reads = 2; drain();
    assert(mcp2515Status().healthy && status.transient_faults == 1 && status.controller_faults == 0);
    assert(countCommand(0xC0) == resets && !status.recovering);
    // Three consecutive bad reads are a fault, scheduled for recovery (not final).
    glitch_reads = 3; drain();
    assert(!mcp2515Status().healthy && status.controller_faults == 1 && status.recovering);
    assert(status.last_failure && std::string(status.last_failure).find("LISTEN_ONLY") != std::string::npos);
    assert(logged("recovery scheduled"));
    const auto before = now;
    recoverController();
    assert(mcp2515Status().healthy && mcp2515Status().listen_only && status.recoveries == 1 && !status.recovering);
    assert(status.recovery_attempts == 1 && now >= before + 100 && status.int_enabled == bool(CAN_USE_INTERRUPT));
    assertPassive(); assert(registers[0x29] == 0x91 && registers[0x2B] == (CAN_USE_INTERRUPT ? 0x23 : 0));
    load(0, frame(0x208)); drain();
    assert(status.frames_received == 1 && status.controller_faults == 1); // CAN RX works again.

    // Chip lost power (brown-out): persistent Configuration mode, full reconfiguration.
    resetFake(); assert(runMcp2515SpiTest()); host_timer::setMs(5000);
    brownOut(); drain();
    assert(!mcp2515Status().healthy && status.controller_faults == 1);
    recoverController();
    assertPassive(); assert(status.recoveries == 1 && registers[0x2A] == 0 && registers[0x28] == 1);

    // MCP2515 stops answering for several attempts, then returns. Faults count once;
    // backoff grows; the worker never gives up.
    resetFake(); assert(runMcp2515SpiTest()); host_timer::setMs(5000);
    absent = 255; drain();
    assert(!mcp2515Status().healthy && status.controller_faults == 1);
    const auto started = now;
    for (unsigned i = 0; i < 3; ++i) { recoverController(); assert(!mcp2515Status().healthy && status.recovering); }
    assert(status.recovery_attempts == 3 && status.controller_faults == 1 && now >= started + 100 + 250 + 500);
    for (unsigned i = 0; i < 10; ++i) recoverController(); // Backoff saturates, no terminal state.
    assert(status.recovery_attempts == 13 && !mcp2515Status().healthy && status.recovering);
    absent = -1; recoverController();
    assertPassive(); assert(status.recoveries == 1 && status.recovery_attempts == 14 && recovery_streak == 0);
    assert(!status.recovering);

    // Boot-time failure stays final: there is no RX task to retry.
    resetFake(); absent = 0; runMcp2515SpiTest();
    assert(!mcp2515Status().healthy && !status.recovering && !rx_task);

    // Real task loop: a brown-out mid-run is repaired without help from the app.
    resetFake(); assert(runMcp2515SpiTest()); host_timer::setMs(now);
    scheduler().running = true; scheduler().max_takes = 256;
    scheduler().before_take = [] { static bool done = false; if (!done) { done = true; brownOut(); } };
    try { created_task(nullptr); } catch (const SchedulerStop&) {}
    scheduler().running = false; scheduler().before_take = nullptr;
    assert(mcp2515Status().healthy && status.recoveries == 1 && status.controller_faults == 1);
    assertPassive();

    // Controller alive + silent bus is NOT a controller fault; a fault is.
    resetFake(); assert(runMcp2515SpiTest()); host_timer::setMs(5000); drain();
    auto s = mcp2515Status();
    assert(s.last_controller_ok_us > 0 && s.frames_received == 0); // Heartbeat without traffic.
    assert(canLinkState(s, esp_timer_get_time(), 3000) == CanLinkState::BusSilent);
    load(0, frame(0x208)); drain(); s = mcp2515Status();
    assert(canLinkState(s, esp_timer_get_time(), 3000) == CanLinkState::Receiving);
    assert(canLinkState(s, esp_timer_get_time() + 4000000, 3000) == CanLinkState::BusSilent);
    s.healthy = false;
    assert(canLinkState(s, esp_timer_get_time(), 3000) == CanLinkState::ControllerFault);
    assert(std::string(canLinkStateName(CanLinkState::BusSilent)) == "BUS_SILENT");
    puts("CAN recovery passed: absorbed glitches, brown-out, repeated failures with backoff, task-level recovery, controller-vs-silent-bus states");
}

void interruptQualificationTests() {
#if CAN_USE_INTERRUPT
    resetFake(); assert(runMcp2515SpiTest());
    // Stable HIGH: SPI polling does not manufacture edges or ISR calls.
    for (unsigned i=0;i<100;++i) drain();
    assert(irq_isr_calls.load()==0 && irq_enabled && status.irq_unbacked_wakes==0);
    // A genuine LOW stays latched in the MCP while the GPIO interrupt is masked.
    load(0,frame(0x208));
    assert(int_level==LOW && !irq_enabled && notifications==1 && irq_isr_low.load()==1);
    load(1,frame(0x305));
    assert(notifications==1); drain();
    assert(status.frames_received==2 && status.irq_valid_wakes==1 && irq_enabled);
    assert(status.caninte==0x23 && status.irq_type==GPIO_INTR_NEGEDGE && !status.gpio_output);
    assert(status.gpio_input && status.gpio_pullup && !status.gpio_pulldown && status.gpio_function==1);

    // Short false pulse: HIGH by ISR entry is evidence to record, not enough
    // alone to reject MCP work. Even an already-dispatched duplicate is bounded.
    isr(nullptr); isr(nullptr);
    assert(!irq_enabled && notifications==1 && irq_isr_coalesced.load()==1);
    drain();
    assert(status.irq_unbacked_wakes==1 && status.irq_recovery_entries==1 && !irq_enabled);
    for (unsigned i=0;i<7;++i) { advanceTicks(rx_poll_ticks); drain(); assert(!irq_enabled); }
    advanceTicks(rx_poll_ticks); drain(); assert(irq_enabled);

    // Polling recovery serves both buffers immediately, even with a HIGH wire
    // (wrong pin/wiring or missing edge); valid CAN work ends recovery early.
    isr(nullptr); drain(); assert(!irq_enabled);
    forced_level=HIGH; syncInt();
    load(0,frame(0x208)); load(1,frame(0x305));
    const auto polled=status.polled_rx_batches;
    advanceTicks(rx_poll_ticks); drain();
    assert(status.frames_received==4 && status.polled_rx_batches==polled+1 && irq_enabled);
    assert(status.int_level==HIGH && !(registers[0x2C]&3));

    // Flags arriving exactly inside gpio_intr_enable (no new falling edge) are
    // caught by the post-arm check, including continuously asserted LOW.
    forced_level=-1;syncInt();
    isr(nullptr); drain(); assert(!irq_enabled);
    advanceTicks(irq_recovery_ticks);
    on_enable=[] { load(0,frame(0x208)); }; // Mock deliberately suppresses the edge callback.
    drain(); on_enable=nullptr;
    assert(status.frames_received==5 && !(registers[0x2C]&3));

    // Overflow and ERRIF are valid IRQ sources even when no frame survives.
    registers[0x2D]=0xC0;registers[0x2C]=0x20;syncInt();drain();
    assert(status.controller_overflows==2 && status.error_interrupts==1 && irq_enabled);
    assert(!(registers[0x2D]&0xC0) && !irq_recovering);
    // A runtime edge-type overwrite is observable and repaired, not diagnosed
    // as a proven electrical fault. Output/routing remain diagnostic evidence.
    GPIO.pin[can_int::pin].int_type=5;
    drain();assert(status.irq_config_repairs==1 && GPIO.pin[can_int::pin].int_type==GPIO_INTR_NEGEDGE);
    assertPassive();
    puts("CAN IRQ passed: HIGH, valid LOW, false/duplicate edges, masked polling, lost edge/rearm race, overflow and GPIO configuration repair");
#endif
}

void rawGpioEvidenceTests() {
#if CAN_USE_INTERRUPT
    resetFake(); assert(runMcp2515SpiTest());
    // Model the ACTUAL IDF HAL: W1TC on disable and enable, never W1TS.
    // A stale bit is discarded, unrelated GPIO bits must remain untouched.
    for (unsigned i=0;i<10000;++i) {
        gpio_intr_disable(can_int::pin);
        GPIO.status |= (can_int::mask) | (previous_int_mask); GPIO.pcpu_int = GPIO.status;
        gpio_intr_enable(can_int::pin);
        assert(GPIO.in & (can_int::mask));
        assert(GPIO.status == (previous_int_mask) && GPIO.pcpu_int == (previous_int_mask));
    }
    assert(irq_isr_calls.load()==0 && notifications==0 && irq_probe.snapshot().calls==0);
    // A software-set interrupt status bit dispatches the callback WITHOUT an
    // electrical edge: raw and API levels remain HIGH. Capture precedes W1TC.
    GPIO.status |= can_int::mask; GPIO.pcpu_int |= can_int::mask;
    isr(nullptr);
    auto evidence=irq_probe.snapshot();
    assert(evidence.calls==1 && evidence.raw_high==1 && evidence.api_high==1 && evidence.pending==1);
    assert((evidence.first.input_before&(can_int::mask)) && (evidence.first.pending&(can_int::mask)));
    assert(!(GPIO.status&(can_int::mask)) && (GPIO.status&(previous_int_mask)) && irq_isr_high.load()==1);
    // Actual LOW transition (no MCP source) is recorded as LOW, before masking.
    gpio_intr_enable(can_int::pin); forced_level=LOW; syncInt();
    evidence=irq_probe.snapshot();
    assert(evidence.calls==2 && evidence.raw_low==1 && evidence.api_low==1 && evidence.pending==2);
    assert(!(evidence.last.input_before&(can_int::mask)) && (evidence.last.pending&(can_int::mask)));
    assert(evidence.first.input_before&(can_int::mask)); // First sample is preserved.
    // Diagnose an API/raw discrepancy instead of presenting API LOW as proof
    // of pad LOW. No pending hardware bit is invented for a manual callback.
    forced_level=HIGH;syncInt();gpio_intr_enable(can_int::pin);api_level_override=LOW;
    isr(nullptr);api_level_override=-1;
    evidence=irq_probe.snapshot();
    assert(evidence.calls==3 && evidence.stable_disagreement==1 && evidence.no_pending==1);
    assert((evidence.last.input_before&(can_int::mask)) && (evidence.last.input_after&(can_int::mask)) && evidence.last.api_level==0);
    assert(irq_isr_low.load()==2 && evidence.raw_low==1);
    const auto before=commands.size();
    const auto cached=mcp2515Status();tickMcp2515(now+1000);
    assert(cached.irq_evidence.calls==3 && cached.irq_evidence.last.pending==GPIO.status);
    assert(commands.size()==before); // Evidence/reporting never accesses SPI.
    GPIO.func_in_sel_cfg[17].func_sel=can_int::pin;GPIO.func_in_sel_cfg[17].sig_in_sel=1;
    auditInputRoutes();
    assert(status.gpio_input_routes==1 && status.gpio_first_input_route==17 && GPIO.func_in_sel_cfg[17].sig_in_sel==1);
    assertPassive();
    puts("CAN INT raw evidence passed: 10000 clean rearms, W1TC/peer-bit preservation, software HIGH versus real LOW, pre-mask snapshots, API disagreement and matrix audit");
#endif
}

void realisticLoadTests() {
    for(unsigned mode=0;mode<5;++mode){
        resetFake();assert(runMcp2515SpiTest());host_timer::setMs(now);
        if(mode==1 || mode==4){forced_level=HIGH;syncInt();} // Lost IRQ; keep MCP flags intact.
        scheduler().running=true;scheduler().spi_byte_us=1;spi_api_us=4;
        load_bus.running=true;load_bus.noise=mode==2 || mode==3;
        load_bus.next=esp_timer_get_time()+(mode==4?100:0);load_bus.next_noise=load_bus.next+700;
        const auto end=load_bus.next+1000000;
        uint64_t poll=esp_timer_get_time();bool more=false;
        while(uint64_t(esp_timer_get_time())<end){
            updateLoadBus();
            if(notifications || more || uint64_t(esp_timer_get_time())>=poll){
                notifications=0;
#if CAN_USE_INTERRUPT
                const auto edges=irq_pending_wakes.exchange(0);
#else
                const unsigned edges=0;
#endif
                more=serviceRx(edges);poll=uint64_t(esp_timer_get_time())+rx_poll_ticks*portTICK_PERIOD_MS*1000;
#if CAN_USE_INTERRUPT
                if(mode!=3)prepareRecoveryWait(!more);
#endif
            }else{
                uint64_t wake=std::min(poll,load_bus.next);
                if(load_bus.noise)wake=std::min(wake,load_bus.next_noise);
                if(host_can_timer::timer().active)wake=std::min(wake,host_can_timer::timer().deadline);
                host_timer::nowUs().store(wake);
                host_can_timer::fireDue();
            }
        }
        load_bus.running=false;
        drain();
        const auto stats=mcp2515Status();
        assert(stats.frames_received+load_bus.lost==load_bus.offered && stats.frames_received>0);
        assert(stats.controller_overflows<=load_bus.lost && stats.rx1_overflow_observations==0);
        assert(canRawStore().statistics().read_errors==0 && canRawStore().statistics().capacity_rejected_frames==0);
        if(mode==0 && CAN_USE_INTERRUPT)assert(load_bus.lost==0 && stats.controller_overflows==0);
        if(mode==1)assert(stats.polled_rx_batches>0);
        if(!CAN_USE_INTERRUPT)assert(load_bus.lost>0);
#if CAN_USE_INTERRUPT
        if(mode<3)assert(load_bus.lost==0); // Active-bus guard closes the blind recovery window.
        if(mode==3)assert(load_bus.lost>0); // Same SPI, previous tick-only recovery.
        if(mode==4)assert(load_bus.lost>0 && load_bus.lost<=2*portTICK_PERIOD_MS); // Cold, invisible bus: first burst cannot be predicted.
        if(mode==1 || mode==2)assert(status.recovery_checks_armed>0);
#endif
        assertPassive();
        printf("CAN realistic load mode=%u tick=%u IRQ=%u offered=%llu received=%llu model_lost=%llu sticky_overflow_observations=%llu drain_max_us=%llu API_calls=%llu\n",
            mode,unsigned(portTICK_PERIOD_MS),unsigned(CAN_USE_INTERRUPT),(unsigned long long)load_bus.offered,
            (unsigned long long)stats.frames_received,(unsigned long long)load_bus.lost,
            (unsigned long long)stats.controller_overflows,(unsigned long long)stats.max_hardware_drain_us,
            (unsigned long long)spi_api_calls);
    }
    // Multiple losses coalesce in one sticky overflow bit until serviced.
    resetFake();assert(runMcp2515SpiTest());host_timer::setMs(now);
    load_bus.running=true;load_bus.next=esp_timer_get_time();
    host_timer::nowUs().fetch_add(100000);updateLoadBus();load_bus.running=false;
    assert(load_bus.lost>10);drain();
    assert(mcp2515Status().controller_overflows==1 && mcp2515Status().rx0_overflow_observations==1);
    assertPassive();scheduler().running=false;
#if CAN_USE_INTERRUPT
    resetFake();assert(runMcp2515SpiTest());host_timer::setMs(now);
    forced_level=HIGH;syncInt();load(0,frame(0x208));drain();
    assert(needsRecoveryCheck(esp_timer_get_time()));
    prepareRecoveryWait(true);assert(host_can_timer::timer().active);
    host_timer::nowUs().fetch_add(active_bus_us+1);
    prepareRecoveryWait(true);assert(!host_can_timer::timer().active);
    assertPassive(); // An idle bus never retains high-rate polling.
    resetFake();recovery_timer=nullptr;host_can_timer::creationError()=ESP_ERR_NO_MEM;
    assert(runMcp2515SpiTest() && status.recovery_timer_failures==1 && !recovery_timer);
    load(0,frame(0x208));drain();assert(status.frames_received==1);assertPassive();
    host_can_timer::creationError()=0;resetFake();assert(runMcp2515SpiTest());host_timer::setMs(now);
    forced_level=HIGH;syncInt();load(0,frame(0x208));drain();
    host_can_timer::startError()=ESP_ERR_NO_MEM;prepareRecoveryWait(true);
    assert(status.recovery_timer_failures==1 && !host_can_timer::timer().active);assertPassive();
    host_can_timer::startError()=0;
#endif
}
}

int main() {
    using namespace can_host;
    resetFake(); assert(runMcp2515SpiTest());
    assert(clock_hz == 8000000 && registers[0x2A] == 0 && registers[0x29] == 0x91 && registers[0x28] == 1);
    assert(task_creates == 1 && created_task && receiver_ready.load());
    assert(logged("INT initial_level=HIGH") && irq_mode == INPUT_PULLUP);
    assert(irq_pin==can_int::pin && GPIO.pin[8].int_ena==0);
    assert(logged(can_int::pin==9?"INT configured GPIO9":"INT configured GPIO10"));
    assert(logged("configured oscillator=8MHz bitrate=500000") && logged("mode=LISTEN_ONLY"));
#if CAN_USE_INTERRUPT
    assert(install_calls == 1 && remove_calls == 0 && intr_type == GPIO_INTR_NEGEDGE && registers[0x2B] == 0x23);
#endif
    assertPassive();
    const auto initialized_commands = commands.size();
    assert(runMcp2515SpiTest() && commands.size() == initialized_commands && task_creates == 1);
    assert(!writeRegister(0x30, 0x08) && !writeRegister(0x31, 0xAA) && !writeRegister(0x0F, 0x07));
    assert(!writeRegister(0x0F, 0x47) && !writeRegister(0x2B, 0x04));
    assert(!clearBits(0x30, 0x08) && !clearBits(0x2C, 0x03) && !clearBits(0x2D, 0x01));
    assert(commands.size() == initialized_commands);
    drain(); assert(canRawStore().snapshot().statistics.frames_received == 0);
    const auto before_summary = commands.size();
    tickMcp2515(now + 60000); assert(commands.size() == before_summary); // Main task never touches SPI.
    assert(logged("rx_total=0") && logged("observed_ids=0") && logged("spi_hz=8000000"));

    // RXB0, RXB1 and both at once; standard data, DLC 0/short/8.
    resetFake(); assert(runMcp2515SpiTest()); host_timer::setMs(1234);
    load(0, frame(0x208, 8, 0xA1)); drain();
    auto snapshot = canRawStore().snapshot();
    assert(snapshot.frames[0].observed && snapshot.frames[0].data[7] == 0xA1 && snapshot.frames[0].last_seen_uptime_ms == 1234);
    load(1, frame(0x2F5, 0)); drain();
    assert(canRawStore().snapshot().frames[1].observed && canRawStore().snapshot().frames[1].dlc == 0);
    bool saw_zero_dlc = false;
    for (const auto& command : commands) if (command[0] == 0x94 && command.size() == 6) saw_zero_dlc = true;
    assert(saw_zero_dlc); // No eight-byte SPI payload padding for a DLC=0 frame.
    load(0, frame(0x208, 3, 0xB2)); load(1, frame(0x305, 8, 0xC3));
#if CAN_USE_INTERRUPT
    assert(notifications == 1); // One edge covers both full buffers.
#endif
    // Inject additional frames at the exact CS-high release boundary. RXnIF must
    // never be cleared a second time by firmware, or these frames would vanish.
    refill[0].push_back(frame(0x208, 2, 0xD4));
    refill[1].push_back(frame(0x30D, 1, 0xE5));
    drain(); snapshot = canRawStore().snapshot();
    tickMcp2515(now);
    assert(snapshot.statistics.frames_received == 6 && snapshot.statistics.frames_stored == 6);
    assert(snapshot.frames[0].data[0] == 0xD4 && snapshot.frames[0].dlc == 2 && snapshot.frames[0].data[2] == 0);
    assert(snapshot.frames[2].data[0] == 0xC3 && snapshot.frames[3].data[0] == 0xE5);
    assert(!(registers[0x2C] & 3) && int_level == HIGH);
    assert(countCommand(0x90) == 3 && countCommand(0x94) == 3 && countCommand(0x02, 0x2C) == 1);
#if APP_LOG_LEVEL >= 1 && CAN_RX_LOG_FRAMES
    unsigned frame_logs = 0;
    for (const auto& line : logs) if (line.find("RX id=") != std::string::npos) ++frame_logs;
    assert(frame_logs == 1 && logged("RX id=0x208 dlc=8"));
#endif
    assertPassive();

    // RXB1 fills during RXB0's SPI read, then RXB0 gets a newer same-ID frame.
    // Stale initial CANINTF must not make us read newer RXB0 before older RXB1.
    resetFake(); assert(runMcp2515SpiTest()); load(0, frame(0x208, 8, 0xA0));
    rx1_during_rx0.push_back(frame(0x208, 8, 0xB0));
    refill[0].push_back(frame(0x208, 8, 0xC0));
    drain();
    assert(canRawStore().snapshot().statistics.frames_received == 3);
    assert(canRawStore().snapshot().frames[0].data[0] == 0xC0);

    // Legacy IDs and arbitrary standard/extended/RTR all pass the real decoder.
    resetFake(); assert(runMcp2515SpiTest());
    const uint32_t ids[] = {0x208,0x2F5,0x305,0x30D,0x348,0x38D,0x3AD,0x3CD,0x3F2,0x412,0x50D,0x552,0x52E,0x56E,0x572,0x588,0x5B2,0x612,0x452,0x5F8};
    for (unsigned i = 0; i < 20; ++i) { load(i & 1, frame(ids[i], i % 9, i)); drain(); }
    snapshot = canRawStore().snapshot();
    assert(snapshot.statistics.observed_ids == 20 && snapshot.statistics.frames_received == 20);
    load(0, frame(0x123)); drain();
    load(1, frame(0x208, 8, 0xFF, true)); drain();
    load(0, frame(0x208, 8, 0xFF, false, true)); drain();
    load(1, frame(0x1ABCDE08, 8, 0xFF, true, true)); drain();
    snapshot = canRawStore().snapshot();
    assert(snapshot.statistics.frames_received == 24 && snapshot.statistics.capacity_rejected_frames == 0);
    assert(snapshot.statistics.observed_ids == 23 && snapshot.statistics.frames_updated == 1);
    assert(snapshot.statistics.extended == 2 && snapshot.statistics.rtr == 2);
    assert(snapshot.frames[20].can_id == 0x123 && snapshot.frames[20].data[7] == 0x11);
    assert(snapshot.frames[21].extended && snapshot.frames[21].data[7] == 0xFF);
    assert(snapshot.frames[0].rtr && snapshot.frames[0].dlc == 8);
    assert(snapshot.frames[22].rtr && snapshot.frames[22].extended);
    for (auto value : snapshot.frames[0].data) assert(value == 0);
    for (auto value : snapshot.frames[22].data) assert(value == 0);
    unsigned reads = 0;
    for (auto it = commands.rbegin(); it != commands.rend() && reads < 4; ++it)
        if ((*it)[0] == 0x90 || (*it)[0] == 0x94) {
            assert(it->size() == (reads < 2 ? 6 : 14)); ++reads;
        }
    assert(reads == 4);

    // Overflow flags are sticky events: count each buffer flag, clear only the
    // observed EFLG bits plus ERRIF, and keep draining. Warnings rate-limited.
    resetFake(); assert(runMcp2515SpiTest());
    registers[0x2D] = 0x40; registers[0x2C] |= 0x20; syncInt(); drain();tickMcp2515(now);
    assert(canRawStore().snapshot().statistics.controller_overflows == 1 && !(registers[0x2D] & 0xC0));
    assert(logged("RX overflow rx0=1 rx1=0 total=1"));
    registers[0x2D] = 0x80; registers[0x2C] |= 0x20; syncInt();
    load(0, frame(0x208)); drain();tickMcp2515(now);
    assert(canRawStore().snapshot().statistics.controller_overflows == 2 && !(registers[0x2C] & 0x23));
    assert(!logged("total=2")); // Suppressed, not a per-frame warning.
    now += 10000; registers[0x2D] = 0xC0; registers[0x2C] |= 0x20; syncInt(); drain();tickMcp2515(now);
    assert(canRawStore().snapshot().statistics.controller_overflows == 4 && logged("total=4"));
    assertPassive();

    // More than one batch is drained without needing another GPIO edge.
    resetFake(); assert(runMcp2515SpiTest()); load(0, frame(0x208));
    for (unsigned i = 0; i < 70; ++i) refill[0].push_back(frame(0x208, 8, i));
    drain(); assert(canRawStore().snapshot().statistics.frames_received == 71);
    assert(!(registers[0x2C] & 3));

    // A corrupt receive header is an observable read error, never a telemetry
    // update. DLC 9..15 is legal classic CAN and maps to eight payload bytes.
    resetFake(); assert(runMcp2515SpiTest());
    auto corrupt = frame(0x208); corrupt[4] |= 0x80; load(0, corrupt); drain();
    assert(canRawStore().snapshot().statistics.read_errors == 1 && !canRawStore().snapshot().frames[0].observed);
    load(0, frame(0x208, 15)); drain();
    assert(canRawStore().snapshot().frames[0].dlc == 8);

    // Initial/stuck electrical LOW does not invent a CAN frame or spin forever.
    resetFake(); forced_level = LOW; syncInt(); assert(runMcp2515SpiTest());
    assert(logged("INT electrical/wiring anomaly: line LOW with no pending MCP2515 interrupt"));
    for (unsigned i = 0; i < 10; ++i) drain();
    assert(canRawStore().snapshot().statistics.frames_received == 0);
    load(0, frame(0x208)); drain(); // No new edge because the line was already LOW.
    assert(canRawStore().snapshot().statistics.frames_received == 1); assertPassive();

    // Any mode loss (including NORMAL injected externally) disables the worker;
    // firmware itself only ever requests CONFIGURATION or LISTEN_ONLY.
    resetFake(); assert(runMcp2515SpiTest());
    load(0, frame(0x208, 3)); drain();
    registers[0x0E] = 0; mode_stuck = true; drain();
    assert(!mcp2515Status().healthy && !mcp2515Status().listen_only && !isr && registers[0x0F] == 0x87);
    assert(canRawStore().snapshot().statistics.read_errors == 1 && logged("no NORMAL fallback"));
    assert(canRawStore().snapshot().frames[0].observed && canRawStore().snapshot().frames[0].dlc == 3);
    resetFake(); assert(runMcp2515SpiTest()); absent = 255; drain();
    assert(!mcp2515Status().healthy && !mcp2515Status().listen_only && canRawStore().snapshot().statistics.read_errors == 1);

    resetFake(); mode_stuck = true; assert(!runMcp2515SpiTest());
    assert(now >= 60 && now <= 70 && logged("OPMOD timeout") && !created_task);
    resetFake(); ctrl_fault = true; assert(!runMcp2515SpiTest() && logged("REQOP read-back failed"));
    resetFake(); timing_fault = true; assert(!runMcp2515SpiTest() && logged("bit timing read-back failed"));
    resetFake(); rw_fault = true; assert(!runMcp2515SpiTest() && logged("register read/write test failed"));
    resetFake(); restore_fault = true; assert(!runMcp2515SpiTest() && logged("register read/write test failed"));
    resetFake(); create_result = 0; assert(!runMcp2515SpiTest() && logged("RX task unavailable"));
    for (int floating : {0, 255}) {
        resetFake(); absent = floating; runMcp2515SpiTest(); // Application can continue.
        assert(!mcp2515Status().healthy && !mcp2515Status().listen_only && !mcp2515Status().detected && now <= 20);
        const auto no_spi = commands.size(); tickMcp2515(60000); assert(commands.size() == no_spi);
    }
#if CAN_USE_INTERRUPT
    // Shared service already installed, then installation/registration failures.
    resetFake(); isr_service_ready = false; service_installed = true;
    assert(runMcp2515SpiTest() && mcp2515Status().int_enabled);
    resetFake(); isr_service_ready = false; service_installed = false; install_result = ESP_ERR_NO_MEM;
    const auto before_removes = remove_calls;
    assert(runMcp2515SpiTest() && !mcp2515Status().int_enabled && remove_calls == before_removes);
    load(0, frame(0x208)); drain(); assert(canRawStore().snapshot().statistics.frames_received == 1);
    resetFake(); add_result = ESP_ERR_NO_MEM;
    assert(runMcp2515SpiTest() && !mcp2515Status().int_enabled && remove_calls == before_removes);
#endif
    recoveryTests();
    interruptQualificationTests();
    rawGpioEvidenceTests();
    realisticLoadTests();
    taskSchedulingTests();
    puts("MCP2515 RX passed: both buffers, drain/refill races, all IDs, RTR/extended, overflows, 8MHz, no ISR SPI, LISTEN_ONLY/no TX");
}
