#include "i2c_diagnostics.h"
#include "board_pins.h"
#include "Wire.h"
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include <cassert>
#include <cstdio>
#include <cstring>

TwoWire Wire;
TestGpio GPIO;
namespace host_i2c { unsigned gpio_reads = 0; int levels[54]; }
unsigned stuck_logs = 0, found_logs = 0, not_found_logs = 0;
void testLogMessage(const char*, const char* format) {
    if (strstr(format, "I2C BUS POSSIBLY STUCK")) ++stuck_logs;
    if (!strcmp(format, "MAX17048 FOUND at 0x36")) ++found_logs;
    if (!strcmp(format, "MAX17048 NOT FOUND")) ++not_found_logs;
}
struct I2cDiagnosticsTest {
    static void reset() {
        Wire = TwoWire{}; GPIO = TestGpio{};
        host_i2c::gpio_reads = 0; stuck_logs = found_logs = not_found_logs = 0;
        for (auto& level : host_i2c::levels) level = 1;
    }
    static void scan(I2cDiagnostics& d) {
        for (unsigned i = 0; i < 126; ++i) d.tick(i * 100);
    }
    static void run() {
        reset(); I2cDiagnostics d;
#if !I2C_DIAG_ENABLED
        d.begin(); d.begin(); scan(d); d.tick(60000);
        const auto s = d.snapshot();
        assert(!s.enabled && !s.initialized && !s.scan_complete);
        assert(s.i2c_errors == 0 && s.i2c_timeouts == 0 && s.i2c_scan_devices == 0 && s.i2c_bus_stuck_events == 0);
        assert(Wire.begin_calls == 0 && Wire.timeout_calls == 0 && Wire.probes.empty() && host_i2c::gpio_reads == 0);
        assert(s.sda_state == I2cLineState::unknown && !strcmp(d.lineName(s.sda_state), "UNKNOWN"));
#else
        if (board_pins::status_led == board_pins::i2c_sda) {
            d.begin(); scan(d); assert(d.snapshot().gpio_conflicts == 1 && !d.snapshot().initialized);
            assert(Wire.begin_calls == 0 && Wire.probes.empty());
            puts("I2C: shared GPIO assignment conflict detected without touching Wire"); return;
        }
        Wire.results[0x36] = 0; Wire.results[0x40] = 0; Wire.results[0x41] = 4; Wire.results[0x42] = 5;
        d.begin(); d.begin(); assert(Wire.begin_calls == 1 && Wire.timeout == 20 && Wire.frequency == 100000);
        assert(Wire.sda == 15 && Wire.scl == 16);
        assert(host_i2c::gpio_reads == 0); // Inputs sampled only after scan, never by snapshot readers.
        scan(d); auto s = d.snapshot();
        assert(s.enabled && s.initialized && s.scan_complete && s.max17048_found);
        assert(s.i2c_scan_devices == 2 && s.i2c_errors == 2 && s.i2c_timeouts == 1);
        assert(found_logs == 1 && not_found_logs == 0 && Wire.probes.size() == 126);
        for (unsigned i = 0; i < 126; ++i) assert(Wire.probes[i] == i + 1);
        const auto reads = host_i2c::gpio_reads;
        for (unsigned i = 0; i < 20; ++i) (void)d.snapshot();
        assert(host_i2c::gpio_reads == reads);
        assert(s.sda_state == I2cLineState::high && s.scl_state == I2cLineState::high);
        host_i2c::levels[15] = 0;
        for (unsigned i = 1; i < 5; ++i) {
            d.tick(12500 + i * 100); assert(d.snapshot().i2c_bus_stuck_events == 0);
        }
        d.tick(13000); assert(d.snapshot().i2c_bus_stuck_events == 1 && stuck_logs == 1);
        for (unsigned i = 0; i < 20; ++i) d.tick(13100 + i * 100);
        assert(d.snapshot().i2c_bus_stuck_events == 1 && Wire.probes.size() == 126); // No recovery/rescan transactions.
        host_i2c::levels[15] = 1; d.tick(16000);
        host_i2c::levels[16] = 0;
        for (unsigned i = 1; i <= 5; ++i) d.tick(16000 + i * 100);
        assert(d.snapshot().i2c_bus_stuck_events == 2);

        reset(); I2cDiagnostics absent; absent.begin(); scan(absent);
        assert(!absent.snapshot().max17048_found && absent.snapshot().i2c_errors == 0 && not_found_logs == 1);
        for (unsigned i = 0; i < 20; ++i) {
            host_i2c::levels[15] = i % 2; host_i2c::levels[16] = 1 - i % 2;
            absent.tick(12600 + i * 100);
        }
        assert(absent.snapshot().i2c_bus_stuck_events == 0); // Alternating LOW lines do not make a continuous-low event.
        reset(); I2cDiagnostics failed; Wire.begin_result = false; failed.begin(); scan(failed);
        assert(failed.snapshot().i2c_errors == 1 && !failed.snapshot().initialized && Wire.probes.empty());
        reset(); I2cDiagnostics conflicts; GPIO.enable = 1U << 16;
        GPIO.func_in_sel_cfg[8].sig_in_sel = 1; GPIO.func_in_sel_cfg[8].func_sel = 15;
        conflicts.begin(); assert(conflicts.snapshot().gpio_conflicts == 2 && Wire.begin_calls == 0);

        reset(); I2cDiagnostics wrap; wrap.begin(); scan(wrap);
        const uint32_t start = UINT32_MAX - 200;
        wrap.sampleLines(start); wrap.publish();
        const auto before = host_i2c::gpio_reads;
        wrap.tick(start + 99); assert(host_i2c::gpio_reads == before);
        wrap.tick(start + 100); wrap.tick(start + 200); wrap.tick(start + 300);
        assert(host_i2c::gpio_reads == before + 6);
#endif
        puts("I2C diagnostics passed: flag, scan, levels, timeouts, stuck detection, pin conflicts and bounded sampling");
    }
};
int main() { I2cDiagnosticsTest::run(); }
