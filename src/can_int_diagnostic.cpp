// Standalone diagnostic environment ONLY. The normal firmware compiles this
// translation unit empty and retains every application service.
#if defined(WAVECAR_CAN_INT_DIAGNOSTIC)
#include "can_int_irq_probe.h"
#include "esp_system.h"
#include <atomic>

namespace {
can_int::Probe probe;
std::atomic<uint32_t> phase{0};
bool ready = false, injected = false;
uint32_t epoch_ms = 0, last_report_ms = 0, last_rearm_ms = 0;
uint32_t rearms = 0, injections = 0, polled_low = 0, sampled_falls = 0;
uint32_t previous_input = can_int::mask;
uint32_t arm_before_in = 0, arm_before_status = 0, arm_after_in = 0, arm_after_status = 0;

void IRAM_ATTR onEdge(void*) {
    probe.capture();
    if (phase.load(std::memory_order_relaxed) == 1) gpio_intr_disable(can_int::pin);
}

void rearm() {
    gpio_intr_disable(can_int::pin);
    arm_before_in = GPIO.in; arm_before_status = GPIO.status;
    gpio_intr_enable(can_int::pin);
    arm_after_in = GPIO.in; arm_after_status = GPIO.status;
    ++rearms;
}

void printSample(const char* name, const can_int::Sample& sample) {
    Serial.printf("CAN-INT-%s us32=%lu core=%u in_before=%08lX in_after=%08lX api=%u status=%08lX cpu_status=%08lX pin_cfg=%08lX iomux=%08lX out_cfg=%08lX\n",
        name, (unsigned long)sample.uptime_us, sample.core, (unsigned long)sample.input_before,
        (unsigned long)sample.input_after, sample.api_level, (unsigned long)sample.pending,
        (unsigned long)sample.cpu_pending, (unsigned long)sample.pin_config, (unsigned long)sample.iomux,
        (unsigned long)sample.output_config);
}
}

void setup() {
    Serial.begin(115200);
    gpio_config_t config{};
    config.pin_bit_mask = can_int::mask;
    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en = GPIO_PULLUP_ENABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;
    auto result = gpio_config(&config);
    if (result == ESP_OK) result = gpio_install_isr_service(0);
    if (result == ESP_ERR_INVALID_STATE) result = ESP_OK;
    if (result == ESP_OK) result = gpio_set_intr_type(can_int::pin, GPIO_INTR_NEGEDGE);
    if (result == ESP_OK) result = gpio_isr_handler_add(can_int::pin, onEdge, nullptr);
    ready = result == ESP_OK;
    epoch_ms = last_report_ms = last_rearm_ms = millis();
    Serial.printf("CAN-INT-ONLY sdk=%s gpio=%d negedge=%d FALLING=%d init=%d; input-only pullup; NO SPI/MCP/LTE/GNSS/I2C\n",
        esp_get_idf_version(), int(can_int::pin), int(GPIO_INTR_NEGEDGE), int(FALLING), int(result));
    Serial.println("CAN-INT phases: A=0..10s continuous IRQ; B=10..20s mask/rearm every 8ms; C=20..30s continuous + ONE declared software status injection; D>=30s continuous");
    for (unsigned signal = 0; signal < 256; ++signal)
        if (GPIO.func_in_sel_cfg[signal].sig_in_sel && GPIO.func_in_sel_cfg[signal].func_sel == unsigned(can_int::pin))
            Serial.printf("CAN-INT input_matrix_signal=%u\n", signal);
}

void loop() {
    const uint32_t now = millis(), elapsed = now - epoch_ms;
    if (ready) {
        const uint32_t next = elapsed < 10000 ? 0 : elapsed < 20000 ? 1 : elapsed < 30000 ? 2 : 3;
        if (next != phase.load(std::memory_order_relaxed)) {
            phase.store(next, std::memory_order_relaxed);
            // Leaving phase B always restores ordinary interrupt operation.
            if (next != 1) rearm();
            Serial.printf("CAN-INT phase=%lu elapsed_ms=%lu\n", (unsigned long)next, (unsigned long)elapsed);
        }
        if (next == 1 && uint32_t(now - last_rearm_ms) >= 8) {
            last_rearm_ms = now; rearm();
        }
        if (next == 2 && elapsed >= 20100 && !injected) {
            Serial.println("CAN-INT SOFTWARE_INJECTION: W1TS configured INT bit ONCE; this is NOT an electrical falling edge; expect HIGH if pad stays pulled up");
            injected = true; ++injections;
            GPIO.status_w1ts = can_int::mask; // Only in this explicitly isolated build.
        }
        const uint32_t input = GPIO.in;
        if (!(input & can_int::mask)) ++polled_low;
        if ((previous_input & can_int::mask) && !(input & can_int::mask)) ++sampled_falls;
        previous_input = input;
        if (uint32_t(now - last_report_ms) >= 1000) {
            last_report_ms = now;
            const auto evidence = probe.snapshot();
            Serial.printf("CAN-INT phase=%lu elapsed_ms=%lu calls=%lu raw_low=%lu raw_high=%lu api_low=%lu api_high=%lu disagreement=%lu pending=%lu no_pending=%lu rearms=%lu injections=%lu polled_low=%lu sampled_falls=%lu task_in=%08lX pin=%08lX mux=%08lX output=%u route=%u\n",
                (unsigned long)next, (unsigned long)elapsed, (unsigned long)evidence.calls,
                (unsigned long)evidence.raw_low, (unsigned long)evidence.raw_high, (unsigned long)evidence.api_low,
                (unsigned long)evidence.api_high, (unsigned long)evidence.stable_disagreement,
                (unsigned long)evidence.pending, (unsigned long)evidence.no_pending,
                (unsigned long)rearms, (unsigned long)injections, (unsigned long)polled_low,
                (unsigned long)sampled_falls, (unsigned long)input, (unsigned long)GPIO.pin[can_int::pin].val,
                (unsigned long)READ_PERI_REG(GPIO_PIN_MUX_REG[can_int::pin]), unsigned(bool(GPIO.enable & can_int::mask)),
                unsigned(GPIO.func_out_sel_cfg[can_int::pin].func_sel));
            printSample("FIRST", evidence.first); printSample("LAST", evidence.last);
            Serial.printf("CAN-INT rearm_before_in=%08lX before_status=%08lX after_in=%08lX after_status=%08lX\n",
                (unsigned long)arm_before_in, (unsigned long)arm_before_status,
                (unsigned long)arm_after_in, (unsigned long)arm_after_status);
        }
    }
    vTaskDelay(pdMS_TO_TICKS(1) ? pdMS_TO_TICKS(1) : 1);
}
#endif
