#include "telemetry_network.h"
#include "app_log.h"
#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "modem_manager.h"
#include "i2c_diagnostics.h"
#include "status_led_service.h"
#include "telemetry_gnss.h"
#include "telemetry_can.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "diagnostic_logger.h"
#include "mcp2515_spi_test.h"
#include "driving_acquisition.h"
#include "driving/runtime.h"
#include "device_health.h"

namespace {
diagnostics::Logger diagnostic_logger;
TaskHandle_t diagnostic_task_handle = nullptr;
uint64_t acquisition_boot_id = 0;
}

static void diagnostic_task(void*)
{
    // One Diagnostics task owns this cache. Keep the aggregate off the task
    // stack; snapshot-return temporaries remain bounded to this sampling loop.
    static diagnostics::CachedState state;
    // Diagnostics only, below ModemTask/application priority: console dumps must not
    // block telemetry production, network scheduling or the UART1 owner.
    for (;;) {
        auto& manager = ModemManager::instance();
        state.uptime_ms = esp_timer_get_time() / 1000;
        state.free_heap = ESP.getFreeHeap();
        state.psram_total = ESP.getPsramSize(); state.psram_free = ESP.getFreePsram();
        state.network = manager.snapshot(); state.mqtt = manager.mqttSnapshot();
        state.gnss = manager.gnssMetrics(state.uptime_ms); state.fix = manager.gnssSnapshot();
        state.i2c = I2cDiagnostics::instance().snapshot();
        diagnostic_logger.tick(state);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void application_setup()
{
    (void)driving::acquisition(); // Construct the fixed queue before the RX task starts.
    // L'inizializzazione di CAN, sensori e memoria locale deve essere indipendente dalla rete LTE.
    runMcp2515SpiTest();
    APP_LOG_INFO("APP", "Applicazione inizializzata");
}

static void application_process()
{
    // Fixed publication budget, independent of LTE/MQTT connectivity.
    static uint64_t next_sample_ms = 0;
    static uint32_t sequence = 0;
    static CanSnapshotBatcher can_batcher;
    const uint64_t boot_id = acquisition_boot_id;
    uint64_t now = esp_timer_get_time() / 1000;
    if (now < next_sample_ms) return;
    if (!next_sample_ms) next_sample_ms = now;
    do { next_sample_ms += CAN_SNAPSHOT_INTERVAL_MS; } while (next_sample_ms <= now);
    auto& modem = ModemManager::instance();
    static telemetry_TelemetryEnvelopeV5 envelope;
    memset(&envelope, 0, sizeof(envelope)); // Producer-owned context stays off the loop task stack.
    envelope.schema_version = 5;
    snprintf(envelope.device_id, sizeof(envelope.device_id), "%s", modem.mqtt().config().device_id);
    envelope.boot_id = boot_id; envelope.uptime_ms = now;
    // Producer-owned cache: avoid stacking these large structures with the
    // encoder and logging call chains on the unchanged 8192-byte loopTask.
    static ModemSnapshot network;
    static MqttSnapshot mqtt;
    modem.networkSnapshots(network, mqtt);
    captureNetwork(envelope, network, mqtt);
    snprintf(envelope.firmware_version, sizeof(envelope.firmware_version), "%s", WAVECAR_FW_VERSION);
    envelope.has_device_health = true;
    envelope.device_health.schema_version = 1;
    envelope.device_health.has_esp = envelope.device_health.has_modem = true;
    device_health::capture(envelope.device_health.esp, now);
    envelope.device_health.modem = network.modem_health; // Sampled by ModemTask before the GNSS poll.
    // Freeze a new CAN epoch every second, independent of MQTT connectivity.
    // Frames the backend needs go out every epoch; the rest only when changed (can_telemetry_policy.h). After any epoch that
    // was not fully enqueued, or when the queue dropped messages, the next epoch is a full snapshot that heals the backend state.
    static bool force_full = true;
    static uint64_t last_queue_loss = 0;
    const auto queue = modem.mqtt().publisher().metrics();
    const uint64_t queue_loss = uint64_t(queue.dropped) + queue.rejected;
    if (queue_loss != last_queue_loss) { last_queue_loss = queue_loss; force_full = true; }
    can_batcher.begin(canRawStore(), now, force_full);
    now = esp_timer_get_time() / 1000;
    envelope.uptime_ms = now;
    const auto fix = modem.gnssSnapshot();
    captureGnss(envelope, fix, now);
    if (fix.has_fix && fix.utc_valid && now >= fix.fix_uptime_ms) {
        envelope.utc_valid = true;
        envelope.utc_timestamp_ms = fix.fix_utc_timestamp_ms + now - fix.fix_uptime_ms;
    }
    const auto controller = mcp2515Status();
    PublishLedMetadata led;
    const auto gnss = modem.gnssMetrics(now);
    // A historical cached fix must not mask an explicit no-fix or powered-off receiver.
    led.gnss_valid = gnss.gnss_power_state == GnssPowerState::ON &&
        gnss.consecutive_no_fix == 0 && gnss.gnss_position_valid && !gnss.gnss_position_stale;
    led.can_valid = controller.detected && controller.healthy && controller.listen_only &&
        can_batcher.hasRecentData(now, STATUS_LED_CAN_FRESH_MS);
    // Rate limited distinction: controller failure versus a healthy but silent bus.
    static uint64_t next_can_led_log = 0;
    if (!led.can_valid && now >= next_can_led_log) {
        const auto link = canLinkState(controller, esp_timer_get_time(), STATUS_LED_CAN_FRESH_MS);
        if (link == CanLinkState::ControllerFault)
            APP_LOG_WARNING("LED", "CAN unavailable: MCP2515 not responding recovering=%u attempts=%lu recoveries=%lu reason=%s",
                controller.recovering, static_cast<unsigned long>(controller.recovery_attempts),
                static_cast<unsigned long>(controller.recoveries), controller.last_failure ? controller.last_failure : "none");
        else if (link == CanLinkState::BusSilent)
            APP_LOG_WARNING("LED", "CAN unavailable: MCP2515 OK, no CAN frames (vehicle off or harness disconnected?)");
        else
            APP_LOG_WARNING("LED", "CAN unavailable: MCP2515 OK and frames arriving, but no recent snapshot data");
        next_can_led_log = now + 10000;
    }
    if (!can_batcher.plan(envelope, modem.mqtt().publisher().payloadLimit())) {
        APP_LOG_WARNING("APP", "CAN snapshot metadata exceeds negotiated payload budget");
        force_full = true;
        return;
    }
    // Every part of this epoch is serialized now; no extra GNSS-only envelopes.
    // UART work remains exclusively on ModemTask. Queue DROP OLDEST still bounds RAM.
    bool all_enqueued = true;
    while (can_batcher.active()) {
        can_batcher.capture(envelope);
        envelope.sequence_number = sequence++;
        if (!modem.mqtt().publisher().telemetry(modem.mqtt().config(), envelope, can_batcher.oldestSampleUptime(), led)) {
            all_enqueued = false;
            APP_LOG_WARNING("APP", "Telemetry enqueue failed snapshot=%llu part=%lu",
                static_cast<unsigned long long>(envelope.snapshot_id), static_cast<unsigned long>(envelope.part_index));
        }
        can_batcher.advance();
    }
    if (all_enqueued) { can_batcher.commit(); force_full = false; }
    else force_full = true;
}

static void application_online_loop()
{
    // MQTT advances on ModemTask through the shared AT owner.
}

static void application_offline_loop()
{
    // The RAM queue continues collecting envelopes during LTE/MQTT outages.
}

void setup()
{
    app_log::initialize();
    APP_LOG_INFO("APP", "Avvio; logging=%s", app_log::levelName());
    const uint32_t psram_total = ESP.getPsramSize();
    if (psram_total)
        APP_LOG_INFO("SYS", "PSRAM detected total=%lu free=%lu",
            static_cast<unsigned long>(psram_total), static_cast<unsigned long>(ESP.getFreePsram()));
    else
        APP_LOG_WARNING("SYS", "PSRAM unavailable/disabled");
    APP_LOG_INFO("SYS", "heap_total=%lu heap_free=%lu",
        static_cast<unsigned long>(ESP.getHeapSize()), static_cast<unsigned long>(ESP.getFreeHeap()));
    device_health::begin();
    if (!StatusLedService::instance().begin())
        APP_LOG_ERROR("APP", "Impossibile avviare StatusLed su GPIO38");
    if (!psram_total) StatusLedService::instance().setError(true);
    application_setup();
    uint8_t mac[6];
    esp_efuse_mac_get_default(mac);
    ModemManager::instance().mqtt().begin(mac);
    acquisition_boot_id = ((static_cast<uint64_t>(esp_random()) << 32) | esp_random()) | 1ULL;
    driving::begin(acquisition_boot_id);
    I2cDiagnostics::instance().begin();
    if (!ModemManager::instance().begin()) {
        APP_LOG_ERROR("APP", "Impossibile avviare la task modem; l'applicazione continua senza rete");
        StatusLedService::instance().setError(true);
    } else
        APP_LOG_INFO("APP", "Task modem avviata");
    if (xTaskCreate(diagnostic_task, "Diagnostics", diagnostics::task_stack_bytes, nullptr, 0, &diagnostic_task_handle) != pdPASS)
        APP_LOG_ERROR("SYS", "Diagnostics task unavailable; periodic summary/incident output disabled");
}

void loop()
{
    tickMcp2515(millis());
    application_process();
    I2cDiagnostics::instance().tick(xTaskGetTickCount() * portTICK_PERIOD_MS);
    const ModemSnapshot modem = ModemManager::instance().snapshot();
    if (modem.data_service_ready)
        application_online_loop();
    else
        application_offline_loop();
    static uint32_t last_stack_report_ms=0;
    const uint32_t stack_now_ms=millis();
    const uint32_t stack_interval_ms=stack_now_ms<15000?1000:60000;
    if(uint32_t(stack_now_ms-last_stack_report_ms)>=stack_interval_ms) {
        last_stack_report_ms=stack_now_ms;
        APP_LOG_INFO("SYS","loopTask stack_hwm=%u bytes",unsigned(uxTaskGetStackHighWaterMark(nullptr)));
    }
    vTaskDelay(pdMS_TO_TICKS(100));
}
