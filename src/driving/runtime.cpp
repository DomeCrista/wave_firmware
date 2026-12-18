#include "driving/runtime.h"
#include "driving/outbox.h"
#include "driving_acquisition.h"
#include "modem_manager.h"
#include "can_raw_store.h"
#include "app_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <new>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <algorithm>

// Thin firmware shell around driving::Engine (docs/driving-v3/02_ARCHITETTURA.md §1).
// Only this file touches FreeRTOS, ModemManager (GNSS, MQTT) and CanRawStore.
namespace driving {
namespace {

uint64_t nowUs() { return uint64_t(esp_timer_get_time()); }

class GnssEnvironment : public Environment {
public:
    bool position(Position& out) override {
        const auto fix = ModemManager::instance().gnssSnapshot();
        const uint64_t now_ms = nowUs() / 1000;
        if (!fix.has_fix || now_ms < fix.fix_uptime_ms) return false;
        out = Position{};
        out.valid = true;
        out.lat_e7 = int32_t(std::lround(fix.latitude * 1e7));
        out.lon_e7 = int32_t(std::lround(fix.longitude * 1e7));
        out.fix_age_ms = uint32_t(std::min<uint64_t>(now_ms - fix.fix_uptime_ms, UINT32_MAX));
        out.hdop_valid = fix.hdop_valid;
        out.hdop_x10 = fix.hdop_valid ? uint32_t(std::lround(fix.hdop * 10.0f)) : 0;
        return true;
    }
    bool utcReference(uint64_t& utc_ms, uint64_t& mono_us) override {
        const auto fix = ModemManager::instance().gnssSnapshot();
        if (!fix.has_fix || !fix.utc_valid) return false;
        utc_ms = fix.fix_utc_timestamp_ms;
        mono_us = fix.fix_uptime_ms * 1000;
        return true;
    }
};

class MqttSink : public PacketSink {
public:
    char topic[MqttConfig::topic_capacity]{};
    bool admits(size_t packets, size_t bytes) const override {
        return ModemManager::instance().mqtt().publisher().drivingAdmits(packets, bytes);
    }
    bool send(const uint8_t* data, size_t length, bool summary) override {
        return ModemManager::instance().mqtt().publisher().drivingEvent(topic, data, length, ++token_,
                                                                         nowUs() / 1000, summary);
    }
private:
    uint64_t token_ = 0; // non-zero admission token
};

struct Runtime {
    explicit Runtime(uint64_t boot)
        : config(Config::defaults()), engine(config), outbox(config, header, DrivingQueueLimits::payload_capacity) {
        header.boot_id = boot;
        header.config_hash = config.hash();
        const uint64_t now = nowUs();
        last_health_us = now;
        next_health_us = now + uint64_t(config.health_period_ms) * 1000;
        next_log_us = now + 60000000;
    }
    Config config;
    PacketHeader header;
    Engine engine;
    Outbox outbox;
    GnssEnvironment env;
    MqttSink sink;
    Maneuver maneuver;
    HealthData health;
    uint64_t last_health_us = 0, next_health_us = 0, next_log_us = 0;
    uint32_t maneuvers_dropped = 0, traces_dropped = 0, encode_failures = 0, summaries_sent = 0, chunks_sent = 0;
};
static_assert(sizeof(Runtime) <= 512 * 1024, "Driving runtime must stay bounded in PSRAM");

Runtime* runtime = nullptr;
TaskHandle_t task = nullptr;

void refreshIdentity(Runtime& r) {
    const char* device = ModemManager::instance().mqtt().config().device_id;
    std::snprintf(r.header.device_id, sizeof(r.header.device_id), "%s", device);
    std::snprintf(r.sink.topic, sizeof(r.sink.topic), "wavecar/v1/devices/%s/driving/maneuvers", device);
}

void publish(Runtime& r) {
    refreshIdentity(r);
    const auto& m = r.maneuver;
    const SendResult res = r.outbox.sendManeuver(m, r.engine.history(), r.sink);
    if (res.encode_failed) ++r.encode_failures;
    if (!res.summary_sent) {
        ++r.maneuvers_dropped;
        APP_LOG_WARNING("DRIVE", "maneuver_dropped id=%llu encode_failed=%u", (unsigned long long)m.id, unsigned(res.encode_failed));
        return;
    }
    ++r.summaries_sent;
    r.chunks_sent += res.chunks_sent;
    if (res.trace_dropped || res.trace_incomplete) ++r.traces_dropped;
    APP_LOG_INFO("DRIVE", "maneuver id=%llu type=%u severity=%u duration_ms=%lu components=%u flags=0x%lx missed=%lu chunks=%lu trace_dropped=%u",
                 (unsigned long long)m.id, unsigned(m.primary), unsigned(m.severity),
                 (unsigned long)((m.end_us - m.start_us) / 1000), m.component_count, (unsigned long)m.flags,
                 (unsigned long)m.missed_samples, (unsigned long)res.chunks_sent, unsigned(res.trace_dropped));
}

void health(Runtime& r, uint64_t now) {
    if (now < r.next_health_us) return;
    auto& d = r.health;
    static const HealthData empty;
    d = empty;
    d.collect(r.engine);
    d.interval_ms = uint32_t((now - r.last_health_us) / 1000);
    d.queue_drops = acquisition().dropped();
    d.controller_overflows = canRawStore().statistics().controller_overflows;
    d.maneuvers_dropped = r.engine.maneuversDropped() + r.maneuvers_dropped;
    d.traces_dropped = r.traces_dropped;
    d.encode_failures = r.encode_failures;
    refreshIdentity(r);
    bool encode_failed = false;
    if (r.outbox.sendHealth(d, r.sink, encode_failed)) {
        r.last_health_us = now;
        r.next_health_us = now + uint64_t(r.config.health_period_ms) * 1000;
    } else {
        if (encode_failed) ++r.encode_failures;
        r.next_health_us = now + 1000000; // bounded retry, never blocks acquisition
    }
}

void logSummary(Runtime& r, uint64_t now) {
    if (now < r.next_log_us) return;
    r.next_log_us = now + 60000000;
    const auto& e = r.engine;
    APP_LOG_INFO("DRIVE", "enabled=%u rx=%llu ticks=%llu open=%u closed=%lu sent=%lu chunks=%lu dropped=%lu traces_dropped=%lu encode_failures=%lu late=%lu backlogs=%lu pending_overflows=%lu queue_drops=%llu rejected=%lu/%lu/%lu/%lu stack_free=%u",
                 unsigned(e.enabled()), (unsigned long long)e.rx_frames, (unsigned long long)e.ticks, unsigned(e.maneuverOpen()),
                 (unsigned long)e.maneuversClosed(), (unsigned long)r.summaries_sent, (unsigned long)r.chunks_sent,
                 (unsigned long)(e.maneuversDropped() + r.maneuvers_dropped), (unsigned long)r.traces_dropped,
                 (unsigned long)r.encode_failures, (unsigned long)e.late_observations, (unsigned long)e.tick_backlogs,
                 (unsigned long)e.pending_overflows, (unsigned long long)acquisition().dropped(),
                 (unsigned long)e.rejected(ManeuverType::Braking), (unsigned long)e.rejected(ManeuverType::Acceleration),
                 (unsigned long)e.rejected(ManeuverType::Steering), (unsigned long)e.rejected(ManeuverType::Jerk),
                 unsigned(uxTaskGetStackHighWaterMark(nullptr)));
    // Measured CAN periods: needed to confirm the 20 ms initial estimates.
    for (unsigned i = 0; i < id_count; ++i) {
        const auto& id = e.signals().idStats(i);
        APP_LOG_INFO("DRIVE", "id=0x%03lx frames=%llu period_us=%lu max_gap_us=%lu",
                     (unsigned long)id.id, (unsigned long long)id.frames, (unsigned long)id.period_us,
                     (unsigned long)id.max_gap_us);
    }
}

void loop(void*) {
    auto& r = *runtime;
    Observation o;
    TickType_t wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(10) ? pdMS_TO_TICKS(10) : 1;
    for (;;) {
        vTaskDelayUntil(&wake, period);
        for (unsigned n = 0; n < ObservationQueue::capacity && acquisition().pop(o); ++n) r.engine.observe(o);
        const uint64_t now = nowUs();
        r.engine.advance(now, acquisition().dropped(), r.env);
        while (r.engine.popClosed(r.maneuver)) publish(r);
        health(r, now);
        logSummary(r, now);
    }
}

}

void begin(uint64_t boot_id) {
    if (runtime) return;
    void* memory = heap_caps_malloc(sizeof(Runtime), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!memory) {
        APP_LOG_ERROR("DRIVE", "PSRAM allocation failed bytes=%u; CAN/modem continue", unsigned(sizeof(Runtime)));
        return;
    }
    runtime = new (memory) Runtime(boot_id);
    if (!runtime->engine.enabled())
        APP_LOG_ERROR("DRIVE", "invalid configuration hash=0x%08lx; maneuvers disabled, health only",
                      (unsigned long)runtime->header.config_hash);
    // Below CanRx (3), above ModemTask (1). Transport is advanced exclusively by ModemTask.
    if (xTaskCreate(loop, "Driving", 8192, nullptr, 2, &task) != pdPASS) {
        APP_LOG_ERROR("DRIVE", "task creation failed; CAN/modem continue");
        return;
    }
    APP_LOG_INFO("DRIVE", "v3 allocated_psram=%u config_hash=0x%08lx topic=driving/maneuvers",
                 unsigned(sizeof(Runtime)), (unsigned long)runtime->header.config_hash);
}

}
