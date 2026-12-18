#pragma once
#include <cstdint>
#include "freertos/FreeRTOS.h"

#ifndef STATUS_LED_FLASH_MS
#define STATUS_LED_FLASH_MS 120
#endif
#ifndef STATUS_LED_BRIGHTNESS
#define STATUS_LED_BRIGHTNESS 38
#endif
#ifndef STATUS_LED_CAN_FRESH_MS
#define STATUS_LED_CAN_FRESH_MS 3000
#endif
#ifndef STATUS_LED_PUBLISH_TIMEOUT_MS
#define STATUS_LED_PUBLISH_TIMEOUT_MS 30000
#endif
static_assert(STATUS_LED_BRIGHTNESS > 0 && STATUS_LED_BRIGHTNESS <= 255, "LED brightness");
static_assert(STATUS_LED_FLASH_MS > 0 && STATUS_LED_FLASH_MS < 0x80000000UL, "LED flash duration");
static_assert(STATUS_LED_PUBLISH_TIMEOUT_MS > 0 && STATUS_LED_PUBLISH_TIMEOUT_MS < 0x80000000UL, "LED timeout");

// Frozen at envelope creation, copied with the queue and in-flight payload.
struct PublishLedMetadata {
    uint64_t boot_id = 0, snapshot_id = 0;
    uint32_t part_index = 0, part_count = 0;
    bool telemetry_v5 = false, can_valid = false, gnss_valid = false;
};

enum class ModemState;
enum class ModemError;
enum class MqttState;

// All visual policy lives here. Producers only report facts; only the LED task
// touches the NeoPixel driver. Public methods are safe across tasks (not ISRs).
class StatusLedService {
public:
    enum class State { BOOTING, WAITING_NETWORK, NETWORK_READY, MQTT_CONNECTING,
                       OPERATIONAL, RECOVERING, ERROR };
    enum class Overlay { NONE, PUBLISH_WHITE, PUBLISH_ORANGE, PUBLISH_RED, PUBLISH_BLUE };
    struct Snapshot {
        State base_state;
        Overlay temporary_overlay;
        uint32_t overlay_expiration_ms;
    };
    static StatusLedService& instance();
    bool begin(); // Initialize the driver and start its dedicated 10 ms task once.
    void onNetworkState(ModemState, ModemError, bool data_ready);
    void onMqttState(MqttState);
    void setError(bool active); // Fatal application error; explicit clear required.
    void notifyQcrdy(uint32_t now_ms);
    void notifyPublishSuccess(uint32_t now_ms, bool can_valid, bool gnss_valid);
    void notifyDrivingPublishSuccess(uint32_t now_ms); // Confirmed Driving Events packet: blue flash.
    void notifyModemPublish(uint32_t now_ms); // Any final successful CMQTTPUB, for liveness only.
    void notifyPublishFailure(uint32_t now_ms);
    uint32_t tick(uint32_t now_ms); // Nonblocking; returns brightness-scaled 0xRRGGBB.
    Snapshot snapshot() const;
private:
    void resolve(); // Caller holds lock_.

    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    State base_state_ = State::BOOTING;
    State network_state_ = State::BOOTING;
    Overlay temporary_overlay_ = Overlay::NONE;
    uint32_t overlay_expiration_ms_ = 0;
    bool operational_clock_ = false;
    uint32_t operational_since_ms_ = 0, last_publish_ms_ = 0;
    bool publish_observed_ = false;
    bool recovering_ = false, fatal_error_ = false;
    bool mqtt_connected_ = false;
};
