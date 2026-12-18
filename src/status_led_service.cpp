#include "status_led_service.h"
#include "modem_manager.h"

StatusLedService& StatusLedService::instance() { static StatusLedService led; return led; }

void StatusLedService::resolve() {
    if (fatal_error_ || network_state_ == State::ERROR) base_state_ = State::ERROR;
    else if (recovering_) base_state_ = State::RECOVERING;
    else if (network_state_ != State::NETWORK_READY) base_state_ = network_state_;
    else if (mqtt_connected_) base_state_ = State::OPERATIONAL;
    else base_state_ = State::MQTT_CONNECTING;
    if (base_state_ != State::OPERATIONAL) {
        temporary_overlay_ = Overlay::NONE;
        operational_clock_ = false;
        publish_observed_ = false;
    }
}
void StatusLedService::onNetworkState(ModemState state, ModemError error, bool ready) {
    portENTER_CRITICAL(&lock_);
    // Transient registration/recovery errors belong to the yellow network state.
    if (error == ModemError::uart_init) network_state_ = State::ERROR;
    else if (ready) network_state_ = State::NETWORK_READY;
    else network_state_ = State::WAITING_NETWORK;
    recovering_ = state == ModemState::recovery || state == ModemState::modem_settling;
    resolve();
    portEXIT_CRITICAL(&lock_);
}
void StatusLedService::onMqttState(MqttState state) {
    portENTER_CRITICAL(&lock_);
    mqtt_connected_ = state == MqttState::connected;
    resolve();
    portEXIT_CRITICAL(&lock_);
}
void StatusLedService::setError(bool active) {
    portENTER_CRITICAL(&lock_); fatal_error_ = active; resolve(); portEXIT_CRITICAL(&lock_);
}
void StatusLedService::notifyQcrdy(uint32_t) {
    portENTER_CRITICAL(&lock_);
    recovering_ = true; mqtt_connected_ = false;
    resolve();
    portEXIT_CRITICAL(&lock_);
}
void StatusLedService::notifyModemPublish(uint32_t now) {
    portENTER_CRITICAL(&lock_);
    last_publish_ms_ = now; publish_observed_ = true;
    portEXIT_CRITICAL(&lock_);
}
void StatusLedService::notifyPublishSuccess(uint32_t now, bool can_valid, bool gnss_valid) {
    portENTER_CRITICAL(&lock_);
    if (base_state_ == State::OPERATIONAL &&
        (temporary_overlay_ == Overlay::NONE || static_cast<int32_t>(now - overlay_expiration_ms_) >= 0)) {
        temporary_overlay_ = !can_valid ? Overlay::PUBLISH_RED :
            gnss_valid ? Overlay::PUBLISH_WHITE : Overlay::PUBLISH_ORANGE;
        overlay_expiration_ms_ = now + STATUS_LED_FLASH_MS;
    } // Coalesce bursts by ignoring events while the single overlay is active.
    portEXIT_CRITICAL(&lock_);
}
void StatusLedService::notifyDrivingPublishSuccess(uint32_t now) {
    portENTER_CRITICAL(&lock_);
    if (base_state_ == State::OPERATIONAL) { // Driving events take precedence over a telemetry flash.
        temporary_overlay_ = Overlay::PUBLISH_BLUE;
        overlay_expiration_ms_ = now + STATUS_LED_FLASH_MS;
    }
    portEXIT_CRITICAL(&lock_);
}
void StatusLedService::notifyPublishFailure(uint32_t) {} // Diagnostics/retry remain in MQTT.
StatusLedService::Snapshot StatusLedService::snapshot() const {
    portENTER_CRITICAL(&lock_);
    Snapshot value{base_state_, temporary_overlay_, overlay_expiration_ms_};
    portEXIT_CRITICAL(&lock_); return value;
}
uint32_t StatusLedService::tick(uint32_t now) {
    portENTER_CRITICAL(&lock_);
    if (temporary_overlay_ != Overlay::NONE && static_cast<int32_t>(now - overlay_expiration_ms_) >= 0)
        temporary_overlay_ = Overlay::NONE;
    if (base_state_ == State::OPERATIONAL && !operational_clock_) {
        operational_clock_ = true; operational_since_ms_ = now;
    }
    const bool stalled = base_state_ == State::OPERATIONAL &&
        static_cast<uint32_t>(now - (publish_observed_ ? last_publish_ms_ : operational_since_ms_)) >= STATUS_LED_PUBLISH_TIMEOUT_MS;
    Snapshot value{base_state_, temporary_overlay_, overlay_expiration_ms_};
    portEXIT_CRITICAL(&lock_);
    constexpr uint32_t b = STATUS_LED_BRIGHTNESS;
    constexpr uint32_t red = b << 16, green = b << 8, blue = b;
    if (value.base_state == State::ERROR || stalled) return now % 200 < 100 ? red : 0;
    switch (value.temporary_overlay) {
    case Overlay::PUBLISH_WHITE: return red | green | blue;
    case Overlay::PUBLISH_ORANGE: return red | ((b / 2) << 8);
    case Overlay::PUBLISH_RED: return red;
    case Overlay::PUBLISH_BLUE: return blue;
    case Overlay::NONE: break;
    }
    switch (value.base_state) {
    case State::BOOTING: return blue;
    case State::WAITING_NETWORK:
    case State::RECOVERING: return now % 1200 < 600 ? red | green : 0;
    case State::NETWORK_READY:
    case State::MQTT_CONNECTING: return now % 1200 < 600 ? green | blue : 0;
    case State::OPERATIONAL: return green;
    case State::ERROR: break;
    }
    return 0;
}
