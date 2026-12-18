#include "status_led_service.h"
#include "modem_manager.h"
#include <cassert>
#include <cstdio>
int main() {
    using O = StatusLedService::Overlay;
    StatusLedService led;
    assert(led.tick(0) == 0x000026 && led.tick(600) == 0x000026);
    led.onMqttState(MqttState::waiting_network);
    assert(led.tick(600) == 0x000026);
    led.onNetworkState(ModemState::network_wait, ModemError::none, false);
    assert(led.tick(0) == 0x262600 && led.tick(600) == 0);
    led.notifyPublishSuccess(10, true, true);
    assert(led.snapshot().temporary_overlay == O::NONE);
    led.onNetworkState(ModemState::online, ModemError::none, true);
    assert(led.tick(0) == 0x002626 && led.tick(600) == 0);
    led.onMqttState(MqttState::connected);
    assert(led.tick(1000) == 0x002600);
    led.notifyModemPublish(1000);
    led.notifyPublishSuccess(1000, true, true);
    assert(led.tick(1119) == 0x262626 && led.tick(1120) == 0x002600);
    led.notifyPublishSuccess(1200, true, false);
    assert(led.tick(1200) == 0x261300);
    led.notifyPublishSuccess(1250, true, true); // No queue or indefinite extension.
    assert(led.tick(1319) == 0x261300 && led.tick(1320) == 0x002600);
    for (bool gps : {false, true}) {
        led.notifyPublishSuccess(1400, false, gps);
        assert(led.tick(1400) == 0x260000);
        assert(led.tick(1520) == 0x002600);
    }
    led.notifyDrivingPublishSuccess(1550); // Driving Events: blue, overrides telemetry flash.
    assert(led.tick(1550) == 0x000026 && led.tick(1670) == 0x002600);
    led.notifyPublishFailure(1600);
    assert(led.tick(1600) == 0x002600);
    led.notifyPublishSuccess(1700, true, true);
    led.onMqttState(MqttState::reconnect_wait);
    assert(led.tick(1700) == 0x002626 && led.tick(1800) == 0);
    led.onMqttState(MqttState::connected);
    led.notifyPublishSuccess(2000, true, true);
    led.onNetworkState(ModemState::recovery, ModemError::none, false);
    assert(led.snapshot().temporary_overlay == O::NONE);
    assert(led.tick(2400) == 0x262600);
    led.onNetworkState(ModemState::network_wait, ModemError::data_open_exhausted, false);
    assert(led.tick(2400) == 0x262600);
    led.notifyQcrdy(2500);
    assert(led.tick(2500) == 0x262600);
    led.setError(true);
    led.notifyPublishSuccess(2600, true, true);
    assert(led.tick(2600) == 0x260000 && led.tick(2700) == 0);
    led.setError(false);
    led.onNetworkState(ModemState::online, ModemError::none, true);
    led.onMqttState(MqttState::connected);
    assert(led.tick(3000) == 0x002600);
    assert(led.tick(33000) == 0x260000 && led.tick(33100) == 0); // Stalled publish.
    led.notifyModemPublish(33200);
    assert(led.tick(33200) == 0x002600);
    led.notifyModemPublish(UINT32_MAX - 39);
    led.notifyPublishSuccess(UINT32_MAX - 39, true, true);
    assert(led.tick(UINT32_MAX - 1) == 0x262626);
    assert(led.tick(79) == 0x262626 && led.tick(80) == 0x002600);
    led.onNetworkState(ModemState::offline, ModemError::uart_init, false);
    assert(led.tick(200) == 0x260000);
    puts("Status LED v5 tests passed");
}
