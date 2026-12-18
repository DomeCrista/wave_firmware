#pragma once
#include "modem_manager.h"

inline telemetry_NetworkState telemetryNetworkState(const ModemSnapshot& n, const MqttSnapshot& m) {
    switch (n.state) {
    case ModemState::offline: case ModemState::booting: case ModemState::sim_wait:
    case ModemState::configuring: case ModemState::recovery: case ModemState::modem_settling:
        return telemetry_NetworkState_NETWORK_STATE_INITIALIZE_MODEM;
    case ModemState::network_wait: return telemetry_NetworkState_NETWORK_STATE_REGISTER_NETWORK;
    case ModemState::packet_wait: case ModemState::data_open: return telemetry_NetworkState_NETWORK_STATE_ACTIVATE_PDP;
    case ModemState::online:
        if (n.gnss_active) return telemetry_NetworkState_NETWORK_STATE_START_GNSS;
        if (m.mqtt_publish_in_progress) return telemetry_NetworkState_NETWORK_STATE_PUBLISH;
        if (m.state != MqttState::disabled && !m.connected) return telemetry_NetworkState_NETWORK_STATE_CONNECT_MQTT;
        return telemetry_NetworkState_NETWORK_STATE_WAIT;
    }
    return telemetry_NetworkState_NETWORK_STATE_INITIALIZE_MODEM;
}
template<typename Envelope>
inline void captureNetwork(Envelope& e, const ModemSnapshot& n, const MqttSnapshot& m) {
    e.has_mobile_network = e.has_network_health = true;
    e.mobile_network = n.mobile_network;
    auto& h = e.network_health;
    h.state = telemetryNetworkState(n, m);
    h.action_attempts = n.action_attempts; h.action_failures = n.action_failures;
    h.publish_attempts = m.mqtt_publish_attempts; h.publish_failures = m.mqtt_publish_failures;
    h.last_publish_uptime_ms = m.mqtt_last_publish_uptime_ms;
    h.last_publish_latency_ms = m.mqtt_last_publish_latency_ms;
}
