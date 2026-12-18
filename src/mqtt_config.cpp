#include "mqtt_config.h"
#include <cstdio>
void MqttConfig::initialize(const uint8_t mac[6]) {
    snprintf(device_id, sizeof(device_id), "wc-%02x%02x%02x%02x%02x%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    snprintf(client_id, sizeof(client_id), "wavecar-%s", device_id);
    snprintf(telemetry, sizeof(telemetry), "wavecar/v1/devices/%s/telemetry", device_id);
    snprintf(radio, sizeof(radio), "wavecar/v1/devices/%s/diagnostics/radio", device_id);
    snprintf(status, sizeof(status), "wavecar/v1/devices/%s/status", device_id);
    snprintf(config, sizeof(config), "wavecar/v1/devices/%s/config", device_id);
    snprintf(commands, sizeof(commands), "wavecar/v1/devices/%s/commands", device_id);
}
