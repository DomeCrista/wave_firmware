#pragma once
#include <cstddef>
#include <cstdint>
#include "mqtt_ca.h"
#if defined(__has_include) && !defined(MQTT_USERNAME)
#  if __has_include("mqtt_secrets.local.h")
#    include "mqtt_secrets.local.h" // Git-ignored: broker, credentials, APN. See mqtt_secrets.local.h.example.
#  endif
#endif
#ifndef MQTT_BROKER_HOST
#  define MQTT_BROKER_HOST "broker.example.com" // Placeholder: set your own broker in mqtt_secrets.local.h.
#endif
#ifndef MQTT_BROKER_PORT
#  define MQTT_BROKER_PORT 8883
#endif
#ifndef MQTT_USERNAME
#  define MQTT_USERNAME ""
#  define MQTT_PASSWORD ""
#endif

struct MqttConfig {
    static constexpr size_t queue_capacity = 200;
    static constexpr size_t payload_capacity = 4096; // Firmware ceiling; negotiated before larger sends.
    static constexpr size_t unverified_payload_capacity = 1203; // Previous operational bound.
    static constexpr size_t payload_safety_margin = 64; // Reserved by CAN size planner.
    static constexpr size_t topic_capacity = 96;
    static constexpr uint32_t publish_interval_ms = 100;
    const char* broker = MQTT_BROKER_HOST;
    uint16_t port = MQTT_BROKER_PORT;
    bool tls = true;                       // SIM767XX: ACCQ server_type=1 + CSSLCFG/CMQTTSSLCFG, URL stays tcp://.
    const char* ca_pem = MQTT_CA_PEM;      // Uploaded to the modem FS as ca_file (AT+CCERTDOWN).
    const char* ca_file = "wave-ca.pem";
    const char* username = MQTT_USERNAME;
    const char* password = MQTT_PASSWORD;
    uint16_t keep_alive_s = 60;
    char device_id[16]{};
    char client_id[24]{};
    char telemetry[topic_capacity]{}, radio[topic_capacity]{}, status[topic_capacity]{};
    char config[topic_capacity]{}, commands[topic_capacity]{}; // Reserved; never subscribed.
    void initialize(const uint8_t mac[6]);
};
