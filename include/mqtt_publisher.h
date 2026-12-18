#pragma once
#include "mqtt_config.h"
#include "status_led_service.h"
#include "freertos/FreeRTOS.h"
#include "telemetry.pb.h"

struct MqttMessage {
    PublishLedMetadata led;
    char topic[MqttConfig::topic_capacity]{};
    uint8_t payload[MqttConfig::payload_capacity]{};
    size_t length = 0;
    uint8_t qos = 0;
    bool retain = false;
    uint64_t created_uptime_ms = 0, id = 0;
    uint64_t oldest_can_sample_ms = UINT64_MAX;
    uint64_t serialization_us = 0;
};
struct MqttQueueMetrics {
    // Retained queue bytes only; psram_bytes includes allocator size rounding,
    // not heap bookkeeping or the independent internal in-flight copy.
    size_t size = 0, payload_bytes = 0, psram_bytes = 0;
    uint32_t dropped = 0, rejected = 0, alloc_failures = 0;
    uint64_t serialization_us = 0; size_t encoded_bytes = 0;
    // Read-only diagnostic boundary, sampled under the same lock as size.
    uint64_t oldest_id = 0, last_enqueued_id = 0;
    uint64_t event_failures = 0, event_confirmed = 0, event_enqueued = 0;
    bool event_pending = false;
    size_t event_packets = 0, event_payload_bytes = 0, event_psram_bytes = 0;
    size_t event_packet_high = 0, event_byte_high = 0, event_metadata_bytes = 0;
    uint64_t event_dropped = 0, event_evidence_dropped = 0, event_summary_dropped = 0, event_alloc_failures = 0;
};

struct DrivingQueueLimits {
    static constexpr size_t payload_capacity = 1100;
    size_t packets = 512, bytes = 512 * 1024;
    size_t reserved_summary_packets = 32, reserved_summary_bytes = 32 * 1104;
    bool valid() const {
        return packets>0 && packets<=4096 && bytes>=payload_capacity && bytes<=4*1024*1024 &&
            reserved_summary_packets<packets && reserved_summary_bytes<bytes;
    }
};

// Producer calls never wait for UART/MQTT. Only short RAM critical sections are shared.
class MqttPublisher {
public:
    ~MqttPublisher();
    MqttPublisher() = default;
    MqttPublisher(const MqttPublisher&) = delete;
    MqttPublisher& operator=(const MqttPublisher&) = delete;
    bool telemetry(const MqttConfig&, const telemetry_TelemetryEnvelopeV4&);
    // Caller supplies frozen controller/CAN and receiver availability; GNSS is also checked against the envelope.
    bool telemetry(const MqttConfig&, const telemetry_TelemetryEnvelopeV5&, uint64_t oldest_can_sample_ms = UINT64_MAX, PublishLedMetadata led = {});
    size_t payloadLimit() const;
    void setPayloadLimit(size_t); // Modem owner only; producer reads under lock.
    bool discardOversize(uint64_t id);
    bool radio(const MqttConfig&, const uint8_t*, size_t, uint64_t uptime);
    bool status(const MqttConfig&, const char*, uint64_t uptime);
    bool peek(MqttMessage&) const;
    void acknowledge(uint64_t id, uint32_t now_ms = 0);
    void confirmed(const MqttMessage&, uint32_t now_ms); // Only after final CMQTTPUB success.
    void failed(const MqttMessage&); // Modem owner only.
    void notifyPublishFailure(uint32_t now_ms);
    MqttQueueMetrics metrics() const;
    // Independent PSRAM FIFO, admitted even offline. summary=true protects event headers.
    bool drivingEvent(const char* topic, const uint8_t*, size_t, uint64_t token, uint64_t uptime, bool summary=false);
    bool drivingWritable(bool summary=false, size_t allocated_bound=1) const; // Hint; never reserves or drops.
    // Room for `packets` evidence (non-summary) packets totalling `allocated_bytes`, ignoring the
    // summary reserve. Hint for a single producer; never reserves or drops.
    bool drivingAdmits(size_t packets, size_t allocated_bytes) const;
    bool configureDrivingQueue(const DrivingQueueLimits&); // Only while the queue is empty.
private:
    bool enqueue(const char*, const uint8_t*, size_t, uint8_t, bool, uint64_t, uint64_t oldest_can_sample_ms = UINT64_MAX, uint64_t serialization_us = 0, PublishLedMetadata led = {});
    // Takes ownership on every path. Uses the SAME queue/FIFO and accounting.
    bool enqueueOwned(const char*, uint8_t*, size_t, uint8_t, bool, uint64_t, uint64_t, uint64_t, PublishLedMetadata);
    void allocationFailed(size_t length, const char* pool);
    // Fixed metadata belongs to the publisher (the production singleton is in DRAM).
    // Only payload storage is allocated dynamically, exclusively in SPIRAM.
    struct Entry {
        PublishLedMetadata led;
        char topic[MqttConfig::topic_capacity];
        size_t length;
        uint8_t qos;
        bool retain;
        uint64_t uptime, id, oldest_can_sample_ms, serialization_us;
        uint8_t* payload;
        size_t psram_bytes;
    };
    void assertInvariants() const; // Caller holds lock_.
    // Modem-owner FIFO tracker: one snapshot, no allocation, strict index ordering.
    PublishLedMetadata tracking_;
    uint32_t next_part_ = 0;
    bool tracking_failed_ = true;
    uint64_t last_confirmed_id_ = 0;
    Entry entries_[MqttConfig::queue_capacity]{};
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    size_t head_ = 0, count_ = 0;
    size_t payload_bytes_ = 0, psram_bytes_ = 0;
    uint32_t dropped_ = 0, rejected_ = 0, alloc_failures_ = 0;
    bool allocation_warning_logged_ = false;
    uint64_t last_allocation_warning_ms_ = 0;
    bool drop_warning_logged_ = false;
    uint64_t last_drop_warning_ms_ = 0;
    uint64_t sequence_ = 0;
    size_t payload_limit_ = MqttConfig::unverified_payload_capacity;
    uint64_t serialization_us_ = 0; size_t encoded_bytes_ = 0;
    struct EventEntry {
        uint8_t* payload = nullptr;
        size_t length = 0, allocated = 0, next = SIZE_MAX;
        uint64_t id = 0, uptime = 0;
        bool summary = false;
    };
    bool prepareDrivingQueue();
    uint8_t* removeEvent(size_t index, size_t previous, bool dropped); // lock held; free outside lock
    DrivingQueueLimits event_limits_;
    EventEntry* event_entries_ = nullptr; // Metadata too is exclusively PSRAM.
    size_t event_head_ = SIZE_MAX, event_tail_ = SIZE_MAX, event_count_ = 0;
    size_t event_bytes_ = 0, event_allocated_ = 0, event_metadata_bytes_ = 0;
    size_t event_packet_high_ = 0, event_byte_high_ = 0;
    mutable uint64_t event_pinned_id_ = 0;
    uint64_t event_sequence_ = 0;
    unsigned event_streak_ = 0;
    char event_topic_[MqttConfig::topic_capacity]{};
    uint64_t event_dropped_ = 0, event_evidence_dropped_ = 0, event_summary_dropped_ = 0, event_alloc_failures_ = 0;
    uint64_t event_failures_ = 0, event_confirmed_ = 0, event_enqueued_ = 0;
};
