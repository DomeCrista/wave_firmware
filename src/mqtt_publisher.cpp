#include "mqtt_publisher.h"
#include "status_led_service.h"
#include "app_log.h"
#include "pb_encode.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include <cassert>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <new>
#include <algorithm>
#include "gnss_service.h"

// Destruction requires all producers/consumers to have stopped.
MqttPublisher::~MqttPublisher() {
    for (auto& entry : entries_) heap_caps_free(entry.payload);
    if(event_entries_)for(size_t i=0;i<event_limits_.packets;++i)heap_caps_free(event_entries_[i].payload);
    heap_caps_free(event_entries_);
}
void MqttPublisher::assertInvariants() const {
    assert(head_ < MqttConfig::queue_capacity && count_ <= MqttConfig::queue_capacity);
    assert((count_ == 0) == (payload_bytes_ == 0));
    assert(psram_bytes_ >= payload_bytes_);
    assert(count_ == 0 || entries_[head_].payload != nullptr);
    if (count_ < MqttConfig::queue_capacity)
        assert(entries_[(head_ + count_) % MqttConfig::queue_capacity].payload == nullptr);
}
void MqttPublisher::allocationFailed(size_t length, const char* pool) {
    const uint64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&lock_);
    ++rejected_;
    const uint32_t failures = ++alloc_failures_;
    const bool warn = !allocation_warning_logged_ ||
        (now >= last_allocation_warning_ms_ && now - last_allocation_warning_ms_ >= 10000);
    if (warn) { allocation_warning_logged_ = true; last_allocation_warning_ms_ = now; }
    portEXIT_CRITICAL(&lock_);
    if (warn) APP_LOG_WARNING("MQTT", "Queue allocation failed pool=%s payload_bytes=%u mqtt_queue_alloc_failures=%lu; rejecting new message",
        pool, static_cast<unsigned>(length), static_cast<unsigned long>(failures));
}
bool MqttPublisher::enqueue(const char* topic, const uint8_t* data, size_t length,
                            uint8_t qos, bool retain, uint64_t uptime, uint64_t oldest_can_sample_ms, uint64_t serialization_us, PublishLedMetadata led) {
    if (!topic || !*topic || strlen(topic) >= MqttConfig::topic_capacity || !data || !length ||
        length > payloadLimit()) {
        portENTER_CRITICAL(&lock_); ++rejected_; portEXIT_CRITICAL(&lock_);
        APP_LOG_WARNING("MQTT", "Queue validation failed; message rejected");
        return false;
    }
    auto* payload = static_cast<uint8_t*>(heap_caps_malloc(length, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!payload) { allocationFailed(length, "psram_payload"); return false; }
    memcpy(payload, data, length);
    return enqueueOwned(topic,payload,length,qos,retain,uptime,oldest_can_sample_ms,serialization_us,led);
}

bool MqttPublisher::enqueueOwned(const char* topic,uint8_t* payload,size_t length,
                                uint8_t qos,bool retain,uint64_t uptime,uint64_t oldest_can_sample_ms,
                                uint64_t serialization_us,PublishLedMetadata led) {
    // Recheck negotiated size: the modem owner may change it during encoding.
    if (!topic || !*topic || strlen(topic)>=MqttConfig::topic_capacity || !payload || !length || length>payloadLimit()) {
        heap_caps_free(payload);
        portENTER_CRITICAL(&lock_);++rejected_;portEXIT_CRITICAL(&lock_);
        APP_LOG_WARNING("MQTT","Queue validation failed; message rejected");return false;
    }
    Entry entry{};
    entry.led = led;entry.payload=payload;
    entry.psram_bytes = heap_caps_get_allocated_size(entry.payload);
    snprintf(entry.topic, sizeof(entry.topic), "%s", topic);
    entry.oldest_can_sample_ms = oldest_can_sample_ms; entry.serialization_us = serialization_us;
    entry.length = length; entry.qos = qos; entry.retain = retain; entry.uptime = uptime;
    uint8_t* oldest_payload = nullptr;
    uint32_t drops = 0;
    const uint64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&lock_);
    assertInvariants();
    entry.id = ++sequence_;
    if (count_ == MqttConfig::queue_capacity) {
        auto& oldest = entries_[head_];
        oldest_payload = oldest.payload;
        payload_bytes_ -= oldest.length; psram_bytes_ -= oldest.psram_bytes;
        oldest = Entry{};
        head_ = (head_ + 1) % MqttConfig::queue_capacity; --count_; ++dropped_;
        if (!drop_warning_logged_ ||
            (now >= last_drop_warning_ms_ && now - last_drop_warning_ms_ >= 10000)) {
            drops = dropped_; drop_warning_logged_ = true; last_drop_warning_ms_ = now;
        }
    }
    entries_[(head_ + count_) % MqttConfig::queue_capacity] = entry; ++count_;
    payload_bytes_ += entry.length; psram_bytes_ += entry.psram_bytes;
    assertInvariants();
    portEXIT_CRITICAL(&lock_);
    heap_caps_free(oldest_payload);
    if (drops) APP_LOG_WARNING("MQTT", "mqtt_queue_dropped=%lu (DROP OLDEST)", static_cast<unsigned long>(drops));
    return true;
}
bool MqttPublisher::telemetry(const MqttConfig& cfg, const telemetry_TelemetryEnvelopeV4& envelope) {
    static_assert(telemetry_TelemetryEnvelopeV4_size <= MqttConfig::payload_capacity, "MQTT payload too small");
    uint8_t bytes[telemetry_TelemetryEnvelopeV4_size];
    auto stream = pb_ostream_from_buffer(bytes, sizeof(bytes));
    if (!pb_encode(&stream, telemetry_TelemetryEnvelopeV4_fields, &envelope)) {
        APP_LOG_ERROR("MQTT", "Protobuf encoding failed: %s", PB_GET_ERROR(&stream));
        return false;
    }
    return enqueue(cfg.telemetry, bytes, stream.bytes_written, 0, false, envelope.uptime_ms);
}
bool MqttPublisher::telemetry(const MqttConfig& cfg, const telemetry_TelemetryEnvelopeV5& envelope, uint64_t oldest_can_sample_ms, PublishLedMetadata led) {
    const int64_t started_us = esp_timer_get_time();
    size_t length=0;
    if(!pb_get_encoded_size(&length,telemetry_TelemetryEnvelopeV5_fields,&envelope)) {
        APP_LOG_ERROR("MQTT","Protobuf sizing failed");return false;
    }
    if(!length || length>payloadLimit()) {
        portENTER_CRITICAL(&lock_);++rejected_;portEXIT_CRITICAL(&lock_);
        APP_LOG_WARNING("MQTT","Queue validation failed; message rejected");return false;
    }
    // Frozen callbacks are deterministic. Encode directly into the PSRAM block
    // retained by the existing queue, never a 4096-byte loopTask local array.
    auto* bytes=static_cast<uint8_t*>(heap_caps_malloc(length,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    if(!bytes){allocationFailed(length,"psram_payload");return false;}
    auto stream = pb_ostream_from_buffer(bytes, length);
    if (!pb_encode(&stream, telemetry_TelemetryEnvelopeV5_fields, &envelope)) {
        heap_caps_free(bytes);
        APP_LOG_ERROR("MQTT", "Protobuf encoding failed: %s", PB_GET_ERROR(&stream));
        return false;
    }
    const uint64_t duration_us = esp_timer_get_time() - started_us;
    portENTER_CRITICAL(&lock_);
    serialization_us_ = duration_us; encoded_bytes_ = stream.bytes_written;
    portEXIT_CRITICAL(&lock_);
    led.telemetry_v5 = true;
    led.boot_id = envelope.boot_id; led.snapshot_id = envelope.snapshot_id;
    led.part_index = envelope.part_index; led.part_count = envelope.part_count;
    const auto& gps = envelope.gps;
    led.gnss_valid = led.gnss_valid && envelope.has_gps && gps.fix_valid && !gps.stale &&
        std::isfinite(gps.latitude) && std::isfinite(gps.longitude) &&
        gps.latitude >= -90 && gps.latitude <= 90 && gps.longitude >= -180 && gps.longitude <= 180 &&
        envelope.uptime_ms >= gps.fix_uptime_ms &&
        gps.age_ms <= gnss_config::GNSS_FIX_FRESHNESS_MS &&
        envelope.uptime_ms - gps.fix_uptime_ms <= gnss_config::GNSS_FIX_FRESHNESS_MS;
    return enqueueOwned(cfg.telemetry, bytes, stream.bytes_written, 0, false, envelope.uptime_ms, oldest_can_sample_ms, duration_us, led);
}
bool MqttPublisher::radio(const MqttConfig& cfg, const uint8_t* p, size_t n, uint64_t uptime) {
    return enqueue(cfg.radio, p, n, 1, false, uptime);
}
bool MqttPublisher::status(const MqttConfig& cfg, const char* text, uint64_t uptime) {
    return text && enqueue(cfg.status, reinterpret_cast<const uint8_t*>(text), strlen(text), 1, true, uptime);
}
bool MqttPublisher::peek(MqttMessage& out) const {
    portENTER_CRITICAL(&lock_);
    if (event_count_ && event_entries_[event_head_].length<=payload_limit_ && (event_streak_<2 || !count_)) {
        const auto& e=event_entries_[event_head_];
        snprintf(out.topic,sizeof(out.topic),"%s",event_topic_);
        out.led={};out.length=e.length;out.id=e.id;out.qos=0;out.retain=false;
        out.created_uptime_ms=e.uptime;out.oldest_can_sample_ms=UINT64_MAX;out.serialization_us=0;
        memcpy(out.payload,e.payload,e.length);event_pinned_id_=e.id;
        portEXIT_CRITICAL(&lock_);return true;
    }
    if (!count_) { portEXIT_CRITICAL(&lock_); return false; }
    const auto* p = &entries_[head_];
    snprintf(out.topic, sizeof(out.topic), "%s", p->topic);
    out.led = p->led;
    out.length = p->length; out.qos = p->qos; out.retain = p->retain;
    out.created_uptime_ms = p->uptime; out.id = p->id; out.oldest_can_sample_ms = p->oldest_can_sample_ms; out.serialization_us = p->serialization_us;
    memcpy(out.payload, p->payload, p->length);
    portEXIT_CRITICAL(&lock_); return true;
}
void MqttPublisher::acknowledge(uint64_t id, uint32_t) {
    uint8_t* payload = nullptr;
    portENTER_CRITICAL(&lock_);
    if(id & (1ULL<<63)) {
        if(event_count_ && event_entries_[event_head_].id==id) {
            payload=removeEvent(event_head_,SIZE_MAX,false);++event_confirmed_;event_streak_=std::min(2u,event_streak_+1);
            event_pinned_id_=0;
        }
        portEXIT_CRITICAL(&lock_);heap_caps_free(payload);return;
    }
    // DROP OLDEST may have removed the in-flight entry. Never remove its successor by mistake.
    if (count_ && entries_[head_].id == id) {
        event_streak_=0;
        auto& entry = entries_[head_]; payload = entry.payload;
        payload_bytes_ -= entry.length; psram_bytes_ -= entry.psram_bytes;
        entry = Entry{};
        head_ = (head_ + 1) % MqttConfig::queue_capacity; --count_;
    }
    assertInvariants();
    portEXIT_CRITICAL(&lock_); heap_caps_free(payload);

}
bool MqttPublisher::configureDrivingQueue(const DrivingQueueLimits& limits) {
    if(!limits.valid())return false;
    portENTER_CRITICAL(&lock_);
    if(event_count_){portEXIT_CRITICAL(&lock_);return false;}
    auto* old=event_entries_;event_entries_=nullptr;event_metadata_bytes_=0;event_limits_=limits;
    event_head_=event_tail_=SIZE_MAX;event_pinned_id_=0;
    portEXIT_CRITICAL(&lock_);heap_caps_free(old);return true;
}

bool MqttPublisher::prepareDrivingQueue() {
    portENTER_CRITICAL(&lock_);
    const bool ready=event_entries_!=nullptr;const auto capacity=event_limits_.packets;
    portEXIT_CRITICAL(&lock_);
    if(ready)return true;
    auto* entries=static_cast<EventEntry*>(heap_caps_malloc(capacity*sizeof(EventEntry),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    if(!entries)return false;
    for(size_t i=0;i<capacity;++i)new(entries+i) EventEntry;
    const auto allocated=heap_caps_get_allocated_size(entries);
    portENTER_CRITICAL(&lock_);
    if(!event_entries_ && capacity==event_limits_.packets){event_entries_=entries;event_metadata_bytes_=allocated;entries=nullptr;}
    const bool initialized=event_entries_!=nullptr;
    portEXIT_CRITICAL(&lock_);heap_caps_free(entries);return initialized;
}

uint8_t* MqttPublisher::removeEvent(size_t index,size_t previous,bool dropped) {
    auto& e=event_entries_[index];auto* payload=e.payload;
    if(previous==SIZE_MAX)event_head_=e.next;else event_entries_[previous].next=e.next;
    if(event_tail_==index)event_tail_=previous;
    --event_count_;event_bytes_-=e.length;event_allocated_-=e.allocated;
    if(dropped){++event_dropped_;if(e.summary)++event_summary_dropped_;else ++event_evidence_dropped_;}
    e=EventEntry{};return payload;
}

bool MqttPublisher::drivingWritable(bool summary,size_t allocated_bound) const {
    portENTER_CRITICAL(&lock_);
    const size_t packets=event_limits_.packets-(summary?0:event_limits_.reserved_summary_packets);
    const size_t bytes=event_limits_.bytes-(summary?0:event_limits_.reserved_summary_bytes);
    const size_t worst=allocated_bound;
    bool room=event_count_<packets && bytes>=worst && event_allocated_<=bytes-worst;
    if(summary && !room)for(size_t i=event_head_;i!=SIZE_MAX;i=event_entries_[i].next)
        if(!event_entries_[i].summary && event_entries_[i].id!=event_pinned_id_){room=true;break;}
    portEXIT_CRITICAL(&lock_);return room;
}

bool MqttPublisher::drivingAdmits(size_t packets,size_t allocated_bytes) const {
    portENTER_CRITICAL(&lock_);
    const size_t max_packets=event_limits_.packets-event_limits_.reserved_summary_packets;
    const size_t max_bytes=event_limits_.bytes-event_limits_.reserved_summary_bytes;
    const bool room=packets<=max_packets && event_count_<=max_packets-packets &&
        allocated_bytes<=max_bytes && event_allocated_<=max_bytes-allocated_bytes;
    portEXIT_CRITICAL(&lock_);return room;
}

bool MqttPublisher::drivingEvent(const char* topic,const uint8_t* data,size_t n,uint64_t token,uint64_t uptime,bool summary) {
    // Admission never depends on MQTT/LTE state or the temporary negotiated limit.
    if(!topic || !*topic || strlen(topic)>=MqttConfig::topic_capacity || !data || !n ||
        n>DrivingQueueLimits::payload_capacity || !token)return false;
    if(!prepareDrivingQueue()) {
        portENTER_CRITICAL(&lock_);++event_alloc_failures_;++event_dropped_;
        if(summary)++event_summary_dropped_;else ++event_evidence_dropped_;
        portEXIT_CRITICAL(&lock_);return false;
    }
    auto* payload=static_cast<uint8_t*>(heap_caps_malloc(n,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    if(!payload) {
        portENTER_CRITICAL(&lock_);++event_alloc_failures_;++event_dropped_;
        if(summary)++event_summary_dropped_;else ++event_evidence_dropped_;
        portEXIT_CRITICAL(&lock_);return false;
    }
    memcpy(payload,data,n);const auto allocated=heap_caps_get_allocated_size(payload);
    for(;;) {
        portENTER_CRITICAL(&lock_);
        if(!event_entries_) {
            portEXIT_CRITICAL(&lock_);
            if(prepareDrivingQueue())continue;
            portENTER_CRITICAL(&lock_);++event_alloc_failures_;++event_dropped_;
            if(summary)++event_summary_dropped_;else ++event_evidence_dropped_;
            portEXIT_CRITICAL(&lock_);heap_caps_free(payload);return false;
        }
        const size_t max_packets=event_limits_.packets-(summary?0:event_limits_.reserved_summary_packets);
        const size_t max_bytes=event_limits_.bytes-(summary?0:event_limits_.reserved_summary_bytes);
        const bool topic_ok=!event_count_ || !strcmp(topic,event_topic_);
        if(topic_ok && event_count_<max_packets && allocated<=max_bytes && event_allocated_<=max_bytes-allocated) {
            size_t index=0;while(index<event_limits_.packets && event_entries_[index].payload)++index;
            assert(index<event_limits_.packets);
            auto& e=event_entries_[index];e.payload=payload;e.length=n;e.allocated=allocated;e.uptime=uptime;
            e.summary=summary;e.id=(1ULL<<63)|++event_sequence_;e.next=SIZE_MAX;
            if(event_tail_!=SIZE_MAX)event_entries_[event_tail_].next=index;else event_head_=index;
            event_tail_=index;++event_count_;event_bytes_+=n;event_allocated_+=allocated;++event_enqueued_;
            event_packet_high_=std::max(event_packet_high_,event_count_);event_byte_high_=std::max(event_byte_high_,event_allocated_);
            snprintf(event_topic_,sizeof(event_topic_),"%s",topic);
            portEXIT_CRITICAL(&lock_);return true;
        }
        // Summary admission may evict evidence, never another summary or a packet in flight.
        size_t previous=SIZE_MAX,index=event_head_;
        if(summary && topic_ok)while(index!=SIZE_MAX && (event_entries_[index].summary || event_entries_[index].id==event_pinned_id_)) {
            previous=index;index=event_entries_[index].next;
        }
        else index=SIZE_MAX;
        if(index!=SIZE_MAX && allocated<=max_bytes) {
            auto* evicted=removeEvent(index,previous,true);
            portEXIT_CRITICAL(&lock_);heap_caps_free(evicted);continue;
        }
        ++event_dropped_;if(summary)++event_summary_dropped_;else ++event_evidence_dropped_;
        portEXIT_CRITICAL(&lock_);heap_caps_free(payload);return false;
    }
}
MqttQueueMetrics MqttPublisher::metrics() const {
    portENTER_CRITICAL(&lock_); MqttQueueMetrics m;
    m.serialization_us = serialization_us_; m.encoded_bytes = encoded_bytes_;
    m.size = count_; m.dropped = dropped_; m.rejected = rejected_;
    m.payload_bytes = payload_bytes_; m.psram_bytes = psram_bytes_; m.alloc_failures = alloc_failures_;
    m.oldest_id = count_ ? entries_[head_].id : 0; m.last_enqueued_id = sequence_;
    m.event_failures = event_failures_; m.event_confirmed = event_confirmed_;
    m.event_enqueued = event_enqueued_; m.event_pending = event_count_!=0;
    m.event_packets=event_count_;m.event_payload_bytes=event_bytes_;m.event_psram_bytes=event_allocated_;
    m.event_packet_high=event_packet_high_;m.event_byte_high=event_byte_high_;m.event_metadata_bytes=event_metadata_bytes_;
    m.event_dropped=event_dropped_;m.event_evidence_dropped=event_evidence_dropped_;m.event_summary_dropped=event_summary_dropped_;
    m.event_alloc_failures=event_alloc_failures_;
    portEXIT_CRITICAL(&lock_); return m;
}

void MqttPublisher::failed(const MqttMessage& message) {
    if (message.id & (1ULL << 63)) {
        portENTER_CRITICAL(&lock_); ++event_failures_; portEXIT_CRITICAL(&lock_);
        return;
    }
    if (!message.led.telemetry_v5) return;
    tracking_ = message.led; tracking_failed_ = true; next_part_ = 0;
}
void MqttPublisher::confirmed(const MqttMessage& message, uint32_t now) {
    if (message.id & (1ULL << 63)) { // Driving Events packet (final CMQTTPUB success).
        StatusLedService::instance().notifyDrivingPublishSuccess(now);
        return;
    }
    const auto& meta = message.led;
    if (!meta.telemetry_v5 || !meta.part_count || meta.part_index >= meta.part_count ||
        message.id <= last_confirmed_id_) return;
    last_confirmed_id_ = message.id;
    portENTER_CRITICAL(&lock_);
    const bool retained = count_ && entries_[head_].id == message.id;
    portEXIT_CRITICAL(&lock_);
    if (!retained) { failed(message); return; } // Even a dropped in-flight part cannot complete an epoch.
    const bool same = tracking_.boot_id == meta.boot_id && tracking_.snapshot_id == meta.snapshot_id;
    if (!same) {
        tracking_ = meta; next_part_ = 0; tracking_failed_ = meta.part_index != 0;
    }
    if (tracking_failed_) return;
    if (meta.part_index != next_part_ || meta.part_count != tracking_.part_count ||
        meta.can_valid != tracking_.can_valid || meta.gnss_valid != tracking_.gnss_valid) {
        tracking_failed_ = true; return;
    }
    if (++next_part_ == meta.part_count) {
        tracking_failed_ = true; // Duplicate/late callbacks cannot flash twice.
        StatusLedService::instance().notifyPublishSuccess(now, meta.can_valid, meta.gnss_valid);
    }
}
void MqttPublisher::notifyPublishFailure(uint32_t now_ms) {
    StatusLedService::instance().notifyPublishFailure(now_ms);
}

size_t MqttPublisher::payloadLimit() const {
    portENTER_CRITICAL(&lock_); const auto limit = payload_limit_; portEXIT_CRITICAL(&lock_); return limit;
}
void MqttPublisher::setPayloadLimit(size_t limit) {
    portENTER_CRITICAL(&lock_);
    payload_limit_ = limit < MqttConfig::payload_capacity ? limit : MqttConfig::payload_capacity;
    portEXIT_CRITICAL(&lock_);
}
bool MqttPublisher::discardOversize(uint64_t id) {
    uint8_t* payload = nullptr;
    portENTER_CRITICAL(&lock_);
    if (count_ && entries_[head_].id == id) {
        auto& e = entries_[head_]; payload = e.payload;
        payload_bytes_ -= e.length; psram_bytes_ -= e.psram_bytes;
        e = Entry{}; head_ = (head_ + 1) % MqttConfig::queue_capacity;
        --count_; ++dropped_; ++rejected_;
    }
    const bool discarded = payload != nullptr;
    assertInvariants(); portEXIT_CRITICAL(&lock_); heap_caps_free(payload);
    return discarded;
}
