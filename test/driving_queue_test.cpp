#include "mqtt_publisher.h"
#include "esp_heap_caps.h"
#include <cassert>
#include <cstring>
#include <cstdio>
#include <thread>

static const char* topic="wavecar/v1/devices/test/driving/maneuvers";
// Driving v3 asks whether a whole maneuver (summary + trace chunks) fits before sending it.
static void admission(){
    MqttPublisher q;DrivingQueueLimits l;l.packets=6;l.bytes=6*1104;l.reserved_summary_packets=1;l.reserved_summary_bytes=1104;
    assert(q.configureDrivingQueue(l));
    assert(q.drivingAdmits(5,5*1104) && !q.drivingAdmits(6,1104) && !q.drivingAdmits(1,5*1104+1));
    uint8_t data[1000]{};
    assert(q.drivingEvent(topic,data,sizeof(data),1,0,true));
    assert(q.drivingEvent(topic,data,sizeof(data),2,0));
    assert(q.drivingAdmits(3,3*1104) && !q.drivingAdmits(4,1104)); // 2 queued of 5 evidence slots
    MqttMessage m;while(q.peek(m))q.acknowledge(m.id);
    assert(q.drivingAdmits(5,1104));
}
static void saturation(){
    MqttPublisher q;DrivingQueueLimits limits;
    limits.packets=4;limits.bytes=4096;limits.reserved_summary_packets=1;limits.reserved_summary_bytes=1104;
    assert(q.configureDrivingQueue(limits));
    uint8_t data[64]{};
    for(unsigned i=0;i<3;++i){data[0]=i;assert(q.drivingEvent(topic,data,sizeof(data),i+1,10));}
    assert(!q.drivingEvent(topic,data,sizeof(data),4,10));
    MqttMessage in;assert(q.peek(in)&&in.payload[0]==0);const auto pinned=in.id;
    data[0]=10;assert(q.drivingEvent(topic,data,sizeof(data),10,10,true));
    data[0]=11;assert(q.drivingEvent(topic,data,sizeof(data),11,10,true)); // Evict evidence 1, preserve in-flight 0.
    data[0]=12;assert(q.drivingEvent(topic,data,sizeof(data),12,10,true)); // Evict evidence 2.
    assert(!q.drivingEvent(topic,data,sizeof(data),13,10,true)); // Only summaries and pinned evidence remain.
    assert(q.peek(in)&&in.id==pinned && in.payload[0]==0);
    auto metrics=q.metrics();assert(metrics.event_packets==4 && metrics.event_packet_high==4);
    assert(metrics.event_evidence_dropped==3 && metrics.event_summary_dropped==1 && metrics.event_dropped==4);
    q.acknowledge(pinned);
    for(unsigned i=10;i<13;++i){assert(q.peek(in));assert(in.payload[0]==i && in.qos==0);q.acknowledge(in.id);}
    assert(!q.peek(in));assert(q.metrics().event_psram_bytes==0);
    assert(metrics.event_metadata_bytes>0);
}
static void bytesAndFailures(){
    MqttPublisher q;DrivingQueueLimits l;l.packets=20;l.bytes=2208;l.reserved_summary_packets=1;l.reserved_summary_bytes=1104;
    assert(q.configureDrivingQueue(l));uint8_t data[1100]{};
    assert(q.drivingEvent(topic,data,sizeof(data),1,0));
    assert(!q.drivingEvent(topic,data,sizeof(data),2,0)); // Byte bound, not packet bound.
    assert(q.drivingEvent(topic,data,sizeof(data),3,0,true));
    assert(q.metrics().event_psram_bytes==2208 && q.metrics().event_byte_high==2208);
    assert(q.drivingEvent(topic,data,sizeof(data),4,0,true)); // Evict non-pinned evidence.
    assert(q.metrics().event_packets==2 && q.metrics().event_evidence_dropped==2);
    assert(!q.configureDrivingQueue(l));
    MqttMessage m;while(q.peek(m))q.acknowledge(m.id);
    auto invalid=l;invalid.packets=0;assert(!q.configureDrivingQueue(invalid));
    host_heap::failNext(MALLOC_CAP_SPIRAM);assert(!q.drivingEvent(topic,data,8,5,0,true));
    assert(q.metrics().event_alloc_failures==1 && q.metrics().event_packets==0);
    assert(q.drivingEvent(topic,data,8,6,0,true));
    MqttPublisher first;host_heap::failNext(MALLOC_CAP_SPIRAM);assert(!first.drivingEvent(topic,data,8,1,0));
    assert(first.metrics().event_alloc_failures==1);assert(first.drivingEvent(topic,data,8,2,0));
}
static void concurrent(){
    MqttPublisher q;uint8_t bytes[32]{};
    std::thread producer([&]{for(unsigned i=1;i<=2000;++i)q.drivingEvent(topic,bytes,sizeof(bytes),i,i,i%10==0);});
    std::thread consumer([&]{for(unsigned i=0;i<3000;++i){MqttMessage m;if(q.peek(m)){assert(m.qos==0);q.acknowledge(m.id);}}});
    std::thread configuration([&]{for(unsigned i=0;i<300;++i)q.configureDrivingQueue(DrivingQueueLimits{});});
    producer.join();consumer.join();configuration.join();auto metrics=q.metrics();
    assert(metrics.event_packets<=512 && metrics.event_psram_bytes<=512*1024);
    MqttMessage m;while(q.peek(m))q.acknowledge(m.id);
    assert(q.metrics().event_packets==0 && q.metrics().event_psram_bytes==0);
}
int main(){saturation();bytesAndFailures();concurrent();admission();assert(host_heap::liveBlocks(MALLOC_CAP_SPIRAM)==0);
    puts("Driving RAM queue: byte/packet limits, reserved summaries, pinned eviction, FIFO, allocation failure, concurrency and cleanup passed");}
