#include "driving/outbox.h"
#include <algorithm>

namespace driving {

SendResult Outbox::sendManeuver(const Maneuver& m, const TickHistory& history, PacketSink& sink) {
    SendResult r;
    const size_t capacity = std::min(capacity_, sizeof(bytes_));
    if (!planTrace(m, history, config_, capacity, packet_, plan_)) {
        r.encode_failed = true;
        static const TracePlan empty;
        plan_ = empty;
    }
    size_t length = 0;
    // Size of the summary as it would be sent with the trace.
    PacketHeader probe = header_;
    if (!encodeSummary(m, plan_, false, config_, probe, packet_, bytes_, capacity, length)) {
        r.encode_failed = true;
        return r;
    }
    size_t bytes = allocationBound(length);
    for (unsigned i = 0; i < plan_.chunk_count; ++i) bytes += allocationBound(plan_.bytes[i]);
    r.trace_dropped = plan_.chunk_count && !sink.admits(plan_.chunk_count + 1, bytes);
    if (!encodeSummary(m, plan_, r.trace_dropped, config_, header_, packet_, bytes_, capacity, length)) {
        r.encode_failed = true;
        return r;
    }
    r.summary_sent = sink.send(bytes_, length, true);
    if (!r.summary_sent || r.trace_dropped) return r;
    for (unsigned i = 0; i < plan_.chunk_count; ++i) {
        if (!encodeChunk(m, history, plan_, i, header_, packet_, bytes_, capacity, length)) {
            r.encode_failed = r.trace_incomplete = true;
            break;
        }
        if (!sink.send(bytes_, length, false)) { r.trace_incomplete = true; break; }
        ++r.chunks_sent;
    }
    return r;
}

bool Outbox::sendHealth(const HealthData& data, PacketSink& sink, bool& encode_failed) {
    size_t length = 0;
    const size_t capacity = std::min(capacity_, sizeof(bytes_));
    encode_failed = !encodeHealth(data, config_, header_, packet_, bytes_, capacity, length);
    return !encode_failed && sink.send(bytes_, length, true);
}

}
