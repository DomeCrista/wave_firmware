#pragma once
#include "telemetry.pb.h"
#include "pb_encode.h"
#include "pb_decode.h"
#include "pb_common.h"
#include <vector>
#include <cassert>
#include <cstring>
struct DecodedV5 {
    telemetry_TelemetryEnvelopeV5 envelope = telemetry_TelemetryEnvelopeV5_init_zero;
    std::vector<telemetry_RawCanFrameV5> frames;
};
inline bool hostDecodeCan(pb_istream_t* in, const pb_field_t*, void** arg) {
    auto& frames = *static_cast<std::vector<telemetry_RawCanFrameV5>*>(*arg);
    telemetry_RawCanFrameV5 frame = telemetry_RawCanFrameV5_init_zero;
    if (!pb_decode(in, telemetry_RawCanFrameV5_fields, &frame)) return false;
    frames.push_back(frame); return true;
}
inline bool hostEncodeCan(pb_ostream_t* out, const pb_field_t* field, void* const* arg) {
    const auto& frames = *static_cast<const std::vector<telemetry_RawCanFrameV5>*>(*arg);
    for (const auto& frame : frames)
        if (!pb_encode_tag_for_field(out, field) || !pb_encode_submessage(out, telemetry_RawCanFrameV5_fields, &frame)) return false;
    return true;
}
inline DecodedV5 decodeV5(const uint8_t* bytes, size_t length) {
    DecodedV5 decoded;
    decoded.envelope.raw_frames.funcs.decode = hostDecodeCan;
    decoded.envelope.raw_frames.arg = &decoded.frames;
    auto stream = pb_istream_from_buffer(bytes, length);
    assert(pb_decode(&stream, telemetry_TelemetryEnvelopeV5_fields, &decoded.envelope));
    decoded.envelope.raw_frames = pb_callback_t{}; return decoded;
}
// Maximize scalar encoded widths and presence, using the real nanopb descriptors.
// Enum values are restored to legal maxima by maxMetadata below.
inline void maxFields(const pb_msgdesc_t* descriptor, void* message) {
    pb_field_iter_t field;
    if (!pb_field_iter_begin(&field, descriptor, message)) return;
    do {
        if (PB_ATYPE(field.type) != PB_ATYPE_STATIC) continue;
        if (PB_HTYPE(field.type) == PB_HTYPE_OPTIONAL && field.pSize) *static_cast<bool*>(field.pSize) = true;
        const auto type = PB_LTYPE(field.type);
        if (type == PB_LTYPE_BOOL) *static_cast<bool*>(field.pData) = true;
        else if (type == PB_LTYPE_SUBMESSAGE) maxFields(field.submsg_desc, field.pData);
        else if (type == PB_LTYPE_STRING) { memset(field.pData, 'f', field.data_size - 1); static_cast<char*>(field.pData)[field.data_size - 1] = 0; }
        else if (type == PB_LTYPE_FIXED32) { const float value = 1.0f; memcpy(field.pData, &value, 4); }
        else if (type == PB_LTYPE_SVARINT) { const int32_t value = INT32_MIN; memcpy(field.pData, &value, 4); }
        else memset(field.pData, 0xFF, field.data_size);
    } while (pb_field_iter_next(&field));
}
inline telemetry_TelemetryEnvelopeV5 maxMetadata() {
    telemetry_TelemetryEnvelopeV5 e = telemetry_TelemetryEnvelopeV5_init_zero;
    maxFields(telemetry_TelemetryEnvelopeV5_fields, &e);
    e.schema_version = 5;
    e.network_health.state = telemetry_NetworkState_NETWORK_STATE_WAIT;
    e.battery.read_status = telemetry_BatteryReadStatus_BATTERY_READ_INVALID;
    auto& m = e.mobile_network;
    m.power.relation = mobile_PowerRelation_AT_LEAST;
    m.connection.technology = mobile_Technology_FOUR_G;
    m.power.observation.attempt_status = m.connection.observation.attempt_status = mobile_QueryStatus_UNSUPPORTED;
    m.power.observation.absence_reason = m.connection.observation.absence_reason = mobile_AbsenceReason_NO_SERVICE;
    return e;
}
