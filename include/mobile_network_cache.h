#pragma once
#include "mobile_network.pb.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <climits>
#include <initializer_list>
#include <cerrno>

inline bool mobileUnsigned(const char* first, const char* last, uint32_t& value) {
    while (first != last && *first == ' ') ++first;
    if (first == last || *first < '0' || *first > '9') return false;
    errno = 0; char* end = nullptr;
    const unsigned long raw = strtoul(first, &end, 10);
    if (errno == ERANGE || raw > UINT32_MAX) return false;
    while (end != last && *end == ' ') ++end;
    if (end != last) return false;
    value = static_cast<uint32_t>(raw); return true;
}

// Written only by ModemTask; copied with ModemSnapshot under the manager lock.
inline mobile_MobileNetworkData initialMobileNetwork() {
    mobile_MobileNetworkData v = mobile_MobileNetworkData_init_zero;
    v.schema_version = 2;
    v.has_power = v.has_connection = true;
    v.power.has_observation = v.connection.has_observation = true;
    v.power.observation.absence_reason = v.connection.observation.absence_reason = mobile_AbsenceReason_NEVER_OBSERVED;
    return v;
}
inline void mobileAttempt(mobile_Observation& o, mobile_QueryStatus result, uint64_t now) {
    o.has_attempt = true; o.attempt_uptime_ms = now; o.attempt_status = result;
}
inline void mobileObserved(mobile_Observation& o, uint64_t now, mobile_AbsenceReason absence) {
    mobileAttempt(o, mobile_QueryStatus_OK, now);
    o.has_observation = true; o.observed_uptime_ms = now;
    o.absence_reason = absence; o.invalidated = false;
}
inline void invalidateMobile(mobile_MobileNetworkData& v, uint64_t now, bool no_service = false) {
    for (auto* o : {&v.power.observation, &v.connection.observation}) {
        // A loss is an attempt outcome only if a query has actually been sent.
        if (o->has_attempt) mobileAttempt(*o, mobile_QueryStatus_LINK_LOST, now);
        o->invalidated = o->has_observation;
        if (no_service) o->absence_reason = mobile_AbsenceReason_NO_SERVICE;
    }
}
inline mobile_Technology mobileTechnology(uint32_t act) {
    // SIM767XX AT manual V1.01, section 4.2.2, p49 (link in docs/mobile_network.md).
    switch (act) {
    case 0: case 1: case 3: return mobile_Technology_TWO_G;
    case 2: case 4: case 5: case 6: case 8: return mobile_Technology_THREE_G;
    case 7: return mobile_Technology_FOUR_G;
    default: return mobile_Technology_UNKNOWN;
    }
}
inline void observeCsq(mobile_ReceivedPower& p, const char* response, mobile_QueryStatus result, uint64_t now) {
    mobileAttempt(p.observation, result, now);
    if (result != mobile_QueryStatus_OK) return;
    uint32_t csq = 0, ber = 0;
    const char* comma = strchr(response, ',');
    if (strncmp(response, "+CSQ:", 5) || !comma ||
        !mobileUnsigned(response + 5, comma, csq) ||
        !mobileUnsigned(comma + 1, response + strlen(response), ber) ||
        !(csq <= 31 || csq == 99) || !(ber <= 7 || ber == 99)) {
        p.observation.attempt_status = mobile_QueryStatus_INVALID_RESPONSE; return;
    }
    p.has_csq_code = true; p.csq_code = csq;
    p.has_rssi_dbm = csq != 99;
    p.rssi_dbm = csq == 99 ? 0 : -113 + 2 * static_cast<int32_t>(csq);
    p.relation = csq == 0 ? mobile_PowerRelation_AT_MOST : csq == 31 ? mobile_PowerRelation_AT_LEAST : mobile_PowerRelation_EXACT;
    mobileObserved(p.observation, now, csq == 99 ? mobile_AbsenceReason_UNKNOWN_VALUE : mobile_AbsenceReason_AVAILABLE);
}
inline void observeCops(mobile_ConnectionTechnology& c, const char* response, mobile_QueryStatus result, uint64_t now) {
    mobileAttempt(c.observation, result, now);
    if (result != mobile_QueryStatus_OK) return;
    // Tokenize only commas outside the quoted operator name (which may contain commas).
    const char* fields[4]{}; const char* ends[4]{};
    if (strncmp(response, "+COPS:", 6)) { c.observation.attempt_status = mobile_QueryStatus_INVALID_RESPONSE; return; }
    unsigned count = 0; bool quoted = false;
    const char* start = response + 6;
    for (const char* s = start;; ++s) {
        if (*s == '"') quoted = !quoted;
        if ((!quoted && *s == ',') || !*s) {
            if (count == 4 || quoted) { c.observation.attempt_status = mobile_QueryStatus_INVALID_RESPONSE; return; }
            fields[count] = start; ends[count++] = s; start = s + 1;
        }
        if (!*s) break;
    }
    uint32_t mode = 0, format = 0;
    if (!mobileUnsigned(fields[0], ends[0], mode) || mode > 4 || count == 2 ||
        (count >= 3 && (!mobileUnsigned(fields[1], ends[1], format) || format > 2 || fields[2] == ends[2]))) {
        c.observation.attempt_status = mobile_QueryStatus_INVALID_RESPONSE; return;
    }
    uint32_t act = 0;
    if (count == 4) {
        if (!mobileUnsigned(fields[3], ends[3], act)) {
            c.observation.attempt_status = mobile_QueryStatus_INVALID_RESPONSE; return;
        }
    }
    c.has_cops_act = count == 4; c.cops_act = act;
    c.technology = c.has_cops_act ? mobileTechnology(act) : mobile_Technology_UNKNOWN;
    mobileObserved(c.observation, now, !c.has_cops_act ? mobile_AbsenceReason_NOT_REPORTED :
        c.technology == mobile_Technology_UNKNOWN ? mobile_AbsenceReason_UNKNOWN_VALUE : mobile_AbsenceReason_AVAILABLE);
}
