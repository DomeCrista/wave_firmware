#pragma once
#include "device_health.pb.h"
#include "mobile_network_cache.h"

// SIM7670G supply/temperature. Written only by ModemTask; copied with ModemSnapshot.
// Verified on hardware: "+CBC: 4.248V" and "+CPMUTEMP: 31" (see docs/project-context/API_REFERENCE.md).
inline health_ModemHealth initialModemHealth() {
    health_ModemHealth v = health_ModemHealth_init_zero;
    v.has_supply = v.has_temperature = true;
    v.supply.absence_reason = v.temperature.absence_reason = mobile_AbsenceReason_NEVER_OBSERVED;
    return v;
}
inline void invalidateModemHealth(health_ModemHealth& v, uint64_t now) {
    for (auto* o : {&v.supply, &v.temperature}) {
        if (o->has_attempt) mobileAttempt(*o, mobile_QueryStatus_LINK_LOST, now);
        o->invalidated = o->has_observation;
    }
}
// "+CBC: 4.248V" -> millivolts (plausible window 2000..6000 mV).
inline void observeCbc(health_ModemHealth& h, const char* response, mobile_QueryStatus result, uint64_t now) {
    mobileAttempt(h.supply, result, now);
    if (result != mobile_QueryStatus_OK) return;
    const char* p = response;
    if (strncmp(p, "+CBC:", 5)) { h.supply.attempt_status = mobile_QueryStatus_INVALID_RESPONSE; return; }
    p += 5; while (*p == ' ') ++p;
    uint32_t volts = 0, frac = 0, digits = 0;
    bool ok = *p >= '0' && *p <= '9';
    for (; *p >= '0' && *p <= '9'; ++p) { volts = volts * 10 + static_cast<uint32_t>(*p - '0'); if (volts > 99) { ok = false; break; } }
    if (ok && *p == '.') {
        for (++p; *p >= '0' && *p <= '9' && digits < 3; ++p, ++digits) frac = frac * 10 + static_cast<uint32_t>(*p - '0');
        for (uint32_t d = digits; d < 3; ++d) frac *= 10;
        ok = digits > 0;
    }
    if (ok && (*p == 'V' || *p == 'v')) ++p;
    while (*p == ' ') ++p;
    const uint32_t mv = volts * 1000 + frac;
    if (!ok || *p || mv < 2000 || mv > 6000) { h.supply.attempt_status = mobile_QueryStatus_INVALID_RESPONSE; return; }
    h.has_supply_mv = true; h.supply_mv = mv;
    mobileObserved(h.supply, now, mobile_AbsenceReason_AVAILABLE);
}
// "+CPMUTEMP: 31" -> degC (plausible window -40..125).
inline void observeCpmutemp(health_ModemHealth& h, const char* response, mobile_QueryStatus result, uint64_t now) {
    mobileAttempt(h.temperature, result, now);
    if (result != mobile_QueryStatus_OK) return;
    if (strncmp(response, "+CPMUTEMP:", 10)) { h.temperature.attempt_status = mobile_QueryStatus_INVALID_RESPONSE; return; }
    const char* p = response + 10; while (*p == ' ') ++p;
    bool neg = *p == '-'; if (neg) ++p;
    int32_t value = 0; bool ok = *p >= '0' && *p <= '9';
    for (; *p >= '0' && *p <= '9'; ++p) { value = value * 10 + (*p - '0'); if (value > 999) { ok = false; break; } }
    while (*p == ' ') ++p;
    if (neg) value = -value;
    if (!ok || *p || value < -40 || value > 125) { h.temperature.attempt_status = mobile_QueryStatus_INVALID_RESPONSE; return; }
    h.has_temperature_c = true; h.temperature_c = value;
    mobileObserved(h.temperature, now, mobile_AbsenceReason_AVAILABLE);
}
