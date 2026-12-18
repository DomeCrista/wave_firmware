#include "telemetry_gnss.h"

template<typename Envelope>
static void captureGnssImpl(Envelope& envelope, const GnssSnapshot& fix,
                 uint64_t now, uint32_t fresh_threshold_ms) {
    envelope.has_gps = true;
    auto& gps = envelope.gps;
    gps = telemetry_GpsData_init_zero;
    gps.fix_valid = fix.has_fix;
    if (!fix.has_fix) return;
    gps.latitude = static_cast<float>(fix.latitude);
    gps.longitude = static_cast<float>(fix.longitude);
    gps.altitude_valid = fix.altitude_valid;
    gps.speed_valid = fix.speed_valid;
    gps.course_valid = fix.course_valid;
    gps.fix_mode_valid = fix.fix_mode_valid;
    gps.sats_gps_valid = fix.gps_satellites_valid;
    gps.sats_glo_valid = fix.glonass_satellites_valid;
    gps.sats_gal_valid = fix.galileo_satellites_valid;
    gps.sats_bd_valid = fix.beidou_satellites_valid;
    gps.sats_total_valid = fix.total_satellites_valid;
    gps.pdop_valid = fix.pdop_valid; gps.hdop_valid = fix.hdop_valid; gps.vdop_valid = fix.vdop_valid;
    if (fix.fix_mode_valid) gps.fix_mode = fix.fix_mode;
    if (fix.gps_satellites_valid) gps.sats_gps = fix.gps_satellites;
    if (fix.glonass_satellites_valid) gps.sats_glo = fix.glonass_satellites;
    if (fix.galileo_satellites_valid) gps.sats_gal = fix.galileo_satellites;
    if (fix.beidou_satellites_valid) gps.sats_bd = fix.beidou_satellites;
    if (fix.total_satellites_valid) gps.sats_total = fix.total_satellites;
    if (fix.pdop_valid) gps.pdop = fix.pdop;
    if (fix.hdop_valid) gps.hdop = fix.hdop;
    if (fix.vdop_valid) gps.vdop = fix.vdop;
    if (fix.altitude_valid) gps.altitude_m = fix.altitude_m;
    if (fix.speed_valid) gps.speed_kmh = fix.speed_knots * 1.852f; // CGPSINFO reports knots.
    if (fix.course_valid) gps.course_deg = fix.course_deg;
    gps.utc_valid = fix.utc_valid;
    gps.fix_utc_timestamp_ms = fix.utc_valid ? fix.fix_utc_timestamp_ms : 0;
    gps.fix_uptime_ms = fix.fix_uptime_ms;
    gps.received_uptime_ms = fix.received_uptime_ms;
    gps.age_ms = GnssService::age(fix, now);
    gps.stale = gps.age_ms > fresh_threshold_ms;
}

void captureGnss(telemetry_TelemetryEnvelopeV4& e, const GnssSnapshot& fix, uint64_t now, uint32_t threshold) {
    captureGnssImpl(e, fix, now, threshold);
}
void captureGnss(telemetry_TelemetryEnvelopeV5& e, const GnssSnapshot& fix, uint64_t now, uint32_t threshold) {
    captureGnssImpl(e, fix, now, threshold);
}
