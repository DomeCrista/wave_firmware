#include "gnss_service.h"
#include "gnss_time.h"
#include "telemetry_gnss.h"
#include "pb_encode.h"
#include "pb_decode.h"
#include "app_log.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>
#include <atomic>
#include <initializer_list>
#include <string>

namespace { unsigned searching_logs = 0, transition_logs = 0, raw_extended_logs = 0; }
void testLogMessage(const char* tag, const char* format) {
    if (std::strcmp(tag, "GNSS")) return;
    if (std::strstr(format, "Ancora in ricerca")) ++searching_logs;
    if (std::strstr(format, "->")) ++transition_logs;
    if (std::strstr(format, "Prima risposta CGNSSINFO")) ++raw_extended_logs;
}

namespace {
GnssConfig testPollConfig() { GnssConfig c; c.poll_ms = 1000; return c; }
GnssConfig legacyConfig() { auto c = testPollConfig(); c.prefer_cgnssinfo = false; return c; }
const char* first = "+CGPSINFO: 4057.6628,N,01655.1249,E,131026,152708.000,216.5,0.14,0.00";
const char* second = "+CGPSINFO: 4057.6628,N,01655.1249,E,131026,152709.000,216.5,0.14,0.00";
void on(GnssService& s) {
    s.start(); assert(s.next(0, true, true) == GnssAction::power_query);
    s.complete(GnssAction::power_query, true, "+CGNSSPWR: 1", 0);
}
void query(GnssService& s, const char* line, uint64_t now, bool success = true) {
    assert(s.next(now, true, true) == GnssAction::position);
    s.complete(GnssAction::position, success, line, now);
}
void powerTests() {
    for (bool already_on : {false, true}) {
        GnssService s(legacyConfig()); s.start();
        assert(s.next(0, false, true) == GnssAction::none);
        assert(!s.snapshot().has_fix);
        assert(s.next(0, true, false) == GnssAction::none);
        assert(s.next(0, true, true) == GnssAction::power_query);
        s.complete(GnssAction::power_query, true, already_on ? "+CGNSSPWR: 1" : "+CGNSSPWR: 0", 0);
        if (!already_on) {
            assert(s.metrics(0).gnss_power_state == GnssPowerState::OFF);
            assert(s.metrics(0).gnss_state == GnssState::OFF);
            assert(s.next(0, true, true) == GnssAction::power_on);
            assert(s.metrics(0).gnss_power_state == GnssPowerState::STARTING);
            assert(s.metrics(0).gnss_state == GnssState::STARTING);
            s.complete(GnssAction::power_on, true, "", 0);
        }
        assert(s.metrics(0).gnss_power_state == GnssPowerState::ON);
        assert(s.metrics(0).gnss_state == GnssState::SEARCHING);
        assert(s.next(0, true, true) == GnssAction::position);
    }
    // ERROR and timeout both have success=false; QCRDY is explicitly indeterminate.
    for (auto action : {GnssAction::power_query, GnssAction::power_on, GnssAction::position}) {
        for (unsigned failure = 0; failure < 3; ++failure) {
            GnssService s(legacyConfig()); on(s); query(s, first, 10);
            if (action != GnssAction::position) s.suspend();
            if (action == GnssAction::power_on) {
                assert(s.next(1000, true, true) == GnssAction::power_query);
                s.complete(GnssAction::power_query, true, "+CGNSSPWR: 0", 1000);
                assert(s.next(1000, true, true) == GnssAction::power_on);
            } else assert(s.next(1010, true, true) == action);
            s.complete(action, false, failure == 0 ? "ERROR" : "", 1010, failure == 2);
            assert(s.snapshot().has_fix && s.snapshot().fix_uptime_ms == 10);
            if (failure == 2) {
                assert(s.next(1020, false, true) == GnssAction::none);
                assert(s.next(1030, true, true) == GnssAction::power_query);
            } else {
                assert(s.next(1500, true, true) == GnssAction::none);
                assert(s.next(2010, true, true) == (action == GnssAction::position ? action : GnssAction::power_query));
            }
        }
    }
    GnssService s(legacyConfig()); on(s);
    query(s, "", 0, false); query(s, "", 1000, false); query(s, "", 3000, false);
    assert(s.next(7999, true, true) == GnssAction::none);
    assert(s.next(8000, true, true) == GnssAction::power_query);
    s.complete(GnssAction::power_query, true, "+CGNSSPWR: 1", 8000);
    assert(s.next(8000, true, true) == GnssAction::position); // No power cycle.
}
void parserTests() {
    GnssSnapshot f; bool errors;
    assert(GnssService::parse(first, f, errors) == GnssParseResult::fix && !errors);
    assert(std::abs(f.latitude - 40.9610466667) < 1e-8);
    assert(std::abs(f.longitude - 16.9187483333) < 1e-8);
    assert(f.utc_valid && f.fix_utc_timestamp_ms == 1791905228000ULL);
    assert(GnssService::parse("+CGPSINFO: 4057.6628,S,01655.1249,W,131026,152708.000,,,", f, errors) == GnssParseResult::fix);
    assert(f.latitude < 0 && f.longitude < 0);
    assert(!f.altitude_valid && !f.speed_valid && !f.course_valid);
    assert(GnssService::parse("+CGPSINFO: 0000,N,00000,E,bad,bad,NaN,-1,360", f, errors) == GnssParseResult::fix);
    assert(errors && !f.utc_valid && f.latitude == 0 && f.longitude == 0);
    assert(!f.altitude_valid && !f.speed_valid && !f.course_valid);
    for (auto line : {
        "+CGPSINFO: 9100,N,01655,E,131026,152708,1,2,3",
        "+CGPSINFO: 4060,N,01655,E,131026,152708,1,2,3",
        "+CGPSINFO: 4057,N,18100,E,131026,152708,1,2,3",
        "+CGPSINFO: NaN,N,01655,E,131026,152708,1,2,3",
        "+CGPSINFO: Inf,N,01655,E,131026,152708,1,2,3",
        "+CGPSINFO: 40x,N,01655,E,131026,152708,1,2,3",
        "+CGPSINFO: 4057,E,01655,E,131026,152708,1,2,3",
        "+CGPSINFO: 4057,N,01655,N,131026,152708,1,2,3",
        "+CGPSINFO: 4057,N,01655,E,131026,152708,1,2",
        "+CGPSINFO: 4057,N,01655,E,131026,152708,1,2,3,4",
        "+CPIN: READY", "SMS DONE", ""})
        assert(GnssService::parse(line, f, errors) == GnssParseResult::malformed);
    assert(GnssService::parse(nullptr, f, errors) == GnssParseResult::malformed);
    assert(GnssService::parse("+CGPSINFO: ,,,,,,,,", f, errors) == GnssParseResult::no_fix);
    uint64_t utc;
    for (auto date : {"310226", "290225", "000126", "131326", "13102x"})
        assert(!GnssTime::parseUtc(date, "152708.000", utc));
    for (auto time : {"240000", "156000", "152760", "152708.", "152708.0000", "152708x"})
        assert(!GnssTime::parseUtc("131026", time, utc));
    assert(GnssTime::parseUtc("290224", "000000.1", utc));
}
void freshnessTests() {
    GnssService s(legacyConfig()); on(s); query(s, first, 100);
    const auto saved = s.snapshot();
    assert(!s.stale(saved, 5100) && s.stale(saved, 5101));
    query(s, first, 1100); query(s, first, 2100);
    assert(s.snapshot().fix_uptime_ms == 100 && s.snapshot().received_uptime_ms == 2100);
    query(s, "+CGPSINFO: ,,,,,,,,", 3100);
    query(s, "bad", 4100); query(s, "", 5100, false);
    assert(s.snapshot().latitude == saved.latitude && s.snapshot().fix_uptime_ms == 100);
    for (uint64_t now = 5100; now < 15000; now += 100) {
        s.next(now, true, false);
        assert(s.metrics(now).gnss_fix_age_ms == now - 100);
    }
    query(s, second, 15000);
    assert(!s.stale(s.snapshot(), 15000) && s.snapshot().fix_uptime_ms == 15000);
    const auto m = s.metrics(15000);
    assert(m.gnss_repeated_fix_count == 2 && m.gnss_fix_updates == 2);
    assert(m.gnss_no_fix_count == 1 && m.gnss_parse_errors == 1 && m.gnss_query_failures == 1);
    assert(s.next(16000, false, true) == GnssAction::none && s.snapshot().has_fix);
    assert(s.metrics(16000).gnss_power_state == GnssPowerState::UNKNOWN);
    assert(s.next(17000, true, true) == GnssAction::power_query);
    s.complete(GnssAction::power_query, true, "+CGNSSPWR: 0", 17000); // Actual modem power cycle.
    assert(s.next(17000, true, true) == GnssAction::power_on);
    // UTC absent: repeated coordinates cannot claim a new measurement.
    GnssService untimed(legacyConfig()); on(untimed);
    const char* noUtc = "+CGPSINFO: 4057,N,01655,E,,,,,";
    query(untimed, noUtc, 100); query(untimed, noUtc, 1100);
    assert(untimed.snapshot().fix_uptime_ms == 100 && !untimed.snapshot().utc_valid);
}
void logicalStateAndLongSearchTests() {
    GnssService s(legacyConfig()); on(s);
    const auto logs = searching_logs, transitions = transition_logs;
    for (uint64_t now = 0; now <= 360000; now += 1000) {
        query(s, "+CGPSINFO: ,,,,,,,,", now);
        const auto m = s.metrics(now);
        assert(m.gnss_state == GnssState::SEARCHING && m.gnss_searching_since_ms == 0);
        assert(!s.snapshot().has_fix && !s.stale(s.snapshot(), now) && m.gnss_fix_age_ms == 0);
        assert(m.gnss_queries == now / 1000 + 1 && m.gnss_query_success == m.gnss_queries);
        assert(m.gnss_no_fix_count == m.gnss_queries);
        assert(m.gnss_query_errors == 0 && m.gnss_query_failures == 0 && m.gnss_parse_errors == 0);
        assert(m.gnss_power_retries == 0 && m.gnss_power_state == GnssPowerState::ON);
        assert(s.next(now + 999, true, true) == GnssAction::none);
#if defined(HOST_LOG_CAPTURE) && APP_LOG_LEVEL >= 2
        const unsigned expected = now < 30000 ? 0 : now < 60000 ? 1 : now < 120000 ? 2 : 2 + unsigned(now / 120000);
        assert(searching_logs == logs + expected && transition_logs == transitions);
#elif defined(HOST_LOG_CAPTURE)
        assert(searching_logs == logs && transition_logs == transitions);
#endif
    }
    (void)logs; (void)transitions;
    query(s, first, 361000);
    assert(s.metrics(361000).gnss_state == GnssState::FIXED);
    const auto saved = s.snapshot();
    query(s, first, 362000);
    assert(s.metrics(362000).gnss_fix_age_ms == 1000 && s.metrics(362000).gnss_fix_updates == 1);
    query(s, "+CGPSINFO: ,,,,,,,,", 363000);
    assert(s.metrics(363000).gnss_state == GnssState::FIXED); // Aging within 5000 ms remains fresh.
    assert(s.metrics(363001).gnss_state == GnssState::FIXED); // Poll/summary jitter does not mark the fix stale.
    s.next(363001, true, false);
    const auto old = s.snapshot();
    assert(old.has_fix && old.latitude == saved.latitude && old.longitude == saved.longitude);
    assert(old.fix_uptime_ms == saved.fix_uptime_ms && old.fix_utc_timestamp_ms == saved.fix_utc_timestamp_ms);
    query(s, first, 364000); // Repeated UTC must not reset the fix timestamp.
    assert(s.metrics(364000).gnss_state == GnssState::FIXED && s.metrics(364000).gnss_fix_age_ms == 3000);
    query(s, second, 365000);
    assert(s.metrics(365000).gnss_state == GnssState::FIXED && s.metrics(365000).gnss_fix_age_ms == 0);
    assert(s.metrics(365000).gnss_fix_updates == 2);
    s.suspend(); assert(s.metrics(365001).gnss_state == GnssState::UNKNOWN);
    assert(s.snapshot().fix_utc_timestamp_ms > saved.fix_utc_timestamp_ms);
    assert(s.next(366000, true, true) == GnssAction::power_query);
    s.complete(GnssAction::power_query, true, "+CGNSSPWR: 0", 366000);
    assert(s.metrics(366000).gnss_state == GnssState::OFF && s.snapshot().has_fix);
    assert(s.next(366000, true, true) == GnssAction::power_on);
    s.complete(GnssAction::power_on, true, "", 366000);
    assert(s.metrics(366000).gnss_state == GnssState::FIXED);
    // A new ESP32 instance queries existing power and never sends another power-on.
    GnssService warm(legacyConfig()); warm.start();
    assert(warm.next(5000, true, true) == GnssAction::power_query);
    warm.complete(GnssAction::power_query, true, "+CGNSSPWR: 1", 5000);
    assert(warm.metrics(5000).gnss_searching_since_ms == 5000);
    assert(warm.next(5000, true, true) == GnssAction::position);
    warm.complete(GnssAction::position, true, "+CGPSINFO: ,,,,,,,,", 5000);
    assert(warm.next(65000, true, false) == GnssAction::none); // Busy channel does not imply GNSS failure.
    assert(warm.metrics(65000).gnss_state == GnssState::SEARCHING && warm.metrics(65000).gnss_query_errors == 0);
    assert(warm.next(65000, true, true) == GnssAction::position);
}
const char* extended = "+CGNSSINFO: 3,09,05,02,01,4057.6628,N,01655.1249,E,131026,152708.000,216.5,0.14,0.00,1.1,0.8,0.7,14";
void extendedParserTests() {
    GnssSnapshot fix; bool errors;
    assert(GnssService::parseExtended(extended, fix, errors) == GnssParseResult::fix && !errors);
    assert(fix.fix_mode_valid && fix.fix_mode == 3 && fix.utc_valid);
    assert(std::abs(fix.latitude - 40.9610466667) < 1e-8);
    assert(fix.gps_satellites_valid && fix.gps_satellites == 9 && fix.glonass_satellites == 5);
    assert(fix.galileo_satellites == 2 && fix.beidou_satellites == 1 && fix.total_satellites == 14);
    assert(fix.pdop_valid && fix.hdop_valid && fix.vdop_valid && std::abs(fix.pdop - 1.1f) < 1e-6);
    assert(GnssService::parseExtended("+CGNSSINFO: 2,,,,,40.9610467,S,016.9187483,W,131026,152708.000,,,", fix, errors)
        == GnssParseResult::fix && !errors);
    assert(fix.fix_mode == 2 && fix.latitude < 0 && fix.longitude < 0);
    assert(!fix.gps_satellites_valid && !fix.total_satellites_valid && !fix.pdop_valid && !fix.altitude_valid);
    assert(GnssService::parseExtended("+CGNSSINFO: 3,0,0,0,0,0000,N,00000,E,131026,152708.000,,,0,99,0,0,0", fix, errors)
        == GnssParseResult::fix && !errors); // Real zeroes and high DOP are valid diagnostics.
    assert(fix.gps_satellites_valid && fix.gps_satellites == 0 && fix.hdop_valid);
    std::string bad = extended;
    bad.replace(bad.find("09,05,02,01"), 11, "999,-1,x,1.5");
    bad.replace(bad.find("1.1,0.8,0.7,14"), 14, "-1,NaN,Inf,999");
    assert(GnssService::parseExtended(bad.c_str(), fix, errors) == GnssParseResult::fix && errors);
    assert(!fix.gps_satellites_valid && !fix.glonass_satellites_valid && !fix.galileo_satellites_valid);
    assert(!fix.beidou_satellites_valid && !fix.total_satellites_valid && !fix.pdop_valid && !fix.hdop_valid && !fix.vdop_valid);
    for (const auto* mode : {"", "0", "1", "4", "x"}) {
        const std::string line = std::string("+CGNSSINFO: ") + mode + ",9,5,2,1,4057,N,01655,E,131026,152708.000,1,2,3";
        assert(GnssService::parseExtended(line.c_str(), fix, errors) == GnssParseResult::no_fix);
    }
    for (const auto* line : {"+CGNSSINFO: ,,,,,,,,,,,,,,,,,", "+CGNSSINFO: ,,,,,,,,,,,,,,,,", "+CGNSSINFO: "})
        assert(GnssService::parseExtended(line, fix, errors) == GnssParseResult::no_fix && !errors);
    for (const auto* line : {
        "+CGNSSINFO: 3,9,5,1,4057,N,01655,E,131026,152708.000,1,2,3,1,1,1", // Different family layout.
        "+CGNSSINFO: 3,9,5,2,1,4060,N,01655,E,131026,152708.000,1,2,3",
        "+CGNSSINFO: 3,9,5,2,1,91,N,16,E,131026,152708.000,1,2,3",
        "+CGNSSINFO: 3,9,5,2,1,40,N,181,E,131026,152708.000,1,2,3",
        "+CGNSSINFO: 3,9,5,2,1,4057,E,01655,E,131026,152708.000,1,2,3",
        "+CGNSSINFO: 3,9,5,2,1,4057,N,01655,N,131026,152708.000,1,2,3",
        "+CGNSSINFO: 3,9,5,2,1,NaN,N,01655,E,131026,152708.000,1,2,3",
        "+CGNSSINFO: 3,9,5,2,1,40,N,01655,E,131026,152708.000,1,2,3",
        "+CGNSSINFO: 3,9,5,2,1,4057,N,01655,E,131026,152708.000,1,2,3,1,1,1,9,unexpected",
        "+CGNSSINFO: junk", "", "+CGPSINFO: ,,,,,,,,"})
        assert(GnssService::parseExtended(line, fix, errors) == GnssParseResult::malformed);
    assert(GnssService::parseExtended(nullptr, fix, errors) == GnssParseResult::malformed);
    const std::string huge = "+CGNSSINFO: " + std::string(512, '1');
    assert(GnssService::parseExtended(huge.c_str(), fix, errors) == GnssParseResult::malformed);
}
void capabilityTests() {
    GnssService s(testPollConfig()); on(s);
    const unsigned raw_before = raw_extended_logs;
    assert(!std::strcmp(s.positionCommand(), "AT+CGNSSINFO"));
    query(s, "+CGNSSINFO: ,,,,,,,,,,,,,,,,,", 0);
    assert(s.metrics(0).gnss_capability == GnssCapability::CGNSSINFO_SUPPORTED);
    assert(s.metrics(0).gnss_no_fix_count == 1 && s.metrics(0).gnss_query_errors == 0 && s.metrics(0).gnss_parse_errors == 0);
    query(s, extended, 1000);
    const auto saved = s.snapshot();
    query(s, extended, 2000);
#if defined(HOST_LOG_CAPTURE) && APP_LOG_LEVEL >= 2
    assert(raw_extended_logs == raw_before + 1);
#endif
    (void)raw_before;
    assert(s.snapshot().fix_uptime_ms == 1000 && s.metrics(2000).gnss_fix_updates == 1);
    query(s, "+CGNSSINFO: ,,,,,,,,,,,,,,,,,", 3000);
    assert(s.snapshot().latitude == saved.latitude && s.snapshot().pdop == saved.pdop);
    assert(s.metrics(3001).gnss_state == GnssState::FIXED);
    s.suspend();
    assert(s.metrics(3001).gnss_capability == GnssCapability::CGNSSINFO_SUPPORTED);
    assert(s.next(4000, true, true) == GnssAction::power_query);
    s.complete(GnssAction::power_query, true, "+CGNSSPWR: 1", 4000);
    assert(s.next(4000, true, true) == GnssAction::position);
    s.complete(GnssAction::position, false, "", 4001, true); // QCRDY must not select fallback or reset support.
    assert(s.metrics(4001).gnss_capability == GnssCapability::CGNSSINFO_SUPPORTED);
    s.resetSession();
    assert(s.metrics(4001).gnss_capability == GnssCapability::UNKNOWN);
    assert(s.next(5000, true, true) == GnssAction::power_query);
    s.complete(GnssAction::power_query, true, "+CGNSSPWR: 0", 5000);
    assert(s.next(5000, true, true) == GnssAction::power_on);
    s.complete(GnssAction::power_on, true, "", 5000);
    assert(s.next(5000, true, true) == GnssAction::position);
    assert(!std::strcmp(s.positionCommand(), "AT+CGNSSINFO"));
    s.complete(GnssAction::position, false, "ERROR", 5000, false, true);
    assert(s.metrics(5000).gnss_capability == GnssCapability::UNKNOWN);
    assert(s.next(6000, true, true) == GnssAction::position);
    s.complete(GnssAction::position, false, "ERROR", 6000, false, true);
    assert(s.metrics(6000).gnss_capability == GnssCapability::CGPSINFO_FALLBACK);
    assert(!std::strcmp(s.positionCommand(), "AT+CGPSINFO"));
    query(s, first, 8000); query(s, second, 9000);
    assert(s.metrics(9000).gnss_capability == GnssCapability::CGPSINFO_FALLBACK && !s.snapshot().fix_mode_valid);
    s.suspend(); assert(s.metrics(9001).gnss_capability == GnssCapability::CGPSINFO_FALLBACK);
    s.resetSession(); assert(s.metrics(9001).gnss_capability == GnssCapability::UNKNOWN);
    GnssService malformed(testPollConfig()); on(malformed);
    query(malformed, "+CGNSSINFO: unknown,layout", 0);
    assert(malformed.metrics(0).gnss_capability == GnssCapability::CGPSINFO_FALLBACK && malformed.metrics(0).gnss_parse_errors == 1);
    query(malformed, first, 1000); assert(malformed.snapshot().has_fix);
    GnssService silent(testPollConfig()); on(silent);
    query(silent, "", 0, false); query(silent, "", 1000, false);
    assert(silent.metrics(1000).gnss_capability == GnssCapability::UNKNOWN); // Timeout is not unsupported.
}
void qualityTelemetryTests() {
    GnssService s(testPollConfig()); on(s); query(s, extended, 100);
    telemetry_TelemetryEnvelopeV4 envelope = telemetry_TelemetryEnvelopeV4_init_zero;
    captureGnss(envelope, s.snapshot(), 100);
    uint8_t bytes[telemetry_TelemetryEnvelopeV4_size]; auto output = pb_ostream_from_buffer(bytes, sizeof(bytes));
    assert(pb_encode(&output, telemetry_TelemetryEnvelopeV4_fields, &envelope));
    telemetry_TelemetryEnvelopeV4 decoded = telemetry_TelemetryEnvelopeV4_init_zero;
    auto input = pb_istream_from_buffer(bytes, output.bytes_written);
    assert(pb_decode(&input, telemetry_TelemetryEnvelopeV4_fields, &decoded));
    const auto& gps = decoded.gps;
    assert(gps.fix_valid && gps.fix_mode_valid && gps.fix_mode == 3);
    assert(gps.sats_gps_valid && gps.sats_glo_valid && gps.sats_gal_valid && gps.sats_bd_valid && gps.sats_total_valid);
    assert(gps.sats_gps == 9 && gps.sats_glo == 5 && gps.sats_gal == 2 && gps.sats_bd == 1 && gps.sats_total == 14);
    assert(gps.pdop_valid && gps.hdop_valid && gps.vdop_valid && std::abs(gps.pdop - 1.1f) < 1e-6);
    assert(envelope.gps.fix_mode == 3); // Captured envelope is independent of subsequent polling.
    GnssService fallback(legacyConfig()); on(fallback); query(fallback, first, 100);
    captureGnss(envelope, fallback.snapshot(), 100);
    assert(envelope.gps.fix_valid && !envelope.gps.fix_mode_valid && !envelope.gps.sats_gps_valid && !envelope.gps.pdop_valid);
}
void realFirmwareAndCorrelationTests() {
    static_assert(gnss_config::GNSS_NETWORK_STABLE_DELAY_MS == 1500, "Diagnostic stable window");
    static_assert(gnss_config::GNSS_POLL_INTERVAL_MS == 1000, "Diagnostic polling interval");
    const char* real = "+CGNSSINFO: 3,10,07,00,12,40.961151,N,16.918676,E,151026,222735.839,232.7,1.14,133.23,1.39,1.05,0.91,9";
    const char* newer = "+CGNSSINFO: 3,10,07,04,13,40.961088,N,16.918628,E,151026,222736.835,232.8,0.78,118.77,1.22,0.86,0.86,12";
    GnssSnapshot fix; bool errors;
    assert(GnssService::parseExtended(real, fix, errors) == GnssParseResult::fix && !errors);
    assert(fix.latitude == 40.961151 && fix.longitude == 16.918676 && fix.utc_valid);
    assert(fix.fix_mode == 3 && fix.gps_satellites == 10 && fix.glonass_satellites == 7);
    assert(fix.galileo_satellites_valid && fix.galileo_satellites == 0 && fix.beidou_satellites == 12);
    assert(fix.total_satellites == 9 && std::abs(fix.pdop - 1.39f) < 1e-6f);
    assert(GnssService::parseExtended(newer, fix, errors) == GnssParseResult::fix && !errors);
    assert(fix.galileo_satellites == 4 && fix.beidou_satellites == 13 && fix.total_satellites == 12);
    assert(GnssService::parseExtended("+CGNSSINFO: ,,,,,,,,", fix, errors) == GnssParseResult::no_fix && !errors);
    GnssService s; s.start();
    assert(!s.metrics(0).gnss_power_on_observed && !s.metrics(0).gnss_query_observed);
    assert(s.next(0, true, true) == GnssAction::power_query);
    s.complete(GnssAction::power_query, true, "+CGNSSPWR: 0", 0);
    assert(s.next(0, true, true) == GnssAction::power_on);
    s.complete(GnssAction::power_on, true, "", 10);
    query(s, real, 10);
    assert(s.next(1009, true, true) == GnssAction::none);
    query(s, real, 1010);
    const auto before = s.metrics(1011);
    assert(before.gnss_queries_since_last_qcrdy == 2 && before.time_since_last_gnss_query_ms == 1);
    assert(before.gnss_power_on_observed && before.time_since_gnss_power_on_ms == 1001);
    assert(before.gnss_fix_updates == 1 && s.snapshot().fix_uptime_ms == 10);
    s.noteQcrdy(); s.suspend();
    const auto suspended = s.metrics(6011);
    assert(suspended.gnss_state == GnssState::UNKNOWN && suspended.gnss_position_valid && suspended.gnss_position_stale);
    assert(suspended.gnss_queries_since_last_qcrdy == 0 && suspended.gnss_queries == 2);
    assert(suspended.gnss_fix_age_ms == 6001 && s.snapshot().pdop == 1.39f);
    telemetry_TelemetryEnvelopeV4 envelope = telemetry_TelemetryEnvelopeV4_init_zero;
    captureGnss(envelope, s.snapshot(), 6011);
    assert(envelope.gps.fix_valid && envelope.gps.stale && envelope.gps.age_ms == 6001);
    assert(envelope.gps.sats_total_valid && envelope.gps.sats_total == 9);
    GnssService already_on; on(already_on);
    assert(!already_on.metrics(10000).gnss_power_on_observed); // Actual power-on time cannot be inferred from a query.
}
void telemetryTests() {
    GnssService s(legacyConfig()); on(s); query(s, first, 100);
    telemetry_TelemetryEnvelopeV4 old = telemetry_TelemetryEnvelopeV4_init_zero;
    uint8_t bytes[telemetry_TelemetryEnvelopeV4_size];
    for (unsigned i = 0; i < 4; ++i) {
        captureGnss(old, s.snapshot(), 100 + i * 250);
        assert(old.gps.fix_valid && !old.gps.stale && old.gps.fix_uptime_ms == 100);
        assert(std::abs(old.gps.speed_kmh - 0.14f * 1.852f) < 1e-6f);
    }
    auto output = pb_ostream_from_buffer(bytes, sizeof(bytes));
    assert(pb_encode(&output, telemetry_TelemetryEnvelopeV4_fields, &old));
    query(s, second, 1100);
    telemetry_TelemetryEnvelopeV4 decoded = telemetry_TelemetryEnvelopeV4_init_zero;
    auto input = pb_istream_from_buffer(bytes, output.bytes_written);
    assert(pb_decode(&input, telemetry_TelemetryEnvelopeV4_fields, &decoded));
    assert(decoded.gps.fix_uptime_ms == 100 && decoded.gps.fix_utc_timestamp_ms != s.snapshot().fix_utc_timestamp_ms);
    captureGnss(old, s.snapshot(), 6101); assert(old.gps.stale && old.gps.fix_valid);
    captureGnss(old, GnssSnapshot{}, 4000); assert(!old.gps.fix_valid && !old.gps.stale);
}
void diagnosticFixTests() {
    GnssService s(legacyConfig()); on(s); query(s, first, 100);
    const unsigned before_freshness = transition_logs;
    assert(s.metrics(100).gnss_valid_responses == 1 && s.metrics(100).gnss_fix_losses == 0);
    assert(s.next(5101, true, false) == GnssAction::none);
    assert(s.metrics(5101).gnss_state == GnssState::STALE);
    query(s, second, 5101);
    assert(s.metrics(5101).gnss_fix_losses == 0 && s.metrics(5101).gnss_fix_recoveries == 0);
#if APP_LOG_LEVEL < 2
    assert(transition_logs == before_freshness); // Ordinary freshness never logs loss/recovery.
#endif
    (void)before_freshness;
    query(s, "+CGPSINFO: ,,,,,,,,", 6101);
    query(s, "+CGPSINFO: ,,,,,,,,", 7101);
    assert(s.metrics(7101).gnss_fix_losses == 1);
    query(s, "+CGPSINFO: 4057.6628,N,01655.1249,E,131026,152710.000,216.5,0.14,0.00", 8101);
    const auto m = s.metrics(8101);
    assert(m.gnss_fix_losses == 1 && m.gnss_fix_recoveries == 1 && m.gnss_valid_responses == 5);
    assert(m.gnss_queries == 5 && m.gnss_query_failures == 0);
}
void defaultFreshnessAndAgingTests() {
    GnssConfig cfg; cfg.prefer_cgnssinfo = false;
    assert(cfg.poll_ms == 1000 && cfg.fresh_threshold_ms == 5000);
    GnssService s(cfg); on(s); query(s, first, 100);
    telemetry_TelemetryEnvelopeV4 envelope = telemetry_TelemetryEnvelopeV4_init_zero;
    for (uint64_t now : {2107ULL, 5099ULL, 5100ULL, 5101ULL}) {
        const auto m = s.metrics(now);
        const bool stale = now > 5100;
        assert(m.gnss_state == (stale ? GnssState::STALE : GnssState::FIXED));
        assert(m.gnss_position_valid && m.gnss_position_stale == stale);
        assert(m.gnss_fix_losses == 0 && m.gnss_fix_recoveries == 0);
        captureGnss(envelope, s.snapshot(), now);
        assert(envelope.gps.fix_valid && envelope.gps.stale == stale);
    }
    s.next(10101, true, false); // Frozen warning must not manufacture a LOST event.
    assert(s.metrics(10101).gnss_fix_losses == 0);
    query(s, first, 11000); // Same GNSS epoch stays stale, with no fake recovery.
    assert(s.metrics(11000).gnss_state == GnssState::STALE);
    assert(s.metrics(11000).gnss_fix_losses == 0 && s.metrics(11000).gnss_fix_recoveries == 0);
    query(s, "+CGPSINFO: ,,,,,,,,", 12000);
    assert(s.metrics(12000).gnss_fix_losses == 1);
    query(s, second, 13000);
    assert(s.metrics(13000).gnss_state == GnssState::FIXED);
    assert(s.metrics(13000).gnss_fix_recoveries == 1);
}
void concurrentTests() {
    GnssService s(legacyConfig()); on(s); std::atomic<bool> done{false};
    std::thread reader([&] {
        while (!done) {
            const auto f = s.snapshot();
            if (f.has_fix) assert(f.fix_uptime_ms == f.received_uptime_ms && f.utc_valid);
            s.metrics(100000);
        }
    });
    for (uint64_t i = 1; i <= 2000; ++i) {
        s.suspend(); assert(s.next(i * 1000, true, true) == GnssAction::power_query);
        s.complete(GnssAction::power_query, true, "+CGNSSPWR: 1", i * 1000);
        char line[160];
        std::snprintf(line, sizeof(line), "+CGPSINFO: 4057,N,01655,E,131026,%02u%02u%02u.000,1,2,3",
                      unsigned(i / 3600), unsigned(i / 60 % 60), unsigned(i % 60));
        query(s, line, i * 1000);
    }
    done = true; reader.join();
}
}
int main() {
    powerTests(); parserTests(); freshnessTests(); logicalStateAndLongSearchTests(); telemetryTests(); concurrentTests();
    extendedParserTests(); capabilityTests(); qualityTelemetryTests();
    realFirmwareAndCorrelationTests();
    diagnosticFixTests();
    defaultFreshnessAndAgingTests();
    std::puts("GNSS: power, parsing, UTC, recovery, stale/frozen, telemetry and concurrent snapshots passed");
}
