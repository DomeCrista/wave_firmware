#include "gnss_service.h"
#include "gnss_time.h"
#include "app_log.h"
#include "modem_protocol.h"
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <cstdio>

namespace {
bool number(const char* text, double& value) {
    if (!*text) return false;
    // Decimal AT format only: reject whitespace, exponents, hex, NaN and infinity.
    const char* p = text;
    if (*p == '+' || *p == '-') ++p;
    unsigned digits = 0, dots = 0;
    for (; *p; ++p) {
        if (*p >= '0' && *p <= '9') ++digits;
        else if (*p != '.' || ++dots > 1) return false;
    }
    if (!digits) return false;
    char* end = nullptr; errno = 0; value = strtod(text, &end);
    return !errno && !*end && std::isfinite(value);
}
bool coordinate(const char* text, const char* hemisphere, bool latitude, double& value) {
    double raw;
    if (!number(text, raw) || raw < 0 || strlen(hemisphere) != 1) return false;
    if (latitude ? (*hemisphere != 'N' && *hemisphere != 'S') :
                   (*hemisphere != 'E' && *hemisphere != 'W')) return false;
    const double degrees = std::floor(raw / 100), minutes = raw - degrees * 100;
    if (minutes >= 60) return false;
    value = degrees + minutes / 60;
    if (value > (latitude ? 90 : 180)) return false;
    if (*hemisphere == 'S' || *hemisphere == 'W') value = -value;
    return true;
}
bool optional(const char* text, float& value, double minimum, double maximum) {
    double parsed;
    if (!number(text, parsed) || parsed < minimum || parsed > maximum) return false;
    value = static_cast<float>(parsed); return true;
}
bool satelliteCount(const char* text, unsigned& value) {
    if (!*text) return false;
    unsigned n = 0;
    for (const char* p = text; *p; ++p) {
        if (*p < '0' || *p > '9' || n > 255) return false;
        n = n * 10 + unsigned(*p - '0');
    }
    if (n > 255) return false;
    value = n; return true;
}
unsigned integerDigits(const char* s) {
    unsigned n = 0;
    while (s[n] >= '0' && s[n] <= '9') ++n;
    return n;
}
}
GnssParseResult GnssService::parse(const char* line, GnssSnapshot& fix, bool& field_errors) {
    field_errors = false;
    if (!line || !modem_protocol::starts(line, "+CGPSINFO:")) return GnssParseResult::malformed;
    const char* data = line + strlen("+CGPSINFO:");
    while (*data == ' ') ++data;
    if (strlen(data) >= 256) return GnssParseResult::malformed;
    char copy[256]; strcpy(copy, data);
    char* fields[9] = {copy}; unsigned count = 1;
    for (char* p = copy; *p; ++p) if (*p == ',') {
        if (count == 9) return GnssParseResult::malformed;
        *p = 0; fields[count++] = p + 1;
    }
    if (count != 9) return GnssParseResult::malformed;
    bool empty = true;
    for (const auto* field : fields) if (*field) empty = false;
    if (empty) return GnssParseResult::no_fix;
    GnssSnapshot parsed;
    if (!coordinate(fields[0], fields[1], true, parsed.latitude) ||
        !coordinate(fields[2], fields[3], false, parsed.longitude)) return GnssParseResult::malformed;
    parsed.has_fix = true;
    parsed.utc_valid = GnssTime::parseUtc(fields[4], fields[5], parsed.fix_utc_timestamp_ms);
    parsed.altitude_valid = optional(fields[6], parsed.altitude_m, -std::numeric_limits<float>::max(), std::numeric_limits<float>::max());
    parsed.speed_valid = optional(fields[7], parsed.speed_knots, 0, std::numeric_limits<float>::max() / 1.852);
    parsed.course_valid = optional(fields[8], parsed.course_deg, 0, 360);
    if (parsed.course_valid && parsed.course_deg >= 360) parsed.course_valid = false;
    field_errors = !parsed.utc_valid || (*fields[6] && !parsed.altitude_valid) ||
        (*fields[7] && !parsed.speed_valid) || (*fields[8] && !parsed.course_valid);
    fix = parsed; return GnssParseResult::fix;
}
GnssParseResult GnssService::parseExtended(const char* line, GnssSnapshot& fix, bool& field_errors) {
    field_errors = false;
    if (!line || !modem_protocol::starts(line, "+CGNSSINFO:")) return GnssParseResult::malformed;
    const char* data = line + strlen("+CGNSSINFO:");
    if (strlen(data) >= 384) return GnssParseResult::malformed;
    char copy[384]; strcpy(copy, data);
    char* fields[24] = {copy}; unsigned count = 1;
    for (char* p = copy; *p; ++p) if (*p == ',') {
        if (count == 24) return GnssParseResult::malformed;
        *p = 0; fields[count++] = p + 1;
    }
    bool empty = true;
    for (unsigned i = 0; i < count; ++i) {
        while (*fields[i] == ' ') ++fields[i];
        size_t len = strlen(fields[i]);
        while (len && fields[i][len - 1] == ' ') fields[i][--len] = 0;
        if (len) empty = false;
    }
    // An empty report proves support, not a layout or a position. No guessing of other families' layouts.
    if (empty) return GnssParseResult::no_fix;
    // SIM767XX layout: mode, GPS, GLO, GAL, BDS, nine position fields, optional DOPs/NoSV.
    if (count < 14 || count > 18) return GnssParseResult::malformed;
    unsigned mode = 0;
    if (!*fields[0] || !strcmp(fields[0], "0") || !strcmp(fields[0], "1")) return GnssParseResult::no_fix;
    if (!satelliteCount(fields[0], mode) || (mode != 2 && mode != 3)) {
        field_errors = true; return GnssParseResult::no_fix;
    }
    const bool nmea = integerDigits(fields[5]) == 4 && integerDigits(fields[7]) == 5;
    const bool decimal = integerDigits(fields[5]) >= 1 && integerDigits(fields[5]) <= 2 &&
        integerDigits(fields[7]) >= 1 && integerDigits(fields[7]) <= 3;
    if (!nmea && !decimal) return GnssParseResult::malformed;
    char position[256];
    const int length = snprintf(position, sizeof(position), "+CGPSINFO: %s,%s,%s,%s,%s,%s,%s,%s,%s",
        nmea ? fields[5] : "0000", fields[6], nmea ? fields[7] : "00000", fields[8],
        fields[9], fields[10], fields[11], fields[12], fields[13]);
    if (length < 0 || static_cast<size_t>(length) >= sizeof(position)) return GnssParseResult::malformed;
    GnssSnapshot parsed;
    if (parse(position, parsed, field_errors) != GnssParseResult::fix) return GnssParseResult::malformed;
    if (decimal) {
        double lat, lon;
        if (!number(fields[5], lat) || !number(fields[7], lon) || lat < 0 || lat > 90 || lon < 0 || lon > 180)
            return GnssParseResult::malformed;
        parsed.latitude = *fields[6] == 'S' ? -lat : lat;
        parsed.longitude = *fields[8] == 'W' ? -lon : lon;
    }
    parsed.fix_mode_valid = true; parsed.fix_mode = mode;
    unsigned* counts[] = {&parsed.gps_satellites, &parsed.glonass_satellites,
        &parsed.galileo_satellites, &parsed.beidou_satellites, &parsed.total_satellites};
    bool* valid[] = {&parsed.gps_satellites_valid, &parsed.glonass_satellites_valid,
        &parsed.galileo_satellites_valid, &parsed.beidou_satellites_valid, &parsed.total_satellites_valid};
    for (unsigned i = 0; i < 5; ++i) {
        const unsigned index = i == 4 ? 17 : i + 1;
        if (index < count && *fields[index]) {
            *valid[i] = satelliteCount(fields[index], *counts[i]);
            if (!*valid[i]) field_errors = true;
        }
    }
    float* dops[] = {&parsed.pdop, &parsed.hdop, &parsed.vdop};
    bool* dop_valid[] = {&parsed.pdop_valid, &parsed.hdop_valid, &parsed.vdop_valid};
    for (unsigned i = 0; i < 3; ++i) if (14 + i < count && *fields[14 + i]) {
        *dop_valid[i] = optional(fields[14 + i], *dops[i], 0, std::numeric_limits<float>::max());
        if (!*dop_valid[i]) field_errors = true;
    }
    fix = parsed; return GnssParseResult::fix;
}
void GnssService::publish() {
    portENTER_CRITICAL(&lock_);
    published_fix_ = fix_; published_metrics_ = metrics_;
    portEXIT_CRITICAL(&lock_);
}
GnssSnapshot GnssService::snapshot() const {
    portENTER_CRITICAL(&lock_); const auto copy = published_fix_; portEXIT_CRITICAL(&lock_); return copy;
}
GnssMetrics GnssService::metrics(uint64_t now) const {
    portENTER_CRITICAL(&lock_);
    auto copy = published_metrics_; const auto fix = published_fix_;
    portEXIT_CRITICAL(&lock_);
    copy.gnss_fix_age_ms = age(fix, now);
    copy.gnss_position_valid = fix.has_fix; copy.gnss_position_stale = stale(fix, now);
    copy.gnss_query_errors = copy.gnss_query_failures; // Compatibility name; same counter.
    if (copy.gnss_power_on_observed && now >= copy.gnss_power_on_uptime_ms)
        copy.time_since_gnss_power_on_ms = now - copy.gnss_power_on_uptime_ms;
    if (copy.gnss_query_observed && now >= copy.gnss_last_query_uptime_ms)
        copy.time_since_last_gnss_query_ms = now - copy.gnss_last_query_uptime_ms;
    if (copy.gnss_state == GnssState::FIXED && stale(fix, now)) copy.gnss_state = GnssState::STALE;
    return copy;
}
void GnssService::power(GnssPowerState state) {
    if (metrics_.gnss_power_state != state)
        APP_LOG_TRACE("GNSS", "GNSS power state: %u -> %u", static_cast<unsigned>(metrics_.gnss_power_state), static_cast<unsigned>(state));
    if (metrics_.gnss_power_state != state && (state == GnssPowerState::ON || state == GnssPowerState::OFF))
        APP_LOG_INFO("GNSS", "GNSS power %s", state == GnssPowerState::ON ? "ON" : "OFF");
    metrics_.gnss_power_state = state;
}
const char* GnssService::stateName(GnssState state) {
    static const char* names[] = {"UNKNOWN", "OFF", "STARTING", "SEARCHING", "FIXED", "STALE"};
    return names[static_cast<unsigned>(state)];
}
void GnssService::state(GnssState value, uint64_t now) {
    if (metrics_.gnss_state == value) return;
    const char* previous = stateName(metrics_.gnss_state);
    metrics_.gnss_state = value;
    metrics_.gnss_searching_since_ms = value == GnssState::SEARCHING ? now : 0;
    next_search_log_ = value == GnssState::SEARCHING ? now + 30000 : 0;
    APP_LOG_TRACE("GNSS", "%s -> %s reason=state_observed duration=%llums", previous, stateName(value),
                  static_cast<unsigned long long>(now >= diagnostic_state_since_ ? now - diagnostic_state_since_ : 0));
    (void)previous;
    diagnostic_state_since_ = now;
}
void GnssService::diagnosticFix(bool valid, uint64_t now) {
    if (valid && (!diagnostic_ever_fixed_ || diagnostic_fix_lost_)) {
        const bool first = !diagnostic_ever_fixed_;
        if (!first) ++metrics_.gnss_fix_recoveries;
        APP_LOG_INFO("GNSS", "%s -> FIXED reason=%s ttff=%llums lat=%.7f lon=%.7f",
            first ? "SEARCHING" : "LOST", first ? "first_fix" : "fix_recovered",
            static_cast<unsigned long long>(now >= diagnostic_acquisition_since_ ? now - diagnostic_acquisition_since_ : 0),
            fix_.latitude, fix_.longitude);
        diagnostic_ever_fixed_ = true; diagnostic_fix_lost_ = false;
    } else if (!valid && diagnostic_ever_fixed_ && !diagnostic_fix_lost_) {
        ++metrics_.gnss_fix_losses; diagnostic_fix_lost_ = true;
        diagnostic_acquisition_since_ = now;
        APP_LOG_WARNING("GNSS", "FIXED -> LOST reason=fix_unavailable age_ms=%llu",
                        static_cast<unsigned long long>(age(fix_, now)));
    }
}
void GnssService::updateState(uint64_t now) {
    switch (metrics_.gnss_power_state) {
    case GnssPowerState::UNKNOWN: state(GnssState::UNKNOWN, now); break;
    case GnssPowerState::OFF: state(GnssState::OFF, now); break;
    case GnssPowerState::STARTING: state(GnssState::STARTING, now); break;
    case GnssPowerState::ON:
        state(!fix_.has_fix ? GnssState::SEARCHING : stale(fix_, now) ? GnssState::STALE : GnssState::FIXED, now);
        break;
    }
    if (metrics_.gnss_state == GnssState::SEARCHING && now >= next_search_log_) {
        const uint64_t elapsed = now - metrics_.gnss_searching_since_ms;
        APP_LOG_TRACE("GNSS", "Ancora in ricerca fix da %llu s", static_cast<unsigned long long>(elapsed / 1000));
        const uint64_t next = elapsed < 60000 ? 60000 : elapsed < 120000 ? 120000 : (elapsed / 120000 + 1) * 120000;
        next_search_log_ = metrics_.gnss_searching_since_ms + next;
    }
}
void GnssService::start() { enabled_ = true; }
const char* GnssService::positionCommand() const {
    return config_.prefer_cgnssinfo && metrics_.gnss_capability != GnssCapability::CGPSINFO_FALLBACK
        ? "AT+CGNSSINFO" : "AT+CGPSINFO";
}
const char* GnssService::positionPrefix() const { return !strcmp(positionCommand(), "AT+CGNSSINFO") ? "+CGNSSINFO:" : "+CGPSINFO:"; }
void GnssService::resetSession() {
    metrics_.gnss_capability = GnssCapability::UNKNOWN;
    metrics_.gnss_power_on_observed = false;
    metrics_.gnss_power_on_uptime_ms = 0;
    extended_errors_ = 0; raw_extended_logged_ = false; suspend();
}
void GnssService::noteQcrdy() { metrics_.gnss_queries_since_last_qcrdy = 0; publish(); }
void GnssService::suspend() {
    available_ = false; pending_ = false; power(GnssPowerState::UNKNOWN); state(GnssState::UNKNOWN, 0); publish();
}
uint32_t GnssService::backoff(unsigned failures) const { return failures <= 1 ? 1000 : failures == 2 ? 2000 : 5000; }
GnssAction GnssService::next(uint64_t now, bool modem_available, bool channel_available) {
    if (!enabled_) return GnssAction::none;
    if (!modem_available) {
        if (!deferred_logged_) { APP_LOG_TRACE("GNSS", "GNSS query deferred: modem not stable"); deferred_logged_ = true; }
        if (available_ || pending_) suspend();
        return GnssAction::none;
    }
    deferred_logged_ = false;
    if (!available_) {
        if (!diagnostic_ever_fixed_) diagnostic_acquisition_since_ = now;
        available_ = true; power(GnssPowerState::UNKNOWN); next_due_ = now;
    }
    updateState(now);
    if (fix_.has_fix && age(fix_, now) > config_.frozen_warning_ms && !frozen_logged_) {
        APP_LOG_TRACE("GNSS", "GNSS fix non aggiornato"); frozen_logged_ = true;
    }
    if (pending_ || !channel_available || now < next_due_) { publish(); return GnssAction::none; }
    GnssAction action = GnssAction::power_query;
    if (metrics_.gnss_power_state == GnssPowerState::OFF) { action = GnssAction::power_on; power(GnssPowerState::STARTING); }
    else if (metrics_.gnss_power_state == GnssPowerState::ON) {
        action = GnssAction::position; ++metrics_.gnss_queries;
        ++metrics_.gnss_queries_since_last_qcrdy;
        metrics_.gnss_query_observed = true; metrics_.gnss_last_query_uptime_ms = now;
        extended_pending_ = !strcmp(positionCommand(), "AT+CGNSSINFO");
    }
    pending_ = true; updateState(now); publish(); return action;
}
void GnssService::complete(GnssAction action, bool success, const char* payload, uint64_t now, bool interrupted, bool terminal_error) {
    pending_ = false;
    if (interrupted) { if (action == GnssAction::position) ++metrics_.gnss_query_failures; suspend(); return; }
    if (action == GnssAction::power_query || action == GnssAction::power_on) {
        int state = action == GnssAction::power_on ? 1 : modem_protocol::integer(payload ? payload : "", "+CGNSSPWR:");
        if (success && (state == 0 || state == 1)) {
            if (action == GnssAction::power_on) {
                metrics_.gnss_power_on_observed = true; metrics_.gnss_power_on_uptime_ms = now;
            }
            power(state ? GnssPowerState::ON : GnssPowerState::OFF); power_failures_ = 0; query_failures_ = 0;
            next_due_ = now; // State query/on followed by first position, without a blocking delay.
        } else {
            power(GnssPowerState::UNKNOWN); ++metrics_.gnss_power_retries;
            next_due_ = now + backoff(++power_failures_);
        }
    } else if (action == GnssAction::position) {
        if (!success) {
            ++metrics_.gnss_query_failures; next_due_ = now + backoff(++query_failures_);
            if (query_failures_ == config_.failures_before_power_check)
                APP_LOG_WARNING("GNSS", "GNSS query failure: consecutive=%u", query_failures_);
            if (extended_pending_ && terminal_error && ++extended_errors_ >= 2) {
                metrics_.gnss_capability = GnssCapability::CGPSINFO_FALLBACK;
                APP_LOG_INFO("GNSS", "CGNSSINFO: ERROR ripetuti; fallback CGPSINFO per la sessione");
            }
            if (query_failures_ >= config_.failures_before_power_check) power(GnssPowerState::UNKNOWN);
        } else {
            ++metrics_.gnss_query_success; query_failures_ = 0; next_due_ = now + config_.poll_ms;
            GnssSnapshot parsed; bool errors;
            const auto result = extended_pending_ ? parseExtended(payload, parsed, errors) : parse(payload, parsed, errors);
            if (result != GnssParseResult::malformed && !errors) ++metrics_.gnss_valid_responses;
            if (result == GnssParseResult::no_fix && !errors) diagnosticFix(false, now);
            if (extended_pending_) {
                if (result == GnssParseResult::malformed) {
                    metrics_.gnss_capability = GnssCapability::CGPSINFO_FALLBACK;
                    APP_LOG_INFO("GNSS", "CGNSSINFO: formato non riconosciuto; fallback CGPSINFO per la sessione");
                } else {
                    metrics_.gnss_capability = GnssCapability::CGNSSINFO_SUPPORTED; extended_errors_ = 0;
                    if (!raw_extended_logged_ && !errors) {
                        APP_LOG_TRACE("GNSS", "Prima risposta CGNSSINFO valida (raw): %s", payload);
                        raw_extended_logged_ = true;
                    }
                }
            }
            if (result == GnssParseResult::malformed || errors) {
                ++metrics_.gnss_parse_errors; APP_LOG_WARNING("GNSS", "Risposta posizione GNSS con campi non validi");
            }
            if (result == GnssParseResult::no_fix) { ++metrics_.gnss_no_fix_count; ++metrics_.consecutive_no_fix; }
            else if (result == GnssParseResult::fix) {
                // A known equal/older GNSS epoch is not a new measurement, even if coordinates differ.
                // Without UTC, only a coordinate change supplies evidence of a new fix.
                const bool new_fix = !fix_.has_fix ||
                    (parsed.utc_valid && (!fix_.utc_valid || parsed.fix_utc_timestamp_ms > fix_.fix_utc_timestamp_ms)) ||
                    ((!parsed.utc_valid || !fix_.utc_valid) && (parsed.latitude != fix_.latitude || parsed.longitude != fix_.longitude));
                fix_.received_uptime_ms = now;
                if (new_fix) {
                    parsed.fix_uptime_ms = now; parsed.received_uptime_ms = now; fix_ = parsed;
                    ++metrics_.gnss_fix_updates; metrics_.gnss_last_fix_uptime_ms = now;
                    frozen_logged_ = false;
                } else ++metrics_.gnss_repeated_fix_count;
                metrics_.consecutive_no_fix = 0;
                if (!stale(fix_, now)) diagnosticFix(true, now);
            }
        }
    }
    updateState(now); publish();
}
