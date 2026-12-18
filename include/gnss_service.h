#pragma once
#include <cstdint>
#include "freertos/FreeRTOS.h"

namespace gnss_config {
constexpr uint32_t GNSS_NETWORK_STABLE_DELAY_MS = 1500;
constexpr uint32_t GNSS_POLL_INTERVAL_MS = 1000;
constexpr uint32_t GNSS_FIX_FRESHNESS_MS = 5000;
}

enum class GnssPowerState { UNKNOWN, OFF, STARTING, ON };
enum class GnssState { UNKNOWN, OFF, STARTING, SEARCHING, FIXED, STALE };
enum class GnssCapability { UNKNOWN, CGNSSINFO_SUPPORTED, CGPSINFO_FALLBACK };
enum class GnssAction { none, power_query, power_on, position };
enum class GnssParseResult { fix, no_fix, malformed };
struct GnssSnapshot {
    bool has_fix = false, utc_valid = false;
    double latitude = 0, longitude = 0;
    bool altitude_valid = false, speed_valid = false, course_valid = false;
    float altitude_m = 0, speed_knots = 0, course_deg = 0;
    uint64_t fix_uptime_ms = 0, fix_utc_timestamp_ms = 0, received_uptime_ms = 0;
    bool fix_mode_valid = false;
    unsigned fix_mode = 0;
    bool gps_satellites_valid = false, glonass_satellites_valid = false;
    bool galileo_satellites_valid = false, beidou_satellites_valid = false, total_satellites_valid = false;
    unsigned gps_satellites = 0, glonass_satellites = 0, galileo_satellites = 0, beidou_satellites = 0, total_satellites = 0;
    bool pdop_valid = false, hdop_valid = false, vdop_valid = false;
    float pdop = 0, hdop = 0, vdop = 0;
};
struct GnssMetrics {
    GnssState gnss_state = GnssState::UNKNOWN;
    GnssCapability gnss_capability = GnssCapability::UNKNOWN;
    uint64_t gnss_queries = 0, gnss_query_success = 0, gnss_query_failures = 0;
    uint64_t gnss_parse_errors = 0, gnss_no_fix_count = 0, gnss_fix_updates = 0;
    uint64_t gnss_repeated_fix_count = 0, gnss_last_fix_uptime_ms = 0, gnss_fix_age_ms = 0;
    uint64_t gnss_power_retries = 0, consecutive_no_fix = 0;
    uint64_t gnss_valid_responses = 0, gnss_fix_losses = 0, gnss_fix_recoveries = 0;
    uint64_t gnss_query_errors = 0, gnss_searching_since_ms = 0;
    GnssPowerState gnss_power_state = GnssPowerState::UNKNOWN;
    uint64_t gnss_queries_since_last_qcrdy = 0;
    uint64_t gnss_power_on_uptime_ms = 0, gnss_last_query_uptime_ms = 0;
    uint64_t time_since_gnss_power_on_ms = 0, time_since_last_gnss_query_ms = 0;
    bool gnss_power_on_observed = false, gnss_query_observed = false;
    bool gnss_position_valid = false, gnss_position_stale = false;
};
struct GnssConfig {
    uint32_t poll_ms = gnss_config::GNSS_POLL_INTERVAL_MS;
    uint32_t fresh_threshold_ms = gnss_config::GNSS_FIX_FRESHNESS_MS, frozen_warning_ms = 10000;
    unsigned failures_before_power_check = 3;
    bool prefer_cgnssinfo = true;
};
class GnssService {
public:
    explicit GnssService(GnssConfig config = {}) : config_(config) {}
    // Writer methods are called exclusively by ModemTask; no UART access here.
    void start();
    void suspend(); // Preserve fix, forget power knowledge, recheck on resume.
    void resetSession(); // Only confirmed session changes, never QCRDY alone.
    void noteQcrdy();
    static const char* stateName(GnssState state);
    const char* positionCommand() const;
    const char* positionPrefix() const;
    GnssAction next(uint64_t now, bool modem_available, bool channel_available);
    void complete(GnssAction action, bool success, const char* payload, uint64_t now, bool interrupted = false,
                  bool terminal_error = false);
    GnssSnapshot snapshot() const;
    GnssMetrics metrics(uint64_t now) const;
    static GnssParseResult parse(const char* line, GnssSnapshot& fix, bool& field_errors);
    static GnssParseResult parseExtended(const char* line, GnssSnapshot& fix, bool& field_errors);
    static uint64_t age(const GnssSnapshot& fix, uint64_t now) {
        return fix.has_fix && now >= fix.fix_uptime_ms ? now - fix.fix_uptime_ms : 0;
    }
    bool stale(const GnssSnapshot& fix, uint64_t now) const {
        return fix.has_fix && age(fix, now) > config_.fresh_threshold_ms;
    }
private:
    void power(GnssPowerState state);
    void updateState(uint64_t now);
    void state(GnssState state, uint64_t now);
    void publish();
    uint32_t backoff(unsigned failures) const;
    GnssConfig config_;
    bool enabled_ = false, available_ = false, pending_ = false;
    bool deferred_logged_ = false;
    bool frozen_logged_ = false;
    bool extended_pending_ = false, raw_extended_logged_ = false;
    bool diagnostic_ever_fixed_ = false, diagnostic_fix_lost_ = false;
    uint64_t diagnostic_state_since_ = 0;
    uint64_t diagnostic_acquisition_since_ = 0;
    void diagnosticFix(bool valid, uint64_t now);
    unsigned extended_errors_ = 0;
    unsigned query_failures_ = 0, power_failures_ = 0;
    uint64_t next_due_ = 0;
    uint64_t next_search_log_ = 0;
    GnssSnapshot fix_{}, published_fix_{};
    GnssMetrics metrics_{}, published_metrics_{};
    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
};
