#pragma once
#include "gnss_service.h"
#include "telemetry.pb.h"

// Call once when creating an envelope. This function only uses the supplied RAM copy.
// Serialization freezes these values; a backlog sender must reuse those payload bytes.
void captureGnss(telemetry_TelemetryEnvelopeV4& envelope, const GnssSnapshot& fix,
                 uint64_t now_uptime_ms, uint32_t fresh_threshold_ms = gnss_config::GNSS_FIX_FRESHNESS_MS);

void captureGnss(telemetry_TelemetryEnvelopeV5& envelope, const GnssSnapshot& fix,
                 uint64_t now_uptime_ms, uint32_t fresh_threshold_ms = gnss_config::GNSS_FIX_FRESHNESS_MS);
