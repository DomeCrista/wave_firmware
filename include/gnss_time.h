#pragma once
#include <cstdint>

// UTC conversion shared by the GNSS parser and telemetry. No system clock mutation.
class GnssTime {
public:
    static bool parseUtc(const char* date, const char* time, uint64_t& timestamp_ms);
};
