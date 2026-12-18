#include "gnss_time.h"
#include <cstring>

namespace {
bool digits(const char* s, unsigned n) {
    for (unsigned i = 0; i < n; ++i) if (s[i] < '0' || s[i] > '9') return false;
    return true;
}
unsigned pair(const char* s) { return (s[0] - '0') * 10 + s[1] - '0'; }
bool leap(unsigned y) { return y % 4 == 0 && (y % 100 != 0 || y % 400 == 0); }
}
bool GnssTime::parseUtc(const char* date, const char* time, uint64_t& timestamp_ms) {
    timestamp_ms = 0;
    if (!date || !time || strlen(date) != 6 || strlen(time) < 6 ||
        !digits(date, 6) || !digits(time, 6)) return false;
    const unsigned day = pair(date), month = pair(date + 2), year = 2000 + pair(date + 4);
    const unsigned hour = pair(time), minute = pair(time + 2), second = pair(time + 4);
    const unsigned lengths[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    if (!month || month > 12 || !day || day > lengths[month - 1] + static_cast<unsigned>(month == 2 && leap(year)) ||
        hour > 23 || minute > 59 || second > 59) return false;
    unsigned millis = 0;
    const size_t length = strlen(time);
    if (length > 6) {
        if (time[6] != '.' || length < 8 || length > 10 || !digits(time + 7, length - 7)) return false;
        unsigned scale = 100;
        for (size_t i = 7; i < length; ++i, scale /= 10) millis += (time[i] - '0') * scale;
    }
    uint64_t days = 0;
    for (unsigned y = 1970; y < year; ++y) days += leap(y) ? 366 : 365;
    for (unsigned m = 1; m < month; ++m) days += lengths[m - 1] + (m == 2 && leap(year));
    days += day - 1;
    timestamp_ms = ((days * 24 + hour) * 3600 + minute * 60 + second) * 1000 + millis;
    return true;
}
