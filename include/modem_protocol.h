#pragma once
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace modem_protocol {
enum class Frame { none, line, invalid };
enum class CommandResult { none, success, partial_success, failed };
class Lines {
public:
    Frame feed(uint8_t c) {
        if (c == '\r' || c == '\n') {
            if (discard_) { reset(); return Frame::none; }
            if (!used_) return Frame::none;
            data_[used_] = 0; used_ = 0; return Frame::line;
        }
        if (discard_) return Frame::none;
        if ((c < 32 && c != '\t') || c > 126 || used_ == sizeof(data_) - 1) {
            // line() keeps the discarded prefix readable for the caller's diagnostics.
            data_[used_] = 0; invalid_byte_ = c;
            discard_ = true; used_ = 0; return Frame::invalid;
        }
        data_[used_++] = static_cast<char>(c);
        return Frame::none;
    }
    const char* line() const { return data_; }
    uint8_t invalidByte() const { return invalid_byte_; }
    bool partial() const { return used_ || discard_; }
    void reset() { used_ = 0; discard_ = false; }
private:
    char data_[512]{};
    size_t used_ = 0;
    bool discard_ = false;
    uint8_t invalid_byte_ = 0;
};
inline bool starts(const char* s, const char* p) { return strncmp(s, p, strlen(p)) == 0; }
inline bool error(const char* s) {
    return !strcmp(s, "ERROR") || starts(s, "+CME ERROR:") || starts(s, "+CMS ERROR:");
}
inline int integer(const char* s, const char* prefix) {
    if (!starts(s, prefix)) return -1;
    char* end = nullptr;
    const char* value = s + strlen(prefix);
    long n = strtol(value, &end, 10);
    if (end == value || n < 0 || n > 255) return -1;
    while (*end == ' ') ++end;
    return *end == 0 ? static_cast<int>(n) : -1;
}
// Interrogazione: <n>,<stat>. Notifica URC: <stat>[,"tac","ci",<AcT>].
// Sul firmware reale TAC e CI possono arrivare anche senza virgolette.
inline int registration(const char* s, bool& query) {
    query = false;
    if (!starts(s, "+CEREG:")) return -1;
    char* end = nullptr;
    const char* first = s + 7;
    long a = strtol(first, &end, 10);
    if (end == first || a < 0 || a > 5) return -1;
    while (*end == ' ') ++end;
    if (!*end) return static_cast<int>(a);
    if (*end++ != ',') return -1;
    while (*end == ' ') ++end;
    if (*end == '"') return static_cast<int>(a);
    const char* second = end;
    const char* comma = strchr(second, ',');
    size_t field_size = comma ? static_cast<size_t>(comma - second) : strlen(second);
    while (field_size && second[field_size - 1] == ' ') --field_size;
    // Lo stat della query è una singola cifra; un TAC esadecimale ha più caratteri.
    if (field_size == 4 && comma) {
        for (size_t i = 0; i < field_size; ++i)
            if (!((second[i] >= '0' && second[i] <= '9') ||
                  (second[i] >= 'A' && second[i] <= 'F') ||
                  (second[i] >= 'a' && second[i] <= 'f'))) return -1;
        return static_cast<int>(a);
    }
    long b = strtol(second, &end, 10);
    if (end == second || a > 2 || b < 0 || b > 5) return -1;
    while (*end == ' ') ++end;
    if (*end && *end != ',') return -1;
    query = true;
    return static_cast<int>(b);
}
// apn=nullptr verifica il dato PDP richiesto senza confrontare il valore APN.
inline bool context(const char* s, int cid, const char* apn) {
    int found = -1, consumed = 0;
    char type[16]{}, value[128]{};
    if (sscanf(s, "+CGDCONT: %d,\"%15[^\"]\",\"%127[^\"]\"%n",
               &found, type, value, &consumed) != 3 || !consumed) return false;
    return (s[consumed] == 0 || s[consumed] == ',') && found == cid &&
           !strcmp(type, "IP") && (!apn || !strcmp(value, apn));
}
inline bool due(uint32_t now, uint32_t deadline) { return static_cast<int32_t>(now - deadline) >= 0; }
inline uint32_t backoff(unsigned failures) {
    unsigned shift = failures ? (failures - 1) / 2 : 0;
    return shift >= 5 ? 300000 : (15000U << shift);
}
} // fine dello spazio dei nomi modem_protocol
