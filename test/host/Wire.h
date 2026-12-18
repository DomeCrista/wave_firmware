#pragma once
#include <cstdint>
#include <vector>
struct TwoWire {
    bool begin_result = true;
    unsigned begin_calls = 0, timeout_calls = 0;
    int sda = -1, scl = -1;
    uint32_t frequency = 0;
    uint16_t timeout = 0;
    uint8_t address = 0, results[128];
    std::vector<unsigned> probes;
    TwoWire() { for (auto& result : results) result = 2; }
    bool begin(int sda_pin, int scl_pin, uint32_t hz) {
        ++begin_calls; sda = sda_pin; scl = scl_pin; frequency = hz; return begin_result;
    }
    void setTimeOut(uint16_t ms) { ++timeout_calls; timeout = ms; }
    void beginTransmission(uint8_t value) { address = value; }
    uint8_t endTransmission(bool stop) { if (!stop) return 4; probes.push_back(address); return results[address]; }
};
extern TwoWire Wire;
