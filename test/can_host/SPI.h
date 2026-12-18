#pragma once
#include <stdint.h>
#include <cassert>
constexpr int FSPI = 0, MSBFIRST = 1, SPI_MODE0 = 0;
namespace can_host {
uint8_t transfer(uint8_t value);
void spiApiCall();
}
struct SPISettings {
    SPISettings(uint32_t hz, int order, int mode) { assert(hz == 8000000 && order == MSBFIRST && mode == SPI_MODE0); }
};
struct SPIClass {
    explicit SPIClass(int) {}
    void begin(int sck, int miso, int mosi, int cs) { assert(sck == 4 && miso == 6 && mosi == 5 && cs == 7); }
    void beginTransaction(const SPISettings&) {}
    void endTransaction() {}
    uint8_t transfer(uint8_t value) { can_host::spiApiCall(); return can_host::transfer(value); }
    void transferBytes(const uint8_t* tx, uint8_t* rx, size_t n) {
        can_host::spiApiCall();
        for (size_t i=0;i<n;++i) { const auto byte=can_host::transfer(tx?tx[i]:0); if(rx)rx[i]=byte; }
    }
};
