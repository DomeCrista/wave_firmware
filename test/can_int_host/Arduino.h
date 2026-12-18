#pragma once
#include "../can_host/Arduino.h"
#include <string>
#include <vector>
#include <cstdarg>
#include <cstdio>
#include <cassert>
struct CanIntSerial {
    std::vector<std::string> lines;
    void begin(unsigned baud) { assert(baud==115200); }
    void println(const char* line) { lines.emplace_back(line); }
    void printf(const char* format, ...) {
        char buffer[1024]; va_list args; va_start(args,format);
        const int size=vsnprintf(buffer,sizeof(buffer),format,args); va_end(args);
        assert(size>=0 && size<int(sizeof(buffer))); lines.emplace_back(buffer);
    }
};
extern CanIntSerial Serial;
