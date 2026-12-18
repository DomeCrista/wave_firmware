#pragma once
#include "driving/types.h"

namespace driving {

// Every tick (100 Hz) for the last capacity ticks. Source of exact peaks and of the 20 Hz trace.
// Indices are monotonic; consecutive indices are consecutive ticks.
class TickHistory {
public:
    static constexpr unsigned capacity = 3000; // 30 s at 10 ms
    void push(const TickSample& s) { data_[written_ % capacity] = s; ++written_; }
    uint64_t begin() const { return written_ > capacity ? written_ - capacity : 0; }
    uint64_t end() const { return written_; }
    bool contains(uint64_t index) const { return index >= begin() && index < end(); }
    const TickSample& at(uint64_t index) const { return data_[index % capacity]; }
    // First index with time >= time_us; end() if none.
    uint64_t lowerBound(uint64_t time_us) const {
        uint64_t low = begin(), high = end();
        while (low < high) {
            const uint64_t middle = low + (high - low) / 2;
            if (at(middle).time_us < time_us) low = middle + 1; else high = middle;
        }
        return low;
    }
private:
    TickSample data_[capacity]{};
    uint64_t written_ = 0;
};

}
