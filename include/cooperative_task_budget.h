#pragma once
#include <stdint.h>

// Bounds consecutive ready-task work, independently of notification counts.
// A call to taskYIELD or a notification take is NOT a proven blocking point.
class CooperativeTaskBudget {
public:
    explicit CooperativeTaskBudget(uint64_t now, uint32_t limit_us = 4000,
                                   unsigned limit_turns = 32)
        : since_(now), limit_us_(limit_us), limit_turns_(limit_turns) {}
    bool exhausted(uint64_t now) {
        return ++turns_ >= limit_turns_ || now < since_ || now - since_ >= limit_us_;
    }
    void blocked(uint64_t now) { since_ = now; turns_ = 0; }
private:
    uint64_t since_;
    uint32_t limit_us_;
    unsigned limit_turns_, turns_ = 0;
};
