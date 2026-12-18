#pragma once
#include <atomic>
#include <cstdint>
namespace host_timer {
inline std::atomic<int64_t>& nowUs() { static std::atomic<int64_t> value{0}; return value; }
inline void setMs(uint64_t ms) { nowUs().store(static_cast<int64_t>(ms * 1000)); }
}
inline int64_t esp_timer_get_time() { return host_timer::nowUs().load(); }
