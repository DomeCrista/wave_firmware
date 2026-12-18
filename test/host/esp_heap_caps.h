#pragma once
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <mutex>

constexpr uint32_t MALLOC_CAP_8BIT = 1, MALLOC_CAP_SPIRAM = 2, MALLOC_CAP_INTERNAL = 4;
namespace host_heap {
struct Allocation { size_t bytes; uint32_t caps; };
struct State {
    std::mutex lock;
    std::map<void*, Allocation> allocations;
    unsigned fail_spiram = 0, fail_internal = 0;
    size_t spiram_frees = 0, internal_frees = 0;
    size_t internal_attempts = 0;
};
inline State& state() { static State value; return value; }
inline void failNext(uint32_t caps, unsigned count = 1) {
    auto& s = state(); std::lock_guard<std::mutex> guard(s.lock);
    (caps & MALLOC_CAP_SPIRAM ? s.fail_spiram : s.fail_internal) = count;
}
inline size_t liveBytes(uint32_t caps) {
    auto& s = state(); std::lock_guard<std::mutex> guard(s.lock);
    size_t bytes = 0;
    for (const auto& item : s.allocations) if (item.second.caps & caps) bytes += item.second.bytes;
    return bytes;
}
inline size_t liveBlocks(uint32_t caps) {
    auto& s = state(); std::lock_guard<std::mutex> guard(s.lock);
    size_t count = 0;
    for (const auto& item : s.allocations) if (item.second.caps & caps) ++count;
    return count;
}
inline size_t frees(uint32_t caps) {
    auto& s = state(); std::lock_guard<std::mutex> guard(s.lock);
    return caps & MALLOC_CAP_SPIRAM ? s.spiram_frees : s.internal_frees;
}
inline size_t internalAttempts() {
    auto& s = state(); std::lock_guard<std::mutex> guard(s.lock); return s.internal_attempts;
}
}
inline void* heap_caps_malloc(size_t size, uint32_t caps) {
    assert(caps & MALLOC_CAP_8BIT);
    assert(bool(caps & MALLOC_CAP_SPIRAM) != bool(caps & MALLOC_CAP_INTERNAL));
    auto& s = host_heap::state(); std::lock_guard<std::mutex> guard(s.lock);
    if (caps & MALLOC_CAP_INTERNAL) ++s.internal_attempts;
    auto& failures = caps & MALLOC_CAP_SPIRAM ? s.fail_spiram : s.fail_internal;
    if (failures) { --failures; return nullptr; }
    // Model allocator rounding so tests distinguish logical and allocated bytes.
    const size_t allocated = (size + 15) & ~size_t(15);
    void* ptr = std::malloc(allocated);
    if (ptr) s.allocations.emplace(ptr, host_heap::Allocation{allocated, caps});
    return ptr;
}
inline size_t heap_caps_get_allocated_size(void* ptr) {
    auto& s = host_heap::state(); std::lock_guard<std::mutex> guard(s.lock);
    const auto found = s.allocations.find(ptr); assert(found != s.allocations.end());
    return found->second.bytes;
}
inline void heap_caps_free(void* ptr) {
    if (!ptr) return;
    auto& s = host_heap::state(); std::lock_guard<std::mutex> guard(s.lock);
    const auto found = s.allocations.find(ptr);
    assert(found != s.allocations.end()); // Detect double frees and foreign ownership.
    if (found->second.caps & MALLOC_CAP_SPIRAM) ++s.spiram_frees;
    else ++s.internal_frees;
    s.allocations.erase(found); std::free(ptr);
}
