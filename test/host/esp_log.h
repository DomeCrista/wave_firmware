#pragma once
#ifdef HOST_LOG_CAPTURE
void testLogMessage(const char*, const char*);
#ifdef HOST_LOG_CAPTURE_FORMATTED
#include <cstdio>
template <typename... Args> void testLog(const char* tag, const char* format, Args... args) {
    char text[1536]; std::snprintf(text, sizeof(text), format, args...); testLogMessage(tag, text);
}
#else
template <typename... Args> void testLog(const char* tag, const char* format, Args...) { testLogMessage(tag, format); }
#endif
#else
template <typename... Args> void testLog(const char*, const char*, Args...) {}
#endif
enum esp_log_level_t { ESP_LOG_NONE, ESP_LOG_ERROR, ESP_LOG_WARN, ESP_LOG_INFO, ESP_LOG_DEBUG };
inline void esp_log_level_set(const char*, esp_log_level_t) {}
#define ESP_LOG_LEVEL(level, ...) do { (void)(level); testLog(__VA_ARGS__); } while (0)
#define ESP_LOGI(...) testLog(__VA_ARGS__)
#define ESP_LOGW(...) testLog(__VA_ARGS__)
#define ESP_LOGE(...) testLog(__VA_ARGS__)
#define ESP_LOGD(...) testLog(__VA_ARGS__)
