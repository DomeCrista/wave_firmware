#pragma once
#include "FreeRTOS.h"
#include <cassert>
#include "esp_timer.h"
#include "esp_freertos_hooks.h"
using TaskHandle_t = void*;
namespace can_host {
extern uint32_t notifications, now;
extern int create_result;
extern unsigned task_creates;
extern void (*created_task)(void*);
struct SchedulerStop {};
struct SchedulerModel {
    bool running = false;
    unsigned takes = 0, blocked_waits = 0, delays = 0, zero_delays = 0, idle_runs = 0;
    uint64_t blocked_us = 0;
    unsigned max_takes = 1000;
    unsigned stack_scans = 0;
    uint32_t spi_byte_us = 0;
    void (*before_take)() = nullptr;
    void (*after_block)() = nullptr;
    void (*after_notify_wait)() = nullptr;
};
inline SchedulerModel& scheduler() { static SchedulerModel value; return value; }
inline void advanceTicks(uint32_t ticks) {
    now += ticks * portTICK_PERIOD_MS;
    if(!scheduler().running)return;
    const auto us=uint64_t(ticks)*portTICK_PERIOD_MS*1000;
    scheduler().blocked_us+=us;host_timer::nowUs().fetch_add(us);
    if(ticks){++scheduler().idle_runs;if(idleCallback())assert(idleCallback()());}
    if(ticks && scheduler().after_block)scheduler().after_block();
}
}
inline TaskHandle_t xTaskGetCurrentTaskHandle() { return reinterpret_cast<void*>(1); }
inline void xTaskNotifyGive(TaskHandle_t task) {assert(task==xTaskGetCurrentTaskHandle());++can_host::notifications;}
inline void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t* woken) {
    assert(task == xTaskGetCurrentTaskHandle());
    ++can_host::notifications;
    if (woken) *woken = pdTRUE;
}
inline uint32_t ulTaskNotifyTake(BaseType_t clear, uint32_t timeout) {
    assert(clear == pdTRUE && timeout <= 1);
    auto& model=can_host::scheduler();
    if(model.running){
        if(++model.takes>model.max_takes)throw can_host::SchedulerStop{};
        if(model.before_take)model.before_take();
        if(!can_host::notifications && timeout){
            ++model.blocked_waits;
            auto& timer=host_can_timer::timer();
            if(timer.active && timer.deadline<=uint64_t(esp_timer_get_time())+timeout*portTICK_PERIOD_MS*1000){
                host_timer::nowUs().store(timer.deadline);can_host::now=timer.deadline/1000;
                ++model.idle_runs;if(can_host::idleCallback())assert(can_host::idleCallback()());
                host_can_timer::fireDue();
            }else can_host::advanceTicks(timeout);
            if(model.after_notify_wait)model.after_notify_wait();
        }
    }
    const auto count = can_host::notifications;
    can_host::notifications = 0;
    return count;
}
inline BaseType_t xTaskCreate(void (*entry)(void*), const char*, unsigned stack, void*, unsigned priority, TaskHandle_t* handle) {
    assert(stack >= 4096 && priority == 3);
    ++can_host::task_creates;
    if (can_host::create_result != pdPASS) return can_host::create_result;
    can_host::created_task = entry;
    *handle = xTaskGetCurrentTaskHandle();
    return pdPASS;
}
inline void vTaskDelay(uint32_t ticks) {
    if(can_host::scheduler().running){
        if(ticks)++can_host::scheduler().delays;else ++can_host::scheduler().zero_delays;
        if(can_host::scheduler().delays>can_host::scheduler().max_takes)throw can_host::SchedulerStop{};
    }
    can_host::advanceTicks(ticks);
}
inline void vTaskSuspend(void*) { if(can_host::scheduler().running)throw can_host::SchedulerStop{}; }
inline uint32_t xTaskGetTickCount() { return can_host::now / portTICK_PERIOD_MS; }
inline unsigned xPortGetCoreID() { return 0; }
inline unsigned uxTaskGetStackHighWaterMark(TaskHandle_t) { ++can_host::scheduler().stack_scans;return 3072; }
#define taskYIELD() do {} while (0)
