#pragma once
#include "../host/esp_timer.h"
struct esp_timer_create_args_t { void (*callback)(void*)=nullptr;void* arg=nullptr;const char* name=nullptr; };
struct HostCanTimer { esp_timer_create_args_t args{};uint64_t deadline=0;bool active=false; };
using esp_timer_handle_t=HostCanTimer*;
namespace host_can_timer {
inline HostCanTimer& timer(){static HostCanTimer t;return t;}
inline int& creationError(){static int value=0;return value;}
inline int& startError(){static int value=0;return value;}
inline void fireDue(){auto& t=timer();if(t.active && uint64_t(esp_timer_get_time())>=t.deadline){t.active=false;t.args.callback(t.args.arg);}}
}
inline int esp_timer_create(const esp_timer_create_args_t* args,esp_timer_handle_t* out){if(host_can_timer::creationError())return host_can_timer::creationError();host_can_timer::timer().args=*args;*out=&host_can_timer::timer();return 0;}
inline int esp_timer_stop(esp_timer_handle_t t){t->active=false;return 0;}
inline int esp_timer_start_once(esp_timer_handle_t t,uint64_t us){if(host_can_timer::startError())return host_can_timer::startError();t->deadline=esp_timer_get_time()+us;t->active=true;return 0;}
