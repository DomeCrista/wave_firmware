#include "Arduino.h"
#include "driver/gpio.h"
#include "freertos/task.h"
CanTestGpio GPIO;
CanIntSerial Serial;
namespace can_host {
uint32_t now=0,notifications=0;
int irq_pin=-1,irq_mode=-1,int_level=HIGH,api_level_override=-1,create_result=pdPASS;
unsigned gpio_reads=0,task_creates=0,install_calls=0,add_calls=0,remove_calls=0,software_writes=0;
void (*created_task)(void*)=nullptr;
void (*isr)(void*)=nullptr;
void (*on_enable)()=nullptr;
bool service_installed=false,fake_handler_registered=false,irq_enabled=false;
int install_result=ESP_OK,add_result=ESP_OK,intr_type=0;
void chipSelect(int) { assert(false && "Isolated CAN INT firmware must never use SPI"); }
void assertIntInitOrder() { assert(false && "Isolated firmware uses explicit IDF input configuration"); }
void dispatch() {
    GPIO.pcpu_int=GPIO.status;
    if(irq_enabled && isr && (GPIO.status&(can_int::mask)))isr(nullptr);
    GPIO.status &= ~(can_int::mask);GPIO.pcpu_int &= ~(can_int::mask);
}
void writeStatusW1ts(uint32_t value) {
    assert(value==(can_int::mask));++software_writes;GPIO.status|=value;dispatch();
}
void setInput(int level) {
    const int previous=int_level;int_level=level;
    if(level)GPIO.in|=can_int::mask;else GPIO.in &= ~(can_int::mask);
    if(previous==HIGH && level==LOW){GPIO.status|=can_int::mask;dispatch();}
}
}
#include "../src/can_int_diagnostic.cpp"
void runUntil(uint32_t target) { while(can_host::now<target){host_timer::setMs(can_host::now);loop();} }
int main() {
    setup();assert(ready && GPIO.pin[can_int::pin].int_type==2 && can_host::irq_enabled);
    runUntil(10000);assert(probe.snapshot().calls==0 && rearms==0 && injections==0);
    runUntil(20000);assert(probe.snapshot().calls==0 && rearms>=1249 && injections==0);
    runUntil(20102);
    auto stats=probe.snapshot();
    assert(injections==1 && can_host::software_writes==1 && stats.calls==1);
    assert(stats.raw_high==1 && stats.api_high==1 && stats.pending==1 && stats.stable_disagreement==0);
    runUntil(22000);can_host::setInput(LOW);loop();can_host::setInput(HIGH);
    stats=probe.snapshot();assert(stats.calls==2 && stats.raw_low==1 && stats.api_low==1);
    runUntil(35000);
    assert(phase.load()==3 && can_host::irq_enabled && injections==1 && can_host::software_writes==1);
    assert(probe.snapshot().calls==2 && polled_low>0 && sampled_falls==1);
    assert(!(GPIO.enable&(can_int::mask)) && (GPIO.in&(can_int::mask)) && GPIO.func_out_sel_cfg[can_int::pin].func_sel==256);
    assert(can_host::task_creates==0);
    puts("CAN INT isolated firmware passed: actual setup/loop, 10s continuous HIGH, 10s clean rearms, one declared software injection HIGH, real LOW edge, automatic continuous restore, no SPI/modem tasks");
}
