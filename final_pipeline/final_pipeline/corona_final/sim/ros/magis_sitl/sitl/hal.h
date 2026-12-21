#pragma once
#include <stdint.h>

bool hal_memory_ok();
void hal_set_time_us(uint64_t t);
uint64_t hal_time_us();
uint16_t hal_motor(int i);
void hal_set_battery_dV(uint16_t dV);
void hal_set_battery_mV(uint16_t mV);
