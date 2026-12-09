#pragma once

#include <stdbool.h>
#include <stdint.h>

void drv8313_init(void);
void drv8313_enable(bool on);
void drv8313_set_pwm3(float da, float db, float dc);
void drv8313_coast(void);
bool drv8313_faulted(void);
