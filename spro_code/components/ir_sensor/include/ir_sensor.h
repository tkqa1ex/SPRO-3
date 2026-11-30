#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// Semaphore to trigger an on-demand reading of the center IR sensor from other files
extern SemaphoreHandle_t READ_CENTER_IR_sem;

// Initializes ADC1, configures channels 4-6, sets up calibration, and spawns the IR tasks
void init_analog(void);