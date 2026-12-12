#pragma once

#include "driver/gpio.h"

// Pin Definitions
#define DIGITAL_LEFT_IR    GPIO_NUM_7
#define DIGITAL_CENTER_IR  GPIO_NUM_6
#define DIGITAL_RIGHT_IR   GPIO_NUM_5

// Track State Macros
#define ON_TRACK           1
#define OFF_TRACK          0

// IR Sensor State Struct
typedef struct {
    int left_state;
    int center_state;
    int right_state;
} IR;


// Public Functions
void init_IR(void);
void update_IR_readings(IR*);