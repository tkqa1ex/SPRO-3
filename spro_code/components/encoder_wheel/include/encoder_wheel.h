#ifndef PULSE_COUNTER_H
#define PULSE_COUNTER_H

#include <stdint.h>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

#define PCNT_HIGH_LIMIT    32767
#define PCNT_LOW_LIMIT    -32768

#define MOTOR_A_FORWARD_ENCODER    GPIO_NUM_1
#define MOTOR_A_BACKWARDS_ENCODER  GPIO_NUM_2
#define MOTOR_B_FORWARD_ENCODER    GPIO_NUM_17
#define MOTOR_B_BACKWARDS_ENCODER  GPIO_NUM_18

typedef enum {
    MOTOR_A = 0,
    MOTOR_B = 1
} motor_id_t;

void init_pulse_counter(void);
int get_pulse_count(motor_id_t motor);
void reset_pulse_count(motor_id_t motor);

#endif // PULSE_COUNTER_H