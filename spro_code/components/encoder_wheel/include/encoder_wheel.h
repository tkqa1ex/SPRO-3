#ifndef PULSE_COUNTER_H
#define PULSE_COUNTER_H

#include <stdint.h>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

#define PCNT_HIGH_LIMIT    32767
#define PCNT_LOW_LIMIT    -32768

#define MOTOR_A_FORWARD    GPIO_NUM_40
#define MOTOR_A_BACKWARDS  GPIO_NUM_39
#define MOTOR_B_FORWARD    GPIO_NUM_42
#define MOTOR_B_BACKWARDS  GPIO_NUM_41

typedef enum {
    MOTOR_A = 0,
    MOTOR_B = 1
} motor_id_t;

void init_pulse_counter(void);
int get_pulse_count(motor_id_t motor);
void reset_pulse_count(motor_id_t motor);

#endif // PULSE_COUNTER_H