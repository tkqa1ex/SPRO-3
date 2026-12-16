#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gptimer.h"
#include "constants.h" // Where PI, PD, SET_VELOCITY, etc. are defined

// Shared state variables (defined in control.c)
extern volatile int dummy_we_are_fucked;
extern PI velocity_control_A;
extern PI velocity_control_B;
extern PD steering_control;
extern float base_v;

// Hardware timer & control loop initialization
void init_hardware_timer(int alarm_count, int ISSR_INDEX);
void init_velocity_control(void);
void init_steering_control(void);
void init_control(void);

// Velocity & safety calculation helpers
float get_safe_velocity(float velocity, int64_t min_distance_cm);
float get_velocity(int motor_id, int direction);

#endif // CONTROL_H