#pragma once

#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"

// Pin Definitions
#define MOTOR_A_FORWARD_PWM    GPIO_NUM_40
#define MOTOR_A_BACKWARDS_PWM  GPIO_NUM_39
#define MOTOR_B_FORWARD_PWM    GPIO_NUM_42
#define MOTOR_B_BACKWARDS_PWM  GPIO_NUM_41

// Timer & PWM Configuration
#define MCPWM_TIMER_RES_HZ     10000000     // 10 MHz tick resolution (0.1 us per tick)
#define MCPWM_PERIOD_TICKS     500          // 500 ticks @ 10 MHz = 20 kHz PWM frequency

typedef struct {
    mcpwm_cmpr_handle_t comparator;
    mcpwm_gen_handle_t generator_forward;
    mcpwm_gen_handle_t generator_backwards;
    mcpwm_oper_handle_t oper;

    gpio_num_t forward_pin;
    gpio_num_t backwards_pin;
    int going_forward;
} motor_t;

extern motor_t PWM_A;
extern motor_t PWM_B;

// Public Functions
void init_motors(void);
void force_level_on_generator(mcpwm_gen_handle_t* generator_to_change_p, int level);
void set_motor_speed(int motor_id, float duty_percent);
void activate_motor(int motor_id,int is_forward);