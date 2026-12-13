#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "constants.h"


#define MOTOR_A_FORWARD_PWM  GPIO_NUM_40
#define MOTOR_A_BACKWARDS_PWM  GPIO_NUM_39
#define MOTOR_B_FORWARD_PWM    GPIO_NUM_41
#define MOTOR_B_BACKWARDS_PWM  GPIO_NUM_42


// Timer & PWM Configuration
#define MCPWM_TIMER_RES_HZ  10000000     // 10 MHz tick resolution (0.1 us per tick)
#define MCPWM_PERIOD_TICKS  500         // 500 ticks @ 10 MHz = 20 kHz PWM frequency

// struct so i can change parameters that are needed in a function without having to go everywhere to add the new parameter 
// also makes code reading easier
typedef struct {
    mcpwm_cmpr_handle_t comparator;
    mcpwm_gen_handle_t generator_forward;
    mcpwm_gen_handle_t generator_backwards;
    mcpwm_oper_handle_t oper;

    gpio_num_t forward_pin;
    gpio_num_t backwards_pin;
    int motor_id;
} motor_t;

motor_t PWM_A = {
    .forward_pin = MOTOR_A_FORWARD_PWM,
    .backwards_pin = MOTOR_A_BACKWARDS_PWM,
    .motor_id = MOTOR_A
};
motor_t PWM_B = {
    .forward_pin = MOTOR_B_FORWARD_PWM,
    .backwards_pin = MOTOR_B_BACKWARDS_PWM,
    .motor_id = MOTOR_B
};

static mcpwm_timer_handle_t timer = NULL;
void init_generator(mcpwm_oper_handle_t oper, mcpwm_cmpr_handle_t* comparator_p, mcpwm_gen_handle_t* generator_p, int channel) {
    mcpwm_generator_config_t generator_config = {
        .gen_gpio_num = channel,
    };
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &generator_config, generator_p));

    // Set output HIGH when timer resets to zero (TEZ)
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
        *generator_p,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)
    ));

    // Set output LOW when timer reaches the comparator threshold
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        *generator_p,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, *comparator_p, MCPWM_GEN_ACTION_LOW)
    ));
}


void force_level_on_generator(mcpwm_gen_handle_t* generator_to_change_p, int level) {
    // force a level, so that u can change the same pwm_unit between forward and backward
    ESP_ERROR_CHECK(mcpwm_generator_set_force_level(*generator_to_change_p, level, true));
}


void init_timer(mcpwm_timer_handle_t* timer_p) {
    mcpwm_timer_config_t timer_config = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = MCPWM_TIMER_RES_HZ, // frequency of the signal, 10MHz
        .period_ticks = MCPWM_PERIOD_TICKS, // number of ticks per period
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, timer_p));
}

void activate_motor(int motor_id,int is_forward) {
    motor_t *motor = NULL;
    if (motor_id == MOTOR_A) {
        motor = &PWM_A;
    } else if (motor_id == MOTOR_B) {
        motor = &PWM_B;
    }

    if (is_forward == 1) {
        force_level_on_generator(&motor->generator_backwards, 0); // 0 forces LOW
        force_level_on_generator(&motor->generator_forward, -1);  // -1 means let the PWM do its thing
    } else {
        force_level_on_generator(&motor->generator_forward, 0);  
        force_level_on_generator(&motor->generator_backwards, -1); 
    }
}

void init_pwm(motor_t* motor) {
    mcpwm_operator_config_t operator_config = {
        .group_id = 0,
    };
    ESP_ERROR_CHECK(mcpwm_new_operator(&operator_config, &motor->oper));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(motor->oper, timer));

    // Create Comparator
    mcpwm_comparator_config_t comparator_config = {
        .flags.update_cmp_on_tez = true, // Update duty cycle safely when timer equals zero (prevents glitches)
    };
    ESP_ERROR_CHECK(mcpwm_new_comparator(motor->oper, &comparator_config, &motor->comparator));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(motor->comparator, 0)); // Start at 0% duty

    init_generator(motor->oper, &motor->comparator, &motor->generator_forward, motor->forward_pin);
    init_generator(motor->oper, &motor->comparator, &motor->generator_backwards, motor->backwards_pin);

    activate_motor(motor->motor_id,1);
}


// main 3 functions that are going to be used

void init_motors(void) {
    init_timer(&timer);

    init_pwm(&PWM_A);
    init_pwm(&PWM_B);

    // Enable and start the MCPWM timer once after all operators are connected
    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));
}

// Helper: Set motor speed (0.0% to +100.0%)
void set_motor_speed(int motor_id, float duty_percent) {
    motor_t *motor = NULL;
    if (motor_id == MOTOR_A) {
        motor = &PWM_A;
    } else if (motor_id == MOTOR_B) {
        motor = &PWM_B;
    }
    // if (duty_percent < 0.0f && motor->going_forward == 1) {
    //     activate_motor(motor,0);
    //     duty_percent *= -1.0;
    // } else if (duty_percent > 0.0f && motor->going_forward == 0) {
    //     activate_motor(motor,1);
    // }

    if (duty_percent > 100.0f) {
        duty_percent = 100.0f;
    }
    if (duty_percent < 0.0f) {
        duty_percent = 0.0f;
    }
    // if (duty_percent < -100.0f) {
    //     duty_percent = -100.0f;
    // }
    // convert the duty_percent into ticks
    uint32_t compare_ticks = (uint32_t)((duty_percent / 100.0f) * MCPWM_PERIOD_TICKS);
    // set the pwm for the needed comparator
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(motor->comparator, compare_ticks));
}

// !!!!!!!!!!!!!! REMEMBER TO ALWAYS HAVE BOTH PWMS CALMPED TO 0 BEFORE SWITCHING THE GENERATOR
// OTHERWISE U CAN SHORT THE THINGIES IF THE MOTOR DRIVER DOESNT HAVE PROTECTION (in our case it does, but apparently still can cause som problems)