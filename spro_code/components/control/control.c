#include "control.h"
#include <math.h>
#include "esp_sleep.h"
#include "esp_err.h"
#include "esp_attr.h"
#include "constants.h"
#include "ir_sensor.h"
#include "encoder_wheel.h"
#include "motor_pwm.h"
#include "ultrasonic.h" // Where last_recorded_distance is declared

static TaskHandle_t steering_control_handle = NULL;
static TaskHandle_t velocity_control_motor_A_handle = NULL;
static TaskHandle_t velocity_control_motor_B_handle = NULL;
static IR ir_sensor = {};
volatile int dummy_we_are_fucked = 0;
bool found_the_track;
typedef enum {
    STATE_FORWARD_FOLLOW = 0,
    STATE_TURN_1_LEAVE_LINE = 1,
    STATE_TURN_1_CATCH_LINE = 2,
    STATE_RETURN_FOLLOW = 3,
    STATE_TURN_2_CATCH_LINE = 4,
} car_state_t;

// this is the interrupt function
// IRAM_ATTR -> places it in ram, not flash 
static bool IRAM_ATTR on_timer_alarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_data) {
    // timer - handle to the thing that trigerred it, for when u have same callback function for more clocks, and want to know who called
    // edata - contains: counter value when irs was shot 
    // user_data - whatever u put as the third thing in gptimer_register_event_callbacks, could be a handle
    BaseType_t high_task_awoken = pdFALSE;
    
    // like a fast binary semaphor to the assigned task
    // not using user_data as a pointer since in our case the pointer is the information
    // its not rly a pointer to sth but the information itself trasmitted in this way
    // cause the parameter list demanded it
    if ((int)user_data == STEERING_CONTROL_ISSR_INDEX) {
        vTaskNotifyGiveFromISR(steering_control_handle, &high_task_awoken);
    } else if ((int)user_data == VELOCITY_CONTROL_ISSR_INDEX){
        // wake up both tasks
        vTaskNotifyGiveFromISR(velocity_control_motor_A_handle, &high_task_awoken);
        vTaskNotifyGiveFromISR(velocity_control_motor_B_handle, &high_task_awoken);
    } else {
        // we're fucked if we get here :)
        // MEMORY CORRUPTION GOES BRRR
        dummy_we_are_fucked = 1;
    }
    return (high_task_awoken == pdTRUE); // rapidly switch to a higher priority task, isnt necesarrily dsp_sampling_task
}
// 10000
void init_hardware_timer(int alarm_count, int ISSR_INDEX) {
    gptimer_handle_t gptimer = NULL;
    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000, // 1 MHz (1 tick = 1 µs)
    };
    // gptimer - general purpose timer
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &gptimer));

    gptimer_alarm_config_t alarm_config = {
        .reload_count = 0,
        .alarm_count = alarm_count, 
        .flags.auto_reload_on_alarm = true,
    };
    // sets up the alarm(ISR) parameters
    ESP_ERROR_CHECK(gptimer_set_alarm_action(gptimer, &alarm_config));

    
    gptimer_event_callbacks_t cbs = { .on_alarm = on_timer_alarm };
    // assigns the function to be an ISR
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(gptimer, &cbs, (void*)ISSR_INDEX));

    ESP_ERROR_CHECK(gptimer_enable(gptimer));
    ESP_ERROR_CHECK(gptimer_start(gptimer));
}

PI velocity_control_A, velocity_control_B;
PD steering_control;

static void update_score(int* score,int8_t state) {
    int new_score = 0;
    update_IR_readings(&ir_sensor);
    found_the_track = found_the_track | ir_sensor.left_state | ir_sensor.right_state | ir_sensor.center_state;

    // score doesnt work unless the line has been found
    if (found_the_track == false) {
        *score = 0;
        return;
    }

    if (ir_sensor.left_state == ON_TRACK) {
        new_score -= 3;
    }
    if (ir_sensor.right_state == ON_TRACK) {
        new_score += 3;
    }
    if (ir_sensor.center_state == OFF_TRACK) {
        if (new_score < 0) { 
            new_score -= 4;
        } else if (new_score > 0) {
            new_score += 4;
        } else { // if all the sensors are off track rly try to bring it back
            if (*score < 0) {
                new_score = -SCORE_COMPLETELY_OFF_TRACK;
            } else if (*score >= 0) {
                new_score = SCORE_COMPLETELY_OFF_TRACK;
            } 
        }
    } 
    *score = new_score;
}

float get_safe_velocity(float velocity, int64_t min_distance_cm) {
    if (min_distance_cm >= SLOW_DIST_CM) {
        gpio_set_level(BUZZER_GPIO_NUM,0);
        return velocity;
    }
    
    if (min_distance_cm <= STOP_DIST_CM) {
        gpio_set_level(BUZZER_GPIO_NUM,1);
        return 0.0f;
    }

    const float norm_factor = 1.0f - expf(-DECEL_K * (SLOW_DIST_CM - STOP_DIST_CM));

    float d = (float)min_distance_cm;
    float scale = (1.0f - expf(-DECEL_K * (d - STOP_DIST_CM))) / norm_factor;

    return velocity * scale;
}

// is in cm
float base_v = SET_VELOCITY; 

static void steering_normal_operation(int score) {
    float v_offset = score * steering_control.KP + 
        (score - steering_control.last_score) * DT_STEERING_INVERSE * steering_control.KD
        ;
    
    // turn into cm/s
    v_offset *= 0.01f;
    if (fabs(v_offset) >= 1.0f) {
        base_v = SET_VELOCITY * 0.6f;
    } else {
        base_v = SET_VELOCITY;
    }


    float max_offset = base_v * 2.0f;
    if (v_offset > max_offset) {
        v_offset = max_offset;
    } else if (v_offset < -max_offset) {
        v_offset = -max_offset;
    }

    steering_control.last_score = score; 
    //printf("vel_offset:%.2f\n",base_v);
    float required_vel_A = base_v - v_offset;
    float required_vel_B = base_v + v_offset;
    float local_save_last_read_distance = last_recorded_distance;
    
    required_vel_A = get_safe_velocity(required_vel_A,local_save_last_read_distance);
    required_vel_B = get_safe_velocity(required_vel_B,local_save_last_read_distance);
    
    velocity_control_A.required_velocity = required_vel_A;
    velocity_control_B.required_velocity = required_vel_B;
}



static void control_for_steering(void *pvParameters) {
    while (1) {
        // waiting for the baton to be passed
        // portMAX_DELAY -> wait time for the baton
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Zero CPU usage while waiting
        int score = 0;
        update_score(&score,state);
        switch (state) {
            case STATE_FORWARD_FOLLOW:
                if (max_weight_reached) {
                    state = STATE_TURN_1_LEAVE_LINE; 
                    // stop and wait 2 seconds while buzzing
                    base_v = 0.0f; 
                    velocity_control_A.required_velocity = 0.0f;
                    velocity_control_B.required_velocity = 0.0f;
                    gpio_set_level(BUZZER_GPIO_NUM,true);
                    vTaskDelay(pdMS_TO_TICKS(2000));
                    
                    base_v = MAX_WEIGHT_VELOCITY;
                    // dont forget in control to overtake the state 1 with fixed velocities
                    velocity_control_A.required_velocity = MAX_WEIGHT_VELOCITY / 2.0;
                    velocity_control_B.required_velocity = -MAX_WEIGHT_VELOCITY / 2.0;
                } else if(abs(score) == SCORE_COMPLETELY_OFF_TRACK) { // reached the end of the track
                    state = STATE_TURN_1_LEAVE_LINE;
                    velocity_control_A.required_velocity = base_v / 2.0;
                    velocity_control_B.required_velocity = -base_v / 2.0;
                } else {
                    steering_normal_operation(score);
                }
                break;

            case STATE_TURN_1_LEAVE_LINE:
                if (abs(score) == SCORE_COMPLETELY_OFF_TRACK) {
                    state = STATE_TURN_1_CATCH_LINE;
                }   
                break;

            case STATE_TURN_1_CATCH_LINE:
                if (abs(score) <= 3) {
                    state = STATE_RETURN_FOLLOW;
                } 
                break;

            case STATE_RETURN_FOLLOW:
                if (max_weight_reached) {
                    base_v = MAX_WEIGHT_VELOCITY;
                    gpio_set_level(BUZZER_GPIO_NUM,1);
                } else {
                    base_v = SET_VELOCITY;
                    gpio_set_level(BUZZER_GPIO_NUM,0);
                }

                if (abs(score) == SCORE_COMPLETELY_OFF_TRACK) {
                    state = STATE_TURN_2_CATCH_LINE;
                    velocity_control_A.required_velocity = MAX_WEIGHT_VELOCITY / 2.0;
                    velocity_control_B.required_velocity = -MAX_WEIGHT_VELOCITY / 2.0;
                } else {
                    steering_normal_operation(score);
                }
                break;
            
            case STATE_TURN_2_CATCH_LINE:
                if (abs(score) == 0) {
                    // turn off the esp
                    esp_deep_sleep_start();
                }
                break;
        }
    }
}
// 1 / (500 * 10^-3)
float get_velocity(int motor_id,int direction) {
    int encoder = get_pulse_count(motor_id);
    // in cm
    int testing = 0;
    float velocity;
    if (testing == 1){
        velocity = encoder * ANGLE_PER_COUNT * 2 * PI_CONST * RADIUS_WHEEL_CM / 360.0f * DT_DEBUG_INVERSE;
    } else {
        velocity = encoder * ANGLE_PER_COUNT * 2 * PI_CONST * RADIUS_WHEEL_CM / 360.0f * DT_VELOCITY_INVERSE;
    }
    return velocity;
}




static void control_for_velocity(void *pvParameters) {
    PI *controller = (PI *)pvParameters;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Zero CPU usage while waiting
        // the feedforward term
        // use just a term that remembers its backwards and use velocity as absolute value !!!!!!
        float required_velocity = controller->required_velocity;
        float last_velocity = controller->last_velocity;
        

        // in cm
        float raw_velocity = get_velocity(controller->motor_id,controller->direction);
        float actual_velocity = controller->filter_factor * raw_velocity + 
        (1 - controller->filter_factor) * last_velocity;


        // check to see if a direction change is required
        int required_velocity_direction = (required_velocity >= 0.0f) ? FORWARD_MOTION : BACKWARDS_MOTION;
        if (required_velocity_direction != controller->direction) {
            activate_motor(controller->motor_id,required_velocity_direction);
            controller->direction = required_velocity_direction;
            last_velocity = 0;
            actual_velocity = 0;
            controller->integral = 0;
        }

        controller->last_velocity = actual_velocity;

        required_velocity = fabsf(required_velocity);

        if (required_velocity == 0.0f) {
            controller->pwm = 0;
            set_motor_speed(controller->motor_id,controller->pwm);
            continue;
        }

        if (fabsf(required_velocity - last_velocity) > MAX_VEL_JUMP_CM) {
            if (last_velocity < required_velocity) {
                required_velocity = last_velocity + MAX_VEL_JUMP_CM;
            } else {
                required_velocity = last_velocity - MAX_VEL_JUMP_CM;
            }
        }

        float error = required_velocity - actual_velocity;
 
        controller->integral += error;
        if (controller->integral > controller->integral_limit) {
            controller->integral = controller->integral_limit;
        } else if (controller->integral < -controller->integral_limit) {
            controller->integral = -controller->integral_limit;
        }

        controller->pwm = controller->KS * required_velocity + controller->KF;
        controller->pwm += controller->KP * error + controller->integral * controller->KI * DT_VELOCITY;


        if (controller->pwm > 100.0f) {
            controller->pwm = 100.0f;
        }
        if (controller->pwm < controller->pwm_limit) {
            controller->pwm = controller->pwm_limit;
        }

        set_motor_speed(controller->motor_id,controller->pwm);
    }
}

void init_velocity_control() {
    velocity_control_A.required_velocity = base_v;
    velocity_control_B.required_velocity = base_v;
    velocity_control_A.direction = FORWARD_MOTION;
    velocity_control_B.direction = FORWARD_MOTION;

    // setup of the A motor
    velocity_control_A.motor_id = MOTOR_A;
    velocity_control_A.pwm_limit = 18.0f;

    velocity_control_A.KF = -4.874911f;
    velocity_control_A.KS = 0.922087f;

    velocity_control_A.filter_factor = 0.35f;

    // oscilating value = 70
    // A was overshooting
    // osc value = 30
    velocity_control_A.KP = 17;
    velocity_control_A.KI = 0.0249;
    //velocity_control_A.KI = 0;

    // should never contribute more than 25% of pwm
    // so integral_limit = 1/4 * PWM / (DT_VELOCITY * KI)
    velocity_control_A.integral_limit = PWM_LIMIT_I_TERM * DT_VELOCITY_INVERSE / velocity_control_A.KI;

    // setup of the B motor
    velocity_control_B.motor_id = MOTOR_B;
    velocity_control_B.pwm_limit = 20.0f;

    velocity_control_B.KF = 10.392765f;
    velocity_control_B.KS = 0.609202f;

    velocity_control_B.filter_factor = 0.35f;

    // B is lower than A, making it bigger, it works, they get closer
    // oscilating value = 30
    velocity_control_B.KP = 16;
    // b was overshooting in the long run, 3.6 was okay
    velocity_control_B.KI = 0.007;
    //velocity_control_B.KI = 0;
    velocity_control_B.integral_limit = PWM_LIMIT_I_TERM * DT_VELOCITY_INVERSE / velocity_control_B.KI;
}
/*
v = 20cm/s:
    - kp = 180, kd = 6

v = 25cm/s:
    - kp = 185, kd = 9.2

V = 30cm/s
    - kp = 200, kd = 10.55 -> pretty stable
*/

void init_steering_control() {
    steering_control.KP = 0.04 * SET_VELOCITY * SET_VELOCITY + 164;
    steering_control.KD = -0.037f * SET_VELOCITY * SET_VELOCITY + 2.305f * SET_VELOCITY - 25.3f;
    steering_control.last_score = 0;
}

void init_control() {
    init_velocity_control();
    init_steering_control();

    xTaskCreatePinnedToCore(control_for_steering, "controls the steering of the car", 4096, NULL, 20, &steering_control_handle, 1);
    xTaskCreatePinnedToCore(control_for_velocity, "velocity controller motor A", 4096, &velocity_control_A, 21, &velocity_control_motor_A_handle, 1);
    xTaskCreatePinnedToCore(control_for_velocity, "velocity controller motor B", 4096, &velocity_control_B, 21, &velocity_control_motor_B_handle, 1);

    init_hardware_timer(VELOCITY_DT_TICKS,VELOCITY_CONTROL_ISSR_INDEX);
    init_hardware_timer(STEERING_DT_TICKS,STEERING_CONTROL_ISSR_INDEX);
}