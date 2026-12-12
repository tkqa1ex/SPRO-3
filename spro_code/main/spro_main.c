#include <stdio.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

#include "soc/timer_group_struct.h"
#include "hal/timer_ll.h"
#include "esp_private/periph_ctrl.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_timer.h"
#include "driver/gptimer.h"


#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"  

#include "ir_sensor.h"
#include "ultrasonic.h"
#include "encoder_wheel.h"
#include "motor_pwm.h"
#include "constants.h"



static TaskHandle_t steering_control_handle = NULL;
static TaskHandle_t velocity_control_motor_A_handle = NULL;
static TaskHandle_t velocity_control_motor_B_handle = NULL;
static IR ir_sensor = {};
volatile int dummy_we_are_fucked = 0;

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

static void update_score(int* score) {
    *score = 0;
    update_IR_readings(&ir_sensor);
    if (ir_sensor.left_state == ON_TRACK) {
        *score -= 2;
    }
    if (ir_sensor.right_state == ON_TRACK) {
        *score += 2;
    }
    if (ir_sensor.center_state == OFF_TRACK) {
        if (*score < 0) {
            *score -= 3;
        } else {
            *score += 3;
        }
    }
}


// is in cm
float base_v = SET_VELOCITY; 
static void control_for_steering(void *pvParameters) {
    int score = 0;
    while (1) {
        // waiting for the baton to be passed
        // portMAX_DELAY -> wait time for the baton
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Zero CPU usage while waiting
        update_score(&score);
        steering_control.integral += score;
        float v_offset = score * steering_control.KP + 
            (score - steering_control.last_score) * DT_STEERING_INVERSE * steering_control.KD
            ;
        // turn into cm/s
        v_offset *= 0.01f;
        if (v_offset >= 2) {
            base_v = SET_VELOCITY * 0.4f;
        } else {
            base_v = SET_VELOCITY;
        }
        steering_control.last_score = score; 
        if (ultrasonic_stop == false) {
            velocity_control_A.required_velocity = base_v - v_offset;
            velocity_control_B.required_velocity = base_v + v_offset;
        } else {
            velocity_control_A.required_velocity = 0;
            velocity_control_B.required_velocity = 0;
        }

    }
}
// 1 / (500 * 10^-3)
float get_velocity(int motor_id) {
    int encoder = get_pulse_count(motor_id);
    // in cm
    float velocity = encoder * ANGLE_PER_COUNT * 2 * PI_CONST * RADIUS_WHEEL_CM / 360.0f * DT_VELOCITY_INVERSE;
    // float velocity = encoder * ANGLE_PER_COUNT * 2 * PI_CONST * RADIUS_WHEEL_CM / 360.0f * DT_DEBUG_INVERSE;
    return velocity;
}



// do not forget that if encoder is 0 or 

static void control_for_velocity(void *pvParameters) {
    PI *controller = (PI *)pvParameters;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Zero CPU usage while waiting
        // the feedforward term
        float required_velocity = controller->required_velocity;
        float last_velocity = controller->last_velocity;
        controller->pwm = controller->KF * required_velocity + controller->KS;

        // in cm
        float actual_velocity = controller->filter_factor * get_velocity(controller->motor_id) + 
        (1 - controller->filter_factor) * last_velocity;
        controller->last_velocity = actual_velocity;
        float error = required_velocity - actual_velocity;
 
        controller->integral += error;
        if (controller->integral > controller->integral_limit) {
            controller->integral = controller->integral_limit;
        }

        if (actual_velocity == 0) {
            controller->integral = 0;
        }
        controller->pwm += controller->KP * error + controller->integral * controller->KI * DT_VELOCITY;
        //printf("Motor %d:%.2f\n",controller->motor_id,controller->pwm);
        if (controller->pwm < pwm_lower_limit) {
            controller->pwm = pwm_lower_limit;
        }
        if (controller->pwm > 100.0f) {
            controller->pwm = 100.0f;
        }
        set_motor_speed(controller->motor_id,controller->pwm);
        // calculate error
        // and update
    }
}

void init_velocity_control() {
    velocity_control_A.required_velocity = base_v;
    velocity_control_B.required_velocity = base_v;


    // setup of the A motor
    velocity_control_A.motor_id = MOTOR_A;
    velocity_control_A.pwm_limit = 18.0f;

    velocity_control_A.KF = 1.2f;
    velocity_control_A.KS = 0;

    velocity_control_A.filter_factor = 0.3f;

    // oscilating value = 70
    // A was overshooting
    velocity_control_A.KP = 27;
    velocity_control_A.KI = 0.25;

    // should never contribute more than 25% of pwm
    // so integral_limit = 1/4 * PWM / (DT_VELOCITY * KI)
    velocity_control_A.integral_limit = 

    // setup of the B motor
    velocity_control_B.motor_id = MOTOR_B;
    velocity_control_B.pwm_limit = 20.0f;

    velocity_control_B.KF = 1.28f;
    velocity_control_B.KS = -11;

    velocity_control_B.filter_factor = 0.3f;

    // B is lower than A, making it bigger, it works, they get closer
    // oscilating value = 25
    velocity_control_B.KP = 18;
    // b was overshooting in the long run, 3.6 was okay
    velocity_control_B.KI = 3;
}

void init_control() {
    init_velocity_control();

    steering_control.KP = 350;
    steering_control.KD = 1900;
    steering_control.last_score = 0;
}

void init_system() {
    //init_ultrasonic();
    init_pulse_counter();
    init_IR();
    init_motors();
    init_control();

    // // make task for the pd
    // // should have lower priotiry than the pi
    // // dt = 20ms
    xTaskCreatePinnedToCore(control_for_steering, "controls the steering of the car", 4096, NULL, 21, &steering_control_handle, 1);
    xTaskCreatePinnedToCore(control_for_velocity, "velocity controller motor A", 4096, &velocity_control_A, 20, &velocity_control_motor_A_handle, 1);
    xTaskCreatePinnedToCore(control_for_velocity, "velocity controller motor B", 4096, &velocity_control_B, 20, &velocity_control_motor_B_handle, 1);

    init_hardware_timer(VELOCITY_DT_TICKS,VELOCITY_CONTROL_ISSR_INDEX);
    init_hardware_timer(STEERING_DT_TICKS,STEERING_CONTROL_ISSR_INDEX);
}

void app_main(void) {
    vTaskDelay(pdMS_TO_TICKS(3000));
    init_system();
    while (true) {
        // printf("%.2f\n",velocity_control_A.filter_factor);
    //     int motor_A_count = get_pulse_count(MOTOR_A);
    //     int motor_B_count = get_pulse_count(MOTOR_B);
        // float new_velocity = get_velocity(MOTOR_B);
        //float velocity = new_velocity * velocity_control_B.filter_factor + last_velocity * (1 - velocity_control_B.filter_factor);
        // last_velocity = velocity;
        // float vel_a = velocity_control_A.last_velocity;
        // float vel_b = velocity_control_B.last_velocity;

        // printf(">Velocity_A:%.2f\n",vel_a);
        // printf(">Velocity_B:%.2f\n",vel_b);

        //update_IR_readings(&ir_sensor);
        //printf("left:%d center:%d right:%d\n",ir_sensor.left_state,ir_sensor.center_state,ir_sensor.right_state);
        //printf("Velocity_B:%.2f\n",get_velocity(MOTOR_B));
        vTaskDelay(pdMS_TO_TICKS(100));
    }

}
