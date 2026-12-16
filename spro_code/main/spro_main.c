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
#include <math.h>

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
#include "hx711.h"
#include "control.h"

void init_buzzer() {
    init_output(BUZZER_GPIO_NUM);
}

void init_system() {
    vTaskDelay(pdMS_TO_TICKS(3000));
    hx711_init();
    init_buzzer();
    //init_ultrasonic();
    init_pulse_counter();
    init_IR();
    init_motors();
    init_control();
}

// phase 0 - normal conditions
// phase 1 ->
/*
    - velocity = 20cm/s
    - keep the buzzing
    - rotate until all ur IR sensors are off the track

phase 2 ->
    - like phase 0 but velocity of 20cm/s is kept
    - once u get off the PATH again (u reached the end) u turn urself off
*/



void app_main(void) {
    init_system();
    while (true) {
        //printf("%.2f\n",hx711_get_load());
        if (state == 0 && hx711_get_load() >= MAX_WEIGHT_ON_TRAY) {
            max_weight_reached = true;
            vTaskDelete(NULL);
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}
// was overshooting, then to correct it shot to the other side where it locked thinking its going forward