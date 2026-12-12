#include "ir_sensor.h"
#include "driver/gpio.h"

static void init_input(gpio_num_t PIN) {
    gpio_config_t input_conf = {
        .pin_bit_mask = (1ULL << PIN),          // Select GPIO
        .mode = GPIO_MODE_INPUT,                // Set as digital input
        .pull_up_en = GPIO_PULLUP_ENABLE,       // Enable internal pull-up
        .pull_down_en = GPIO_PULLDOWN_DISABLE,  // Disable pull-down
        .intr_type = GPIO_INTR_DISABLE          // No interrupt 
    };
    gpio_config(&input_conf);
}   

void update_IR_readings(IR *ir_sensor) {
    ir_sensor->left_state   = gpio_get_level(DIGITAL_LEFT_IR);
    ir_sensor->center_state = gpio_get_level(DIGITAL_CENTER_IR);
    ir_sensor->right_state  = gpio_get_level(DIGITAL_RIGHT_IR);
}

void init_IR(void) {
    init_input(DIGITAL_LEFT_IR);
    init_input(DIGITAL_CENTER_IR);
    init_input(DIGITAL_RIGHT_IR);
}