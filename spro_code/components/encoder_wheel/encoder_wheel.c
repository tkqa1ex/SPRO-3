#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "constants.h"

// Hardware counter limits (16-bit signed hardware register: -32768 to 32767)
// When the hardware counter hits either PCNT_HIGH_LIMIT or 
// PCNT_LOW_LIMIT, the silicon automatically resets the 16-bit hardware register back to 0 
#define PCNT_HIGH_LIMIT     32767
#define PCNT_LOW_LIMIT     -32768

// gonna use same unit for forward and backward motion
static pcnt_unit_handle_t pcnt_unit_A = NULL;
static pcnt_unit_handle_t pcnt_unit_B = NULL;

#define MOTOR_A_FORWARD_ENCODER    GPIO_NUM_1
#define MOTOR_A_BACKWARDS_ENCODER  GPIO_NUM_2
#define MOTOR_B_FORWARD_ENCODER    GPIO_NUM_18
#define MOTOR_B_BACKWARDS_ENCODER  GPIO_NUM_17
 

void init_channel(pcnt_unit_handle_t current_unit, gpio_num_t GPIO) {
    // 3. Configure the channels for forward and backwards
    pcnt_chan_config_t chan_forward_config = {
        .edge_gpio_num = GPIO,
        .level_gpio_num = -1
    };
    pcnt_channel_handle_t pcnt_chan = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(current_unit, &chan_forward_config, &pcnt_chan));

    // Define counting rules for Channel A (standard quadrature decoding)
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
        pcnt_chan,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE, // Rising edge -> increase
        PCNT_CHANNEL_EDGE_ACTION_HOLD  // Falling edge -> dont change
    ));

    //gpio_set_pull_mode(GPIO, GPIO_PULLUP_ONLY);
}

void init_unit(pcnt_unit_handle_t* current_unit_pt,gpio_num_t pin_forward,gpio_num_t pin_backward) {
    // 1. Create the PCNT Unit (the 16-bit hardware counter)
    pcnt_unit_config_t unit_config = {
        .high_limit = PCNT_HIGH_LIMIT,
        .low_limit = PCNT_LOW_LIMIT,
        .flags.accum_count = true, // Automatically accumulate overflows in hardware/driver to prevent 16-bit wrap-around
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, current_unit_pt));

    // 2. Configure the Hardware Glitch Filter (rejects pulses shorter than 1 us)
    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = 1000,
    };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(*current_unit_pt, &filter_config));
    init_channel(*current_unit_pt,pin_forward);
    //init_channel(*current_unit_pt,pin_backward); 
    

    // 4. Add watch points so the driver tracks limit crossings for accum_count
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(*current_unit_pt, PCNT_HIGH_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(*current_unit_pt, PCNT_LOW_LIMIT));

    // 5. Enable, clear, and start the hardware counter
    ESP_ERROR_CHECK(pcnt_unit_enable(*current_unit_pt));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(*current_unit_pt));
    ESP_ERROR_CHECK(pcnt_unit_start(*current_unit_pt));
}


void reset_pulse_count(pcnt_unit_handle_t current_unit) {
    ESP_ERROR_CHECK(pcnt_unit_clear_count(current_unit));
}

// Helper: Read the current accumulated pulse count safely from any task
int get_pulse_count(int motor_id) {
    pcnt_unit_handle_t current_unit = NULL;
    if (motor_id == MOTOR_A) {
        current_unit = pcnt_unit_A;
    } else if (motor_id == MOTOR_B){
        current_unit = pcnt_unit_B;
    }
    int pulse_count = 0;
    // this one already adds the overflow extension meaning pcnt_unit_get_count returns
    // current_counter + added_overflow
    ESP_ERROR_CHECK(pcnt_unit_get_count(current_unit, &pulse_count));
    reset_pulse_count(current_unit);
    return pulse_count;
}


void init_pulse_counter(void) {
    init_unit(&pcnt_unit_A,MOTOR_A_FORWARD_ENCODER,MOTOR_A_BACKWARDS_ENCODER);
    init_unit(&pcnt_unit_B,MOTOR_B_FORWARD_ENCODER,MOTOR_B_BACKWARDS_ENCODER);
}