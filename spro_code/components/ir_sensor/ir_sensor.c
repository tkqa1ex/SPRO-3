#include "ir_sensor.h"
#include <stdio.h>
#include "freertos/task.h"
#include "esp_rom_sys.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"


static const int DIGITAL_LEFT_IR   = GPIO_NUM_5;
static const int DIGITAL_CENTER_IR = GPIO_NUM_6;
static const int DIGITAL_RIGHT_IR  = GPIO_NUM_7;

// i know OFF_TRACK is just !ON_TRACK but using defines doesnt use any extra memory
// so what wouldnt i do to have to think less
#define ON_TRACK 1
#define OFF_TRACK 0

static void init_input(int PIN) {
    gpio_config_t input_conf = {
        .pin_bit_mask = (1ULL << PIN),    // Select GPIO
        .mode = GPIO_MODE_INPUT,                // Set as digital input
        .pull_up_en = GPIO_PULLUP_ENABLE,       // Enable internal pull-up (reads 1 when open, 0 when connected to GND)
        .pull_down_en = GPIO_PULLDOWN_DISABLE,  // Disable pull-down
        .intr_type = GPIO_INTR_DISABLE          // No interrupt 
    };
    gpio_config(&input_conf);
}   


static void READ_IR(void *pvParameters) {
    while (1) {
        int level_LEFT  = gpio_get_level(DIGITAL_LEFT_IR);
        int level_RIGHT = gpio_get_level(DIGITAL_RIGHT_IR);
        int level_CENTER = gpio_get_level(DIGITAL_CENTER_IR);

        if (level_CENTER == OFF_TRACK) {
            printf("Fellows, there is no more road for me, here it ends for me\n");
        }
        (void)level_CENTER; // Remove once you use this value
        (void)level_LEFT ;   // Remove once you use these values
        (void)level_RIGHT;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void init_IR(void) {
    init_input(DIGITAL_LEFT_IR);
    init_input(DIGITAL_CENTER_IR);
    init_input(DIGITAL_RIGHT_IR);

    xTaskCreatePinnedToCore(READ_IR, "read_ir_", 4096, NULL, 5, NULL, tskNO_AFFINITY);
}