#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "constants.h"

#define ULTRASONIC_TRIGGER_PIN GPIO_NUM_4
#define VELOCITY_OF_SOUND 340 // m/s
#define NUM_SENSORS 3

typedef struct {
    gpio_num_t echo_pin;
    volatile int64_t rising_time_us;
    volatile int64_t pulse_duration_us;
} ultrasonic_sensor_t;

static ultrasonic_sensor_t sensors[NUM_SENSORS] = {
    { .echo_pin = GPIO_NUM_14, .rising_time_us = 0, .pulse_duration_us = -1 },
    { .echo_pin = GPIO_NUM_15, .rising_time_us = 0, .pulse_duration_us = -1 },
    { .echo_pin = GPIO_NUM_16, .rising_time_us = 0, .pulse_duration_us = -1 }
};

static void IRAM_ATTR gpio_isr_handler(void* arg) {
    ultrasonic_sensor_t* sensor = (ultrasonic_sensor_t*)arg;
    int level = gpio_get_level(sensor->echo_pin);
    int64_t now = esp_timer_get_time();

    if (level == 1) {
        sensor->rising_time_us = now;
    } else if (sensor->rising_time_us > 0) {
        sensor->pulse_duration_us = now - sensor->rising_time_us;
        sensor->rising_time_us = 0;
    }
}

void init_output_ultrasonic(gpio_num_t output_pin) {
    gpio_config_t output_conf = {
        .pin_bit_mask = (1ULL << output_pin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&output_conf);
}

void init_input_ultrasonic(gpio_num_t input_pin) {
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_ANYEDGE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << input_pin),
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE
    };
    gpio_config(&io_conf);
}

void GET_DISTANCE_ULTRASONIC(void* arg) {
    while (true) {
        // 1. Reset timestamps and durations before triggering
        for (int i = 0; i < NUM_SENSORS; i++) {
            sensors[i].rising_time_us = 0;
            sensors[i].pulse_duration_us = -1;
        }

        // 2. Trigger all ultrasonic sensors
        gpio_set_level(ULTRASONIC_TRIGGER_PIN, 1);
        esp_rom_delay_us(15);
        gpio_set_level(ULTRASONIC_TRIGGER_PIN, 0);

        // 3. Wait 40 ms (~6.8 meters max range) for echoes to return
        vTaskDelay(pdMS_TO_TICKS(40));

        // 4. Evaluate all 3 sensors independently
        int64_t min_dist = INT64_MAX;
        for (int i = 0; i < NUM_SENSORS; i++) {
            int64_t duration = sensors[i].pulse_duration_us;

            if (duration > 100 && duration < 30000) {
                int64_t dist_cm = (duration * VELOCITY_OF_SOUND) / 20000;
                if (dist_cm < min_dist) {
                    min_dist = dist_cm;
                }
                //printf("Sensor %d: %" PRId64 " cm  |  ", i + 1, dist_cm);

            } else {
                //printf("Sensor %d: Out of range  |  ", i + 1);
            }
        }
        last_recorded_distance = min_dist;

        // 5. Wait remaining 60 ms so total cycle is ~100 ms
        vTaskDelay(pdMS_TO_TICKS(60));
    }
}

void init_ultrasonic(void) {
    init_output_ultrasonic(ULTRASONIC_TRIGGER_PIN);
    gpio_set_level(ULTRASONIC_TRIGGER_PIN, 0);

    gpio_install_isr_service(0);

    for (int i = 0; i < NUM_SENSORS; i++) {
        init_input_ultrasonic(sensors[i].echo_pin);
        // Pass pointer to the specific sensor struct directly to the ISR
        gpio_isr_handler_add(sensors[i].echo_pin, gpio_isr_handler, (void*)&sensors[i]);
    }

    xTaskCreatePinnedToCore(GET_DISTANCE_ULTRASONIC, "ultrasonic_task", 4096, NULL, 4, NULL, 1);
}