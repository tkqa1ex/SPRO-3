#include <stdio.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_system.h"
#include "driver/gpio.h"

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
#include "ir_sensor.h"

#define ULTRASONIC_TRIGGER_PIN GPIO_NUM_4
#define VELOCITY_OF_SOUND 340 // m/s
static const int ECHO_NUM_1 = GPIO_NUM_14;
static const int ECHO_NUM_2 = GPIO_NUM_15;
static const int ECHO_NUM_3 = GPIO_NUM_16;

// ultrasonic sensors 
// one sends and waits for one callback, IR on 
// GPIO14-16 - for receiving
// GPIO4 - triggers
// think ill have a different task for each receiver, not memory efficient tho

typedef struct {
    uint32_t gpio_num;
    int64_t timestamp_us; // microseconds since boot
} gpio_event_t;
static QueueHandle_t gpio_evt_queue = NULL;

static void IRAM_ATTR gpio_isr_handler(void* arg) {
    uint32_t pin = (uint32_t)arg;
    gpio_event_t gpio_num = {
        .gpio_num = pin,
        .timestamp_us = esp_timer_get_time()
    };
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    
    // Defer work to a FreeRTOS task; never log, malloc, or block inside an ISR
    xQueueSendFromISR(gpio_evt_queue, &gpio_num, &xHigherPriorityTaskWoken);
    
    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}


void init_output_ultrasonic(int OUTPUT_PIN) {
    gpio_config_t output_conf = {
        .pin_bit_mask = (1ULL << OUTPUT_PIN),    // Select GPIO 5
        .mode = GPIO_MODE_OUTPUT,                // Set as digital output
        .pull_up_en = GPIO_PULLUP_DISABLE,       // Disable internal pull_up
        .pull_down_en = GPIO_PULLDOWN_DISABLE,  // Disable pull-down
        .intr_type = GPIO_INTR_DISABLE          // No interrupt
    };
    gpio_config(&output_conf);
}

void init_input_ultrasonic(int INPUT_PIN) {
   gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_ANYEDGE,         // Trigger on both rising and falling edges
        .mode = GPIO_MODE_INPUT,                // Set as input
        .pin_bit_mask = (1ULL << INPUT_PIN),    // Bitmask of the pin(s)
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,      // Enable internal pull-up if needed
    };
    gpio_config(&io_conf);
}

// echo stays high from sending the signal all the way to the signal returning
// => time on = time edge is 1
void GET_DISTANCE_ULTRASONIC(void* arg) {
    gpio_event_t pin;
    int64_t time_at_rising = 0;
    int64_t time_at_falling = 0;
    int64_t elapsed_time;
    while (true) {
        // gpio_evt_queue = handle of the queue we want to use
        // pin -> where to save the element
        // how much to wait? portMAX_DELAY = forever 

        // empty the queue
        xQueueReset(gpio_evt_queue);

        // trig the us and leave on for 10us as given by the datasheet
        gpio_set_level(ULTRASONIC_TRIGGER_PIN, 1);
        esp_rom_delay_us(20);
        gpio_set_level(ULTRASONIC_TRIGGER_PIN, 0);

        if (xQueueReceive(gpio_evt_queue, &pin, pdMS_TO_TICKS(60))) {
            time_at_rising = pin.timestamp_us;
        } else {
            printf("No response on rising\n");
        }

        if (xQueueReceive(gpio_evt_queue, &pin, pdMS_TO_TICKS(60))) {
            time_at_falling = pin.timestamp_us;
        } else {
            printf("No response on falling\n");
        }
        elapsed_time = time_at_falling - time_at_rising;
        printf("Time: %"PRId64 "cm\n",elapsed_time * VELOCITY_OF_SOUND / 10000);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

}
// never know when u need a male escort

void app_main(void) {
    init_output_ultrasonic(ULTRASONIC_TRIGGER_PIN);
    gpio_set_level(ULTRASONIC_TRIGGER_PIN,0);
    init_input_ultrasonic(ECHO_NUM_1);
    init_input_ultrasonic(ECHO_NUM_2);
    init_input_ultrasonic(ECHO_NUM_3);

    // initialising the queue and task
    gpio_evt_queue = xQueueCreate(10, sizeof(gpio_event_t));
    xTaskCreatePinnedToCore(GET_DISTANCE_ULTRASONIC, "distance from US to a nearby surface", 4096, NULL, 5, NULL, 1);

    // adding the ISR
    gpio_install_isr_service(0);
    gpio_isr_handler_add(ECHO_NUM_1, gpio_isr_handler, (void*) ECHO_NUM_1);

}
