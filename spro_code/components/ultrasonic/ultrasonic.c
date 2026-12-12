#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_flash.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_timer.h"
#include "constants.h"


#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#define ULTRASONIC_TRIGGER_PIN GPIO_NUM_4
#define VELOCITY_OF_SOUND 340 // m/s
static const gpio_num_t ECHO_NUM_1 = GPIO_NUM_14;
static const gpio_num_t ECHO_NUM_2 = GPIO_NUM_15;
static const gpio_num_t ECHO_NUM_3 = GPIO_NUM_16;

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


void init_output_ultrasonic(gpio_num_t OUTPUT_PIN) {
    gpio_config_t output_conf = {
        .pin_bit_mask = (1ULL << OUTPUT_PIN),    
        .mode = GPIO_MODE_OUTPUT,                
        .pull_up_en = GPIO_PULLUP_DISABLE,       
        .pull_down_en = GPIO_PULLDOWN_DISABLE,  
        .intr_type = GPIO_INTR_DISABLE          
    };
    gpio_config(&output_conf);
}

void init_input_ultrasonic(gpio_num_t INPUT_PIN) {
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
            //printf("No response on rising\n");
        }

        if (xQueueReceive(gpio_evt_queue, &pin, pdMS_TO_TICKS(60))) {
            time_at_falling = pin.timestamp_us;
        } else {
            //printf("No response on falling\n");
        }
        elapsed_time = time_at_falling - time_at_rising;
        int64_t distance_from_object = elapsed_time * VELOCITY_OF_SOUND / 20000; // in cm
        printf("Distance: %" PRId64 " cm\n", distance_from_object);
        if (distance_from_object < OBJECT_TOO_CLOSE) {
            ultrasonic_stop = true;
            printf("Too close\n");
        } else {
            ultrasonic_stop = false;
            printf("Too far\n");
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

}
// never know when u need a male escort

void init_ultrasonic() {
    init_output_ultrasonic(ULTRASONIC_TRIGGER_PIN);
    gpio_set_level(ULTRASONIC_TRIGGER_PIN,0);
    init_input_ultrasonic(ECHO_NUM_1);
    init_input_ultrasonic(ECHO_NUM_2);
    init_input_ultrasonic(ECHO_NUM_3);

    // initialising the queue and task
    gpio_evt_queue = xQueueCreate(10, sizeof(gpio_event_t));
    xTaskCreatePinnedToCore(GET_DISTANCE_ULTRASONIC, "distance from US to a nearby surface", 4096, NULL, 4, NULL, 1);

    // adding the ISR
    gpio_install_isr_service(0);
    gpio_isr_handler_add(ECHO_NUM_1, gpio_isr_handler, (void*) ECHO_NUM_1);
    gpio_isr_handler_add(ECHO_NUM_2, gpio_isr_handler, (void*) ECHO_NUM_2);
    gpio_isr_handler_add(ECHO_NUM_3, gpio_isr_handler, (void*) ECHO_NUM_3);
}
