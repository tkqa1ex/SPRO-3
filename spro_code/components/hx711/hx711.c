#include "hx711.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static int32_t zero_offset = 0;
static float calibration_factor = 440259.0f;
// 214748.0f; // Example starting estimate for a 20 kg cell

bool read_load_cell(int32_t *raw_data) {
    *raw_data = 0;

    while (gpio_get_level(DOUT)) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    for (int bit = 0; bit < LOAD_CELL_RESOLUTION; ++bit) {
        int64_t t_high = esp_timer_get_time();
        gpio_set_level(PD_SCK, 1);
        esp_rom_delay_us(1);
        if ((esp_timer_get_time() - t_high) > 55) {
            return false;
        }
        *raw_data = (*raw_data << 1) | gpio_get_level(DOUT);
        gpio_set_level(PD_SCK, 0);
        esp_rom_delay_us(1);
    }

    // Set next mode: Channel A, Gain = 64 (3 extra pulses = 27 total)
    for (int i = 0; i < 3; ++i) {
        gpio_set_level(PD_SCK, 1);
        esp_rom_delay_us(1);
        gpio_set_level(PD_SCK, 0);
        esp_rom_delay_us(1);
    }

    if (*raw_data & 0x800000) {
        *raw_data |= 0xFF000000;
    }
    return true;
}

void init_output(gpio_num_t output_pin) {
    gpio_config_t output_conf = {
        .pin_bit_mask = (1ULL << output_pin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&output_conf);
    gpio_set_level(output_pin, 0);
}

void init_input(gpio_num_t input_pin) {
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << input_pin),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE
    };
    gpio_config(&io_conf);
}

void hx711_tare(int samples) {
    int64_t sum = 0;
    int32_t val = 0;
    int valid = 0;

    for (int i = 0; i < samples; i++) {
        if (read_load_cell(&val)) {
            sum += val;
            valid++;
        }
    }
    if (valid > 0) {
        zero_offset = (int32_t)(sum / valid);
    }
}

void hx711_calibrate(int samples, float correlated_weight) {
    int64_t sum = 0;
    int32_t val = 0;
    int valid = 0;

    for (int i = 0; i < samples; i++) {
        if (read_load_cell(&val)) {
            sum += val;
            valid++;
        }
    }
    long int average = sum / valid; 
    printf("%ld\n",average);
    calibration_factor = (float)average / correlated_weight;
}

float hx711_get_kg(int32_t raw_reading) {
    return (float)(raw_reading - zero_offset) / calibration_factor;
}

float hx711_get_load(void) {
    int32_t raw_data = 0;
    while (read_load_cell(&raw_data) == false);
    if (raw_data == 0)
        return -1.0f;
    return hx711_get_kg(raw_data);
}

#define WEIGHT_FOR_CALIBRATION_KG 0.14f
void hx711_init(void) {
    init_input(DOUT);
    init_output(PD_SCK);
    
    //hx711_calibrate(100,WEIGHT_FOR_CALIBRATION_KG);
    hx711_tare(10);

}