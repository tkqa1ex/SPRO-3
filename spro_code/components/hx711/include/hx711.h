#ifndef HX711_H
#define HX711_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"

#define PD_SCK               GPIO_NUM_21
#define DOUT                 GPIO_NUM_9
#define LOAD_CELL_RESOLUTION 24

void init_output(gpio_num_t output_pin);
void init_input(gpio_num_t input_pin);

void hx711_init(void);
bool read_load_cell(int32_t *raw_data);
void hx711_tare(int samples);
void hx711_set_calibration_factor(float factor);
float hx711_get_kg(int32_t raw_reading);
float hx711_get_load(void);

#endif // HX711_H