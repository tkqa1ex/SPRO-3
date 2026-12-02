#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdint.h>
#include "driver/gpio.h"

#define ULTRASONIC_TRIGGER_PIN GPIO_NUM_4
#define VELOCITY_OF_SOUND      340 // m/s

void init_output_ultrasonic(int output_pin);
void init_input_ultrasonic(int input_pin);
void GET_DISTANCE_ULTRASONIC(void *arg);
void init_ultrasonic(void);

#endif // ULTRASONIC_H