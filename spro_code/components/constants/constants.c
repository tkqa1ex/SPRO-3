#include "constants.h"
#include <stdio.h>

volatile int64_t last_recorded_distance = INT64_MAX;
volatile int8_t state = 0;
volatile bool max_weight_reached;