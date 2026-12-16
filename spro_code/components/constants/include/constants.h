#pragma once
#include <stdint.h>

// Control Loop Timing (microseconds)
#define DT_STEERING                 0.02f           // 20 ms
#define DT_STEERING_INVERSE         50.0f           // 1 / 0.020 s = 50 Hz
#define DT_VELOCITY                 0.01f          // 10 ms
#define DT_VELOCITY_INVERSE        100.0f          // 100Hz
#define DT_DEBUG_INVERSE            10 // 10Hz 1 / (100 * 10^-3)
#define PWM_LIMIT_I_TERM    25.0f      // 25% at most from the I term

// Timer ISR Identifiers
#define STEERING_CONTROL_ISSR_INDEX 0
#define VELOCITY_CONTROL_ISSR_INDEX 1

// ticks for the timers
#define STEERING_DT_TICKS           20000
#define VELOCITY_DT_TICKS           10000


// Encoder & Wheel Geometry
#define CPR                         700.0f             // Counts per revolution of the motor shaft
#define ANGLE_PER_COUNT             0.5142857f         // Degrees per count (360.0 / 16.0)
#define PI_CONST                    3.1415926f         // Avoids colliding with math.h M_PI or PI macros
#define RADIUS_WHEEL_CM             5.0f               // Wheel radius in cm
#define OBJECT_TOO_CLOSE            20                 // cm
#define SET_VELOCITY                30.0f              // cm/s
#define MAX_WEIGHT_VELOCITY         20.0f              // cm/s
#define SCORE_COMPLETELY_OFF_TRACK  13

#define MAX_VEL_JUMP_CM                1.5
#define MAX_WEIGHT_ON_TRAY             0.3f            // kg

#define MOTOR_A 0
#define MOTOR_B 1
#define FORWARD_MOTION 1
#define BACKWARDS_MOTION -1

extern volatile int64_t last_recorded_distance;
extern volatile int8_t state;
extern volatile bool max_weight_reached;

typedef struct {
    float KP;
    float KD;
    float last_score; // for derivative
} PD;

typedef struct {
    float KP;
    float KI;
    float KF;
    float KS;
    float integral;
    float integral_limit;
    volatile float required_velocity;
    volatile float last_velocity; // for debugging
    float pwm_limit;    
    float filter_factor;
    float pwm;
    int motor_id;
    int direction;
} PI;

#define STOP_DIST_CM   50.0f   // 0.5 m -> full stop
#define SLOW_DIST_CM   75.0f  // 2.0 m -> begin slowing down
#define DECEL_K        0.025f  // Curve steepness

#define BUZZER_GPIO_NUM         GPIO_NUM_2