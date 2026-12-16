idf_component_register(
    SRCS "control.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gptimer constants ir_sensor encoder_wheel motor_pwm ultrasonic esp_hw_support
)