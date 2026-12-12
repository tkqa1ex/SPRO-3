idf_component_register(SRCS "motor_pwm.c"
                    REQUIRES
                        esp_driver_gpio
                        esp_timer
                        esp_adc
                        esp_driver_pcnt
                        esp_driver_mcpwm
                        constants
                    INCLUDE_DIRS "include")
