idf_component_register(SRCS "ir_sensor.c"
                    INCLUDE_DIRS "include"
                    REQUIRES freertos esp_adc esp_driver_gpio
                    )
