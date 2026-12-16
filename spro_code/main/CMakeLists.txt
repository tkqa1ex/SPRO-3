idf_component_register(SRCS "spro_main.c" 
                       PRIV_REQUIRES spi_flash
                       REQUIRES  
                        esp_driver_gpio
                        esp_timer
                        esp_adc
                        esp_driver_pcnt
                        esp_driver_mcpwm
                        ir_sensor
                        ultrasonic
                        encoder_wheel
                        motor_pwm
                        constants
                        hx711
                        control
                       PRIV_REQUIRES hal soc esp_driver_gptimer    
                       INCLUDE_DIRS ".")
