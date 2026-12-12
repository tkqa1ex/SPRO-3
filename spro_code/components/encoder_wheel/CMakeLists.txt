idf_component_register(
    SRCS "encoder_wheel.c" 
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_pcnt esp_driver_gpio driver constants
)