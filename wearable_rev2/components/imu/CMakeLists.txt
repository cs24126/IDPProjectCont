idf_component_register(
    SRCS "bno080.c"
    INCLUDE_DIRS "include"
    REQUIRES driver esp_driver_gpio esp_driver_i2c esp_timer freertos protocol log
)
