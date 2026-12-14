idf_component_register(
    SRCS "battery_mon.c"
    INCLUDE_DIRS "include"
    REQUIRES driver esp_driver_gpio esp_adc freertos protocol log
)
