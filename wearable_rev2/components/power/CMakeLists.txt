idf_component_register(
    SRCS "power_mgmt.c"
    INCLUDE_DIRS "include"
    REQUIRES driver esp_driver_gpio esp_hw_support freertos log
)
