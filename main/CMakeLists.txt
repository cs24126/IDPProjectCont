idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES nvs_flash esp_timer freertos driver esp_driver_gpio
             protocol device_config imu power battery led synchronisation network ble log
)
