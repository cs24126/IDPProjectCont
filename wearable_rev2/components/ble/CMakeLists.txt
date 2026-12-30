idf_component_register(
    SRCS "../../../components/ble/ble_network.c"
    INCLUDE_DIRS "include"
    REQUIRES device_config bt esp_timer freertos protocol network synchronisation log
)
