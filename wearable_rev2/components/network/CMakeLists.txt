idf_component_register(
    SRCS "election.c"
    INCLUDE_DIRS "include"
    REQUIRES nvs_flash esp_system freertos protocol log
)
