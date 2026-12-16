idf_component_register(
    SRCS "clock_sync.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_timer freertos protocol log
)
