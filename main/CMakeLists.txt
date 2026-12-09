idf_component_register(
    SRCS "main.c" "foc.c" "drv8313.c" "hall.c" "current_sense.c"
    INCLUDE_DIRS "include"
    REQUIRES driver esp_timer esp_adc
)
