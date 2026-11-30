idf_component_register(
    SRCS
        "main.c"
        "person_counter.c"
        "VL53L1X_api.c"
        "vl53l1_platform.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer
)