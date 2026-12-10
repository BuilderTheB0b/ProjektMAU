
idf_component_register(
    SRCS
        "main.c"
        "mesh_tasks.c"
        "mesh_comm.c"
        "evacuation.c"
        "evacuation_app.c"
        "test_client.c"
        "sensor_module.c"
        "VL53L1X_api.c"
        "vl53l1_platform.c"
        "oled.c"
        "speaker.c"
    INCLUDE_DIRS
        "../include"
      
)
