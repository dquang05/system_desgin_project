idf_component_register(
    SRCS
        "main.cpp"
        "motion_task.cpp"
        "autonomous_control.cpp"
        "manual_control.cpp"
        "line_tracker.cpp"
        "telemetry_task.cpp"
    INCLUDE_DIRS "../include"
    REQUIRES esp_driver_gpio esp_timer freertos json log lwip nvs_flash
)
