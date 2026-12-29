idf_component_register(
    SRCS "app_main.c" "poc_diag.c"
    INCLUDE_DIRS "."
    REQUIRES tx_core tx_bsp agent_protocol boot_gesture
    PRIV_REQUIRES esp_driver_gpio esp_driver_i2c esp_wifi esp_event nvs_flash esp_timer
)
