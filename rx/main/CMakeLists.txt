idf_component_register(
    SRCS "app_main.c" "poc_diag.c"
    INCLUDE_DIRS "."
    REQUIRES rx_session rx_usb rx_link rx_pair rx_audio agent_protocol tx_core
    PRIV_REQUIRES esp_driver_gpio esp_wifi esp_event nvs_flash esp_timer esp_system
                  esp_hw_support
)
