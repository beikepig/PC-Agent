# TX 板级支持包：tx_board.h 是引脚与常量权威头；
# tx_bsp_audio.c 承载 ES7210 + I2S 采集的硬件动作；
# tx_bsp_display.c 承载 ST77916 QSPI LCD + LEDC 背光 + CST816S 触摸。
idf_component_register(
    SRCS
        "src/tx_bsp_audio.c"
        "src/tx_bsp_display.c"
        "src/tx_ui_simple.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_gpio esp_driver_i2c esp_driver_i2s
        esp_driver_spi esp_driver_ledc esp_lcd
        esp_lcd_st77916
        tx_core esp_timer
)
