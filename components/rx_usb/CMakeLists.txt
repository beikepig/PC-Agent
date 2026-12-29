# CONFIG_USB_DEVICE_UAC_AS_PART=y 时官方组件只提供头文件与实现，不向
# TinyUSB 注入 tusb_uac 的 include 路径；本工程复合描述符需要这些头文件。
idf_component_get_property(uac_dir espressif__usb_device_uac COMPONENT_DIR)

idf_component_register(
    SRCS
        "src/rx_usb.c"
        "src/rx_uac1.c"
        "src/rx_hid.c"
        "src/rx_usb_descriptors.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "tusb" "${uac_dir}/tusb_uac"
    REQUIRES rx_session esp_driver_gpio
    PRIV_REQUIRES espressif__tinyusb espressif__usb_device_uac usb esp_timer efuse esp_driver_usb_serial_jtag
)

# AS_PART=y 时官方组件不会注入自己的 tusb 目录，因此 TinyUSB 和
# espressif__usb_device_uac 编译单元都需要本工程的 tusb_config.h。
idf_component_get_property(tusb_lib espressif__tinyusb COMPONENT_LIB)
target_include_directories(${tusb_lib} PRIVATE "${CMAKE_CURRENT_LIST_DIR}/tusb"
                                              "${uac_dir}/tusb_uac")
idf_component_get_property(uac_lib espressif__usb_device_uac COMPONENT_LIB)
target_include_directories(${uac_lib} PRIVATE "${CMAKE_CURRENT_LIST_DIR}/tusb"
                                             "${uac_dir}/tusb_uac")
# TinyUSB 0.19 在 LOG_LEVEL=0 时仍保留两个调试变量；关闭其无用告警以保证 ISR 无打印。
target_compile_options(${tusb_lib} PRIVATE
    -Wno-unused-const-variable -Wno-unused-but-set-variable -Wno-empty-body
)
