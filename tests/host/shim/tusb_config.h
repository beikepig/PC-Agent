#pragma once

/* 主机测试只需要音频类描述符宏，无需 FreeRTOS/ESP-IDF 配置。 */
#define CFG_TUSB_MCU OPT_MCU_ESP32S3
#define CFG_TUD_ENABLED 1
#include "tusb_config_uac.h"
