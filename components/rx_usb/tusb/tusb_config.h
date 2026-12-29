#pragma once

#include "sdkconfig.h"

#define CFG_TUSB_MCU OPT_MCU_ESP32S3
#define CFG_TUSB_OS OPT_OS_FREERTOS
#define CFG_TUSB_OS_INC_PATH freertos/
#define CFG_TUSB_DEBUG 1
#define CFG_TUSB_RHPORT0_MODE (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUD_ENABLED 1
#define CFG_TUD_ENDPOINT0_SIZE 64

#define CFG_TUD_CDC 1
#define CFG_TUD_MSC 0
#define CFG_TUD_HID 1
#define CFG_TUD_MIDI 0
#define CFG_TUD_AUDIO 0
#define CFG_TUD_VENDOR 0
#define CFG_TUD_VIDEO 0
#define CFG_TUD_BTH 0
#define CFG_TUD_USBTMC 0
#define CFG_TUD_DFU_RUNTIME 0
#define CFG_TUD_ECM_RNDIS 0
#define CFG_TUD_NCM 0

#define CFG_TUD_HID_EP_BUFSIZE 32
#define CFG_TUD_CDC_RX_BUFSIZE 256
#define CFG_TUD_CDC_TX_BUFSIZE 512
#define CFG_TUD_CDC_EP_BUFSIZE 64
#define CFG_TUD_LOG_LEVEL 0

#ifndef CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_SECTION
#endif
#ifndef CFG_TUSB_MEM_ALIGN
#define CFG_TUSB_MEM_ALIGN __attribute__((aligned(4)))
#endif
#ifndef CFG_TUD_MEM_SECTION
#define CFG_TUD_MEM_SECTION
#endif
#ifndef CFG_TUD_MEM_ALIGN
#define CFG_TUD_MEM_ALIGN __attribute__((aligned(4)))
#endif

/* 官方 espressif/usb_device_uac（AS_PART 模式）的 UAC2 音频类配置。
 * EP_OUT/FEEDBACK 编译开关保持开启（组件源码无条件编译 speaker 回调）；
 * 本工程 mic-only 描述符不含 OUT/FB 端点，TinyUSB 不会打开它们。 */
#undef CFG_TUD_AUDIO
#include "tusb_config_uac.h"
