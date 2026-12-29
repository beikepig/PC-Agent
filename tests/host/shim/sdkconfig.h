#pragma once

/* 主机测试复现 RX 官方 espressif/usb_device_uac 的 Kconfig 选项，
 * 使 rx_usb_descriptors.c 与设备端共用同一套 TUD_AUDIO_MIC_DESCRIPTOR 宏。 */
#define CONFIG_USB_DEVICE_UAC_AS_PART 1
#define CONFIG_UAC_SPEAKER_CHANNEL_NUM 0
#define CONFIG_UAC_MIC_CHANNEL_NUM 1
#define CONFIG_UAC_SAMPLE_RATE 48000
#define CONFIG_UAC_BIT_RESOLUTION 16
#define CONFIG_UAC_BYTES_PER_SAMPLE 2
#define CONFIG_UAC_SPK_INTERVAL_MS 10
#define CONFIG_UAC_MIC_INTERVAL_MS 10
