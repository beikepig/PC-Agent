#pragma once

#include <stddef.h>
#include <stdint.h>


#ifdef __cplusplus
extern "C" {
#endif

/* UAC2（官方 espressif/usb_device_uac 组件，mic-only）音频功能描述符长度，
 * 与 TUD_AUDIO_DEVICE_DESC_LEN 一致，在 rx_usb_descriptors.c 中静态断言。 */
#define RX_USB_UAC2_FUNCTION_LENGTH 132u
#define RX_USB_CONFIG_DESCRIPTOR_LENGTH 232u
#define RX_USB_INTERFACE_COUNT 5u
#define RX_USB_HID_REPORT_DESCRIPTOR_LENGTH 116u
#define RX_USB_AUDIO_PACKET_BYTES 96u
#define RX_USB_AUDIO_EP_PACKET_BYTES 98u
#define RX_USB_AUDIO_SAMPLES_PER_PACKET 48u
#define RX_USB_AUDIO_SAMPLES_PER_MS 48u

extern const uint8_t rx_usb_device_descriptor[18];
extern const uint8_t rx_usb_configuration_descriptor[RX_USB_CONFIG_DESCRIPTOR_LENGTH];
extern const uint8_t rx_usb_hid_report_descriptor[RX_USB_HID_REPORT_DESCRIPTOR_LENGTH];

#ifdef __cplusplus
}
#endif
