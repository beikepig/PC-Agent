#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t rx_uac1_adapter_init(void);
void rx_uac1_audio_clear(void);
void rx_uac1_audio_set_active(bool active);
bool rx_uac1_audio_is_streaming(void);
size_t rx_uac1_audio_write(const int16_t *samples, size_t sample_count);
void rx_uac1_audio_get_stats(uint32_t *underruns, uint32_t *overflows);
void rx_uac1_get_debug(uint8_t out[16]);
void rx_uac1_maintain(uint8_t rhport);
uint32_t rx_uac1_get_rearm_count(void);
uint32_t rx_uac1_get_xfer_count(void);
uint32_t rx_uac1_get_xfer_fail_count(void);
