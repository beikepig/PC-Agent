/* SPDX-License-Identifier: MIT
 * TX 侧 LCD / 背光 / 触摸（ST77916 + CST816S）
 *
 * 关键参考：同设备已验证可显示的 xiaozhi-esp32 1.85B 板级实现
 *   - ST77916 v1/v2 vendor init 表逐字段原样移植，不得手工重排命令与参数
 *   - 面板 IO 80 MHz；读 LCD ID 时临时 3 MHz
 *   - PSRAM framebuffer 先按 20 行复制/字节交换到内部 DMA SRAM，再分块刷屏
 *   - LCD_RST GPIO 手动 reset，再交给 esp_lcd_panel_reset
 *   - 背光 GPIO5 高有效，LEDC 10-bit PWM
 */

#include "tx_bsp_display.h"
#include "tx_board.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_st77916.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/spi_types.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static const char *TAG = "tx_display";

extern i2c_master_bus_handle_t tx_i2c_bus_handle(void);

/* ---------------- 静态变量 ---------------- */

#define TX_BACKLIGHT_LEDC_CH  LEDC_CHANNEL_0
#define TX_BACKLIGHT_LEDC_TIMER LEDC_TIMER_0
/* 与正常项目一致：内部 DMA bounce buffer 每次刷 20 行。 */
#define TX_LCD_FLUSH_LINES 20u
#define TX_LCD_FLUSH_BOUNCE_SIZE (TX_LCD_WIDTH * TX_LCD_FLUSH_LINES * sizeof(uint16_t))
/* TX_BACKLIGHT_DUTY_MAX / TX_BACKLIGHT_PWM_HZ / TX_BACKLIGHT_PWM_BITS /
 * TX_BACKLIGHT_ACTIVE_LOW 统一取自 tx_board.h，本文件不再重复定义，
 * 避免同名宏二次定义掩盖板级口径。 */

static esp_lcd_panel_io_handle_t s_lcd_io  = NULL;
static esp_lcd_panel_handle_t    s_panel   = NULL;
static uint16_t                 *s_framebuffer = NULL;
static uint16_t                 *s_flush_bounce = NULL;
static uint32_t                  s_backlight_duty = 0;
static bool                      s_initialized = false;
/* flush 结果统计：用于区分「背光没亮」与「画面没送上去」。 */
static uint32_t                  s_flush_ok_count = 0;
static uint32_t                  s_flush_fail_count = 0;

/* ---------------- Waveshare ST77916 vendor init v1 ---------------- */

/* Exact working tables ported from xiaozhi-esp32 1.85B board. */
static const st77916_lcd_init_cmd_t vendor_specific_init_version_1[] = {
    {0xF0, (uint8_t []){0x28}, 1, 0},
    {0xF2, (uint8_t []){0x28}, 1, 0},
    {0x7C, (uint8_t []){0xD1}, 1, 0},
    {0x83, (uint8_t []){0xE0}, 1, 0},
    {0x84, (uint8_t []){0x61}, 1, 0},
    {0xF2, (uint8_t []){0x82}, 1, 0},
    {0xF0, (uint8_t []){0x00}, 1, 0},
    {0xF0, (uint8_t []){0x01}, 1, 0},
    {0xF1, (uint8_t []){0x01}, 1, 0},
    {0xB0, (uint8_t []){0x49}, 1, 0},
    {0xB1, (uint8_t []){0x4A}, 1, 0},
    {0xB2, (uint8_t []){0x1F}, 1, 0},
    {0xB4, (uint8_t []){0x46}, 1, 0},
    {0xB5, (uint8_t []){0x34}, 1, 0},
    {0xB6, (uint8_t []){0xD5}, 1, 0},
    {0xB7, (uint8_t []){0x30}, 1, 0},
    {0xB8, (uint8_t []){0x04}, 1, 0},
    {0xBA, (uint8_t []){0x00}, 1, 0},
    {0xBB, (uint8_t []){0x08}, 1, 0},
    {0xBC, (uint8_t []){0x08}, 1, 0},
    {0xBD, (uint8_t []){0x00}, 1, 0},
    {0xC0, (uint8_t []){0x80}, 1, 0},
    {0xC1, (uint8_t []){0x10}, 1, 0},
    {0xC2, (uint8_t []){0x37}, 1, 0},
    {0xC3, (uint8_t []){0x80}, 1, 0},
    {0xC4, (uint8_t []){0x10}, 1, 0},
    {0xC5, (uint8_t []){0x37}, 1, 0},
    {0xC6, (uint8_t []){0xA9}, 1, 0},
    {0xC7, (uint8_t []){0x41}, 1, 0},
    {0xC8, (uint8_t []){0x01}, 1, 0},
    {0xC9, (uint8_t []){0xA9}, 1, 0},
    {0xCA, (uint8_t []){0x41}, 1, 0},
    {0xCB, (uint8_t []){0x01}, 1, 0},
    {0xD0, (uint8_t []){0x91}, 1, 0},
    {0xD1, (uint8_t []){0x68}, 1, 0},
    {0xD2, (uint8_t []){0x68}, 1, 0},
    {0xF5, (uint8_t []){0x00, 0xA5}, 2, 0},
    // {0xDD, (uint8_t []){0x35}, 1, 0},
    // {0xDE, (uint8_t []){0x35}, 1, 0},
    // {0xDD, (uint8_t []){0x3F}, 1, 0},
    // {0xDE, (uint8_t []){0x3F}, 1, 0},
    {0xF1, (uint8_t []){0x10}, 1, 0},
    {0xF0, (uint8_t []){0x00}, 1, 0},
    {0xF0, (uint8_t []){0x02}, 1, 0},
    {0xE0, (uint8_t []){0x70, 0x09, 0x12, 0x0C, 0x0B, 0x27, 0x38, 0x54, 0x4E, 0x19, 0x15, 0x15, 0x2C, 0x2F}, 14, 0},
    {0xE1, (uint8_t []){0x70, 0x08, 0x11, 0x0C, 0x0B, 0x27, 0x38, 0x43, 0x4C, 0x18, 0x14, 0x14, 0x2B, 0x2D}, 14, 0},
    // {0xE0, (uint8_t []){0xF0, 0x0E, 0x15, 0x0B, 0x0B, 0x07, 0x3C, 0x44, 0x51, 0x38, 0x15, 0x15, 0x32, 0x36}, 14, 0},
    // {0xE1, (uint8_t []){0xF0, 0x0D, 0x15, 0x0A, 0x0A, 0x26, 0x3B, 0x43, 0x50, 0x37, 0x14, 0x15, 0x31, 0x36}, 14, 0},
    {0xF0, (uint8_t []){0x10}, 1, 0},
    {0xF3, (uint8_t []){0x10}, 1, 0},
    {0xE0, (uint8_t []){0x08}, 1, 0},
    {0xE1, (uint8_t []){0x00}, 1, 0},
    {0xE2, (uint8_t []){0x0B}, 1, 0},
    {0xE3, (uint8_t []){0x00}, 1, 0},
    {0xE4, (uint8_t []){0xE0}, 1, 0},
    {0xE5, (uint8_t []){0x06}, 1, 0},
    {0xE6, (uint8_t []){0x21}, 1, 0},
    {0xE7, (uint8_t []){0x00}, 1, 0},
    {0xE8, (uint8_t []){0x05}, 1, 0},
    {0xE9, (uint8_t []){0x82}, 1, 0},
    {0xEA, (uint8_t []){0xDF}, 1, 0},
    {0xEB, (uint8_t []){0x89}, 1, 0},
    {0xEC, (uint8_t []){0x20}, 1, 0},
    {0xED, (uint8_t []){0x14}, 1, 0},
    {0xEE, (uint8_t []){0xFF}, 1, 0},
    {0xEF, (uint8_t []){0x00}, 1, 0},
    {0xF8, (uint8_t []){0xFF}, 1, 0},
    {0xF9, (uint8_t []){0x00}, 1, 0},
    {0xFA, (uint8_t []){0x00}, 1, 0},
    {0xFB, (uint8_t []){0x30}, 1, 0},
    {0xFC, (uint8_t []){0x00}, 1, 0},
    {0xFD, (uint8_t []){0x00}, 1, 0},
    {0xFE, (uint8_t []){0x00}, 1, 0},
    {0xFF, (uint8_t []){0x00}, 1, 0},
    {0x60, (uint8_t []){0x42}, 1, 0},
    {0x61, (uint8_t []){0xE0}, 1, 0},
    {0x62, (uint8_t []){0x40}, 1, 0},
    {0x63, (uint8_t []){0x40}, 1, 0},
    {0x64, (uint8_t []){0x02}, 1, 0},
    {0x65, (uint8_t []){0x00}, 1, 0},
    {0x66, (uint8_t []){0x40}, 1, 0},
    {0x67, (uint8_t []){0x03}, 1, 0},
    {0x68, (uint8_t []){0x00}, 1, 0},
    {0x69, (uint8_t []){0x00}, 1, 0},
    {0x6A, (uint8_t []){0x00}, 1, 0},
    {0x6B, (uint8_t []){0x00}, 1, 0},
    {0x70, (uint8_t []){0x42}, 1, 0},
    {0x71, (uint8_t []){0xE0}, 1, 0},
    {0x72, (uint8_t []){0x40}, 1, 0},
    {0x73, (uint8_t []){0x40}, 1, 0},
    {0x74, (uint8_t []){0x02}, 1, 0},
    {0x75, (uint8_t []){0x00}, 1, 0},
    {0x76, (uint8_t []){0x40}, 1, 0},
    {0x77, (uint8_t []){0x03}, 1, 0},
    {0x78, (uint8_t []){0x00}, 1, 0},
    {0x79, (uint8_t []){0x00}, 1, 0},
    {0x7A, (uint8_t []){0x00}, 1, 0},
    {0x7B, (uint8_t []){0x00}, 1, 0},
    // {0x80, (uint8_t []){0x38}, 1, 0},
    {0x80, (uint8_t []){0x38}, 1, 0},
    {0x81, (uint8_t []){0x00}, 1, 0},
    // {0x82, (uint8_t []){0x04}, 1, 0},
    {0x82, (uint8_t []){0x04}, 1, 0},
    {0x83, (uint8_t []){0x02}, 1, 0},
    // {0x84, (uint8_t []){0xDC}, 1, 0},
    {0x84, (uint8_t []){0xDC}, 1, 0},
    {0x85, (uint8_t []){0x00}, 1, 0},
    {0x86, (uint8_t []){0x00}, 1, 0},
    {0x87, (uint8_t []){0x00}, 1, 0},
    // {0x88, (uint8_t []){0x38}, 1, 0},
    {0x88, (uint8_t []){0x38}, 1, 0},
    {0x89, (uint8_t []){0x00}, 1, 0},
    // {0x8A, (uint8_t []){0x06}, 1, 0},
    {0x8A, (uint8_t []){0x06}, 1, 0},
    {0x8B, (uint8_t []){0x02}, 1, 0},
    // {0x8C, (uint8_t []){0xDE}, 1, 0},
    {0x8C, (uint8_t []){0xDE}, 1, 0},
    {0x8D, (uint8_t []){0x00}, 1, 0},
    {0x8E, (uint8_t []){0x00}, 1, 0},
    {0x8F, (uint8_t []){0x00}, 1, 0},
    // {0x90, (uint8_t []){0x38}, 1, 0},
    {0x90, (uint8_t []){0x38}, 1, 0},
    {0x91, (uint8_t []){0x00}, 1, 0},
    // {0x92, (uint8_t []){0x08}, 1, 0},
    {0x92, (uint8_t []){0x08}, 1, 0},
    {0x93, (uint8_t []){0x02}, 1, 0},
    // {0x94, (uint8_t []){0xE0}, 1, 0},
    {0x94, (uint8_t []){0xE0}, 1, 0},
    {0x95, (uint8_t []){0x00}, 1, 0},
    {0x96, (uint8_t []){0x00}, 1, 0},
    {0x97, (uint8_t []){0x00}, 1, 0},
    // {0x98, (uint8_t []){0x38}, 1, 0},
    {0x98, (uint8_t []){0x38}, 1, 0},
    {0x99, (uint8_t []){0x00}, 1, 0},
    // {0x9A, (uint8_t []){0x0A}, 1, 0},
    {0x9A, (uint8_t []){0x0A}, 1, 0},
    {0x9B, (uint8_t []){0x02}, 1, 0},
    // {0x9C, (uint8_t []){0xE2}, 1, 0},
    {0x9C, (uint8_t []){0xE2}, 1, 0},
    {0x9D, (uint8_t []){0x00}, 1, 0},
    {0x9E, (uint8_t []){0x00}, 1, 0},
    {0x9F, (uint8_t []){0x00}, 1, 0},
    // {0xA0, (uint8_t []){0x38}, 1, 0},
    {0xA0, (uint8_t []){0x38}, 1, 0},
    {0xA1, (uint8_t []){0x00}, 1, 0},
    // {0xA2, (uint8_t []){0x03}, 1, 0},
    {0xA2, (uint8_t []){0x03}, 1, 0},
    {0xA3, (uint8_t []){0x02}, 1, 0},
    // {0xA4, (uint8_t []){0xDB}, 1, 0},
    {0xA4, (uint8_t []){0xDB}, 1, 0},
    {0xA5, (uint8_t []){0x00}, 1, 0},
    {0xA6, (uint8_t []){0x00}, 1, 0},
    {0xA7, (uint8_t []){0x00}, 1, 0},
    // {0xA8, (uint8_t []){0x38}, 1, 0},
    {0xA8, (uint8_t []){0x38}, 1, 0},
    {0xA9, (uint8_t []){0x00}, 1, 0},
    // {0xAA, (uint8_t []){0x05}, 1, 0},
    {0xAA, (uint8_t []){0x05}, 1, 0},
    {0xAB, (uint8_t []){0x02}, 1, 0},
    // {0xAC, (uint8_t []){0xDD}, 1, 0},
    {0xAC, (uint8_t []){0xDD}, 1, 0},
    {0xAD, (uint8_t []){0x00}, 1, 0},
    {0xAE, (uint8_t []){0x00}, 1, 0},
    {0xAF, (uint8_t []){0x00}, 1, 0},
    // {0xB0, (uint8_t []){0x38}, 1, 0},
    {0xB0, (uint8_t []){0x38}, 1, 0},
    {0xB1, (uint8_t []){0x00}, 1, 0},
    // {0xB2, (uint8_t []){0x07}, 1, 0},
    {0xB2, (uint8_t []){0x07}, 1, 0},
    {0xB3, (uint8_t []){0x02}, 1, 0},
    // {0xB4, (uint8_t []){0xDF}, 1, 0},
    {0xB4, (uint8_t []){0xDF}, 1, 0},
    {0xB5, (uint8_t []){0x00}, 1, 0},
    {0xB6, (uint8_t []){0x00}, 1, 0},
    {0xB7, (uint8_t []){0x00}, 1, 0},
    // {0xB8, (uint8_t []){0x38}, 1, 0},
    {0xB8, (uint8_t []){0x38}, 1, 0},
    {0xB9, (uint8_t []){0x00}, 1, 0},
    // {0xBA, (uint8_t []){0x09}, 1, 0},
    {0xBA, (uint8_t []){0x09}, 1, 0},
    {0xBB, (uint8_t []){0x02}, 1, 0},
    // {0xBC, (uint8_t []){0xE1}, 1, 0},
    {0xBC, (uint8_t []){0xE1}, 1, 0},
    {0xBD, (uint8_t []){0x00}, 1, 0},
    {0xBE, (uint8_t []){0x00}, 1, 0},
    {0xBF, (uint8_t []){0x00}, 1, 0},
    // {0xC0, (uint8_t []){0x22}, 1, 0},
    {0xC0, (uint8_t []){0x22}, 1, 0},
    {0xC1, (uint8_t []){0xAA}, 1, 0},
    {0xC2, (uint8_t []){0x65}, 1, 0},
    {0xC3, (uint8_t []){0x74}, 1, 0},
    {0xC4, (uint8_t []){0x47}, 1, 0},
    {0xC5, (uint8_t []){0x56}, 1, 0},
    {0xC6, (uint8_t []){0x00}, 1, 0},
    {0xC7, (uint8_t []){0x88}, 1, 0},
    {0xC8, (uint8_t []){0x99}, 1, 0},
    {0xC9, (uint8_t []){0x33}, 1, 0},
    // {0xD0, (uint8_t []){0x11}, 1, 0},
    {0xD0, (uint8_t []){0x11}, 1, 0},
    {0xD1, (uint8_t []){0xAA}, 1, 0},
    {0xD2, (uint8_t []){0x65}, 1, 0},
    {0xD3, (uint8_t []){0x74}, 1, 0},
    {0xD4, (uint8_t []){0x47}, 1, 0},
    {0xD5, (uint8_t []){0x56}, 1, 0},
    {0xD6, (uint8_t []){0x00}, 1, 0},
    {0xD7, (uint8_t []){0x88}, 1, 0},
    {0xD8, (uint8_t []){0x99}, 1, 0},
    {0xD9, (uint8_t []){0x33}, 1, 0},
    {0xF3, (uint8_t []){0x01}, 1, 0},
    {0xF0, (uint8_t []){0x00}, 1, 0},
    // {0x3A, (uint8_t []){0x55}, 1, 0},
    {0x21, (uint8_t []){0x00}, 0, 0},
    {0x11, (uint8_t []){0x00}, 0, 120},
    {0x29, (uint8_t []){0x00}, 0, 0},
};
static const st77916_lcd_init_cmd_t vendor_specific_init_version_2[] = {
  {0xF0, (uint8_t []){0x28}, 1, 0},
  {0xF2, (uint8_t []){0x28}, 1, 0},
  {0x73, (uint8_t []){0xF0}, 1, 0},
  {0x7C, (uint8_t []){0xD1}, 1, 0},
  {0x83, (uint8_t []){0xE0}, 1, 0},
  {0x84, (uint8_t []){0x61}, 1, 0},
  {0xF2, (uint8_t []){0x82}, 1, 0},
  {0xF0, (uint8_t []){0x00}, 1, 0},
  {0xF0, (uint8_t []){0x01}, 1, 0},
  {0xF1, (uint8_t []){0x01}, 1, 0},
  {0xB0, (uint8_t []){0x56}, 1, 0},
  {0xB1, (uint8_t []){0x4D}, 1, 0},
  {0xB2, (uint8_t []){0x24}, 1, 0},
  {0xB4, (uint8_t []){0x87}, 1, 0},
  {0xB5, (uint8_t []){0x44}, 1, 0},
  {0xB6, (uint8_t []){0x8B}, 1, 0},
  {0xB7, (uint8_t []){0x40}, 1, 0},
  {0xB8, (uint8_t []){0x86}, 1, 0},
  {0xBA, (uint8_t []){0x00}, 1, 0},
  {0xBB, (uint8_t []){0x08}, 1, 0},
  {0xBC, (uint8_t []){0x08}, 1, 0},
  {0xBD, (uint8_t []){0x00}, 1, 0},
  {0xC0, (uint8_t []){0x80}, 1, 0},
  {0xC1, (uint8_t []){0x10}, 1, 0},
  {0xC2, (uint8_t []){0x37}, 1, 0},
  {0xC3, (uint8_t []){0x80}, 1, 0},
  {0xC4, (uint8_t []){0x10}, 1, 0},
  {0xC5, (uint8_t []){0x37}, 1, 0},
  {0xC6, (uint8_t []){0xA9}, 1, 0},
  {0xC7, (uint8_t []){0x41}, 1, 0},
  {0xC8, (uint8_t []){0x01}, 1, 0},
  {0xC9, (uint8_t []){0xA9}, 1, 0},
  {0xCA, (uint8_t []){0x41}, 1, 0},
  {0xCB, (uint8_t []){0x01}, 1, 0},
  {0xD0, (uint8_t []){0x91}, 1, 0},
  {0xD1, (uint8_t []){0x68}, 1, 0},
  {0xD2, (uint8_t []){0x68}, 1, 0},
  {0xF5, (uint8_t []){0x00, 0xA5}, 2, 0},
  {0xDD, (uint8_t []){0x4F}, 1, 0},
  {0xDE, (uint8_t []){0x4F}, 1, 0},
  {0xF1, (uint8_t []){0x10}, 1, 0},
  {0xF0, (uint8_t []){0x00}, 1, 0},
  {0xF0, (uint8_t []){0x02}, 1, 0},
  {0xE0, (uint8_t []){0xF0, 0x0A, 0x10, 0x09, 0x09, 0x36, 0x35, 0x33, 0x4A, 0x29, 0x15, 0x15, 0x2E, 0x34}, 14, 0},
  {0xE1, (uint8_t []){0xF0, 0x0A, 0x0F, 0x08, 0x08, 0x05, 0x34, 0x33, 0x4A, 0x39, 0x15, 0x15, 0x2D, 0x33}, 14, 0},
  {0xF0, (uint8_t []){0x10}, 1, 0},
  {0xF3, (uint8_t []){0x10}, 1, 0},
  {0xE0, (uint8_t []){0x07}, 1, 0},
  {0xE1, (uint8_t []){0x00}, 1, 0},
  {0xE2, (uint8_t []){0x00}, 1, 0},
  {0xE3, (uint8_t []){0x00}, 1, 0},
  {0xE4, (uint8_t []){0xE0}, 1, 0},
  {0xE5, (uint8_t []){0x06}, 1, 0},
  {0xE6, (uint8_t []){0x21}, 1, 0},
  {0xE7, (uint8_t []){0x01}, 1, 0},
  {0xE8, (uint8_t []){0x05}, 1, 0},
  {0xE9, (uint8_t []){0x02}, 1, 0},
  {0xEA, (uint8_t []){0xDA}, 1, 0},
  {0xEB, (uint8_t []){0x00}, 1, 0},
  {0xEC, (uint8_t []){0x00}, 1, 0},
  {0xED, (uint8_t []){0x0F}, 1, 0},
  {0xEE, (uint8_t []){0x00}, 1, 0},
  {0xEF, (uint8_t []){0x00}, 1, 0},
  {0xF8, (uint8_t []){0x00}, 1, 0},
  {0xF9, (uint8_t []){0x00}, 1, 0},
  {0xFA, (uint8_t []){0x00}, 1, 0},
  {0xFB, (uint8_t []){0x00}, 1, 0},
  {0xFC, (uint8_t []){0x00}, 1, 0},
  {0xFD, (uint8_t []){0x00}, 1, 0},
  {0xFE, (uint8_t []){0x00}, 1, 0},
  {0xFF, (uint8_t []){0x00}, 1, 0},
  {0x60, (uint8_t []){0x40}, 1, 0},
  {0x61, (uint8_t []){0x04}, 1, 0},
  {0x62, (uint8_t []){0x00}, 1, 0},
  {0x63, (uint8_t []){0x42}, 1, 0},
  {0x64, (uint8_t []){0xD9}, 1, 0},
  {0x65, (uint8_t []){0x00}, 1, 0},
  {0x66, (uint8_t []){0x00}, 1, 0},
  {0x67, (uint8_t []){0x00}, 1, 0},
  {0x68, (uint8_t []){0x00}, 1, 0},
  {0x69, (uint8_t []){0x00}, 1, 0},
  {0x6A, (uint8_t []){0x00}, 1, 0},
  {0x6B, (uint8_t []){0x00}, 1, 0},
  {0x70, (uint8_t []){0x40}, 1, 0},
  {0x71, (uint8_t []){0x03}, 1, 0},
  {0x72, (uint8_t []){0x00}, 1, 0},
  {0x73, (uint8_t []){0x42}, 1, 0},
  {0x74, (uint8_t []){0xD8}, 1, 0},
  {0x75, (uint8_t []){0x00}, 1, 0},
  {0x76, (uint8_t []){0x00}, 1, 0},
  {0x77, (uint8_t []){0x00}, 1, 0},
  {0x78, (uint8_t []){0x00}, 1, 0},
  {0x79, (uint8_t []){0x00}, 1, 0},
  {0x7A, (uint8_t []){0x00}, 1, 0},
  {0x7B, (uint8_t []){0x00}, 1, 0},
  {0x80, (uint8_t []){0x48}, 1, 0},
  {0x81, (uint8_t []){0x00}, 1, 0},
  {0x82, (uint8_t []){0x06}, 1, 0},
  {0x83, (uint8_t []){0x02}, 1, 0},
  {0x84, (uint8_t []){0xD6}, 1, 0},
  {0x85, (uint8_t []){0x04}, 1, 0},
  {0x86, (uint8_t []){0x00}, 1, 0},
  {0x87, (uint8_t []){0x00}, 1, 0},
  {0x88, (uint8_t []){0x48}, 1, 0},
  {0x89, (uint8_t []){0x00}, 1, 0},
  {0x8A, (uint8_t []){0x08}, 1, 0},
  {0x8B, (uint8_t []){0x02}, 1, 0},
  {0x8C, (uint8_t []){0xD8}, 1, 0},
  {0x8D, (uint8_t []){0x04}, 1, 0},
  {0x8E, (uint8_t []){0x00}, 1, 0},
  {0x8F, (uint8_t []){0x00}, 1, 0},
  {0x90, (uint8_t []){0x48}, 1, 0},
  {0x91, (uint8_t []){0x00}, 1, 0},
  {0x92, (uint8_t []){0x0A}, 1, 0},
  {0x93, (uint8_t []){0x02}, 1, 0},
  {0x94, (uint8_t []){0xDA}, 1, 0},
  {0x95, (uint8_t []){0x04}, 1, 0},
  {0x96, (uint8_t []){0x00}, 1, 0},
  {0x97, (uint8_t []){0x00}, 1, 0},
  {0x98, (uint8_t []){0x48}, 1, 0},
  {0x99, (uint8_t []){0x00}, 1, 0},
  {0x9A, (uint8_t []){0x0C}, 1, 0},
  {0x9B, (uint8_t []){0x02}, 1, 0},
  {0x9C, (uint8_t []){0xDC}, 1, 0},
  {0x9D, (uint8_t []){0x04}, 1, 0},
  {0x9E, (uint8_t []){0x00}, 1, 0},
  {0x9F, (uint8_t []){0x00}, 1, 0},
  {0xA0, (uint8_t []){0x48}, 1, 0},
  {0xA1, (uint8_t []){0x00}, 1, 0},
  {0xA2, (uint8_t []){0x05}, 1, 0},
  {0xA3, (uint8_t []){0x02}, 1, 0},
  {0xA4, (uint8_t []){0xD5}, 1, 0},
  {0xA5, (uint8_t []){0x04}, 1, 0},
  {0xA6, (uint8_t []){0x00}, 1, 0},
  {0xA7, (uint8_t []){0x00}, 1, 0},
  {0xA8, (uint8_t []){0x48}, 1, 0},
  {0xA9, (uint8_t []){0x00}, 1, 0},
  {0xAA, (uint8_t []){0x07}, 1, 0},
  {0xAB, (uint8_t []){0x02}, 1, 0},
  {0xAC, (uint8_t []){0xD7}, 1, 0},
  {0xAD, (uint8_t []){0x04}, 1, 0},
  {0xAE, (uint8_t []){0x00}, 1, 0},
  {0xAF, (uint8_t []){0x00}, 1, 0},
  {0xB0, (uint8_t []){0x48}, 1, 0},
  {0xB1, (uint8_t []){0x00}, 1, 0},
  {0xB2, (uint8_t []){0x09}, 1, 0},
  {0xB3, (uint8_t []){0x02}, 1, 0},
  {0xB4, (uint8_t []){0xD9}, 1, 0},
  {0xB5, (uint8_t []){0x04}, 1, 0},
  {0xB6, (uint8_t []){0x00}, 1, 0},
  {0xB7, (uint8_t []){0x00}, 1, 0},
  
  {0xB8, (uint8_t []){0x48}, 1, 0},
  {0xB9, (uint8_t []){0x00}, 1, 0},
  {0xBA, (uint8_t []){0x0B}, 1, 0},
  {0xBB, (uint8_t []){0x02}, 1, 0},
  {0xBC, (uint8_t []){0xDB}, 1, 0},
  {0xBD, (uint8_t []){0x04}, 1, 0},
  {0xBE, (uint8_t []){0x00}, 1, 0},
  {0xBF, (uint8_t []){0x00}, 1, 0},
  {0xC0, (uint8_t []){0x10}, 1, 0},
  {0xC1, (uint8_t []){0x47}, 1, 0},
  {0xC2, (uint8_t []){0x56}, 1, 0},
  {0xC3, (uint8_t []){0x65}, 1, 0},
  {0xC4, (uint8_t []){0x74}, 1, 0},
  {0xC5, (uint8_t []){0x88}, 1, 0},
  {0xC6, (uint8_t []){0x99}, 1, 0},
  {0xC7, (uint8_t []){0x01}, 1, 0},
  {0xC8, (uint8_t []){0xBB}, 1, 0},
  {0xC9, (uint8_t []){0xAA}, 1, 0},
  {0xD0, (uint8_t []){0x10}, 1, 0},
  {0xD1, (uint8_t []){0x47}, 1, 0},
  {0xD2, (uint8_t []){0x56}, 1, 0},
  {0xD3, (uint8_t []){0x65}, 1, 0},
  {0xD4, (uint8_t []){0x74}, 1, 0},
  {0xD5, (uint8_t []){0x88}, 1, 0},
  {0xD6, (uint8_t []){0x99}, 1, 0},
  {0xD7, (uint8_t []){0x01}, 1, 0},
  {0xD8, (uint8_t []){0xBB}, 1, 0},
  {0xD9, (uint8_t []){0xAA}, 1, 0},
  {0xF3, (uint8_t []){0x01}, 1, 0},
  {0xF0, (uint8_t []){0x00}, 1, 0},
  {0x21, (uint8_t []){0x00}, 1, 0},
  {0x11, (uint8_t []){0x00}, 1, 120},
  {0x29, (uint8_t []){0x00}, 1, 0},  
};

/* ---------------- 背光 ---------------- */

static bool backlight_init(void)
{
    ledc_timer_config_t tc = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num       = TX_BACKLIGHT_LEDC_TIMER,
        .freq_hz         = TX_BACKLIGHT_PWM_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&tc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config failed: %s", esp_err_to_name(err));
        return false;
    }

    /*
     * 极性：统一由 tx_board.h 的 TX_BACKLIGHT_ACTIVE_LOW 表达，set_backlight()
     * 只按「0 = 关 / DUTY_MAX = 全亮」的业务语义换算成硬件占空比，
     * 不再出现第二套极性口径。注意这里**不用** output_invert：极性换算已经在
     * 占空比里完成，再叠加 output_invert 会把两次取反抵消回高有效。
     */
    ledc_channel_config_t ch = {
        .gpio_num      = TX_GPIO_LCD_BL,
        .speed_mode    = LEDC_LOW_SPEED_MODE,
        .channel       = TX_BACKLIGHT_LEDC_CH,
        .intr_type     = LEDC_INTR_DISABLE,
        .timer_sel     = TX_BACKLIGHT_LEDC_TIMER,
        .duty          = TX_BACKLIGHT_ACTIVE_LOW ? TX_BACKLIGHT_DUTY_MAX : 0u,
        .hpoint        = 0,
    };
    err = ledc_channel_config(&ch);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc_channel_config failed: %s", esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(TAG, "backlight init GPIO=%u freq=%uHz bits=%u active_low=%d",
             TX_GPIO_LCD_BL, (unsigned)TX_BACKLIGHT_PWM_HZ,
             (unsigned)TX_BACKLIGHT_PWM_BITS, TX_BACKLIGHT_ACTIVE_LOW);
    return true;
}

void tx_bsp_display_set_backlight(uint32_t duty)
{
    if (duty > TX_BACKLIGHT_DUTY_MAX) duty = TX_BACKLIGHT_DUTY_MAX;
    s_backlight_duty = duty;

    /*
     * 关背光必须走 LEDC，不能用 gpio_set_level()：ledc_channel_config() 已通过
     * GPIO 矩阵把该引脚接到 LEDC 信号，此后写 GPIO_OUT 寄存器被旁路、完全无效。
     * 旧实现在 duty==0 时调 gpio_set_level()，导致背光永远关不掉，
     * 直接违反低功耗文档 §10.1「息屏时完全关闭背光」。
     * 统一用 duty 换算：业务语义 0 = 关、DUTY_MAX = 全亮；极性只在下面的
     * 占空比换算里处理，不叠加 output_invert，避免二次取反。
     */
    uint32_t hw_duty = TX_BACKLIGHT_ACTIVE_LOW
                           ? (TX_BACKLIGHT_DUTY_MAX - duty)
                           : duty;
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, TX_BACKLIGHT_LEDC_CH, hw_duty);
    if (err == ESP_OK) {
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE, TX_BACKLIGHT_LEDC_CH);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_backlight(%u) failed: %s", (unsigned)duty,
                 esp_err_to_name(err));
    }
}

uint32_t tx_bsp_display_get_backlight(void) { return s_backlight_duty; }

void tx_bsp_display_log_runtime(void)
{
    if (!s_initialized) {
        ESP_LOGW(TAG, "runtime display not initialized");
        return;
    }
    uint32_t hw_duty = ledc_get_duty(LEDC_LOW_SPEED_MODE, TX_BACKLIGHT_LEDC_CH);
    ESP_LOGI(TAG,
             "runtime panel=%d bl=%u hw_duty=%u gpio5=%d flush_ok=%u flush_fail=%u",
             s_panel != NULL, (unsigned)s_backlight_duty, (unsigned)hw_duty,
             gpio_get_level(TX_GPIO_LCD_BL), (unsigned)s_flush_ok_count,
             (unsigned)s_flush_fail_count);
}

/* ---------------- LCD ---------------- */

static bool lcd_init(void)
{
    /* 手动 LCD reset */
    gpio_config_t reset = {};
    reset.pin_bit_mask = 1ULL << TX_GPIO_LCD_RST;
    reset.mode = GPIO_MODE_OUTPUT;
    if (gpio_config(&reset) != ESP_OK) {
        ESP_LOGE(TAG, "RST gpio_config");
        return false;
    }
    gpio_set_level(TX_GPIO_LCD_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(TX_GPIO_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_LOGI(TAG, "LCD reset done");

    /* 与正常项目一致：QSPI bus 不额外设置 SPICOMMON_BUSFLAG_QUAD，
     * max_transfer_sz 按 80 行配置，而不是 253 KB 整帧。 */
    ESP_LOGI(TAG, "QSPI bus init (QUAD, 80-line transfers)");
    spi_bus_config_t buscfg = ST77916_PANEL_BUS_QSPI_CONFIG(
        TX_GPIO_LCD_SCK,  TX_GPIO_LCD_D0,  TX_GPIO_LCD_D1,
        TX_GPIO_LCD_D2,   TX_GPIO_LCD_D3,
        TX_LCD_WIDTH * 80u * sizeof(uint16_t));
    if (spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO) != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed");
        return false;
    }

    /* ---- 1) 先用 3MHz 临时读 LCD ID（参考 Waveshare BSP） ---- */
    esp_lcd_panel_io_handle_t id_io = NULL;
    esp_lcd_panel_io_spi_config_t id_io_cfg = ST77916_PANEL_IO_QSPI_CONFIG(
        TX_GPIO_LCD_CS, NULL, NULL);
    id_io_cfg.pclk_hz = 3 * 1000 * 1000;
    if (esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST,
                                 &id_io_cfg, &id_io) == ESP_OK) {
        uint8_t id[4] = {0};
        int rd_cmd = (0x0B << 24) | (0x04 << 8);  /* RDID + 读参数 */
        esp_err_t r = esp_lcd_panel_io_rx_param(id_io, rd_cmd, id, sizeof(id));
        ESP_LOGI(TAG, "LCD ID: cmd=0x%08X result=%s bytes=[0x%02X 0x%02X 0x%02X 0x%02X]",
                 rd_cmd, esp_err_to_name(r),
                 id[0], id[1], id[2], id[3]);
        esp_lcd_panel_io_del(id_io);
        id_io = NULL;

        /* ---- 2) 根据 ID 选 v1 / v2 / 默认 ---- */
        const st77916_lcd_init_cmd_t *init_cmds = NULL;
        uint16_t init_cmds_size = 0;
        if (r == ESP_OK && id[0] == 0x00 && id[1] == 0x7F && id[2] == 0x7F && id[3] == 0x7F) {
            ESP_LOGI(TAG, "LCD ID -> vendor init v1");
            init_cmds = vendor_specific_init_version_1;
            init_cmds_size = sizeof(vendor_specific_init_version_1) / sizeof(vendor_specific_init_version_1[0]);
        } else if (r == ESP_OK && id[0] == 0x00 && id[1] == 0x02 && id[2] == 0x7F && id[3] == 0x7F) {
            ESP_LOGI(TAG, "LCD ID -> vendor init v2");
            init_cmds = vendor_specific_init_version_2;
            init_cmds_size = sizeof(vendor_specific_init_version_2) / sizeof(vendor_specific_init_version_2[0]);
        } else {
            ESP_LOGW(TAG, "LCD ID unknown (0x%02X 0x%02X 0x%02X 0x%02X), using ST77916 default init",
                     id[0], id[1], id[2], id[3]);
        }

        /* ---- 3) 正式 panel io + panel driver，与正常项目一致使用 80 MHz ---- */
        ESP_LOGI(TAG, "panel io init (80MHz)");
        esp_lcd_panel_io_spi_config_t io_config = ST77916_PANEL_IO_QSPI_CONFIG(
            TX_GPIO_LCD_CS, NULL, NULL);
        io_config.pclk_hz = 80 * 1000 * 1000;
        if (esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST,
                                     &io_config, &s_lcd_io) != ESP_OK) {
            ESP_LOGE(TAG, "esp_lcd_new_panel_io_spi failed");
            return false;
        }

        st77916_vendor_config_t vendor_cfg = {
            .flags = { .use_qspi_interface = 1 },
        };
        if (init_cmds) {
            vendor_cfg.init_cmds = init_cmds;
            vendor_cfg.init_cmds_size = init_cmds_size;
        }

        const esp_lcd_panel_dev_config_t panel_dev = {
            .reset_gpio_num = TX_GPIO_LCD_RST,
            .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
            .bits_per_pixel = 16,
            .vendor_config = (void *)&vendor_cfg,
        };
        ESP_LOGI(TAG, "ST77916 panel driver init (vendor=%s, %u cmds)",
                 init_cmds ? "on" : "off (default)", init_cmds_size);
        if (esp_lcd_new_panel_st77916(s_lcd_io, &panel_dev, &s_panel) != ESP_OK) {
            ESP_LOGE(TAG, "esp_lcd_new_panel_st77916 failed");
            return false;
        }

        esp_err_t err = esp_lcd_panel_reset(s_panel);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_lcd_panel_reset failed: %s", esp_err_to_name(err));
            return false;
        }
        err = esp_lcd_panel_init(s_panel);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_lcd_panel_init failed: %s", esp_err_to_name(err));
            return false;
        }
        /*
         * 开显示失败必须可见：此前这里是 (void) 强转，disp_on_off 失败时屏幕保持
         * 关闭且日志无任何痕迹，无法与「背光没亮」区分。
         */
        err = esp_lcd_panel_disp_on_off(s_panel, true);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_lcd_panel_disp_on_off(true) failed: %s",
                     esp_err_to_name(err));
            return false;
        }
        ESP_LOGI(TAG, "panel reset + init + disp_on OK");
    } else {
        ESP_LOGW(TAG, "LCD ID read failed (%s), skipping panel", esp_err_to_name(id_io ? ESP_OK : ESP_FAIL));
        return false;
    }

    /* UI 仍在 PSRAM 里绘制整帧；DMA 源 buffer 单独放内部 SRAM。 */
    s_framebuffer = (uint16_t *)heap_caps_malloc(TX_LCD_FRAMEBUFFER_SIZE,
                                                 MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_framebuffer == NULL) {
        ESP_LOGE(TAG, "PSRAM framebuffer alloc failed");
        return false;
    }
    s_flush_bounce = (uint16_t *)heap_caps_malloc(TX_LCD_FLUSH_BOUNCE_SIZE,
                                                  MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (s_flush_bounce == NULL) {
        ESP_LOGE(TAG, "internal DMA flush bounce alloc failed (%u bytes)",
                 (unsigned)TX_LCD_FLUSH_BOUNCE_SIZE);
        heap_caps_free(s_framebuffer);
        s_framebuffer = NULL;
        return false;
    }
    ESP_LOGI(TAG, "framebuffer %ux%u RGB565 @ %p (PSRAM), DMA bounce %u bytes (internal)",
             TX_LCD_WIDTH, TX_LCD_HEIGHT, (void *)s_framebuffer,
             (unsigned)TX_LCD_FLUSH_BOUNCE_SIZE);
    return true;
}

/* ---------------- touch ---------------- */

bool tx_bsp_touch_poll(tx_touch_event_t *event)
{
    if (!event) return false;
    memset(event, 0, sizeof(*event));

    i2c_master_bus_handle_t bus = tx_i2c_bus_handle();
    if (!bus) return false;

    i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x15,
        .scl_speed_hz = 400 * 1000,
    };
    i2c_master_dev_handle_t hdl;
    if (i2c_master_bus_add_device(bus, &dev, &hdl) != ESP_OK) {
        ESP_LOGW(TAG, "CST816S add device failed");
        return false;
    }

    uint8_t reg = 0x02;
    uint8_t data[4] = {0};
    esp_err_t r = i2c_master_transmit_receive(hdl, &reg, 1, data, 4, 100);
    i2c_master_bus_rm_device(hdl);

    if (r != ESP_OK) {
        ESP_LOGW(TAG, "CST816S read failed");
        return false;
    }

    uint16_t x = ((data[0] & 0x0F) << 8) | data[1];
    uint16_t y = ((data[2] & 0x0F) << 8) | data[3];
    x &= 0x0FFF; y &= 0x0FFF;
    if (x >= TX_LCD_WIDTH) x = TX_LCD_WIDTH - 1;
    if (y >= TX_LCD_HEIGHT) y = TX_LCD_HEIGHT - 1;

    static bool s_last_pressed = false;
    bool pressed = (data[0] & 0x80) != 0;  /* gesture bit = press */

    event->x = x; event->y = y;
    event->pressed = pressed;
    event->just_pressed = pressed && !s_last_pressed;
    event->just_released = !pressed && s_last_pressed;
    s_last_pressed = pressed;
    return true;
}

/* ---------------- public API ---------------- */

bool tx_bsp_display_init(void)
{
    if (s_initialized) return true;

    ESP_LOGI(TAG, "display init");

    if (!backlight_init()) return false;
    tx_bsp_display_set_backlight(0);

    if (!lcd_init()) return false;

    s_initialized = true;
    ESP_LOGI(TAG, "display ready");
    return true;
}

void tx_bsp_display_flush(void)
{
    if (!s_initialized || s_panel == NULL || s_framebuffer == NULL ||
        s_flush_bounce == NULL) {
        return;
    }

    /*
     * 与正常项目一致：SPI LCD 的 PSRAM 源数据需要内部 SRAM DMA bounce buffer，
     * 不能把 253 KB 整帧直接从 PSRAM 交给 draw_bitmap。这里每次搬 20 行，
     * 并执行正常项目 LVGL `swap_bytes=1` 所做的 RGB565 字节交换。
     * on_color_trans_done == NULL 时 esp_lcd SPI 使用同步传输，返回后即可复用
     * bounce buffer。失败日志限流，避免主循环刷屏日志淹没业务日志。
     */
    for (int y = 0; y < TX_LCD_HEIGHT; ) {
        int lines = TX_LCD_HEIGHT - y;
        if (lines > (int)TX_LCD_FLUSH_LINES) {
            lines = (int)TX_LCD_FLUSH_LINES;
        }
        size_t pixels = (size_t)TX_LCD_WIDTH * (size_t)lines;
        const uint16_t *src = s_framebuffer + (size_t)y * TX_LCD_WIDTH;
        for (size_t i = 0; i < pixels; i++) {
            uint16_t v = src[i];
            s_flush_bounce[i] = (uint16_t)((v >> 8) | (v << 8));
        }

        esp_err_t err = esp_lcd_panel_draw_bitmap(s_panel, 0, y,
                                                  TX_LCD_WIDTH, y + lines,
                                                  s_flush_bounce);
        if (err != ESP_OK) {
            s_flush_fail_count++;
            if (s_flush_fail_count <= 3u || (s_flush_fail_count % 200u) == 0u) {
                ESP_LOGE(TAG, "draw_bitmap failed y=%d lines=%d (#%u): %s",
                         y, lines, (unsigned)s_flush_fail_count,
                         esp_err_to_name(err));
            }
            return;
        }
        y += lines;
    }

    if (s_flush_ok_count == 0u) {
        ESP_LOGI(TAG, "first full frame flushed OK (%ux%u RGB565, %u-line chunks)",
                 TX_LCD_WIDTH, TX_LCD_HEIGHT, (unsigned)TX_LCD_FLUSH_LINES);
    }
    s_flush_ok_count++;
}

uint16_t *tx_bsp_display_framebuffer(void)
{
    return s_framebuffer;
}

void tx_bsp_display_deinit(void)
{
    if (!s_initialized) return;
    tx_bsp_display_set_backlight(0);
    if (s_panel) {
        esp_err_t err = esp_lcd_panel_disp_on_off(s_panel, false);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_lcd_panel_disp_on_off(false) failed: %s",
                     esp_err_to_name(err));
        }
        esp_lcd_panel_del(s_panel);
        s_panel = NULL;
    }
    if (s_lcd_io) {
        esp_lcd_panel_io_del(s_lcd_io);
        s_lcd_io = NULL;
    }
    if (s_flush_bounce) {
        heap_caps_free(s_flush_bounce);
        s_flush_bounce = NULL;
    }
    if (s_framebuffer) {
        heap_caps_free(s_framebuffer);
        s_framebuffer = NULL;
    }
    spi_bus_free(SPI2_HOST);
    s_initialized = false;
}
