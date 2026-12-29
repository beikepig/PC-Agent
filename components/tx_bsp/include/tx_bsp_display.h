#ifndef TX_BSP_DISPLAY_H
#define TX_BSP_DISPLAY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TX 侧 LCD / 背光 / 触摸 最小实现
 *
 * 硬件：ST77916 360×360 QSPI LCD，CST816S I²C 触摸，LEDC PWM 背光。
 * 不引入 LVGL，保持工程轻量：framebuffer 放 PSRAM，用 RGB565 自绘
 * 两个大按钮（PC Agent / 录音），按触摸坐标直接切换 owner。
 *
 * ST77916 命令集与 ST7789 兼容，直接复用 esp_lcd_new_panel_st7789。
 */

#define TX_LCD_WIDTH   360
#define TX_LCD_HEIGHT  360
#define TX_LCD_FRAMEBUFFER_SIZE (TX_LCD_WIDTH * TX_LCD_HEIGHT * 2u) /* RGB565 */

/* 触摸坐标（原始值，已按 LCD 分辨率映射） */
typedef struct {
    bool pressed;           /* 当前是否按下 */
    uint16_t x;
    uint16_t y;
    /* 边沿标记：本次 poll 是刚按下 / 刚释放 / 持续按下 */
    bool just_pressed;
    bool just_released;
} tx_touch_event_t;

/* 初始化 LCD + 背光 + 触摸。framebuffer 走 PSRAM。 */
bool tx_bsp_display_init(void);

/* 把 framebuffer 刷到屏幕上（整块 flush）。 */
void tx_bsp_display_flush(void);

/* 直接拿到 framebuffer 指针（PSRAM），上层自绘。 */
uint16_t *tx_bsp_display_framebuffer(void);

/* 背光：0 = 关，TX_BACKLIGHT_DUTY_MAX = 全亮。 */
void tx_bsp_display_set_backlight(uint32_t duty);
uint32_t tx_bsp_display_get_backlight(void);

/* 低频运行诊断：主循环存活时输出 LEDC/GPIO 背光状态及 flush 统计。 */
void tx_bsp_display_log_runtime(void);

/* 触摸轮询：返回上次到本次之间的事件。 */
bool tx_bsp_touch_poll(tx_touch_event_t *event);

/* 整个显示子系统 shutdown（关背光 + 面板休眠）。 */
void tx_bsp_display_deinit(void);

#ifdef __cplusplus
}
#endif

#endif /* TX_BSP_DISPLAY_H */
