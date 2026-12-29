#ifndef TX_UI_SIMPLE_H
#define TX_UI_SIMPLE_H

#include "tx_bsp_display.h"
#include "tx_pair.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TX 侧极简 UI：两个大按钮，触摸切换 PC Agent / 录音模式。
 * 不依赖 LVGL / 字体库，纯 framebuffer 自绘。
 */

typedef enum {
    TX_UI_MODE_PC = 0,     /* PC Agent：键鼠通过 ESP-NOW 发给 RX → PC */
    TX_UI_MODE_AUDIO,      /* 录音：ES7210 音频帧经 ESP-NOW 发给 RX */
} tx_ui_mode_t;

typedef enum {
    TX_UI_ACTION_NONE = 0,
    TX_UI_ACTION_PAIR_OPEN,
    TX_UI_ACTION_PAIR_CONFIRM,
    TX_UI_ACTION_PAIR_CANCEL,
} tx_ui_action_t;

typedef struct {
    tx_ui_mode_t mode;
    bool needs_redraw;
} tx_ui_state_t;

/* 设置 / 查询模式（设置内部会标记 needs_redraw）。 */
void tx_ui_set_mode(tx_ui_mode_t mode);
tx_ui_mode_t tx_ui_get_mode(void);

/* UI 主循环 tick：
 *   1. 触摸命中哪个按钮就切 mode；
 *   2. 仅在界面内容变化时重绘 framebuffer；
 *   3. 接受 owner_active 参数（可选，在状态栏显示 PTT 状态）。
 * 返回 true 表示本次确实重绘，调用方才需要执行整屏 flush。 */
bool tx_ui_tick(uint16_t *fb, tx_touch_event_t *event,
                uint32_t now_ms, bool owner_active);

/* 强制重绘（例如 owner 切换但 mode 没变时）。 */
void tx_ui_request_redraw(void);

/* 主界面大 PAIR 按钮先打开确认弹窗；START 才产生 PAIR_OPEN。
 * 独立配对页展示进度。动作由 app glue 取走后调用 tx_pair，BSP 不直接改 Bond。 */
void tx_ui_show_pair_page(void);
void tx_ui_set_pair_status(tx_pair_state_t state,
                           const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE],
                           uint16_t error);
/* 配对请求已受理但需等待 J3 清理旧备份槽位（T_TX_PURGE_DELAY）才能真正
 * 启动：挂起期间配对页保持显示 "WAIT"，状态机为 IDLE 也不自动关页。 */
void tx_ui_set_pair_pending(bool pending);
/* 主屏下方状态区展示的 Bond / 链路信息：是否已配对、当前代、链路是否就绪。 */
void tx_ui_set_bond_status(bool bonded, uint32_t generation, bool link_ready);
tx_ui_action_t tx_ui_take_action(void);

/* 返回 true 时该触摸属于本机 UI，禁止同时送入 PC Agent 鼠标。 */
bool tx_ui_touch_owns(int16_t x, int16_t y);

#ifdef __cplusplus
}
#endif

#endif /* TX_UI_SIMPLE_H */
