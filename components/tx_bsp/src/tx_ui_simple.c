/*
 * TX-UI-SIMPLE：PC/AUDIO 主页与独立配对页。
 *
 * 纯 framebuffer 自绘，不依赖 LVGL。配对页只产生用户动作，Bond、peer 与
 * 空口事务全部由 app glue 交给 tx_pair 处理；BOOT 的 Enter/Esc/PTT 不参与导航。
 */

#include "tx_ui_simple.h"
#include "tx_bsp_display.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define UI_COLOR_BG        0x0000
#define UI_COLOR_BTN_PC    0x2BEF
#define UI_COLOR_BTN_AUD   0x07E0
#define UI_COLOR_WARN      0xFFE0
#define UI_COLOR_CONFIRM   0x07E0
#define UI_COLOR_CANCEL    0x780F
#define UI_COLOR_TEXT      0xFFFF
#define UI_COLOR_TEXT_DIM  0x18C3
#define UI_COLOR_FOCUS     0xFFFF
#define UI_COLOR_ERROR     0xF800
#define UI_COLOR_PANEL     0x1082

#define FONT_W 5
#define FONT_H 7
#define FONT_GAP 1

/* 5x7 ASCII 字体，每列 bit0 为最上像素。 */
static const uint8_t FONT_DIGITS[10][FONT_W] = {
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E},
};
static const uint8_t FONT_LETTERS[26][FONT_W] = {
    {0x7E,0x09,0x09,0x09,0x7E}, {0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43},
};
static const uint8_t FONT_SPACE[FONT_W] = {0,0,0,0,0};
static const uint8_t FONT_COLON[FONT_W] = {0x00,0x36,0x36,0x00,0x00};
static const uint8_t FONT_QUESTION[FONT_W] = {0x02,0x01,0x51,0x09,0x06};

static const uint8_t *font_char(char c)
{
    if (c >= '0' && c <= '9') return FONT_DIGITS[c - '0'];
    if (c >= 'A' && c <= 'Z') return FONT_LETTERS[c - 'A'];
    if (c == ':') return FONT_COLON;
    if (c == '?') return FONT_QUESTION;
    return FONT_SPACE;
}

static void draw_char(uint16_t *fb, const uint8_t *glyph,
                      int x, int y, int scale, uint16_t color)
{
    for (int col = 0; col < FONT_W; ++col) {
        for (int row = 0; row < FONT_H; ++row) {
            if ((glyph[col] & (uint8_t)(1u << row)) == 0u) continue;
            for (int dx = 0; dx < scale; ++dx) {
                for (int dy = 0; dy < scale; ++dy) {
                    int px = x + col * scale + dx;
                    int py = y + row * scale + dy;
                    if (px >= 0 && px < TX_LCD_WIDTH &&
                        py >= 0 && py < TX_LCD_HEIGHT) {
                        fb[py * TX_LCD_WIDTH + px] = color;
                    }
                }
            }
        }
    }
}

static void draw_text(uint16_t *fb, const char *s,
                      int x, int y, int scale, uint16_t color)
{
    while (*s != '\0') {
        draw_char(fb, font_char(*s), x, y, scale, color);
        x += (FONT_W + FONT_GAP) * scale;
        ++s;
    }
}

static void draw_text_center(uint16_t *fb, const char *s, int y,
                             int scale, uint16_t color)
{
    int width = (int)strlen(s) * (FONT_W + FONT_GAP) * scale - scale;
    int x = (TX_LCD_WIDTH - width) / 2;
    draw_text(fb, s, x, y, scale, color);
}

static void fill_rect(uint16_t *fb, int x0, int y0, int w, int h, uint16_t color)
{
    if (x0 < 0) { w += x0; x0 = 0; }
    if (y0 < 0) { h += y0; y0 = 0; }
    if (x0 + w > TX_LCD_WIDTH) w = TX_LCD_WIDTH - x0;
    if (y0 + h > TX_LCD_HEIGHT) h = TX_LCD_HEIGHT - y0;
    for (int y = y0; y < y0 + h; ++y) {
        for (int x = x0; x < x0 + w; ++x) {
            fb[y * TX_LCD_WIDTH + x] = color;
        }
    }
}

static void rect_outline(uint16_t *fb, int x, int y, int w, int h,
                         int border, uint16_t color)
{
    fill_rect(fb, x, y, w, border, color);
    fill_rect(fb, x, y + h - border, w, border, color);
    fill_rect(fb, x, y, border, h, color);
    fill_rect(fb, x + w - border, y, border, h, color);
}

#define BUTTON_TOP     20
#define BUTTON_BOTTOM  240
#define BUTTON_MID     (TX_LCD_WIDTH / 2)
#define BUTTON_H_PAD   12
#define BUTTON_V_PAD   12
#define BTN_LEFT_X     BUTTON_H_PAD
#define BTN_RIGHT_X    (BUTTON_MID + BUTTON_H_PAD / 2)
#define BTN_W          (BUTTON_MID - 2 * BUTTON_H_PAD)
#define BTN_H          (BUTTON_BOTTOM - BUTTON_TOP - 2 * BUTTON_V_PAD)
/* 圆屏下方的配对状态区：显示当前配对/链路状态，点击仍打开重绑确认弹窗。
 * 位置避开最外侧不可见/难按区域。 */
#define STATUS_X       80
#define STATUS_Y       266
#define STATUS_W       200
#define STATUS_H       64
#define STATUS_BORDER  2

/* PAIR 确认弹窗。打开弹窗本身不启动配对，START 才产生 PAIR_OPEN。 */
#define PROMPT_X       40
#define PROMPT_Y       70
#define PROMPT_W       280
#define PROMPT_H       220
#define PROMPT_CANCEL_X 55
#define PROMPT_CANCEL_Y 190
#define PROMPT_START_X  195
#define PROMPT_START_Y  190
#define PROMPT_BTN_W    110
#define PROMPT_BTN_H    70

static tx_ui_state_t s_state = {
    .mode = TX_UI_MODE_PC,
    .needs_redraw = true,
};
static bool s_pair_page;
static bool s_pair_prompt;
/* 配对成功（VERIFIED/OK）后在配对页短暂停留的计时，到期自动回主屏。 */
static bool s_pair_ok_hold_active;
static uint32_t s_pair_ok_hold_start_ms;
#define TX_UI_PAIR_OK_HOLD_MS 1200u
/* 配对请求等待 J3 清理备份槽位期间置位：配对页保持打开并显示 WAIT，
 * 此时状态机仍为 IDLE，不得触发 IDLE 自动关页。 */
static bool s_pair_pending;
static tx_pair_state_t s_pair_state = TX_PAIR_STATE_IDLE;
static uint8_t s_rx_mac[AGENT_PROTOCOL_MAC_SIZE];
static bool s_rx_mac_valid;
static uint16_t s_pair_error;
static bool s_bonded;
static uint32_t s_bond_generation;
static bool s_link_ready;
static tx_ui_action_t s_pending_action = TX_UI_ACTION_NONE;

void tx_ui_set_mode(tx_ui_mode_t mode)
{
    if (s_state.mode != mode) {
        s_state.mode = mode;
        s_state.needs_redraw = true;
    }
}

tx_ui_mode_t tx_ui_get_mode(void)
{
    return s_state.mode;
}

void tx_ui_show_pair_page(void)
{
    if (!s_pair_page || s_pair_prompt) {
        s_pair_page = true;
        s_pair_prompt = false;
        s_pair_ok_hold_active = false;
        s_pair_ok_hold_start_ms = 0u;
        s_state.needs_redraw = true;
    }
}

void tx_ui_set_pair_status(tx_pair_state_t state,
                           const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE],
                           uint16_t error)
{
    bool mac_changed = false;
    bool mac_valid = rx_mac != NULL;
    if (mac_valid != s_rx_mac_valid ||
        (mac_valid && memcmp(s_rx_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE) != 0)) {
        mac_changed = true;
    }
    if (state != s_pair_state || error != s_pair_error || mac_changed) {
        s_pair_state = state;
        s_pair_error = error;
        if (state != TX_PAIR_STATE_VERIFIED) {
            s_pair_ok_hold_active = false;
            s_pair_ok_hold_start_ms = 0u;
        }
        s_rx_mac_valid = mac_valid;
        if (mac_valid) {
            memcpy(s_rx_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
        } else {
            memset(s_rx_mac, 0, sizeof(s_rx_mac));
        }
        s_state.needs_redraw = true;
    }
    /* 配对事务结束并回到空闲（例如候选提交前 ACK 丢失、回滚恢复旧代并
     * 重连成功）：自动退出配对页回主屏，显示当前配对状态面板，而不是
     * 停留在没有返回按钮的 "PAIR/PAIR" 页。弹窗打开时由用户选择。 */
    if (s_pair_page && !s_pair_prompt && !s_pair_pending &&
        s_pair_state == TX_PAIR_STATE_IDLE) {
        s_pair_page = false;
        s_state.needs_redraw = true;
    }
}

void tx_ui_set_pair_pending(bool pending)
{
    if (s_pair_pending != pending) {
        s_pair_pending = pending;
        if (pending) {
            /* 延后等待期间显示 WAIT，不能被上一轮留在 VERIFIED 的 OK
             * 停留计时提前关页。 */
            s_pair_ok_hold_active = false;
            s_pair_ok_hold_start_ms = 0u;
        }
        s_state.needs_redraw = true;
    }
}

void tx_ui_set_bond_status(bool bonded, uint32_t generation, bool link_ready)
{
    if (bonded != s_bonded || generation != s_bond_generation ||
        link_ready != s_link_ready) {
        s_bonded = bonded;
        s_bond_generation = generation;
        s_link_ready = link_ready;
        s_state.needs_redraw = true;
    }
}

tx_ui_action_t tx_ui_take_action(void)
{
    tx_ui_action_t action = s_pending_action;
    s_pending_action = TX_UI_ACTION_NONE;
    return action;
}

static bool pair_allows_cancel(void)
{
    if (s_pair_pending) {
        return true; /* 等待 J3 期间状态为 IDLE，仍必须允许 CANCEL 放弃 */
    }
    switch (s_pair_state) {
    case TX_PAIR_STATE_REBIND_REQUEST:
    case TX_PAIR_STATE_SCAN:
    case TX_PAIR_STATE_AWAIT_CONFIRM:
    case TX_PAIR_STATE_REQUEST_SENT:
    case TX_PAIR_STATE_VERIFIED:
    case TX_PAIR_STATE_FAILED:
        return true;
    default:
        return false;
    }
}

static bool hit_circle(int x, int y, int cx, int cy, int radius)
{
    int dx = x - cx;
    int dy = y - cy;
    return dx * dx + dy * dy <= radius * radius;
}

static bool rect_hit(int x, int y, int x0, int y0, int w, int h)
{
    return x >= x0 && x < x0 + w && y >= y0 && y < y0 + h;
}

static bool pair_entry_hit(int x, int y)
{
    return rect_hit(x, y, STATUS_X, STATUS_Y, STATUS_W, STATUS_H);
}

bool tx_ui_touch_owns(int16_t x, int16_t y)
{
    if (s_pair_page || s_pair_prompt) return true;
    if (y >= BUTTON_TOP && y <= BUTTON_BOTTOM) return true;
    return pair_entry_hit(x, y);
}

static const char *pair_status_text(void)
{
    if (s_pair_pending) {
        return "WAIT";
    }
    switch (s_pair_state) {
    case TX_PAIR_STATE_REBIND_REQUEST: return "OPEN RX";
    case TX_PAIR_STATE_SCAN: return "SCAN";
    case TX_PAIR_STATE_AWAIT_CONFIRM: return "CONFIRM?";
    case TX_PAIR_STATE_PREPARING_PEER: return "PREPARE";
    case TX_PAIR_STATE_REQUEST_SENT:
    case TX_PAIR_STATE_RESPONSE_OK:
    case TX_PAIR_STATE_COMMITTING:
    case TX_PAIR_STATE_CONFIRMING:
    case TX_PAIR_STATE_WAIT_ACK: return "PAIRING";
    case TX_PAIR_STATE_VERIFYING:
    case TX_PAIR_STATE_FALLBACK_LINK: return "VERIFY";
    case TX_PAIR_STATE_PRECOMMIT_RECOVERY:
    case TX_PAIR_STATE_PEER_RECOVERY: return "RESTORE";
    case TX_PAIR_STATE_VERIFIED: return "OK";
    case TX_PAIR_STATE_FAILED:
    case TX_PAIR_STATE_SAFE_RECOVERY: return "FAIL";
    case TX_PAIR_STATE_ROLLBACK:
    case TX_PAIR_STATE_ROLLBACK_RETRY: return "ROLLBACK";
    default: return "PAIR";
    }
}

/* 主屏下方状态区的两行文字与颜色：
 *   配对事务进行中 -> 显示进度（SCAN/CONFIRM?/PAIRING/VERIFY/...）；
 *   失败 -> PAIR FAIL + ERR:<n>（红）；
 *   未配对 -> NOT PAIRED + NO BOND；
 *   已配对 -> PAIRED + ONLINE/OFFLINE G<gen>（绿/黄）。 */
static void home_pair_status_text(char *main_text, size_t main_size,
                                  uint16_t *main_color,
                                  char *sub_text, size_t sub_size,
                                  uint16_t *sub_color)
{
    *main_color = UI_COLOR_TEXT;
    *sub_color = UI_COLOR_TEXT_DIM;
    sub_text[0] = '\0';

    switch (s_pair_state) {
    case TX_PAIR_STATE_IDLE:
    case TX_PAIR_STATE_VERIFIED:
        break;
    case TX_PAIR_STATE_FAILED:
    case TX_PAIR_STATE_SAFE_RECOVERY:
        (void)snprintf(main_text, main_size, "PAIR FAIL");
        (void)snprintf(sub_text, sub_size, "ERR:%u", (unsigned)s_pair_error);
        *main_color = UI_COLOR_ERROR;
        *sub_color = UI_COLOR_ERROR;
        return;
    default:
        (void)snprintf(main_text, main_size, "%s", pair_status_text());
        return;
    }

    if (!s_bonded) {
        (void)snprintf(main_text, main_size, "NOT PAIRED");
        (void)snprintf(sub_text, sub_size, "NO BOND");
        return;
    }
    (void)snprintf(main_text, main_size, "PAIRED");
    if (s_link_ready) {
        (void)snprintf(sub_text, sub_size, "ONLINE G%lu",
                       (unsigned long)s_bond_generation);
        *main_color = UI_COLOR_BTN_AUD;
        *sub_color = UI_COLOR_BTN_AUD;
    } else {
        (void)snprintf(sub_text, sub_size, "OFFLINE G%lu",
                       (unsigned long)s_bond_generation);
        *main_color = UI_COLOR_WARN;
        *sub_color = UI_COLOR_WARN;
    }
}

static void draw_home(uint16_t *fb)
{
    char main_text[16];
    char sub_text[16];
    uint16_t main_color;
    uint16_t sub_color;

    fill_rect(fb, 0, 0, TX_LCD_WIDTH, TX_LCD_HEIGHT, UI_COLOR_BG);
    fill_rect(fb, BTN_LEFT_X, BUTTON_TOP + BUTTON_V_PAD,
              BTN_W, BTN_H, UI_COLOR_BTN_PC);
    fill_rect(fb, BTN_RIGHT_X, BUTTON_TOP + BUTTON_V_PAD,
              BTN_W, BTN_H, UI_COLOR_BTN_AUD);
    rect_outline(fb, s_state.mode == TX_UI_MODE_PC ? BTN_LEFT_X : BTN_RIGHT_X,
                 BUTTON_TOP + BUTTON_V_PAD, BTN_W, BTN_H, 4, UI_COLOR_FOCUS);

    int label_y = BUTTON_TOP + BUTTON_V_PAD + (BTN_H - 35) / 2;
    draw_text(fb, "PC", BTN_LEFT_X + (BTN_W - 60) / 2,
              label_y, 5, UI_COLOR_TEXT);
    draw_text(fb, "AUDIO", BTN_RIGHT_X + (BTN_W - 150) / 2,
              label_y, 5, UI_COLOR_TEXT);
    draw_text(fb, s_state.mode == TX_UI_MODE_PC ? "MODE:PC" : "MODE:AUDIO",
              10, BUTTON_BOTTOM + 10, 2, UI_COLOR_TEXT_DIM);

    /* 原大 PAIR 按钮位置改为配对状态区；点击仍打开确认弹窗（显式重绑入口），
     * 不直接改变 Bond 或发送空口命令。 */
    home_pair_status_text(main_text, sizeof(main_text), &main_color,
                          sub_text, sizeof(sub_text), &sub_color);
    fill_rect(fb, STATUS_X, STATUS_Y, STATUS_W, STATUS_H, UI_COLOR_PANEL);
    rect_outline(fb, STATUS_X, STATUS_Y, STATUS_W, STATUS_H,
                 STATUS_BORDER, UI_COLOR_FOCUS);
    draw_text_center(fb, main_text, STATUS_Y + 10, 3, main_color);
    if (sub_text[0] != '\0') {
        draw_text_center(fb, sub_text, STATUS_Y + 38, 2, sub_color);
    }
}

static void draw_pair_prompt(uint16_t *fb)
{
    fill_rect(fb, PROMPT_X, PROMPT_Y, PROMPT_W, PROMPT_H, UI_COLOR_PANEL);
    rect_outline(fb, PROMPT_X, PROMPT_Y, PROMPT_W, PROMPT_H, 4,
                 UI_COLOR_FOCUS);
    draw_text_center(fb, "START PAIR?", 102, 3, UI_COLOR_TEXT);
    draw_text_center(fb, "REBIND RX", 140, 2, UI_COLOR_TEXT_DIM);

    fill_rect(fb, PROMPT_CANCEL_X, PROMPT_CANCEL_Y, PROMPT_BTN_W,
              PROMPT_BTN_H, UI_COLOR_CANCEL);
    draw_text(fb, "CANCEL", PROMPT_CANCEL_X + 20, PROMPT_CANCEL_Y + 28, 2,
              UI_COLOR_TEXT);
    fill_rect(fb, PROMPT_START_X, PROMPT_START_Y, PROMPT_BTN_W,
              PROMPT_BTN_H, UI_COLOR_CONFIRM);
    draw_text(fb, "START", PROMPT_START_X + 26, PROMPT_START_Y + 28, 2,
              UI_COLOR_TEXT);
}

static void draw_pair_page(uint16_t *fb)
{
    char text[24];
    static const char hex[] = "0123456789ABCDEF";

    fill_rect(fb, 0, 0, TX_LCD_WIDTH, TX_LCD_HEIGHT, UI_COLOR_BG);
    draw_text_center(fb, "PAIR", 30, 5, UI_COLOR_TEXT);
    if (s_rx_mac_valid) {
        text[0] = 'R'; text[1] = 'X'; text[2] = ':';
        text[3] = hex[(s_rx_mac[4] >> 4) & 0x0F];
        text[4] = hex[s_rx_mac[4] & 0x0F];
        text[5] = hex[(s_rx_mac[5] >> 4) & 0x0F];
        text[6] = hex[s_rx_mac[5] & 0x0F];
        text[7] = '\0';
        draw_text_center(fb, text, 92, 3, UI_COLOR_TEXT);
    } else {
        draw_text_center(fb, "RX:----", 92, 3, UI_COLOR_TEXT_DIM);
    }
    draw_text_center(fb, pair_status_text(), 142, 3,
                     s_pair_state == TX_PAIR_STATE_FAILED ? UI_COLOR_ERROR
                                                          : UI_COLOR_TEXT);
    if (s_pair_state == TX_PAIR_STATE_FAILED) {
        (void)snprintf(text, sizeof(text), "ERR:%u", (unsigned)s_pair_error);
        draw_text_center(fb, text, 184, 2, UI_COLOR_ERROR);
    }

    if (pair_allows_cancel()) {
        fill_rect(fb, 60, 225, 100, 80, UI_COLOR_CANCEL);
        draw_text_center(fb,
                         (s_pair_state == TX_PAIR_STATE_VERIFIED ||
                          s_pair_state == TX_PAIR_STATE_FAILED) ? "BACK" : "CANCEL",
                         254, s_pair_state == TX_PAIR_STATE_AWAIT_CONFIRM ? 1 : 2,
                         UI_COLOR_TEXT);
    }
    if (s_pair_state == TX_PAIR_STATE_AWAIT_CONFIRM) {
        fill_rect(fb, 200, 225, 100, 80, UI_COLOR_CONFIRM);
        draw_text(fb, "CONFIRM", 229, 258, 1, UI_COLOR_TEXT);
    }
}

bool tx_ui_tick(uint16_t *fb, tx_touch_event_t *event,
                uint32_t now_ms, bool owner_active)
{
    (void)owner_active;
    if (fb == NULL) return false;

    if (event != NULL && event->just_pressed) {
        int x = event->x;
        int y = event->y;
        if (s_pair_prompt) {
            if (rect_hit(x, y, PROMPT_CANCEL_X, PROMPT_CANCEL_Y,
                         PROMPT_BTN_W, PROMPT_BTN_H)) {
                s_pair_prompt = false;
                s_state.needs_redraw = true;
            } else if (rect_hit(x, y, PROMPT_START_X, PROMPT_START_Y,
                                PROMPT_BTN_W, PROMPT_BTN_H)) {
                s_pair_prompt = false;
                tx_ui_show_pair_page();
                s_pending_action = TX_UI_ACTION_PAIR_OPEN;
            }
        } else if (s_pair_page) {
            if (pair_allows_cancel() &&
                hit_circle(x, y, TX_TOUCH_CANCEL_X, TX_TOUCH_CANCEL_Y,
                           TX_TOUCH_BUTTON_RADIUS)) {
                s_pair_page = false;
                s_pending_action = TX_UI_ACTION_PAIR_CANCEL;
                s_state.needs_redraw = true;
            } else if (s_pair_state == TX_PAIR_STATE_AWAIT_CONFIRM &&
                       hit_circle(x, y, TX_TOUCH_CONFIRM_X, TX_TOUCH_CONFIRM_Y,
                                  TX_TOUCH_BUTTON_RADIUS)) {
                s_pending_action = TX_UI_ACTION_PAIR_CONFIRM;
            }
        } else if (y >= BUTTON_TOP && y <= BUTTON_BOTTOM) {
            tx_ui_set_mode(x < BUTTON_MID ? TX_UI_MODE_PC : TX_UI_MODE_AUDIO);
        } else if (pair_entry_hit(x, y)) {
            s_pair_prompt = true;
            s_state.needs_redraw = true;
        }
    }

    /* 配对成功（VERIFIED）后在配对页显示 OK 短暂停留，超时自动退回主屏，
     * 主屏状态面板随即显示 PAIRED / ONLINE G<gen>，不再停在配对结果页。 */
    if (s_pair_page && !s_pair_prompt && !s_pair_pending &&
        s_pair_state == TX_PAIR_STATE_VERIFIED) {
        if (!s_pair_ok_hold_active) {
            s_pair_ok_hold_active = true;
            s_pair_ok_hold_start_ms = now_ms;
        } else if ((uint32_t)(now_ms - s_pair_ok_hold_start_ms) >=
                   TX_UI_PAIR_OK_HOLD_MS) {
            s_pair_ok_hold_active = false;
            s_pair_page = false;
            s_state.needs_redraw = true;
        }
    }

    if (!s_state.needs_redraw) return false;
    if (s_pair_page) {
        draw_pair_page(fb);
    } else {
        draw_home(fb);
        if (s_pair_prompt) {
            draw_pair_prompt(fb);
        }
    }
    s_state.needs_redraw = false;
    return true;
}

void tx_ui_request_redraw(void)
{
    s_state.needs_redraw = true;
}
