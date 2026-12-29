#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "rx_hid.h"
#include "rx_session.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t audio_underrun_samples;
    uint32_t audio_overflow_samples;
    uint32_t hid_dropped_reports;
} rx_usb_stats_t;

esp_err_t rx_usb_init(rx_session_t *session);
bool rx_usb_is_mounted(void);
bool rx_usb_is_audio_streaming(void);
bool rx_usb_hid_ready(void);
/* 应用 set_target_app 解析出的目标应用/平台策略到 USB HID 输出实例。
 * rx_link 的 SET_TARGET_APP 与 PTT 快捷键（左 Alt/Option、Alt+V）都依赖这里。 */
void rx_usb_set_hid_policy(rx_hid_target_t target, rx_hid_platform_t platform);
void rx_usb_process(void);
/* DWC2 ISO IN 停摆 / USB 整机掉线时的软件重枚举（等效一次 USB 拔插，
 * 无需给 RX 断电）。仅在连续超时无传输时由应用主循环调用。 */
void rx_usb_soft_reconnect(void);
uint32_t rx_usb_get_iso_xfer_count(void);
void rx_usb_on_session_event(const rx_session_event_t *event);
void rx_usb_safety_stop(rx_session_safety_reason_t reason);

/* 配对与 Bond 恢复状态注入（协议 V1.8 §6.9.3.1 CRC-R3）。
 * SAFE_RECOVERY 的唯一退出路径是上位机经现有 CDC `PAIR` 命令发起显式
 * 重新配对授权（60 s 窗口），因此 CDC 必须能触达 rx_pair / rx_link。
 * 回调全部为可选，传 NULL 时对应命令返回 ERR UNSUPPORTED。 */
typedef struct {
    /* 开启 60 s 配对窗口（含 SAFE_RECOVERY 的显式重新配对授权）。 */
    bool (*open_pairing_window)(void *user, uint32_t window_ms);
    /* 查询 safe_recovery / journal_recovery_needed 两个持久化标志。 */
    void (*get_recovery_state)(void *user, bool *safe_recovery,
                               bool *journal_recovery_needed);
    /* 仅在 CONFIG_APP_POC_DIAG 诊断构建中注入；生产构建保持 NULL。 */
    void (*poc_command)(void *user, const char *cmd, char *reply,
                        size_t reply_size);
    void *user;
} rx_usb_pair_hooks_t;

void rx_usb_set_pair_hooks(const rx_usb_pair_hooks_t *hooks);

/* 写入已重采样到 48kHz 的单声道 PCM16。只有 PTT 有效时才接收数据。 */
size_t rx_usb_audio_write_48k(const int16_t *samples, size_t sample_count);
rx_usb_stats_t rx_usb_get_stats(void);

#ifdef __cplusplus
}
#endif
