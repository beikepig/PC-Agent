#ifndef TX_POWER_H
#define TX_POWER_H

#include "tx_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TX-PWR：低功耗状态机（低功耗 §4 / §6 / §7 / §8 / §11，详设 §15.15 / §16.14）。
 *
 * 纯 C，不含任何 ESP-IDF 头。esp_pm / esp_sleep / 模块停止 属副作用，
 * 由 glue 按本模块产出的 action 执行。
 *
 * 首版唯一路径：休眠即离线（低功耗 §8.5 / §2 第 5 条）。
 * 唤醒后首发 link_request.link_session_id = 0 + 新 tx_nonce；
 * RX 按自己 Bond 记忆三分支分流：
 *   ① 同代 gen_active 有效 → SGL-e 回 ACCEPT；
 *   ② 匹配 PENDING → PVL / J0；
 *   ③ 皆无 → 普通首次建链。
 *
 * 六步 Light-sleep 进入顺序（详设 §15.15）由 glue 执行，本模块只产出
 * TX_POWER_ACTION_ENTER_LIGHT_SLEEP，并要求 glue 回报结果。
 *
 * 三项清除（协议 §6.10.1 / 低功耗 §7.2 第 4 条）在进 Deep-sleep 前执行：
 *   ① 当前生效 link_session_id 置 0；② reconnect_session 置 0；
 *   ③ 旧去重/序号上下文（sent_sequences[]、tx_nonce 池、stream/ACK 序号、
 *      motion_epoch）全部作废。
 *
 * §15.15：PC 从最后一次有效业务活动起累计 30 分钟未恢复时，由 RTC 定时唤醒
 * 进入 PREPARE_DEEP_SLEEP；定时事件不重置用户活动时间；
 * 实板确认的有效触摸/BOOT 才同时重置 5 分钟与 30 分钟计时。
 */

/* glue 必须执行的动作。 */
typedef enum {
    TX_POWER_ACTION_NONE = 0,
    TX_POWER_ACTION_ENTER_LIGHT_SLEEP,   /* 六步进入顺序 */
    TX_POWER_ACTION_ENTER_DEEP_SLEEP,    /* 三项清除后进入 */
    TX_POWER_ACTION_ARM_RTC_WAKE,        /* PC_LIGHT 中武装 30 分钟 RTC 定时 */
    TX_POWER_ACTION_STOP_MODULES,        /* PREP：停 Audio/HID/Cloud/Link/UI */
    TX_POWER_ACTION_RESTORE_MODULES,     /* WAKE：重建设备与链路 */
    TX_POWER_ACTION_REQUEST_LINK,        /* 唤醒后首发 link_request(session=0) */
    TX_POWER_ACTION_RELEASE_PM_LOCK,     /* 归还 esp_pm lock */
    TX_POWER_ACTION_NOTIFY_UI,           /* 状态变化通知 UI */
} tx_power_action_t;

/* 唤醒源。§9.3 只给判据、未列出哪些引脚可做 ext0/ext1（待 POC）。
 * 实板确认 TP_INT = GPIO4、IMU INT1 = GPIO8 都在 RTC GPIO 范围 GPIO0–GPIO21 内，
 * 深睡唤醒可行。首版只用触摸 IRQ 与 BOOT。 */
typedef enum {
    TX_WAKE_SOURCE_NONE = 0,
    TX_WAKE_SOURCE_TOUCH,
    TX_WAKE_SOURCE_BOOT,
    TX_WAKE_SOURCE_RTC_TIMER,
    TX_WAKE_SOURCE_USB,
    TX_WAKE_SOURCE_LINK,
} tx_wake_source_t;

/* 活动类型。只有「实板确认的有效触摸/BOOT」才同时重置 5 分钟与 30 分钟计时。 */
typedef enum {
    TX_ACTIVITY_NONE = 0,
    TX_ACTIVITY_TOUCH,      /* 实板确认的有效触摸 */
    TX_ACTIVITY_BOOT,       /* 实板确认的 BOOT 手势 */
    TX_ACTIVITY_BUSINESS,   /* 有效业务（含 PTT、鼠标移动、滚轮） */
    TX_ACTIVITY_POWER_LOCK, /* 新 Power lock */
    TX_ACTIVITY_BACKGROUND, /* 后台中断：不重置空闲计时 */
    TX_ACTIVITY_TIMER,      /* RTC 定时事件：不重置用户活动时间 */
} tx_activity_t;

typedef struct {
    tx_power_state_t state;
    tx_power_state_t state_before_prep;

    /* 空闲计时 */
    uint32_t last_user_activity_ms;   /* 实板确认的有效触摸/BOOT */
    uint32_t last_business_ms;        /* 有效业务活动 */
    uint32_t light_sleep_since_ms;    /* 进入 PC_LIGHT 的时刻 */
    uint32_t idle_since_ms;

    /* 六个 Power lock，每个都必须有超时 */
    bool lock_held[TX_POWER_LOCK_COUNT];
    uint32_t lock_deadline_ms[TX_POWER_LOCK_COUNT];
    uint32_t lock_timeout_count[TX_POWER_LOCK_COUNT];
    uint32_t lock_acquire_count[TX_POWER_LOCK_COUNT];

    /* 待执行动作队列（glue 每次 tick 取一个执行并回报） */
    tx_power_action_t pending_actions[4];
    uint8_t pending_count;

    /* 唤醒 */
    tx_wake_source_t wake_source;
    bool first_event_after_wake;      /* 第一次事件仅唤醒 */

    /* PREP → DEEP 的模块清理进度 */
    bool modules_stopped;
    bool module_stop_failed;          /* PREP → IDLE：模块停止失败，保持安全唤醒 */

    /* 低电量保护 / 严重错误 */
    bool battery_critical;
    uint8_t battery_percent;
    bool safe_state_active;

    /* 自动休眠总开关，**默认关闭**。
     * 低功耗文档 §9.1/§9.3 要求唤醒源必须经实板验证后才可作为默认路径；
     * 在触摸芯片在位情况与 TP_INT 的 IRQ 极性尚未实测之前，若自动进入
     * Light/Deep-sleep 且 ext0 低电平唤醒被悬空低电平持续触发，会形成
     * 休眠/唤醒循环，使原生 USB-Serial/JTAG 反复掉线、最终无法烧录。
     * 因此：状态机与全部判定逻辑照常运行，但仅在 glue 显式置位本字段后
     * 才会真正下发 ENTER_LIGHT_SLEEP / ENTER_DEEP_SLEEP 动作。 */
    bool auto_sleep_enabled;

    /* 统计 */
    uint32_t light_sleep_enter_count;
    uint32_t deep_sleep_enter_count;
    uint32_t wake_count;
    uint32_t prep_abort_count;
    uint32_t safe_enter_count;
    uint16_t last_error;

    tx_hooks_t hooks;
} tx_power_t;

void tx_power_init(tx_power_t *power, const tx_hooks_t *hooks);

/*
 * 上报活动。TX_ACTIVITY_TOUCH / _BOOT 同时重置 5 分钟与 30 分钟计时；
 * TX_ACTIVITY_TIMER / _BACKGROUND 不重置用户活动时间。
 */
void tx_power_notify_activity(tx_power_t *power, tx_activity_t activity,
                              uint32_t now_ms);

/* Power lock。timeout_ms = 0 时使用该锁的默认超时（见 tx_common.h）。 */
bool tx_power_lock_acquire(tx_power_t *power, tx_power_lock_t lock,
                           uint32_t now_ms, uint32_t timeout_ms);
void tx_power_lock_release(tx_power_t *power, tx_power_lock_t lock);
bool tx_power_lock_is_held(const tx_power_t *power, tx_power_lock_t lock);
uint32_t tx_power_lock_held_count(const tx_power_t *power);

/* 低电量保护：ACTIVE | IDLE | PC_LIGHT → SAFE。 */
void tx_power_notify_battery(tx_power_t *power, uint8_t percent, bool critical);

/*
 * 周期推进。判据（详设 §16.14）：
 *   ACTIVE → IDLE：无有效业务约 30 s。
 *   IDLE → ACTIVE：触摸 / BOOT / 有效业务。
 *   IDLE → PC_LIGHT：PC 无业务活动 5 分钟；进入前必须走完六步 Light-sleep 进入顺序。
 *   PC_LIGHT → ACTIVE：实板确认的触摸 / BOOT。
 *   PC_LIGHT → PC_LIGHT：后台中断，不重置空闲计时，无线与心跳仍停。
 *   PC_LIGHT → PREP：Light 中 RTC 定时到期，累计约 30 分钟。
 *   IDLE → PREP：模式选择页 5 分钟无选择。
 *   PREP → ACTIVE：新活动或新 Power lock。
 *   PREP → IDLE：模块停止失败，保持安全唤醒。
 *   PREP → DEEP：Audio/HID/Cloud/Link/UI 清理成功；执行三项清除。
 *   DEEP → WAKE：实板矩阵允许的触摸 IRQ / BOOT。
 *   WAKE → IDLE：重建设备与链路；首发 link_session_id = 0、新 tx_nonce、新 session。
 *   ACTIVE | IDLE | PC_LIGHT → SAFE：低电量保护或严重错误。
 *   SAFE → ACTIVE。
 *
 * 返回本次 tick 产出的最高优先级动作（同时保留在 pending_actions 中）。
 */
tx_power_action_t tx_power_tick(tx_power_t *power, uint32_t now_ms);

/* 取走 pending 动作队列的头一个并移除。 */
tx_power_action_t tx_power_take_action(tx_power_t *power);

/* glue 回报动作执行结果。失败时 PREP → IDLE（保持安全唤醒）。 */
void tx_power_notify_action_result(tx_power_t *power, tx_power_action_t action,
                                   bool ok);

/* 唤醒事件（从 Deep-sleep 复位启动，或 Light-sleep 中被中断唤醒）。 */
void tx_power_notify_wake(tx_power_t *power, tx_wake_source_t source,
                          uint32_t now_ms);

/* 链路恢复完成（WAKE → IDLE 的最后一步）。 */
void tx_power_notify_link_restored(tx_power_t *power, uint32_t now_ms);

/* 休眠前是否允许：所有 Power lock 均已释放且无待处理动作。 */
bool tx_power_sleep_allowed(const tx_power_t *power);

/* 是否处于必须保持唤醒的状态。 */
bool tx_power_must_stay_awake(const tx_power_t *power);

tx_power_state_t tx_power_state(const tx_power_t *power);
const char *tx_power_state_name(tx_power_state_t state);
uint16_t tx_power_last_error(const tx_power_t *power);

#ifdef __cplusplus
}
#endif

#endif /* TX_POWER_H */
