/*
 * TX-PWR 低功耗状态机实现（低功耗 V0.5 §4/§6/§7/§8/§11，详设 V2.7 §15.15/§16.14）。
 *
 * 本文件为纯 C，不包含任何 ESP-IDF 头。所有硬件副作用（esp_pm lock、
 * esp_light_sleep_start、esp_deep_sleep_start、模块停止与恢复、RTC 定时唤醒）
 * 都以 tx_power_action_t 形式交给 glue 执行，本模块只推进状态并等待结果回报。
 */

#include "tx_power.h"

#include <string.h>

/* 动作队列容量，与 tx_power_t.pending_actions 数组长度一致。 */
#define TX_POWER_ACTION_QUEUE_SIZE 4u

/* 默认锁超时下标表，顺序与 tx_power_lock_t 枚举一致。
 * 文档只要求「每个 Power lock 必须有超时」而未给数值，以下为首版裁定值。 */
static const uint32_t s_lock_default_timeout_ms[TX_POWER_LOCK_COUNT] = {
    TX_POWER_LOCK_TIMEOUT_AUDIO_MS,
    TX_POWER_LOCK_TIMEOUT_LINK_MS,
    TX_POWER_LOCK_TIMEOUT_HID_MS,
    TX_POWER_LOCK_TIMEOUT_CLOUD_MS,
    TX_POWER_LOCK_TIMEOUT_OTA_MS,
    TX_POWER_LOCK_TIMEOUT_PROV_MS,
};

static const char *const s_state_names[] = {
    "ACTIVE",          "IDLE_CONNECTED",     "LIGHT_STANDBY",
    "DEEP_STANDBY",    "HW_OFF",             "PREPARE_LIGHT_SLEEP",
    "PREPARE_DEEP_SLEEP", "WAKING",          "LINK_RESTORING",
    "READY",
};

/* 入队一个待执行动作。队列满时记错误并丢弃，避免越界写。 */
static bool power_push_action(tx_power_t *power, tx_power_action_t action)
{
    if (action == TX_POWER_ACTION_NONE) {
        return false;
    }
    /* 幂等：队尾已是同一动作时不重复入队。 */
    if (power->pending_count != 0u &&
        power->pending_actions[power->pending_count - 1u] == action) {
        return true;
    }
    if (power->pending_count >= TX_POWER_ACTION_QUEUE_SIZE) {
        power->last_error = AGENT_AIR_ERR_QUEUE_OVERFLOW;
        return false;
    }
    power->pending_actions[power->pending_count] = action;
    power->pending_count++;
    return true;
}

/* 通用状态迁移：迁移即通知 UI，保证界面与状态机一致。 */
static void power_set_state(tx_power_t *power, tx_power_state_t state)
{
    if (power->state == state) {
        return;
    }
    power->state = state;
    (void)power_push_action(power, TX_POWER_ACTION_NOTIFY_UI);
}

/* 请求进入休眠前的准备态。two_phase 指明是 Light 还是 Deep。 */
static void power_begin_prepare(tx_power_t *power, tx_power_state_t prepare_state)
{
    power->state_before_prep = power->state;
    power->modules_stopped = false;
    power->module_stop_failed = false;
    power_set_state(power, prepare_state);
}

/*
 * 六个 Power lock 到期自动释放（低功耗 §6.4）。
 * 超时释放只影响本模块的锁视图，glue 侧对应的 esp_pm lock 由
 * TX_POWER_ACTION_RELEASE_PM_LOCK 归还。
 */
static void power_expire_locks(tx_power_t *power, uint32_t now_ms)
{
    bool expired = false;
    for (uint32_t i = 0; i < TX_POWER_LOCK_COUNT; i++) {
        if (!power->lock_held[i]) {
            continue;
        }
        if (tx_elapsed_ms(now_ms, power->lock_deadline_ms[i]) < UINT32_MAX / 2u) {
            /* deadline 已过：now - deadline 落在无符号回绕的前半区间。 */
            power->lock_held[i] = false;
            power->lock_timeout_count[i]++;
            expired = true;
        }
    }
    if (expired) {
        (void)power_push_action(power, TX_POWER_ACTION_RELEASE_PM_LOCK);
    }
}

void tx_power_init(tx_power_t *power, const tx_hooks_t *hooks)
{
    if (power == NULL) {
        return;
    }
    memset(power, 0, sizeof(*power));
    power->state = TX_POWER_STATE_ACTIVE;
    power->state_before_prep = TX_POWER_STATE_ACTIVE;
    power->battery_percent = 100u;
    power->first_event_after_wake = false;
    if (hooks != NULL) {
        power->hooks = *hooks;
    }
}

void tx_power_notify_activity(tx_power_t *power, tx_activity_t activity,
                              uint32_t now_ms)
{
    if (power == NULL) {
        return;
    }

    switch (activity) {
    case TX_ACTIVITY_TOUCH:
    case TX_ACTIVITY_BOOT:
        /* 实板确认的有效触摸/BOOT：同时重置 5 分钟与 30 分钟计时。 */
        power->last_user_activity_ms = now_ms;
        power->last_business_ms = now_ms;
        power->idle_since_ms = now_ms;
        power->light_sleep_since_ms = 0u;
        /* 唤醒后的第一次触摸仅作唤醒事件，不产生业务（详设 §15.6）。 */
        power->first_event_after_wake = false;
        if (power->state == TX_POWER_STATE_LIGHT_STANDBY ||
            power->state == TX_POWER_STATE_IDLE_CONNECTED ||
            power->state == TX_POWER_STATE_PREPARE_LIGHT_SLEEP ||
            power->state == TX_POWER_STATE_PREPARE_DEEP_SLEEP) {
            power->module_stop_failed = false;
            power_set_state(power, TX_POWER_STATE_ACTIVE);
        }
        break;

    case TX_ACTIVITY_BUSINESS:
        /* 有效业务只重置 5 分钟业务计时，不重置 30 分钟用户活动计时。 */
        power->last_business_ms = now_ms;
        power->idle_since_ms = now_ms;
        if (power->state == TX_POWER_STATE_IDLE_CONNECTED ||
            power->state == TX_POWER_STATE_PREPARE_LIGHT_SLEEP ||
            power->state == TX_POWER_STATE_PREPARE_DEEP_SLEEP) {
            power->module_stop_failed = false;
            power_set_state(power, TX_POWER_STATE_ACTIVE);
        }
        break;

    case TX_ACTIVITY_POWER_LOCK:
        /* 新 Power lock：中止进行中的休眠准备。 */
        if (power->state == TX_POWER_STATE_PREPARE_LIGHT_SLEEP ||
            power->state == TX_POWER_STATE_PREPARE_DEEP_SLEEP) {
            power->module_stop_failed = false;
            power_set_state(power, TX_POWER_STATE_ACTIVE);
        }
        break;

    case TX_ACTIVITY_BACKGROUND:
        /* 后台中断：不重置任何空闲计时，无线与心跳仍停。 */
        break;

    case TX_ACTIVITY_TIMER:
        /* RTC 定时事件：不重置用户活动时间，只推进状态。
         * PC_LIGHT 中累计约 30 分钟未恢复 → 进入 Deep-sleep 准备。 */
        if (power->state == TX_POWER_STATE_LIGHT_STANDBY) {
            if (tx_elapsed_ms(now_ms, power->light_sleep_since_ms) >=
                TX_DEEP_SLEEP_TIMEOUT_MS) {
                power_begin_prepare(power, TX_POWER_STATE_PREPARE_DEEP_SLEEP);
            }
        }
        break;

    case TX_ACTIVITY_NONE:
    default:
        break;
    }
}

bool tx_power_lock_acquire(tx_power_t *power, tx_power_lock_t lock,
                           uint32_t now_ms, uint32_t timeout_ms)
{
    if (power == NULL || lock >= TX_POWER_LOCK_COUNT) {
        return false;
    }
    uint32_t timeout = (timeout_ms != 0u) ? timeout_ms
                                          : s_lock_default_timeout_ms[lock];
    power->lock_held[lock] = true;
    power->lock_deadline_ms[lock] = now_ms + timeout;
    power->lock_acquire_count[lock]++;
    /* 新 lock 属于活动，可中止休眠准备。 */
    tx_power_notify_activity(power, TX_ACTIVITY_POWER_LOCK, now_ms);
    return true;
}

void tx_power_lock_release(tx_power_t *power, tx_power_lock_t lock)
{
    if (power == NULL || lock >= TX_POWER_LOCK_COUNT) {
        return;
    }
    power->lock_held[lock] = false;
    power->lock_deadline_ms[lock] = 0u;
}

bool tx_power_lock_is_held(const tx_power_t *power, tx_power_lock_t lock)
{
    if (power == NULL || lock >= TX_POWER_LOCK_COUNT) {
        return false;
    }
    return power->lock_held[lock];
}

uint32_t tx_power_lock_held_count(const tx_power_t *power)
{
    if (power == NULL) {
        return 0u;
    }
    uint32_t count = 0u;
    for (uint32_t i = 0; i < TX_POWER_LOCK_COUNT; i++) {
        if (power->lock_held[i]) {
            count++;
        }
    }
    return count;
}

void tx_power_notify_battery(tx_power_t *power, uint8_t percent, bool critical)
{
    if (power == NULL) {
        return;
    }
    power->battery_percent = percent;
    power->battery_critical = critical;
}

tx_power_action_t tx_power_tick(tx_power_t *power, uint32_t now_ms)
{
    if (power == NULL) {
        return TX_POWER_ACTION_NONE;
    }

    power_expire_locks(power, now_ms);

    /* 低电量保护：ACTIVE | IDLE | PC_LIGHT → SAFE。 */
    if (power->battery_critical && !power->safe_state_active) {
        if (power->state == TX_POWER_STATE_ACTIVE ||
            power->state == TX_POWER_STATE_IDLE_CONNECTED ||
            power->state == TX_POWER_STATE_LIGHT_STANDBY) {
            power->safe_state_active = true;
            power->safe_enter_count++;
            /* 只推进到准备态，STOP_MODULES 由准备态分支统一入队，
             * 避免同一次 tick 里重复下发停止动作。 */
            power_begin_prepare(power, TX_POWER_STATE_PREPARE_DEEP_SLEEP);
        }
    } else if (!power->battery_critical && power->safe_state_active) {
        /* SAFE → ACTIVE：电量恢复。 */
        power->safe_state_active = false;
        power_set_state(power, TX_POWER_STATE_ACTIVE);
    }

    const bool locked = (tx_power_lock_held_count(power) != 0u);

    switch (power->state) {
    case TX_POWER_STATE_ACTIVE:
        if (power->module_stop_failed) {
            break;
        }
        if (!locked &&
            tx_elapsed_ms(now_ms, power->last_business_ms) >=
                TX_IDLE_TIMEOUT_MS) {
            power->idle_since_ms = now_ms;
            power_set_state(power, TX_POWER_STATE_IDLE_CONNECTED);
        }
        break;

    case TX_POWER_STATE_IDLE_CONNECTED:
        if (locked) {
            break;
        }
        if (tx_elapsed_ms(now_ms, power->last_business_ms) >=
            TX_LIGHT_SLEEP_TIMEOUT_MS) {
            /* 六步 Light-sleep 进入顺序由 glue 执行，先进入准备态。 */
            power_begin_prepare(power, TX_POWER_STATE_PREPARE_LIGHT_SLEEP);
        }
        break;

    case TX_POWER_STATE_PREPARE_LIGHT_SLEEP:
        /* 唤醒源未实测前不真正休眠：回到 IDLE 并保持唤醒，
         * 状态机其余判定照常运行（详见 tx_power.h 对该开关的说明）。 */
        if (!power->auto_sleep_enabled) {
            power_set_state(power, TX_POWER_STATE_IDLE_CONNECTED);
            break;
        }
        /* 六步进入顺序只在进入准备态的这一次 tick 下发，
         * 之后等 glue 回报，不重复入队，避免重复停止模块。 */
        if (!power->modules_stopped) {
            (void)power_push_action(power, TX_POWER_ACTION_STOP_MODULES);
            (void)power_push_action(power, TX_POWER_ACTION_ENTER_LIGHT_SLEEP);
            power->modules_stopped = true;
        }
        break;

    case TX_POWER_STATE_LIGHT_STANDBY:
        /* 武装 30 分钟 RTC 定时，用于到期后转 Deep-sleep。 */
        if (power->light_sleep_since_ms == 0u) {
            power->light_sleep_since_ms = now_ms;
            (void)power_push_action(power, TX_POWER_ACTION_ARM_RTC_WAKE);
        }
        break;

    case TX_POWER_STATE_PREPARE_DEEP_SLEEP:
        if (power->module_stop_failed) {
            /* PREP → IDLE：模块停止失败，保持安全唤醒。 */
            power->prep_abort_count++;
            power_set_state(power, TX_POWER_STATE_IDLE_CONNECTED);
            break;
        }
        if (locked) {
            power_set_state(power, TX_POWER_STATE_ACTIVE);
            break;
        }
        /* 自动休眠未使能时不进入 Deep-sleep，保持唤醒。 */
        if (!power->auto_sleep_enabled) {
            power_set_state(power, TX_POWER_STATE_IDLE_CONNECTED);
            break;
        }
        if (!power->modules_stopped) {
            (void)power_push_action(power, TX_POWER_ACTION_STOP_MODULES);
            /* 三项清除由 glue 在收到本动作后、真正进 Deep-sleep 前执行：
             * 必须先调 tx_link_clear_for_sleep()，再调 esp_deep_sleep_start()。 */
            (void)power_push_action(power, TX_POWER_ACTION_ENTER_DEEP_SLEEP);
            power->modules_stopped = true;
        }
        break;

    case TX_POWER_STATE_DEEP_STANDBY:
        /* 实际 Deep-sleep 不会返回；此处仅供主机测试观察。 */
        break;

    case TX_POWER_STATE_WAKING:
        (void)power_push_action(power, TX_POWER_ACTION_RESTORE_MODULES);
        power_set_state(power, TX_POWER_STATE_LINK_RESTORING);
        break;

    case TX_POWER_STATE_LINK_RESTORING:
        /* 唤醒后首发 link_request(session = 0) 只下发一次，
         * 后续由 tx_power_notify_link_restored() 推进到 READY。 */
        if (power->idle_since_ms == 0u) {
            power->idle_since_ms = now_ms;
            (void)power_push_action(power, TX_POWER_ACTION_REQUEST_LINK);
        }
        break;

    case TX_POWER_STATE_READY:
        power_set_state(power, TX_POWER_STATE_IDLE_CONNECTED);
        break;

    case TX_POWER_STATE_HW_OFF:
    default:
        break;
    }

    if (power->pending_count == 0u) {
        return TX_POWER_ACTION_NONE;
    }
    return power->pending_actions[0];
}

tx_power_action_t tx_power_take_action(tx_power_t *power)
{
    if (power == NULL || power->pending_count == 0u) {
        return TX_POWER_ACTION_NONE;
    }
    tx_power_action_t action = power->pending_actions[0];
    for (uint32_t i = 1u; i < power->pending_count; i++) {
        power->pending_actions[i - 1u] = power->pending_actions[i];
    }
    power->pending_count--;
    power->pending_actions[power->pending_count] = TX_POWER_ACTION_NONE;
    return action;
}

void tx_power_notify_action_result(tx_power_t *power, tx_power_action_t action,
                                   bool ok)
{
    if (power == NULL) {
        return;
    }
    if (!ok) {
        power->last_error = AGENT_AIR_ERR_NVS_FAIL;
        if (power->state == TX_POWER_STATE_PREPARE_LIGHT_SLEEP ||
            power->state == TX_POWER_STATE_PREPARE_DEEP_SLEEP) {
            /* PREP → IDLE：保持安全唤醒。 */
            power->module_stop_failed = true;
            power->modules_stopped = false;
        }
        return;
    }

    switch (action) {
    case TX_POWER_ACTION_ENTER_LIGHT_SLEEP:
        power->light_sleep_since_ms = 0u;
        power->light_sleep_enter_count++;
        power_set_state(power, TX_POWER_STATE_LIGHT_STANDBY);
        break;
    case TX_POWER_ACTION_ENTER_DEEP_SLEEP:
        power->deep_sleep_enter_count++;
        power_set_state(power, TX_POWER_STATE_DEEP_STANDBY);
        break;
    default:
        break;
    }
}

void tx_power_notify_wake(tx_power_t *power, tx_wake_source_t source,
                          uint32_t now_ms)
{
    if (power == NULL) {
        return;
    }
    power->wake_source = source;
    power->wake_count++;
    power->modules_stopped = false;
    power->module_stop_failed = false;
    power->light_sleep_since_ms = 0u;
    /* 唤醒后的第一次事件仅作唤醒事件，不产生业务包。 */
    power->first_event_after_wake = true;

    if (source == TX_WAKE_SOURCE_TOUCH || source == TX_WAKE_SOURCE_BOOT) {
        power->last_user_activity_ms = now_ms;
        power->last_business_ms = now_ms;
    }

    if (power->state == TX_POWER_STATE_DEEP_STANDBY) {
        /* WAKE → IDLE：重建设备与链路。
         * 首发 link_request.link_session_id = 0 + 新 tx_nonce，
         * RX 按 Bond 记忆三分支分流（见头文件注释）。 */
        power_set_state(power, TX_POWER_STATE_WAKING);
    } else {
        power_set_state(power, TX_POWER_STATE_ACTIVE);
    }
}

void tx_power_notify_link_restored(tx_power_t *power, uint32_t now_ms)
{
    if (power == NULL) {
        return;
    }
    power->idle_since_ms = now_ms;
    power_set_state(power, TX_POWER_STATE_READY);
}

bool tx_power_sleep_allowed(const tx_power_t *power)
{
    if (power == NULL) {
        return false;
    }
    return tx_power_lock_held_count(power) == 0u && power->pending_count == 0u;
}

bool tx_power_must_stay_awake(const tx_power_t *power)
{
    if (power == NULL) {
        return true;
    }
    if (power->safe_state_active) {
        return true;
    }
    if (power->state == TX_POWER_STATE_LIGHT_STANDBY ||
        power->state == TX_POWER_STATE_DEEP_STANDBY ||
        power->state == TX_POWER_STATE_HW_OFF) {
        return false;
    }
    /* 准备态在模块清理完成前必须保持唤醒。 */
    return true;
}

tx_power_state_t tx_power_state(const tx_power_t *power)
{
    if (power == NULL) {
        return TX_POWER_STATE_ACTIVE;
    }
    return power->state;
}

const char *tx_power_state_name(tx_power_state_t state)
{
    size_t count = sizeof(s_state_names) / sizeof(s_state_names[0]);
    if ((size_t)state >= count) {
        return "UNKNOWN";
    }
    return s_state_names[state];
}

uint16_t tx_power_last_error(const tx_power_t *power)
{
    if (power == NULL) {
        return 0u;
    }
    return power->last_error;
}
