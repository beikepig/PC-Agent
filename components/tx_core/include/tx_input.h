#ifndef TX_INPUT_H
#define TX_INPUT_H

#include "tx_common.h"
#include "tx_link.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TX-INPUT：触摸分区与空中鼠标（详设 §15.6 / §15.33 / §16.5 / §16.32，功能 §5.7）。
 *
 * 纯 C，不含任何 ESP-IDF 头。I2C 读取 CST816S / QMI8658 属 glue 职责。
 *
 * 触摸（详设 §15.6）：
 *   touch down 时锁定 MOVE/BUTTON/SCROLL/UI/AIR_CLUTCH 区域，手势存续期间
 *   跨区域不改变区域类型；空中开启时中央区改为 air_mouse_set_clutch(true/false)；
 *   SCROLL 仅在「空中关闭」或 air_mouse_submode = MOVE 时累计。
 *   PTT / OTA / 配网 / 子模式变化 / 模式切换 / 链路断开 / 休眠前取消手势。
 *   离合仍按下时先发释放并失效旧 epoch。
 *   Deep-sleep 唤醒的第一次触摸仅作唤醒事件。
 *
 * 空中鼠标（详设 §15.33）：
 *   六轴样本 + 实际 dt → 陀螺零偏补偿 + 静止联合判据 → 加速度计辅助重力校正 /
 *   六轴融合 → MOVE 分支 q_rel = q_ref⁻¹ ⊗ q_now → 相对旋转轴映射 dx/dy →
 *   死区/迟滞/低通/速度限制/亚像素累计 → mouse_move(source=AIR, motion_epoch=E)。
 *   SCROLL 分支 omega_scroll = 去偏置后的所选陀螺轴 →
 *   scroll_acc += omega_scroll × dt × sensitivity → 达阈值输出有符号 steps。
 *
 *   禁止把任务周期当精确采样周期：每样本必须带单调时间戳、由相邻时间戳算实际 dt、
 *   异常 dt 丢弃或限幅。禁止对加速度二次积分。无磁力计 → 无绝对 yaw、无绝对定位。
 *   温度补偿仅保留为待实测调优项、当前不启用。
 *
 *   epoch 门控：递增 epoch_counter 得新非零 E → 高优先级可靠发送
 *   air_motion_control(ACTIVATE, E, mode) → 等待 ACK 期间只维护姿态、
 *   不累计待发送位移或滚动 → 仅收到「当前 session + E + 请求序号」的接受 ACK 后
 *   才开放 E 的数据入队；释放/暂停时先本地关门控并取消待处理 ACTIVATE，
 *   递增得失效水位 D，清除所有 ≤ D 的 AIR 队列与待 ACK 滚轮副本，
 *   再优先发 air_motion_control(DEACTIVATE, D)。
 *
 *   离合规则 1 ～ 5：默认 CLUTCHED；无有效零偏时短暂静止估计并提示保持静止、
 *   期间禁止输出、若估计结束时仍按下必须释放后重新按下；按下建立 q_ref 并清空
 *   上一周期积分/滤波历史/输出余量；释放立即离合、停止输出、清空队列与余量、
 *   失效当前 epoch、接收器不发送反向补偿位移；再次按下建立新 q_ref、绝不恢复旧值。
 *
 *   零偏 vs q_ref：零偏 = 传感器误差，q_ref = 握持姿态。桌面拾起/手回位/
 *   每次离合恢复只做自动重基准；只在零偏无效/IMU 重启/静止估计质量不足时
 *   才重新估计并必须显示状态。
 *
 *   只有实际发送的有效空中位移/滚轮档位才重置业务空闲计时器。
 */

typedef enum {
    TX_TOUCH_ZONE_NONE = 0,
    TX_TOUCH_ZONE_MOVE,      /* 中央移动区 ρ ≤ 0.40 */
    TX_TOUCH_ZONE_SCROLL,    /* 右侧滚轮区 |θ| ≤ 30° 且 0.60 ≤ ρ ≤ 1.00 */
    TX_TOUCH_ZONE_LEFT,      /* 左下左键区 θ ∈ [+105°, +165°] 且 0.60 ≤ ρ ≤ 1.00 */
    TX_TOUCH_ZONE_RIGHT,     /* 右下右键区 θ ∈ [+40°, +95°] 且 0.60 ≤ ρ ≤ 1.00 */
    TX_TOUCH_ZONE_UI,        /* 本机页确认/取消圆形按钮 */
    TX_TOUCH_ZONE_AIR_CLUTCH,/* 空中开启时的中央区 */
} tx_touch_zone_t;

typedef enum {
    TX_AIR_SUBMODE_MOVE = 0,
    TX_AIR_SUBMODE_SCROLL,
} tx_air_submode_t;

typedef enum {
    TX_INPUT_MODE_IDLE = 0,
    TX_INPUT_MODE_PC,
    TX_INPUT_MODE_LOCAL,
    TX_INPUT_MODE_OTA,
    TX_INPUT_MODE_PROVISION,
} tx_input_mode_t;

typedef struct {
    tx_touch_zone_t zone;      /* touch down 时锁定，手势存续期间不变 */
    bool active;
    bool debounce_valid;
    uint32_t down_ms;          /* 消抖通过的时刻（点击窗口起算点） */
    uint32_t last_report_ms;
    int16_t anchor_x;
    int16_t anchor_y;
    int16_t last_x;
    int16_t last_y;
    int32_t residual_x10;      /* X 轴亚像素余量，×10 定点，不丢弃 */
    int32_t residual_y10;      /* Y 轴亚像素余量，×10 定点，不丢弃 */
    int32_t scroll_residual_px;/* 滚轮余量，保留不丢弃 */
    int32_t total_move_px_sq;  /* 累计位移平方，用于点击判定 ≤ 12 px */
    bool click_candidate;
    bool button_reported;
} tx_touch_t;

/* 单位四元数（w, x, y, z），×10000 定点存储以避免主机测试的浮点差异。 */
typedef struct {
    int32_t w;
    int32_t x;
    int32_t y;
    int32_t z;
} tx_quat_i32_t;

typedef struct {
    tx_air_state_t state;
    tx_air_submode_t submode;
    uint32_t epoch_counter;      /* 递增得新非零 E */
    uint32_t active_epoch;       /* 已被 ACK 接受的 E */
    uint32_t deactivate_watermark; /* 失效水位 D */
    bool gate_open;              /* 仅收到「当前 session + E + 请求序号」的接受 ACK 后为 true */
    uint32_t activate_sequence;  /* ACTIVATE 请求的可靠 sequence */
    bool activate_pending;

    /* 陀螺零偏（×1000 dps 定点） */
    bool bias_valid;
    int32_t gyro_bias[3];
    uint32_t bias_sample_count;
    int32_t bias_accum[3];
    int32_t bias_spread[3];      /* 静止窗口内的最大偏差，用于质量判定 */

    /* 姿态 */
    tx_quat_i32_t q_ref;         /* 握持姿态基准 */
    tx_quat_i32_t q_now;
    bool q_ref_valid;

    /* 采样时间戳 */
    bool last_sample_valid;
    uint64_t last_sample_us;
    uint32_t sample_count;
    uint32_t dropped_dt_count;

    /* 输出整形 */
    int32_t residual_dx10;       /* 亚像素累计余量 */
    int32_t residual_dy10;
    int32_t scroll_accum_deg10;  /* 累计 15° → 1 档，余量保留 */
    bool scroll_started;
    int32_t lpf_dx10;            /* 低通状态 */
    int32_t lpf_dy10;

    /* 静止联合判据 */
    bool still;
    uint32_t still_since_ms;

    /* 统计 */
    uint32_t move_sent_count;
    uint32_t scroll_sent_count;
    uint32_t clutch_press_count;
    uint32_t clutch_release_count;
    uint32_t calib_retry_count;
    uint32_t gate_reject_count;
    uint16_t last_error;
} tx_air_t;

typedef struct {
    tx_input_mode_t mode;
    tx_touch_t touch;
    tx_air_t air;
    bool air_enabled;
    bool first_touch_after_wake;  /* Deep-sleep 唤醒的第一次触摸仅作唤醒事件 */
    bool ptt_active;              /* PTT 期间取消手势 */
    bool ota_active;
    bool provisioning_active;

    /* 速率限制：合并后 ≤ 50 事件/s */
    uint32_t window_start_ms;
    uint32_t window_event_count;
    uint32_t rate_limited_count;

    /* 业务空闲计时：只有实际发送的有效位移/滚轮档位才重置 */
    uint32_t last_effective_activity_ms;

    /* 本机页 UI 事件 */
    bool ui_confirm_pressed;
    bool ui_cancel_pressed;

    /* 统计 */
    uint32_t touch_down_count;
    uint32_t click_count;
    uint32_t button_count;
    uint32_t scroll_step_count;
    uint32_t gesture_cancel_count;

    tx_hooks_t hooks;
} tx_input_t;

void tx_input_init(tx_input_t *input, const tx_hooks_t *hooks);

/* 模式切换：切换时取消手势。 */
void tx_input_set_mode(tx_input_t *input, tx_input_mode_t mode);

/*
 * 触摸中断到达后由 glue 读取坐标并调用本函数。
 * pressed = false 表示抬起。now_ms 必须是单调时间戳。
 * 返回 true 表示本次事件需要重置业务空闲计时器。
 */
bool tx_input_handle_touch(tx_input_t *input, tx_link_t *link,
                           int16_t x, int16_t y, bool pressed,
                           uint32_t now_ms, tx_outbox_t *outbox);

/*
 * 空中鼠标离合（中央区按下/抬起，或专用手势）。
 * press = true 建立 q_ref 并清空上一周期积分/滤波历史/输出余量；
 * press = false 立即离合、停止输出、清空队列与余量、失效当前 epoch。
 */
void tx_input_air_clutch(tx_input_t *input, tx_link_t *link, bool press,
                         uint32_t now_ms, tx_outbox_t *outbox);

/* 开启/关闭空中鼠标；切换子模式会取消手势并失效 epoch。 */
void tx_input_air_enable(tx_input_t *input, tx_link_t *link, bool enable,
                         tx_outbox_t *outbox);
void tx_input_air_set_submode(tx_input_t *input, tx_link_t *link,
                              tx_air_submode_t submode, tx_outbox_t *outbox);

/*
 * IMU 六轴样本。gyro_dps / accel_g 均为 ×1000 定点三轴数组，
 * timestamp_us 必须是单调递增的硬件或系统时间戳。
 * 返回 true 表示本次样本产生了实际发送的有效位移/滚轮档位。
 */
bool tx_input_handle_imu(tx_input_t *input, tx_link_t *link,
                         const int32_t gyro_dps_x1000[3],
                         const int32_t accel_g_x1000[3],
                         uint64_t timestamp_us, tx_outbox_t *outbox);

/*
 * ACTIVATE 的接受 ACK 到达：只有 sequence == activate_sequence 且
 * E == active_epoch 时才开放门控。
 */
void tx_input_notify_activate_ack(tx_input_t *input, uint32_t sequence, bool accepted);

/* 周期推进：处理 epoch 门控、速率窗口、点击超时。 */
void tx_input_tick(tx_input_t *input, tx_link_t *link, uint32_t now_ms,
                   tx_outbox_t *outbox);

/* 强制取消手势（PTT / OTA / 配网 / 链路断开 / 休眠前）。
 * 离合仍按下时先发释放并失效旧 epoch。 */
void tx_input_cancel_gesture(tx_input_t *input, tx_link_t *link,
                             uint32_t now_ms, tx_outbox_t *outbox);

/* 休眠：Deep-sleep 唤醒的第一次触摸仅作唤醒事件。 */
void tx_input_prepare_sleep(tx_input_t *input, tx_link_t *link, tx_outbox_t *outbox);
void tx_input_notify_wake(tx_input_t *input);

/* 链路失效：失效当前 epoch。 */
void tx_input_notify_link_lost(tx_input_t *input, tx_link_t *link, tx_outbox_t *outbox);

/* 只有实际发送的有效空中位移/滚轮档位才重置业务空闲计时器。 */
uint32_t tx_input_last_activity_ms(const tx_input_t *input);
void tx_input_mark_activity(tx_input_t *input, uint32_t now_ms);

/* 供 TX-UI 查询 */
tx_air_state_t tx_input_air_state(const tx_input_t *input);
tx_touch_zone_t tx_input_touch_zone(const tx_input_t *input);
bool tx_input_air_bias_valid(const tx_input_t *input);

/* ---------------- 可独立测试的纯函数 ---------------- */

/* 由坐标判定分区。命中顺序：中央 → 滚轮 → 左键 → 右键 → 非功能。 */
tx_touch_zone_t tx_touch_zone_from_point(int16_t x, int16_t y);

/* 位移 → counts：1 px → 1.6 counts（×10 定点），余量保留，单帧限幅 ±200。 */
int32_t tx_touch_delta_to_counts(int32_t delta_px, int32_t *residual_x10);

/* 滚轮：每 24 px 一档，余量保留，单次 |steps| ≤ 8。 */
int32_t tx_touch_scroll_steps(int32_t accumulated_px, int32_t *residual_px);

/* θ 归一化到 (-180, +180]，y 向下为正，0° = 右，+90° = 下。 */
int32_t tx_touch_theta_deg(int32_t dx, int32_t dy);

/* ρ ×100 定点。 */
uint32_t tx_touch_rho_x100(int32_t dx, int32_t dy);

#ifdef __cplusplus
}
#endif

#endif /* TX_INPUT_H */
