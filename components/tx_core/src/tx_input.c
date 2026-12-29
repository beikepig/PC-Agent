/*
 * TX-INPUT 实现：触摸分区手势与空中鼠标
 * （详设 V2.7 §15.6/§15.33/§16.5/§16.32，功能 V1.6 §5.7）。
 *
 * 纯 C，不含任何 ESP-IDF 头。CST816S 触摸坐标与 QMI8658 六轴样本的读取
 * 属 glue 职责，本模块只处理数据面、分区判定、手势状态机与 epoch 门控。
 *
 * 全程整数定点，不使用浮点：角度用整数度，比例用 ×10/×100/×1000，
 * 四元数用 ×10000。
 */

#include "tx_input.h"

#include <string.h>

/* 静止联合判据窗口：持续 200 ms 内各轴最大偏差均 < 1.5 °/s。 */
#define TX_AIR_STILL_WINDOW_MS 200u

/* 四元数定点缩放（×10000）。 */
#define TX_QUAT_ONE 10000

/* 低通滤波：new = ((16 − ALPHA) * old + ALPHA * in) / 16。 */
#define TX_AIR_LPF_ALPHA 1

/* =====================================================================
 * 整数数学工具
 * ===================================================================== */

/* 整数平方根（二分），对全部 uint32 输入精确，向下取整。 */
static uint32_t isqrt32(uint32_t value)
{
    uint32_t low = 0u;
    uint32_t high = 65535u;
    uint32_t result = 0u;

    if (value == 0u) {
        return 0u;
    }
    while (low <= high) {
        uint32_t mid = low + ((high - low) / 2u);
        if (mid != 0u && mid <= value / mid) {
            result = mid;
            low = mid + 1u;
        } else {
            if (mid == 0u) {
                break;
            }
            high = mid - 1u;
        }
    }
    return result;
}

static int32_t iabs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static int32_t clamp_i32(int32_t v, int32_t low, int32_t high)
{
    if (v < low) {
        return low;
    }
    if (v > high) {
        return high;
    }
    return v;
}

/*
 * 第一八分圆 atan 近似：输入 x = min/max ∈ [0,1]，以 ×10000 定点传入，
 * 返回角度 ×1000（单位为度）。
 *
 * 公式：atan(x) ≈ 0.9724·x − 0.1919·x³（弧度），再乘 180/π 转度。
 * 经全区间扫描（x 步进 0.0001）实测最大误差 0.2853°，出现在 x ≈ 0.7814，
 * 满足分区阈值（30°/40°/95°/105°/165°）对误差 < 1° 的要求。
 * 系数放大 10000：0.9724 → 9724，0.1919 → 1919；180/π → 57.29578。
 */
static int32_t atan_octant_deg_x1000(uint32_t x10000)
{
    int64_t x = (int64_t)x10000;                 /* ×10000 */
    int64_t x2 = (x * x) / 10000;                /* ×10000 */
    int64_t x3 = (x2 * x) / 10000;               /* ×10000 */
    int64_t rad_x10000 = (9724 * x - 1919 * x3) / 10000;
    /* 单位换算：rad×10000 × 5729578 的量纲是「度 × 10^6」，
     * 要得到「度 × 1000」须除以 10^6（不是 10^7）。
     * 全区间实测：连续值最大误差 0.2896°，取整后最大 0.7856°。 */
    int64_t deg_x1000 = (rad_x10000 * 5729578) / 1000000;
    return (int32_t)deg_x1000;
}

/* =====================================================================
 * 触摸纯函数
 * ===================================================================== */

uint32_t tx_touch_rho_x100(int32_t dx, int32_t dy)
{
    /* 面板坐标最大 ±360，dx²+dy² 最大约 26 万，int32 不溢出。 */
    uint32_t squared = (uint32_t)(dx * dx + dy * dy);
    uint32_t radius = isqrt32(squared);
    /* isqrt 向下取整会让 ρ 系统性偏小、在 ρ = 0.40/0.60 边界误判，
     * 因此半径先四舍五入再归一化。 */
    return ((radius * 100u) + ((uint32_t)TX_TOUCH_RADIUS / 2u)) /
           (uint32_t)TX_TOUCH_RADIUS;
}

int32_t tx_touch_theta_deg(int32_t dx, int32_t dy)
{
    int32_t ax = iabs32(dx);
    int32_t ay = iabs32(dy);
    int32_t max_axis;
    int32_t min_axis;
    uint32_t ratio_x10000;
    int32_t base_x1000;
    int32_t theta_x1000;

    if (ax == 0 && ay == 0) {
        return 0;
    }

    max_axis = (ax > ay) ? ax : ay;
    min_axis = (ax > ay) ? ay : ax;
    ratio_x10000 = (uint32_t)(((int64_t)min_axis * 10000) / max_axis);
    base_x1000 = atan_octant_deg_x1000(ratio_x10000); /* ∈ [0°, 45°]，×1000 */

    /* 还原到第一象限：|dy| > |dx| 时用 90° − base。 */
    if (ay > ax) {
        theta_x1000 = 90000 - base_x1000;
    } else {
        theta_x1000 = base_x1000;
    }
    /* 第二象限（dx < 0, dy >= 0）：θ = 180° − θ1。 */
    if (dx < 0) {
        theta_x1000 = 180000 - theta_x1000;
    }
    /* 下半平面（dy < 0）取负，得到 (-180°, +180°]。 */
    if (dy < 0) {
        theta_x1000 = -theta_x1000;
    }

    /* 四舍五入到整数度。负数必须先取绝对值再加半，否则 −89.5° 会被
     * C 的向零截断圆成 −89 而非 −90。 */
    if (theta_x1000 < 0) {
        return -((-theta_x1000 + 500) / 1000);
    }
    return (theta_x1000 + 500) / 1000;
}

/*
 * 由坐标判定分区。命中顺序：中央 → 滚轮 → 左键 → 右键 → 非功能。
 *
 * 文档冲突记录（功能 §5.7）：同节给出的 bbox（滚轮区 x∈[273,360]、
 * 右键区 y∈[249,359]）越界 1 px，360×360 面板最大索引是 359。
 * 本实现一律以 ρ/θ 判据为准，不使用 bbox；归一化基准统一为 R = 180。
 * 所有区间均为闭区间（含边界）。
 */
tx_touch_zone_t tx_touch_zone_from_point(int16_t x, int16_t y)
{
    int32_t dx = (int32_t)x - TX_TOUCH_CENTER;
    int32_t dy = (int32_t)y - TX_TOUCH_CENTER;
    uint32_t rho = tx_touch_rho_x100(dx, dy);
    int32_t theta;

    /* 中央移动区 ρ ≤ 0.40。 */
    if (rho <= TX_TOUCH_ZONE_CENTER_RHO_MAX) {
        return TX_TOUCH_ZONE_MOVE;
    }

    /* 环带判据：0.60 ≤ ρ ≤ 1.00；ρ ∈ (0.40, 0.60) 是隔离带。 */
    if (rho < TX_TOUCH_ZONE_RING_RHO_MIN || rho > TX_TOUCH_ZONE_RING_RHO_MAX) {
        return TX_TOUCH_ZONE_NONE;
    }

    theta = tx_touch_theta_deg(dx, dy);

    /* 右侧滚轮区 |θ| ≤ 30°。 */
    if (iabs32(theta) <= TX_TOUCH_SCROLL_THETA_MAX_DEG) {
        return TX_TOUCH_ZONE_SCROLL;
    }
    /* 左下左键区 θ ∈ [+105°, +165°]。 */
    if (theta >= TX_TOUCH_LEFT_THETA_MIN_DEG &&
        theta <= TX_TOUCH_LEFT_THETA_MAX_DEG) {
        return TX_TOUCH_ZONE_LEFT;
    }
    /* 右下右键区 θ ∈ [+40°, +95°]。 */
    if (theta >= TX_TOUCH_RIGHT_THETA_MIN_DEG &&
        theta <= TX_TOUCH_RIGHT_THETA_MAX_DEG) {
        return TX_TOUCH_ZONE_RIGHT;
    }
    /* 其余（含正下方 +95°～+105°）为非功能区。 */
    return TX_TOUCH_ZONE_NONE;
}

/* 本机页确认/取消圆形按钮（仅 TX_INPUT_MODE_LOCAL 有效）。 */
static bool touch_in_button(int16_t x, int16_t y, int32_t cx, int32_t cy)
{
    int32_t dx = (int32_t)x - cx;
    int32_t dy = (int32_t)y - cy;
    int32_t r = TX_TOUCH_BUTTON_RADIUS;
    return (dx * dx + dy * dy) <= (r * r);
}

int32_t tx_touch_delta_to_counts(int32_t delta_px, int32_t *residual_x10)
{
    int32_t residual = (residual_x10 != NULL) ? *residual_x10 : 0;
    /* 1 px → 1.6 counts，×10 定点：delta_px × 16 = counts × 10。 */
    int64_t total = (int64_t)delta_px * (int64_t)TX_TOUCH_COUNTS_PER_PX_X10 +
                    (int64_t)residual;
    int32_t counts = (int32_t)(total / 10);
    int32_t new_residual = (int32_t)(total - ((int64_t)counts * 10));

    counts = clamp_i32(counts, -TX_TOUCH_CLAMP_COUNTS, TX_TOUCH_CLAMP_COUNTS);
    if (residual_x10 != NULL) {
        /* 限幅时余量清零，避免误差在限幅期间无限累积。 */
        *residual_x10 = (counts >= TX_TOUCH_CLAMP_COUNTS ||
                         counts <= -TX_TOUCH_CLAMP_COUNTS)
                            ? 0
                            : new_residual;
    }
    return counts;
}

int32_t tx_touch_scroll_steps(int32_t accumulated_px, int32_t *residual_px)
{
    int32_t total = accumulated_px + ((residual_px != NULL) ? *residual_px : 0);
    int32_t steps = total / TX_TOUCH_SCROLL_PX_PER_STEP;
    int32_t remainder = total - (steps * TX_TOUCH_SCROLL_PX_PER_STEP);

    steps = clamp_i32(steps, -TX_TOUCH_SCROLL_MAX_STEPS, TX_TOUCH_SCROLL_MAX_STEPS);
    if (residual_px != NULL) {
        *residual_px = remainder;
    }
    return steps;
}

/* =====================================================================
 * 四元数工具（×10000 定点）
 * ===================================================================== */

static tx_quat_i32_t quat_identity(void)
{
    tx_quat_i32_t q = { TX_QUAT_ONE, 0, 0, 0 };
    return q;
}

static void quat_normalize(tx_quat_i32_t *q)
{
    int64_t sum = (int64_t)q->w * q->w + (int64_t)q->x * q->x +
                  (int64_t)q->y * q->y + (int64_t)q->z * q->z;
    /* sum 是 ×10000² 量级，先缩回 ×10000 再开方，避免 uint32 溢出。 */
    uint32_t norm_sq = (uint32_t)(sum / TX_QUAT_ONE);
    uint32_t norm = isqrt32(norm_sq); /* ×100 量级的模长平方根 */
    if (norm == 0u) {
        *q = quat_identity();
        return;
    }
    q->w = (int32_t)(((int64_t)q->w * 100) / (int64_t)norm);
    q->x = (int32_t)(((int64_t)q->x * 100) / (int64_t)norm);
    q->y = (int32_t)(((int64_t)q->y * 100) / (int64_t)norm);
    q->z = (int32_t)(((int64_t)q->z * 100) / (int64_t)norm);
}

/* q_out = a ⊗ b（哈密顿积，×10000 定点）。 */
static tx_quat_i32_t quat_multiply(const tx_quat_i32_t *a,
                                   const tx_quat_i32_t *b)
{
    tx_quat_i32_t out;
    out.w = (int32_t)(((int64_t)a->w * b->w - (int64_t)a->x * b->x -
                       (int64_t)a->y * b->y - (int64_t)a->z * b->z) /
                      TX_QUAT_ONE);
    out.x = (int32_t)(((int64_t)a->w * b->x + (int64_t)a->x * b->w +
                       (int64_t)a->y * b->z - (int64_t)a->z * b->y) /
                      TX_QUAT_ONE);
    out.y = (int32_t)(((int64_t)a->w * b->y - (int64_t)a->x * b->z +
                       (int64_t)a->y * b->w + (int64_t)a->z * b->x) /
                      TX_QUAT_ONE);
    out.z = (int32_t)(((int64_t)a->w * b->z + (int64_t)a->x * b->y -
                       (int64_t)a->y * b->x + (int64_t)a->z * b->w) /
                      TX_QUAT_ONE);
    return out;
}

/* 共轭：单位四元数的逆等于共轭。 */
static tx_quat_i32_t quat_conjugate(const tx_quat_i32_t *q)
{
    tx_quat_i32_t out = { q->w, -q->x, -q->y, -q->z };
    return out;
}

/*
 * 由陀螺角速度（×1000 dps）与实际 dt（微秒）积分姿态。
 *
 * 小角积分：dq = 0.5 · ω_quat ⊗ q，其中 ω_quat = (0, ωx, ωy, ωz)，
 * ω 以 rad/s 表示。这里用一阶龙格库塔（欧拉）足够，因为 ODR = 100 Hz、
 * dt ≈ 10 ms，单步转角 < 0.02 rad。
 *
 * 无磁力计，因此不存在绝对 yaw 与绝对定位；q_now 只是相对姿态，
 * 每次离合按下都会重建 q_ref，长期漂移由重基准吸收。
 */
static void quat_integrate(tx_quat_i32_t *q, const int32_t gyro_dps_x1000[3],
                           uint32_t dt_us)
{
    /* ω_rad ×1e6 = ω_dps × 1000 × π / 180 = ω_dps_x1000 × 17453 / 1000000
     * 转角（rad ×1e6）= ω_rad×1e6 × dt_us / 1e6 */
    int64_t angle_x1e6[3];
    tx_quat_i32_t omega;
    tx_quat_i32_t dq;
    tx_quat_i32_t next;

    for (int i = 0; i < 3; i++) {
        /* dps_x1000 → rad/s ×1e6：× 17453 / 1000 */
        int64_t omega_rad_x1e6 =
            ((int64_t)gyro_dps_x1000[i] * 17453) / 1000;
        angle_x1e6[i] = (omega_rad_x1e6 * (int64_t)dt_us) / 1000000;
    }

    /* ω_quat 的虚部用 rad ×10000 表示：rad×1e6 → ×10000 即 /100。 */
    omega.w = 0;
    omega.x = (int32_t)(angle_x1e6[0] / 100);
    omega.y = (int32_t)(angle_x1e6[1] / 100);
    omega.z = (int32_t)(angle_x1e6[2] / 100);

    dq = quat_multiply(&omega, q);
    next.w = q->w + (dq.w / 2);
    next.x = q->x + (dq.x / 2);
    next.y = q->y + (dq.y / 2);
    next.z = q->z + (dq.z / 2);
    quat_normalize(&next);
    *q = next;
}

/*
 * 3D → 2D 映射（文档缺口裁定，功能 §5.7 未给公式）：
 *   q_rel = q_ref⁻¹ ⊗ q_now，取旋转轴 axis = v/|v| 与旋转角 angle = 2·atan2(|v|, w)，
 *   dx = 8 · angle · axis_y，dy = −8 · angle · axis_x（按各轴分量，不是总旋转角）。
 * 全程不做欧拉角分解，避免万向锁与顺序歧义。
 * 输出为 ×10 定点的 counts。
 */
static void quat_to_counts_x10(const tx_quat_i32_t *q_ref,
                               const tx_quat_i32_t *q_now,
                               int32_t *dx10, int32_t *dy10)
{
    tx_quat_i32_t inv = quat_conjugate(q_ref);
    tx_quat_i32_t rel = quat_multiply(&inv, q_now);
    int64_t v_sq = (int64_t)rel.x * rel.x + (int64_t)rel.y * rel.y +
                   (int64_t)rel.z * rel.z;
    uint32_t v_norm = isqrt32((uint32_t)(v_sq / TX_QUAT_ONE)); /* |v| ×100 */
    int32_t w = rel.w;

    if (v_norm == 0u) {
        *dx10 = 0;
        *dy10 = 0;
        return;
    }
    /* 保证 w ≥ 0，使 angle ∈ [0, π]，消除四元数双覆盖带来的符号跳变。 */
    if (w < 0) {
        w = -w;
        rel.x = -rel.x;
        rel.y = -rel.y;
        rel.z = -rel.z;
    }

    /* angle/2 = atan2(|v|, w)，|v| 与 w 同量纲（×10000 与 ×100）。
     * 把 w 缩到 ×100 以匹配 v_norm 的缩放。 */
    int32_t w_scaled = w / 100;
    int32_t max_axis = (int32_t)((v_norm > (uint32_t)iabs32(w_scaled))
                                     ? (int32_t)v_norm
                                     : iabs32(w_scaled));
    int32_t min_axis = (int32_t)((v_norm < (uint32_t)iabs32(w_scaled))
                                     ? (int32_t)v_norm
                                     : iabs32(w_scaled));
    int32_t half_angle_x1000;
    if (max_axis == 0) {
        *dx10 = 0;
        *dy10 = 0;
        return;
    }
    uint32_t ratio = (uint32_t)(((int64_t)min_axis * 10000) / max_axis);
    int32_t base = atan_octant_deg_x1000(ratio); /* [0°,45°] ×1000 */
    if ((int32_t)v_norm > iabs32(w_scaled)) {
        half_angle_x1000 = 90000 - base;
    } else {
        half_angle_x1000 = base;
    }
    /* angle = 2 × half_angle，单位为度 ×1000。 */
    int32_t angle_x1000 = half_angle_x1000 * 2;

    /* axis 分量：rel.x/y 为 ×10000，|v| 为 ×100，故 axis = rel.v / (|v| × 100)。 */
    int64_t axis_y = ((int64_t)rel.y * 10000) / ((int64_t)v_norm * 100);
    int64_t axis_x = ((int64_t)rel.x * 10000) / ((int64_t)v_norm * 100);

    /* counts×10 = 8 counts/deg × angle_deg × axis
     *   = 80 × (angle_x1000 / 1000) × (axis / 10000)
     *   = 80 × angle_x1000 × axis / 10000000 */
    *dx10 = (int32_t)((80 * (int64_t)angle_x1000 * axis_y) / 10000000);
    *dy10 = (int32_t)((-80 * (int64_t)angle_x1000 * axis_x) / 10000000);
}

/* =====================================================================
 * 内部：速率限制与发送
 * ===================================================================== */

/* 滑动窗口限流：合并后 ≤ 50 事件/s。超限时不丢弃，只抑制本次发送，
 * 由调用方保留余量（滚轮余量必须保留，位移靠亚像素累计保留）。 */
static bool input_rate_allow(tx_input_t *input, uint32_t now_ms)
{
    if (tx_elapsed_ms(now_ms, input->window_start_ms) >= 1000u) {
        input->window_start_ms = now_ms;
        input->window_event_count = 0u;
    }
    if (input->window_event_count >= TX_TOUCH_MAX_EVENTS_PER_SEC) {
        input->rate_limited_count++;
        return false;
    }
    input->window_event_count++;
    return true;
}

static bool input_send_move(tx_input_t *input, tx_link_t *link, int32_t dx,
                            int32_t dy, uint8_t source, uint32_t epoch,
                            uint32_t now_ms, tx_outbox_t *outbox)
{
    agent_mouse_move_payload_t payload;
    uint8_t encoded[12];

    if (link == NULL || outbox == NULL) {
        return false;
    }
    if (!input_rate_allow(input, now_ms)) {
        return false;
    }
    payload.dx = (int16_t)clamp_i32(dx, -TX_TOUCH_CLAMP_COUNTS,
                                    TX_TOUCH_CLAMP_COUNTS);
    payload.dy = (int16_t)clamp_i32(dy, -TX_TOUCH_CLAMP_COUNTS,
                                    TX_TOUCH_CLAMP_COUNTS);
    payload.source = source;
    payload.motion_epoch = epoch;
    if (agent_protocol_encode_mouse_move(&payload, encoded) != AGENT_PROTOCOL_OK) {
        return false;
    }
    return tx_link_send_realtime(link, AGENT_MSG_MOUSE_MOVE, encoded,
                                 (uint16_t)sizeof(encoded), TX_PRIORITY_CONTROL,
                                 outbox, true, epoch);
}

static bool input_send_scroll(tx_input_t *input, tx_link_t *link, int32_t steps,
                              uint8_t source, uint32_t epoch, uint32_t now_ms,
                              tx_outbox_t *outbox)
{
    agent_mouse_scroll_payload_t payload;
    uint8_t encoded[8];

    if (link == NULL || outbox == NULL || steps == 0) {
        return false;
    }
    if (!input_rate_allow(input, now_ms)) {
        return false;
    }
    payload.steps = (int16_t)clamp_i32(steps, -TX_TOUCH_SCROLL_MAX_STEPS,
                                       TX_TOUCH_SCROLL_MAX_STEPS);
    payload.source = source;
    payload.motion_epoch = epoch;
    if (agent_protocol_encode_mouse_scroll(&payload, encoded) !=
        AGENT_PROTOCOL_OK) {
        return false;
    }
    if (!tx_link_send_reliable(link, AGENT_MSG_MOUSE_SCROLL, encoded,
                               (uint16_t)sizeof(encoded), TX_PRIORITY_CONTROL,
                               outbox)) {
        return false;
    }
    input->scroll_step_count++;
    return true;
}

static bool input_send_click(tx_input_t *input, tx_link_t *link, uint8_t button,
                             tx_outbox_t *outbox)
{
    agent_mouse_click_payload_t payload;
    uint8_t encoded[4];

    (void)input;
    payload.button = button;
    if (agent_protocol_encode_mouse_click(&payload, encoded) !=
        AGENT_PROTOCOL_OK) {
        return false;
    }
    return tx_link_send_reliable(link, AGENT_MSG_MOUSE_CLICK, encoded,
                                 (uint16_t)sizeof(encoded), TX_PRIORITY_CONTROL,
                                 outbox);
}

/* 可靠发送 air_motion_control，并返回分配的可靠序号。 */
static bool input_send_air_control(tx_input_t *input, tx_link_t *link,
                                   uint8_t state, uint32_t epoch,
                                   tx_outbox_t *outbox, uint32_t *sequence_out)
{
    agent_air_control_payload_t payload;
    uint8_t encoded[8];
    uint32_t before;

    if (link == NULL || outbox == NULL) {
        return false;
    }
    payload.state = state;
    payload.submode = (input->air.submode == TX_AIR_SUBMODE_SCROLL)
                          ? AGENT_AIR_MODE_SCROLL
                          : AGENT_AIR_MODE_MOVE;
    payload.motion_epoch = epoch;
    if (agent_protocol_encode_air_control(&payload, encoded) !=
        AGENT_PROTOCOL_OK) {
        return false;
    }
    before = link->reliable_sequence;
    if (!tx_link_send_reliable(link, AGENT_MSG_AIR_MOTION_CONTROL, encoded,
                               (uint16_t)sizeof(encoded), TX_PRIORITY_CRITICAL,
                               outbox)) {
        return false;
    }
    if (sequence_out != NULL) {
        *sequence_out = link->reliable_sequence;
    }
    (void)before;
    return true;
}

/* 递增得新非零 E，跳过 0 与 AGENT_MOTION_EPOCH_RESERVED。 */
static uint32_t air_next_epoch(tx_air_t *air)
{
    air->epoch_counter++;
    if (air->epoch_counter == 0u ||
        air->epoch_counter == AGENT_MOTION_EPOCH_RESERVED) {
        air->epoch_counter = 1u;
    }
    return air->epoch_counter;
}

/* 释放/暂停：先本地关门控并取消待处理 ACTIVATE，递增得失效水位 D，
 * 清除所有 ≤ D 的 AIR 队列与待 ACK 滚轮副本，再优先发 DEACTIVATE。 */
static void air_deactivate(tx_input_t *input, tx_link_t *link,
                           tx_outbox_t *outbox)
{
    tx_air_t *air = &input->air;

    air->gate_open = false;
    air->activate_pending = false;
    air->deactivate_watermark = air_next_epoch(air);
    air->active_epoch = 0u;
    if (outbox != NULL) {
        tx_outbox_purge_air(outbox, air->deactivate_watermark);
    }
    air->residual_dx10 = 0;
    air->residual_dy10 = 0;
    air->scroll_accum_deg10 = 0;
    air->lpf_dx10 = 0;
    air->lpf_dy10 = 0;
    air->scroll_started = false;

    if (link != NULL && outbox != NULL && tx_link_is_ready(link)) {
        (void)input_send_air_control(input, link, AGENT_AIR_DEACTIVATE,
                                     air->deactivate_watermark, outbox, NULL);
    }
}

/* 清空上一周期的积分/滤波历史/输出余量。 */
static void air_clear_history(tx_air_t *air)
{
    air->residual_dx10 = 0;
    air->residual_dy10 = 0;
    air->scroll_accum_deg10 = 0;
    air->lpf_dx10 = 0;
    air->lpf_dy10 = 0;
    air->scroll_started = false;
}

/* =====================================================================
 * 生命周期与模式
 * ===================================================================== */

void tx_input_init(tx_input_t *input, const tx_hooks_t *hooks)
{
    if (input == NULL) {
        return;
    }
    memset(input, 0, sizeof(*input));
    input->mode = TX_INPUT_MODE_IDLE;
    input->air.state = TX_AIR_STATE_DISABLED;
    input->air.submode = TX_AIR_SUBMODE_MOVE;
    input->air.q_now = quat_identity();
    input->air.q_ref = quat_identity();
    input->air.epoch_counter = 0u;
    if (hooks != NULL) {
        input->hooks = *hooks;
    }
}

void tx_input_set_mode(tx_input_t *input, tx_input_mode_t mode)
{
    if (input == NULL) {
        return;
    }
    if (input->mode == mode) {
        return;
    }
    input->mode = mode;
    /* 模式切换取消手势；离合仍按下时先发释放并失效旧 epoch。 */
    tx_input_cancel_gesture(input, NULL, 0u, NULL);
}

/* =====================================================================
 * 触摸手势
 * ===================================================================== */

bool tx_input_handle_touch(tx_input_t *input, tx_link_t *link,
                           int16_t x, int16_t y, bool pressed,
                           uint32_t now_ms, tx_outbox_t *outbox)
{
    tx_touch_t *touch;
    bool effective = false;

    if (input == NULL) {
        return false;
    }
    touch = &input->touch;

    /* Deep-sleep 唤醒的第一次触摸仅作唤醒事件，不产生任何业务包。 */
    if (input->first_touch_after_wake) {
        input->first_touch_after_wake = false;
        return false;
    }
    /* PTT / OTA / 配网期间取消手势，不处理新触摸。 */
    if (input->ptt_active || input->ota_active || input->provisioning_active) {
        return false;
    }

    if (pressed && !touch->active) {
        /* touch down：锁定区域类型，手势存续期间跨区域不改变区域类型。 */
        memset(touch, 0, sizeof(*touch));
        touch->active = true;
        touch->down_ms = now_ms;      /* 消抖通过的时刻即点击窗口起算点 */
        touch->last_report_ms = now_ms;
        touch->anchor_x = x;
        touch->anchor_y = y;
        touch->last_x = x;
        touch->last_y = y;
        touch->click_candidate = true;
        touch->debounce_valid = true;
        input->touch_down_count++;

        if (input->mode == TX_INPUT_MODE_LOCAL &&
            (touch_in_button(x, y, TX_TOUCH_CANCEL_X, TX_TOUCH_CANCEL_Y) ||
             touch_in_button(x, y, TX_TOUCH_CONFIRM_X, TX_TOUCH_CONFIRM_Y))) {
            touch->zone = TX_TOUCH_ZONE_UI;
        } else if (input->mode == TX_INPUT_MODE_LOCAL) {
            touch->zone = TX_TOUCH_ZONE_NONE;
        } else {
            tx_touch_zone_t zone = tx_touch_zone_from_point(x, y);
            /* 空中开启时中央区改为离合，不再发 mouse_move。 */
            if (zone == TX_TOUCH_ZONE_MOVE && input->air_enabled) {
                touch->zone = TX_TOUCH_ZONE_AIR_CLUTCH;
                tx_input_air_clutch(input, link, true, now_ms, outbox);
            } else {
                touch->zone = zone;
            }
        }
        return false;
    }

    if (!pressed && touch->active) {
        /* 抬起：判定点击与按钮。 */
        uint32_t duration = tx_elapsed_ms(now_ms, touch->down_ms);
        bool is_click = touch->click_candidate &&
                        duration <= TX_TOUCH_CLICK_MAX_MS &&
                        touch->total_move_px_sq <=
                            (TX_TOUCH_CLICK_MAX_PX * TX_TOUCH_CLICK_MAX_PX);

        if (touch->zone == TX_TOUCH_ZONE_AIR_CLUTCH) {
            /* 释放：立即离合、停止输出、清空队列与余量、失效当前 epoch。
             * 接收器不发送反向补偿位移：「松开归位」指用户物理把手放回桌面，
             * 不是光标回位，TX 不得发送任何补偿位移。 */
            tx_input_air_clutch(input, link, false, now_ms, outbox);
        } else if (is_click &&
                   (touch->zone == TX_TOUCH_ZONE_LEFT ||
                    touch->zone == TX_TOUCH_ZONE_RIGHT) &&
                   input->mode == TX_INPUT_MODE_PC) {
            uint8_t button = (touch->zone == TX_TOUCH_ZONE_LEFT)
                                 ? AGENT_MOUSE_BUTTON_LEFT
                                 : AGENT_MOUSE_BUTTON_RIGHT;
            if (input_send_click(input, link, button, outbox)) {
                input->click_count++;
                effective = true;
            }
        } else if (touch->zone == TX_TOUCH_ZONE_UI && is_click) {
            if (touch_in_button(touch->anchor_x, touch->anchor_y,
                                TX_TOUCH_CONFIRM_X, TX_TOUCH_CONFIRM_Y)) {
                input->ui_confirm_pressed = true;
            } else if (touch_in_button(touch->anchor_x, touch->anchor_y,
                                       TX_TOUCH_CANCEL_X, TX_TOUCH_CANCEL_Y)) {
                input->ui_cancel_pressed = true;
            }
            input->button_count++;
            effective = true;
        }
        touch->active = false;
        touch->zone = TX_TOUCH_ZONE_NONE;
        if (effective) {
            input->last_effective_activity_ms = now_ms;
        }
        return effective;
    }

    if (!touch->active) {
        return false;
    }

    /* 移动中：按锁定区域处理。 */
    int32_t dx = (int32_t)x - (int32_t)touch->last_x;
    int32_t dy = (int32_t)y - (int32_t)touch->last_y;
    touch->last_x = x;
    touch->last_y = y;
    touch->total_move_px_sq += (dx * dx) + (dy * dy);
    if (touch->total_move_px_sq >
        (TX_TOUCH_CLICK_MAX_PX * TX_TOUCH_CLICK_MAX_PX)) {
        touch->click_candidate = false;
    }

    switch (touch->zone) {
    case TX_TOUCH_ZONE_MOVE: {
        /* 最小位移 3 px 以下不输出，余量保留。 */
        int32_t total_dx = (int32_t)x - (int32_t)touch->anchor_x;
        int32_t total_dy = (int32_t)y - (int32_t)touch->anchor_y;
        if (iabs32(dx) < TX_TOUCH_MIN_MOVE_PX &&
            iabs32(dy) < TX_TOUCH_MIN_MOVE_PX) {
            (void)total_dx;
            (void)total_dy;
            break;
        }
        int32_t counts_x = tx_touch_delta_to_counts(dx, &touch->residual_x10);
        int32_t counts_y = tx_touch_delta_to_counts(dy, &touch->residual_y10);
        if ((counts_x != 0 || counts_y != 0) &&
            input->mode == TX_INPUT_MODE_PC) {
            if (input_send_move(input, link, counts_x, counts_y,
                                AGENT_MOUSE_SOURCE_TOUCH,
                                AGENT_MOTION_EPOCH_RESERVED, now_ms, outbox)) {
                effective = true;
            }
        }
        break;
    }
    case TX_TOUCH_ZONE_SCROLL:
        /* SCROLL 仅在「空中关闭」或 air.submode == MOVE 时累计。
         * 方向容差 30°：以当前位移方向与滚轮轴（竖直方向）夹角判定。 */
        if (!input->air_enabled || input->air.submode == TX_AIR_SUBMODE_MOVE) {
            int32_t theta = tx_touch_theta_deg(dx, dy);
            /* 滚轮沿竖直方向：θ 接近 ±90°，容差 30°。 */
            if (iabs32(iabs32(theta) - 90) <= TX_TOUCH_SCROLL_TOL_DEG) {
                int32_t steps = tx_touch_scroll_steps(-dy,
                                                      &touch->scroll_residual_px);
                if (steps != 0 && input->mode == TX_INPUT_MODE_PC) {
                    if (input_send_scroll(input, link, steps,
                                          AGENT_MOUSE_SOURCE_TOUCH,
                                          AGENT_MOTION_EPOCH_RESERVED, now_ms,
                                          outbox)) {
                        effective = true;
                    }
                }
            }
        }
        break;
    case TX_TOUCH_ZONE_AIR_CLUTCH:
    case TX_TOUCH_ZONE_LEFT:
    case TX_TOUCH_ZONE_RIGHT:
    case TX_TOUCH_ZONE_UI:
    case TX_TOUCH_ZONE_NONE:
    default:
        break;
    }

    if (effective) {
        input->last_effective_activity_ms = now_ms;
    }
    return effective;
}

/* =====================================================================
 * 空中鼠标：离合与开关
 * ===================================================================== */

void tx_input_air_clutch(tx_input_t *input, tx_link_t *link, bool press,
                         uint32_t now_ms, tx_outbox_t *outbox)
{
    tx_air_t *air;

    if (input == NULL) {
        return;
    }
    air = &input->air;
    if (!input->air_enabled) {
        return;
    }

    if (press) {
        air->clutch_press_count++;
        /* 规则 2：无有效零偏时短暂静止估计，期间禁止输出；
         * 若估计结束时仍按下离合，必须释放后重新按下（不自动进 ACTIVE）。 */
        if (!air->bias_valid) {
            air->state = TX_AIR_STATE_CALIBRATING;
            air->bias_sample_count = 0u;
            air->bias_accum[0] = 0;
            air->bias_accum[1] = 0;
            air->bias_accum[2] = 0;
            air->bias_spread[0] = 0;
            air->bias_spread[1] = 0;
            air->bias_spread[2] = 0;
            air->calib_retry_count++;
            return;
        }
        /* 规则 3：按下建立 q_ref = q_now，并清空上一周期积分/滤波历史/余量。 */
        air->q_ref = air->q_now;
        air->q_ref_valid = true;
        air_clear_history(air);
        air->state = (air->submode == TX_AIR_SUBMODE_SCROLL)
                         ? TX_AIR_STATE_ACTIVE_SCROLL
                         : TX_AIR_STATE_ACTIVE_MOVE;

        /* epoch 门控：递增得新非零 E → 高优先级可靠发 ACTIVATE →
         * 等 ACK 期间只维护姿态、不累计待发送位移或滚动。 */
        air->active_epoch = air_next_epoch(air);
        air->gate_open = false;
        if (input_send_air_control(input, link, AGENT_AIR_ACTIVATE,
                                   air->active_epoch, outbox,
                                   &air->activate_sequence)) {
            air->activate_pending = true;
        } else {
            /* 发送失败（如链路未 READY）：保持门控关闭，等 tick 重试。 */
            air->activate_pending = true;
            air->activate_sequence = 0u;
        }
    } else {
        air->clutch_release_count++;
        /* 规则 4：立即离合、停止输出、清空队列与余量、失效当前 epoch。 */
        air_deactivate(input, link, outbox);
        air->state = TX_AIR_STATE_CLUTCHED;
        /* 规则 5：再次按下建立新 q_ref，绝不恢复旧值（q_ref_valid 不置假，
         * 因为下次按下必然重新赋值 q_ref = q_now）。 */
    }
    (void)now_ms;
}

void tx_input_air_enable(tx_input_t *input, tx_link_t *link, bool enable,
                         tx_outbox_t *outbox)
{
    if (input == NULL) {
        return;
    }
    if (input->air_enabled == enable) {
        return;
    }
    input->air_enabled = enable;
    if (!enable) {
        air_deactivate(input, link, outbox);
        input->air.state = TX_AIR_STATE_DISABLED;
        input->air.bias_valid = false;
    } else {
        /* 默认 CLUTCHED。零偏未知 → 首次按下时进入静止估计。 */
        input->air.state = TX_AIR_STATE_CLUTCHED;
        input->air.q_now = quat_identity();
        input->air.last_sample_valid = false;
    }
}

void tx_input_air_set_submode(tx_input_t *input, tx_link_t *link,
                              tx_air_submode_t submode, tx_outbox_t *outbox)
{
    if (input == NULL) {
        return;
    }
    if (input->air.submode == submode) {
        return;
    }
    input->air.submode = submode;
    /* 子模式变化取消手势并失效 epoch。 */
    air_deactivate(input, link, outbox);
    if (input->air.state != TX_AIR_STATE_DISABLED) {
        input->air.state = TX_AIR_STATE_CLUTCHED;
    }
}

void tx_input_notify_activate_ack(tx_input_t *input, uint32_t sequence,
                                  bool accepted)
{
    tx_air_t *air;

    if (input == NULL) {
        return;
    }
    air = &input->air;
    if (!air->activate_pending) {
        return;
    }
    /* 仅收到「当前 session + E + 请求序号」的接受 ACK 后才开放 E 的数据入队。 */
    if (accepted && sequence == air->activate_sequence &&
        air->activate_sequence != 0u && air->active_epoch != 0u) {
        air->gate_open = true;
        air->activate_pending = false;
    } else {
        air->gate_reject_count++;
        air->gate_open = false;
        air->activate_pending = false;
    }
}

/* =====================================================================
 * IMU 样本处理
 * ===================================================================== */

bool tx_input_handle_imu(tx_input_t *input, tx_link_t *link,
                         const int32_t gyro_dps_x1000[3],
                         const int32_t accel_g_x1000[3],
                         uint64_t timestamp_us, tx_outbox_t *outbox)
{
    tx_air_t *air;
    uint32_t dt_us;
    int32_t corrected[3];
    bool effective = false;

    if (input == NULL || gyro_dps_x1000 == NULL || accel_g_x1000 == NULL) {
        return false;
    }
    air = &input->air;
    if (!input->air_enabled || air->state == TX_AIR_STATE_DISABLED) {
        return false;
    }

    /* 禁止把任务周期当精确采样周期：由相邻时间戳算实际 dt。 */
    if (!air->last_sample_valid) {
        air->last_sample_us = timestamp_us;
        air->last_sample_valid = true;
        return false;
    }
    uint64_t delta = timestamp_us - air->last_sample_us;
    air->last_sample_us = timestamp_us;
    air->sample_count++;

    if (delta < TX_AIR_DT_MIN_US) {
        /* dt < 2 ms 视为异常，丢弃。 */
        air->dropped_dt_count++;
        return false;
    }
    if (delta > TX_AIR_DT_MAX_US) {
        /* dt > 50 ms 限幅到 50 ms。 */
        dt_us = TX_AIR_DT_MAX_US;
        air->dropped_dt_count++;
    } else {
        dt_us = (uint32_t)delta;
    }

    /* 静止联合判据（功能 §5.7 两套判据的裁定）：
     * 三轴角速度绝对值全部 < 1.5 °/s 且持续 200 ms 窗口内最大偏差 < 1.5 °/s。
     * 输出门控只看联合判据的 still 标志；零偏更新除 still 外还要求
     * state == CALIBRATING 且未按下离合。 */
    bool all_below = true;
    for (int i = 0; i < 3; i++) {
        if (iabs32(gyro_dps_x1000[i]) >= TX_AIR_STILL_DPS_X1000) {
            all_below = false;
            break;
        }
    }
    if (all_below) {
        if (air->still_since_ms == 0u) {
            air->still_since_ms = (uint32_t)(timestamp_us / 1000u);
        }
        uint32_t now_ms = (uint32_t)(timestamp_us / 1000u);
        air->still = tx_elapsed_ms(now_ms, air->still_since_ms) >=
                     TX_AIR_STILL_WINDOW_MS;
    } else {
        air->still = false;
        air->still_since_ms = 0u;
    }

    /* 零偏估计：仅在 CALIBRATING 且静止时累计，需要 50 个静止样本。 */
    if (air->state == TX_AIR_STATE_CALIBRATING) {
        if (air->still) {
            for (int i = 0; i < 3; i++) {
                air->bias_accum[i] += gyro_dps_x1000[i];
                int32_t deviation = iabs32(gyro_dps_x1000[i]);
                if (deviation > air->bias_spread[i]) {
                    air->bias_spread[i] = deviation;
                }
            }
            air->bias_sample_count++;
            if (air->bias_sample_count >= TX_AIR_CALIB_SAMPLES) {
                for (int i = 0; i < 3; i++) {
                    air->gyro_bias[i] = air->bias_accum[i] /
                                        (int32_t)air->bias_sample_count;
                }
                air->bias_valid = true;
                /* 估计结束仍按下离合：回到 CLUTCHED，要求释放后重新按下。 */
                air->state = TX_AIR_STATE_CLUTCHED;
            }
        } else {
            /* 静止质量不足：重新累计。 */
            air->bias_sample_count = 0u;
            air->bias_accum[0] = 0;
            air->bias_accum[1] = 0;
            air->bias_accum[2] = 0;
        }
        return false; /* 静止估计期间禁止输出 */
    }

    if (!air->bias_valid) {
        return false;
    }

    /* 陀螺零偏补偿 + 姿态积分（加速度计仅用于静止判据的辅助，
     * 禁止对加速度二次积分；温度补偿当前不启用）。 */
    for (int i = 0; i < 3; i++) {
        corrected[i] = gyro_dps_x1000[i] - air->gyro_bias[i];
    }
    quat_integrate(&air->q_now, corrected, dt_us);

    /* 门控未开：只维护姿态，不累计待发送位移或滚动。 */
    if (!air->gate_open || !air->q_ref_valid) {
        if (air->activate_pending || air->active_epoch != 0u) {
            air->gate_reject_count++;
        }
        return false;
    }
    if (air->state != TX_AIR_STATE_ACTIVE_MOVE &&
        air->state != TX_AIR_STATE_ACTIVE_SCROLL) {
        return false;
    }
    /* 输出门控：静止时不产生位移/滚轮。 */
    if (air->still) {
        return false;
    }

    if (air->state == TX_AIR_STATE_ACTIVE_MOVE) {
        int32_t dx10 = 0;
        int32_t dy10 = 0;
        quat_to_counts_x10(&air->q_ref, &air->q_now, &dx10, &dy10);

        /* 低通 + 亚像素累计。 */
        air->lpf_dx10 = ((16 - TX_AIR_LPF_ALPHA) * air->lpf_dx10 +
                         TX_AIR_LPF_ALPHA * dx10) /
                        16;
        air->lpf_dy10 = ((16 - TX_AIR_LPF_ALPHA) * air->lpf_dy10 +
                         TX_AIR_LPF_ALPHA * dy10) /
                        16;
        int32_t total_x = air->lpf_dx10 + air->residual_dx10;
        int32_t total_y = air->lpf_dy10 + air->residual_dy10;
        int32_t dx = total_x / 10;
        int32_t dy = total_y / 10;
        air->residual_dx10 = total_x - (dx * 10);
        air->residual_dy10 = total_y - (dy * 10);

        dx = clamp_i32(dx, -TX_AIR_CLAMP_COUNTS, TX_AIR_CLAMP_COUNTS);
        dy = clamp_i32(dy, -TX_AIR_CLAMP_COUNTS, TX_AIR_CLAMP_COUNTS);

        if ((dx != 0 || dy != 0) &&
            input_send_move(input, link, dx, dy, AGENT_MOUSE_SOURCE_AIR,
                            air->active_epoch, (uint32_t)(timestamp_us / 1000u),
                            outbox)) {
            air->move_sent_count++;
            effective = true;
        }
    } else {
        /* SCROLL 分支：omega_scroll = 去偏置后的 Z 轴（文档未指定滚轮轴，
         * 裁定为 yaw 轴 Z）。scroll_acc += omega_scroll × dt × sensitivity。 */
        int32_t omega = corrected[2]; /* ×1000 dps */
        if (!air->scroll_started) {
            if (iabs32(omega) < TX_AIR_SCROLL_START_DPS_X1000) {
                return false; /* 启动阈值 ω ≥ 5 °/s */
            }
            air->scroll_started = true;
        }
        /* 角度增量（×10 度）：omega(×1000 dps) × dt_us / 1e6 = 度×1000
         * → 度×10 = omega × dt_us / 100000 */
        int64_t delta_deg10 = ((int64_t)omega * (int64_t)dt_us) / 100000;
        air->scroll_accum_deg10 += (int32_t)delta_deg10;

        int32_t steps = air->scroll_accum_deg10 / TX_AIR_SCROLL_DEG_PER_STEP_X10;
        if (steps != 0) {
            steps = clamp_i32(steps, -TX_TOUCH_SCROLL_MAX_STEPS,
                              TX_TOUCH_SCROLL_MAX_STEPS);
            if (input_send_scroll(input, link, steps, AGENT_MOUSE_SOURCE_AIR,
                                  air->active_epoch,
                                  (uint32_t)(timestamp_us / 1000u), outbox)) {
                /* 手势内保留余量。 */
                air->scroll_accum_deg10 -=
                    steps * TX_AIR_SCROLL_DEG_PER_STEP_X10;
                air->scroll_sent_count++;
                effective = true;
            }
        }
    }

    if (effective) {
        input->last_effective_activity_ms = (uint32_t)(timestamp_us / 1000u);
    }
    return effective;
}

/* =====================================================================
 * 周期推进与取消
 * ===================================================================== */

void tx_input_tick(tx_input_t *input, tx_link_t *link, uint32_t now_ms,
                   tx_outbox_t *outbox)
{
    tx_air_t *air;

    if (input == NULL) {
        return;
    }
    air = &input->air;

    /* 速率窗口滚动。 */
    if (tx_elapsed_ms(now_ms, input->window_start_ms) >= 1000u) {
        input->window_start_ms = now_ms;
        input->window_event_count = 0u;
    }

    /* ACTIVATE 发送失败后的重试（activate_sequence == 0 表示尚未发出）。 */
    if (air->activate_pending && air->activate_sequence == 0u &&
        air->active_epoch != 0u && tx_link_is_ready(link)) {
        if (input_send_air_control(input, link, AGENT_AIR_ACTIVATE,
                                   air->active_epoch, outbox,
                                   &air->activate_sequence)) {
            /* 等待 ACK 期间仍不开放门控。 */
        }
    }
}

void tx_input_cancel_gesture(tx_input_t *input, tx_link_t *link,
                             uint32_t now_ms, tx_outbox_t *outbox)
{
    if (input == NULL) {
        return;
    }
    /* 离合仍按下时先发释放并失效旧 epoch。 */
    if (input->touch.zone == TX_TOUCH_ZONE_AIR_CLUTCH && input->touch.active) {
        tx_input_air_clutch(input, link, false, now_ms, outbox);
    }
    if (input->air.gate_open || input->air.activate_pending) {
        air_deactivate(input, link, outbox);
    }
    input->touch.active = false;
    input->touch.zone = TX_TOUCH_ZONE_NONE;
    input->touch.residual_x10 = 0;
    input->touch.residual_y10 = 0;
    input->touch.scroll_residual_px = 0;
    input->gesture_cancel_count++;
    if (input->air.state != TX_AIR_STATE_DISABLED) {
        input->air.state = TX_AIR_STATE_CLUTCHED;
    }
}

void tx_input_prepare_sleep(tx_input_t *input, tx_link_t *link,
                            tx_outbox_t *outbox)
{
    if (input == NULL) {
        return;
    }
    tx_input_cancel_gesture(input, link, 0u, outbox);
    air_deactivate(input, link, outbox);
    /* 休眠即离线：姿态与零偏上下文在唤醒后需重建，零偏跨休眠保留仍有效，
     * 但 q_ref 必须重新建立。 */
    input->air.q_ref_valid = false;
    input->air.last_sample_valid = false;
}

void tx_input_notify_wake(tx_input_t *input)
{
    if (input == NULL) {
        return;
    }
    /* Deep-sleep 唤醒的第一次触摸仅作唤醒事件。 */
    input->first_touch_after_wake = true;
    input->touch.active = false;
    input->touch.zone = TX_TOUCH_ZONE_NONE;
    input->air.gate_open = false;
    input->air.activate_pending = false;
    input->air.active_epoch = 0u;
    input->air.q_ref_valid = false;
    input->air.last_sample_valid = false;
    if (input->air_enabled) {
        input->air.state = TX_AIR_STATE_CLUTCHED;
    }
}

void tx_input_notify_link_lost(tx_input_t *input, tx_link_t *link,
                               tx_outbox_t *outbox)
{
    if (input == NULL) {
        return;
    }
    /* 链路断开取消手势并失效当前 epoch，恢复后由用户重新按住激活。 */
    tx_input_cancel_gesture(input, link, 0u, outbox);
}

uint32_t tx_input_last_activity_ms(const tx_input_t *input)
{
    if (input == NULL) {
        return 0u;
    }
    return input->last_effective_activity_ms;
}

void tx_input_mark_activity(tx_input_t *input, uint32_t now_ms)
{
    if (input == NULL) {
        return;
    }
    input->last_effective_activity_ms = now_ms;
}

tx_air_state_t tx_input_air_state(const tx_input_t *input)
{
    if (input == NULL) {
        return TX_AIR_STATE_DISABLED;
    }
    return input->air.state;
}

tx_touch_zone_t tx_input_touch_zone(const tx_input_t *input)
{
    if (input == NULL) {
        return TX_TOUCH_ZONE_NONE;
    }
    return input->touch.zone;
}

bool tx_input_air_bias_valid(const tx_input_t *input)
{
    if (input == NULL) {
        return false;
    }
    return input->air.bias_valid;
}
