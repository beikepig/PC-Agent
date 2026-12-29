#ifndef TX_COMMON_H
#define TX_COMMON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "agent_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TX 侧全部纯 C 模块的共享契约。
 *
 * 对应文档：
 *   协议 esp32-1.85b-communication-protocol.md（V1.8）
 *   详设 esp32-1.85b-software-module-design-flow.md（V2.7）
 *   功能 esp32-1.85b-pc-agent-functional-spec.md（V1.6）
 *   硬件 esp32-1.85b-hardware-io-and-clock.md（V1.13）
 *   低功耗 esp32-1.85b-low-power-design.md（V0.5）
 *
 * 架构范式（与 RX 侧 rx_link / rx_pair 完全一致）：
 *   纯 C 模块 + tx_hooks_t 注入（时间/随机数）+ 有序副作用计划 tx_op_t
 *   由目标侧 glue 顺序执行、在第一个失败处停止，再用 tx_op_result_t 回报，
 *   模块据此推进或回滚。纯 C 部分不含任何 ESP-IDF 头，可进主机测试。
 */

/* =====================================================================
 * 1. 协议与链路常量（协议 §4.1.3 / §6.8 / §6.9 / §6.10，详设 §15.9 / §15.10）
 * ===================================================================== */

/* 信道：首版 C_pc = C_DISCOVERY = 1，不支持运行时变更（OTA 维护信道除外）。
 * TX 侧不存在任何信道扫描/遍历行为。 */
#define TX_CHANNEL_DISCOVERY      1u
#define TX_CHANNEL_PC_DEFAULT     TX_CHANNEL_DISCOVERY

/* link_request 重传：T_ACK = 400 ms，时刻 t0 / t0+100 / t0+200 / t0+300，共 4 次。
 * 注意 T_ACK 与 T_LINK_READY 不得混用。 */
#define TX_T_ACK_MS               400u
#define TX_LINK_REQ_ATTEMPTS_L1   4u   /* LINK_REQ_OUTSTANDING_L1 */
#define TX_LINK_REQ_ATTEMPTS_L2   12u  /* LINK_REQ_OUTSTANDING_L2 */
#define TX_LINK_REQ_INTERVAL_MS   100u

/* T_LINK_READY 仅用于「收到 ACCEPT 并切信道后等待链路业务可用」。 */
#define TX_T_LINK_READY_MS        1500u

/* 心跳三参数（低功耗 §4.2 / §7.2.1 / §8.4，三行不得混写）。 */
#define TX_HEARTBEAT_PERIOD_MS        500u   /* TX 自身发送心跳周期 */
#define RX_HEARTBEAT_PERIOD_MS        1000u  /* RX 自身发送心跳周期（仅记录） */
#define RX_LINK_LOSS_TIMEOUT_MS       1500u  /* RX 接收看门狗 T_LINK_LOSS（仅记录） */
#define TX_LINK_LOSS_TIMEOUT_MS       3000u  /* TX 判 RX 失联 */
#define TX_PTT_AUDIO_WATCHDOG_MS      800u   /* PTT 音频看门狗 */

/* 建链失败退避（协议 §6.8 S6）：停留在 C_pc，指数退避重试。 */
#define TX_BACKOFF_BASE_MS        200u
#define TX_BACKOFF_MAX_MS         8000u
#define TX_BACKOFF_MAX_STEPS      6u

/* =====================================================================
 * 2. 配对与 Bond 事务常量（协议 §6.9 / §6.9.1 / §6.9.3，详设 §15.10）
 * ===================================================================== */

/* T5：pair_confirm 3 轮 × 4 次 = 12 次；轮起点 t0+0/600/1200 ms，各轮 100 ms × 4。
 * L1 的 pair_request 轮次时刻表与之**完全同构**（协议 §4.1.3），复用同一组常量，
 * 只有事务原点不同：pair_request 相对「发起配对」，pair_confirm 相对 t0。 */
#define TX_PAIR_CONFIRM_ROUNDS        3u
#define TX_PAIR_CONFIRM_PER_ROUND     4u
#define TX_PAIR_CONFIRM_ROUND_MS      600u
#define TX_PAIR_CONFIRM_INTERVAL_MS   100u
#define TX_T_PAIR_CONFIRM_TXN_MS      1600u
#define TX_T_PAIR_REQUEST_TXN_MS      1600u
/* 方案 B（§6.9.1.1 备选方案 B / §4.1.3）：TX 收到首个有效 pair_response 后
 * 强制等待 T_PAIR_CONFIRM_DELAY = 2500 ms 再发首个加密 pair_confirm，
 * 使到达时刻晚于 RX 明文响应窗口结束后的候选切换完成上界（t_R6+2300）。 */
#define TX_T_PAIR_CONFIRM_DELAY_MS    2500u
/* 唯一候选自动确认前的发现观察窗：覆盖 pair_advertise 的两次 1000 ms
 * 周期广播。窗口内发现不同 MAC 即取消自动确认，保留人工确认路径。 */
#define TX_PAIR_UNIQUE_WINDOW_MS      2000u

/* T7/L2：兜底 link_request 窗口 T_PAIR_FALLBACK_LINK = 3000 ms。
 * 发送时刻表（相对 t0 = TX 发出首个 pair_confirm 的时刻）：
 *   1600/1700/1800/1900、2200/2300/2400/2500、2800/2900/3000/3100 ms。
 * 窗口终点是「T_PAIR_FALLBACK_LINK 判定失败 → T9」= t0 + 4600（协议 §4.1.3（3）
 * 时刻表），**不是**最后一次发送时刻 3100 —— 3100 只是第 12 次发送，之后还要
 * 等满整个兜底窗口才允许判 T9。 */
#define TX_T_PAIR_FALLBACK_LINK_MS    3000u
#define TX_PAIR_FALLBACK_ROUNDS       3u
#define TX_PAIR_FALLBACK_PER_ROUND    4u
#define TX_PAIR_FALLBACK_ROUND_MS     600u
#define TX_PAIR_FALLBACK_START_MS     1600u
#define TX_PAIR_FALLBACK_INTERVAL_MS  100u
#define TX_T_FALLBACK_END_MS          (TX_PAIR_FALLBACK_START_MS + TX_T_PAIR_FALLBACK_LINK_MS)

/* T8/T9/L4 回滚重试 T_TX_ROLLBACK_RETRY：
 *   t_k = t0 + 4600 + 1500k（k 从 0 起），首次立即 + 每 1500 ms 一次。
 *   覆盖证明：S = D_PVL_COMMIT + D_RB；M_k = 1500k − 6500 − S；
 *   判据 M_{N-2} > 0 且 M_{N-1} > 0（严格大于，等号即不满足）；
 *   N_min(S) = floor((6500 + S) / 1500) + 3。 */
#define TX_ROLLBACK_RETRY_FIRST_MS    4600u
#define TX_ROLLBACK_RETRY_PERIOD_MS   1500u
#define TX_T_RB_END_MS                13600u   /* t0 + 4600 + 1500×6，N=7 名义值 */
/* T_RB_END 的跨度形式：T_RB_END = t_rb + 9000，t_rb 是**实际进入回滚**的时刻。
 * T9 分支 t_rb = t0 + 4600（于是 T_RB_END = t0 + 13600，与上一行一致）；
 * T8 分支 1600 ≤ t_rb ≤ 4600，取实际收到世代不符 link_ack 的时刻。
 * 调度一律以 t_rb 为原点，不得写死成 t0 + 4600。 */
#define TX_T_RB_SPAN_MS               9000u
#define TX_MARGIN_ANCHOR_MS           6500u    /* M_k 公式中的常数项 */

/* POC-8 实测校准项的名义值（未实测，仅名义）。 */
#define TX_D_PVL_COMMIT_NOMINAL_MS    300u
#define TX_D_RB_NOMINAL_MS            300u
#define TX_S_NOMINAL_MS               (TX_D_PVL_COMMIT_NOMINAL_MS + TX_D_RB_NOMINAL_MS)

/* R11 验证未确认窗口与 TX 侧本地派生常量 T_TX_PURGE_DELAY。
 * 硬不等式：T_TX_PURGE_DELAY ≥ T_VERIFY_UNCONFIRMED + D_RB。
 * 名义 9000 ≥ 8000 + 300 = 8300，余量 700 ms。 */
#define TX_T_VERIFY_UNCONFIRMED_MS    8000u
#define TX_T_TX_PURGE_DELAY_MS        9000u
#define TX_T_TX_PURGE_MIN_MS          (TX_T_VERIFY_UNCONFIRMED_MS + TX_D_RB_NOMINAL_MS)

/* =====================================================================
 * 3. 触摸几何与阈值（功能 §5.7，详设 §15.6 / §16.5）
 * ===================================================================== */

/* 面板 360×360，中心 (180,180)，R = 180。
 * r = sqrt((x-180)^2 + (y-180)^2)，ρ = r/R，θ = atan2(y-180, x-180)（度，
 * y 向下为正，0° = 右，+90° = 下）。
 * 命中顺序：中央 → 滚轮 → 左键 → 右键 → 非功能。
 * 分区判据一律以 ρ/θ 为准，不使用文档中越界 1 px 的 bbox。 */
#define TX_TOUCH_PANEL_SIZE       360
#define TX_TOUCH_CENTER           180
#define TX_TOUCH_RADIUS           180

#define TX_TOUCH_ZONE_CENTER_RHO_MAX    40u   /* ρ ≤ 0.40，×100 定点 */
#define TX_TOUCH_ZONE_RING_RHO_MIN      60u   /* 0.60 ≤ ρ ≤ 1.00，×100 定点 */
#define TX_TOUCH_ZONE_RING_RHO_MAX      100u

#define TX_TOUCH_SCROLL_THETA_MAX_DEG   30    /* |θ| ≤ 30° */
#define TX_TOUCH_LEFT_THETA_MIN_DEG     105   /* θ ∈ [+105°, +165°] */
#define TX_TOUCH_LEFT_THETA_MAX_DEG     165
#define TX_TOUCH_RIGHT_THETA_MIN_DEG    40    /* θ ∈ [+40°, +95°] */
#define TX_TOUCH_RIGHT_THETA_MAX_DEG    95

/* 本机页确认/取消圆形按钮（仅本机页面有效）。 */
#define TX_TOUCH_CANCEL_X         110
#define TX_TOUCH_CANCEL_Y         265
#define TX_TOUCH_CONFIRM_X        250
#define TX_TOUCH_CONFIRM_Y        265
#define TX_TOUCH_BUTTON_RADIUS    40

/* 阈值：归一化基准统一为 R = 180（修正文档中 ρ 用 180、阈值表用 360 的不一致）。 */
#define TX_TOUCH_COUNTS_PER_PX_X10   16u   /* 1 px → 1.6 counts，×10 定点 */
#define TX_TOUCH_MIN_MOVE_PX         3     /* 最小位移 3 px */
#define TX_TOUCH_CLAMP_COUNTS        200   /* 单帧限幅 ±200 counts */
#define TX_TOUCH_DEBOUNCE_MS         20u   /* 触摸消抖 */
#define TX_TOUCH_CLICK_MAX_MS        300u  /* 点击有效 ≤ 300 ms */
#define TX_TOUCH_CLICK_MAX_PX        12    /* 且累计位移 ≤ 12 px */
#define TX_TOUCH_SCROLL_PX_PER_STEP  24    /* 滚轮每 24 px 一档，余量保留 */
#define TX_TOUCH_SCROLL_TOL_DEG      30    /* 滚轮方向容差 */
#define TX_TOUCH_SCROLL_MAX_STEPS    8     /* 单次 |steps| ≤ 8 */
#define TX_TOUCH_MAX_EVENTS_PER_SEC  50u   /* 合并后 ≤ 50 事件/s */

/* =====================================================================
 * 4. 空中鼠标常量（详设 §15.33 / §16.32，功能 §5.7）
 * ===================================================================== */

#define TX_AIR_ODR_HZ               100u   /* QMI8658 初始目标 ODR */
#define TX_AIR_COUNTS_PER_DEG_X10   80u    /* 1° → 8 counts，×10 定点 */
#define TX_AIR_STILL_DPS_X1000      1500   /* 单轴角速度 < 1.5 °/s 视为静止，×1000 定点 */
#define TX_AIR_SCROLL_DEG_PER_STEP_X10 150 /* 累计 15° → 1 档，×10 定点 */
#define TX_AIR_SCROLL_START_DPS_X1000 5000 /* 滚轮启动 ω ≥ 5 °/s，×1000 定点 */
#define TX_AIR_CALIB_SAMPLES        50u    /* 静止估计所需样本数 */
#define TX_AIR_DT_MIN_US            2000u  /* dt < 2 ms 视为异常，丢弃 */
#define TX_AIR_DT_MAX_US            50000u /* dt > 50 ms 视为异常，限幅 */
#define TX_AIR_CLAMP_COUNTS         200    /* 与触摸共用单帧限幅 */

/* 8 个固定状态；CLUTCHED 是开启后的默认待命态。 */
typedef enum {
    TX_AIR_STATE_DISABLED = 0,
    TX_AIR_STATE_CALIBRATING,
    TX_AIR_STATE_CLUTCHED,
    TX_AIR_STATE_REBASE,
    TX_AIR_STATE_ACTIVE_MOVE,
    TX_AIR_STATE_ACTIVE_SCROLL,
    TX_AIR_STATE_SUSPENDED,
    TX_AIR_STATE_ERROR,
} tx_air_state_t;

/* =====================================================================
 * 5. 音频常量（硬件 §5.1，详设 §15.8）
 * ===================================================================== */

#define TX_AUDIO_SAMPLE_RATE        16000u
#define TX_AUDIO_BITS               16u
#define TX_AUDIO_FRAME_MS           5u
#define TX_AUDIO_FRAME_SAMPLES      (TX_AUDIO_SAMPLE_RATE * TX_AUDIO_FRAME_MS / 1000u) /* 80 */
#define TX_AUDIO_FRAME_BYTES        (TX_AUDIO_FRAME_SAMPLES * TX_AUDIO_BITS / 8u)       /* 160 */
#define TX_AUDIO_ES7210_CHANNELS    2u   /* ES7210 双通道原始采集 */
#define TX_AUDIO_RAW_FRAME_BYTES    (TX_AUDIO_FRAME_SAMPLES * 2u * TX_AUDIO_ES7210_CHANNELS) /* 320 */
/* AI owner 累计 100 ms = 1600 samples = 3200 B。 */
#define TX_AUDIO_AI_CHUNK_MS        100u
#define TX_AUDIO_AI_CHUNK_SAMPLES   (TX_AUDIO_SAMPLE_RATE * TX_AUDIO_AI_CHUNK_MS / 1000u)
#define TX_AUDIO_AI_CHUNK_BYTES     (TX_AUDIO_AI_CHUNK_SAMPLES * 2u)

/* =====================================================================
 * 6. 低功耗常量（低功耗 §4 / §6 / §7 / §11，详设 §15.15 / §16.14）
 * ===================================================================== */

#define TX_IDLE_TIMEOUT_MS              30000u    /* ACTIVE → IDLE：无有效业务约 30 s */
#define TX_LIGHT_SLEEP_TIMEOUT_MS       300000u   /* PC 无业务 5 分钟 → PC_LIGHT */
#define TX_DEEP_SLEEP_TIMEOUT_MS        1800000u  /* PC_LIGHT 中 RTC 累计约 30 分钟 → PREP */
#define TX_MODE_PAGE_TIMEOUT_MS         300000u   /* 模式选择页 5 分钟无选择 → PREP */

/* 五稳态 + 五过渡态。 */
typedef enum {
    TX_POWER_STATE_ACTIVE = 0,
    TX_POWER_STATE_IDLE_CONNECTED,
    TX_POWER_STATE_LIGHT_STANDBY,
    TX_POWER_STATE_DEEP_STANDBY,
    TX_POWER_STATE_HW_OFF,
    TX_POWER_STATE_PREPARE_LIGHT_SLEEP,
    TX_POWER_STATE_PREPARE_DEEP_SLEEP,
    TX_POWER_STATE_WAKING,
    TX_POWER_STATE_LINK_RESTORING,
    TX_POWER_STATE_READY,
} tx_power_state_t;

/* 六个 Power lock。首版无 SoftAP 配网，POWER_LOCK_PROV 可能无持有者
 * （低功耗 §6.4 vs §3.2 的冲突，已在文档同步中记录）。 */
typedef enum {
    TX_POWER_LOCK_AUDIO = 0,
    TX_POWER_LOCK_LINK,
    TX_POWER_LOCK_HID,
    TX_POWER_LOCK_CLOUD,
    TX_POWER_LOCK_OTA,
    TX_POWER_LOCK_PROV,
    TX_POWER_LOCK_COUNT
} tx_power_lock_t;

/* 每个 Power lock 必须有超时（低功耗 §6.4 只要求「必须有超时」，未给数值）。
 * 这里给出首版实现值，已在文档同步中回填。 */
#define TX_POWER_LOCK_TIMEOUT_AUDIO_MS      600000u   /* 10 min */
#define TX_POWER_LOCK_TIMEOUT_LINK_MS       60000u    /* 1 min */
#define TX_POWER_LOCK_TIMEOUT_HID_MS        60000u    /* 1 min */
#define TX_POWER_LOCK_TIMEOUT_CLOUD_MS      300000u   /* 5 min */
#define TX_POWER_LOCK_TIMEOUT_OTA_MS        1800000u  /* 30 min */
#define TX_POWER_LOCK_TIMEOUT_PROV_MS       120000u   /* 2 min */

/* =====================================================================
 * 7. hooks 与副作用计划
 * ===================================================================== */

/* 时间与随机源注入点，便于主机测试确定性复现。 */
typedef struct {
    uint32_t (*now_ms)(void *user);
    uint32_t (*random32)(void *user);
    void (*fill_random)(void *user, uint8_t *buf, size_t len);
    void *user;
} tx_hooks_t;

/*
 * 有序副作用计划。glue 必须严格按数组顺序执行，在第一个失败处停止，
 * 然后用 tx_op_result_t 回报。模块据 all_ok / failed_op 推进或回滚。
 *
 * 协议 §6.9.1 确定性换钥顺序（T3/T4）：
 *   NVS_WRITE_PENDING → NVS_COMMIT → ESPNOW_DEL_PEER → ESPNOW_ADD_PEER
 *   NVS_COMMIT 失败时不得触碰 peer，回 AGENT_AIR_ERR_NVS_FAIL。
 *
 * 协议 §6.9.3.2 动作 A→E 串行化：A → S5B(WRITE_JOURNAL：step+resp_ctx 同一
 * blob)+NVS_COMMIT → B → C 必须在同一临界区内串行，由 bond_journal_mutex
 * 保护，禁止 B/C 之间让出 CPU。V1.8 已废止记录级 resp_*（原 NVS_WRITE_RESP）。
 */
typedef enum {
    TX_OP_NONE = 0,
    TX_OP_NVS_WRITE_JOURNAL,      /* J* S1：写 txn_kind/txn_step/指针/resp_ctx（同一 blob） */
    TX_OP_NVS_WRITE_PENDING,      /* T3：写 PENDING 记录（LMK+MAC+session+世代） */
    TX_OP_NVS_MARK_DELETE_PENDING,/* I7：先写 journal step，再置 erase_state→DELETE_PENDING */
    TX_OP_NVS_ERASE_BACKUP,       /* J3 S3：擦除源记录，backup_gen ← 0 */
    TX_OP_NVS_PROMOTE_ACTIVE,     /* 指针迁移：active_gen / backup_gen 更新 */
    TX_OP_NVS_CLEAR_JOURNAL,      /* 动作 E（J1–J4）：清零 journal（J0 不适用，见 §6.9.3.1（4）） */
    TX_OP_NVS_SET_SAFE_RECOVERY,  /* §CRC-R3：置 safe_recovery = 1 */
    TX_OP_NVS_COMMIT,             /* nvs_commit()；失败即中止整个计划 */
    TX_OP_ESPNOW_DEL_PEER,        /* 删除同 MAC peer */
    TX_OP_ESPNOW_ADD_PEER,        /* 用指定世代的 LMK 添加 peer */
    TX_OP_ESPNOW_SET_CHANNEL,     /* 切换 ESP-NOW 主信道（S0/S4） */
    TX_OP_ESPNOW_RESTART_STACK,   /* 恢复也失败时的兜底：重启无线栈 */
} tx_op_t;

#define TX_MAX_OPS 8u

/* op 执行所需的参数，由模块填写、glue 读取。 */
typedef struct {
    tx_op_t op;
    uint32_t generation;                          /* peer/journal 相关 op 的世代 */
    uint8_t mac[AGENT_PROTOCOL_MAC_SIZE];
    const uint8_t *lmk;                           /* 指向模块内部存储，glue 只读 */
    uint8_t channel;
    uint8_t txn_kind;                             /* tx_txn_kind_t */
    uint8_t txn_step;                             /* tx_txn_step_t */
    uint32_t target_gen;
    uint32_t source_gen;
} tx_op_plan_entry_t;

typedef struct {
    tx_op_plan_entry_t entries[TX_MAX_OPS];
    size_t count;
} tx_op_plan_t;

/* glue 回报的执行结果。 */
typedef struct {
    bool all_ok;
    tx_op_t failed_op;   /* all_ok = false 时有效 */
    int error_code;      /* ESP-IDF 错误码，仅日志用 */
} tx_op_result_t;

/* =====================================================================
 * 8. Bond journal（协议 §6.9.3.1 / §6.9.3.2，不变量 I1–I8）
 * ===================================================================== */

/* txn_kind：J0–J4 五类互斥事务。 */
typedef enum {
    TX_TXN_NONE = 0,
    TX_TXN_PVL_COMMIT,        /* J0 */
    TX_TXN_COMMIT_CANDIDATE,  /* J1 */
    TX_TXN_ROLLBACK_SWAP,     /* J2 */
    TX_TXN_PURGE_BACKUP,      /* J3 */
    TX_TXN_DISCARD_ACTIVE,    /* J4 */
} tx_txn_kind_t;

/*
 * txn_step 枚举。序关系 S1 < S2 < S3 < S4 < S5 < S5B < S6 < S7。
 * S5B_RESP_ARMED 仅 J0 使用，是位于 S5_DONE 与 S6_RESP_SENT 之间的前置持久化点。
 * 起始值一律 S1_TARGET_WRITTEN，废止 S0_IDLE 作为起始值
 * （S0_IDLE 仅表示 journal 已清零的空闲态）。
 */
typedef enum {
    TX_TXN_S0_IDLE = 0,
    TX_TXN_S1_TARGET_WRITTEN,
    TX_TXN_S2_SOURCE_MARKED,
    TX_TXN_S3_SOURCE_ERASED,
    TX_TXN_S4_POINTERS_SWAPPED,
    TX_TXN_S5_DONE,
    TX_TXN_S5B_RESP_ARMED,
    TX_TXN_S6_RESP_SENT,
    TX_TXN_S7_REGISTERED,
} tx_txn_step_t;

/* Bond 记录角色。 */
typedef enum {
    TX_BOND_ROLE_NONE = 0,
    TX_BOND_ROLE_CANDIDATE,
    TX_BOND_ROLE_PENDING,
    TX_BOND_ROLE_ACTIVE_UNVERIFIED,
    TX_BOND_ROLE_ACTIVE_VERIFIED,
    TX_BOND_ROLE_ROLLBACK_BACKUP,
} tx_bond_role_t;

/*
 * erase_state。唯一可用的记录级硬证据是 DELETE_PENDING。
 * ERASED 是两阶段删除的终点（协议 §6.9.1.6 行 1/2/9/10/11/12/15 的
 * 「DELETE_PENDING → ERASED → 回收槽位」）。它必须可被持久化表示，
 * 否则行 15（P5：erase_state = ERASED 但槽位仍残留可解析内容）无法判定。
 * 追加在末尾，不改变已有取值的编号。
 */
typedef enum {
    TX_ERASE_NONE = 0,
    TX_ERASE_KEEP,
    TX_ERASE_DELETE_PENDING,
    TX_ERASE_ERASED,
} tx_erase_state_t;

/* TX-CFG 状态机（详设 §16.13）。 */
typedef enum {
    TX_CFG_IDLE = 0,
    TX_CFG_READ,
    TX_CFG_PENDING,
    TX_CFG_COMMITTED,
    TX_CFG_ACTIVE,
    TX_CFG_VERIFIED,
    TX_CFG_BACKUP_KEEP,
    TX_CFG_DEL_PENDING,
    TX_CFG_ERASED,
    TX_CFG_ROLLBACK,
    TX_CFG_ERROR,
} tx_cfg_state_t;

/*
 * N_min(S) = floor((6500 + S) / 1500) + 3。
 * 分段：S ∈ [0,1000) → 7；[1000,2500) → 8；[2500,4000) → 9；[4000,5500) → 10。
 * S 超界（≥ 5500 ms）即判本时间轴不成立、必须重新设计，返回 0。
 */
uint32_t tx_rollback_retry_count(uint32_t s_ms);

/* M_k = 1500k − 6500 − S（k 从 0 起）。返回 int32，可为负。 */
int32_t tx_rollback_margin_ms(uint32_t k, uint32_t s_ms);

/* 覆盖判据：M_{N-2} > 0 且 M_{N-1} > 0（严格大于，等号即不满足）。 */
bool tx_rollback_coverage_ok(uint32_t n, uint32_t s_ms);

/* t_k = t0 + 4600 + 1500k。 */
uint32_t tx_rollback_retry_offset_ms(uint32_t k);

/* =====================================================================
 * 9. 链路状态（详设 §4.6 / §15.9）
 * ===================================================================== */

/*
 * 文档 §4.6 用 READY、§15.9 / T_LINK_READY 用 LINK_READY，两处命名不一致。
 * 实现统一为 TX_LINK_READY，已在文档同步中记录该归一。
 * BACKOFF 与 RETRY 文档未说明是一个还是两个状态；实现拆为两个：
 *   TX_LINK_BACKOFF = 等待退避计时到期；TX_LINK_RETRY = 正在重发 link_request。
 */
typedef enum {
    TX_LINK_STOPPED = 0,
    TX_LINK_INIT,
    TX_LINK_LINK_REQUEST,
    TX_LINK_READY,
    TX_LINK_BACKOFF,
    TX_LINK_RETRY,
    TX_LINK_LINK_LOST,
    TX_LINK_STOPPING,
} tx_link_state_t;

/* =====================================================================
 * 10. 发送优先级（详设 §15.9）
 * ===================================================================== */

/*
 * 控制优先于音频；ptt_stop 与释放事件优先于其他控制。
 * PTT stop/释放与空中 DEACTIVATE 走预留高优先级通道，可中止仍在等待的旧业务
 * 但不能删除自身；PTT stop/释放必须预留槽位、禁止被覆盖。
 */
typedef enum {
    TX_PRIORITY_REALTIME_AUDIO = 0,  /* audio / mouse_move / status：不占可靠窗口 */
    TX_PRIORITY_CONTROL,             /* 普通可靠控制 */
    TX_PRIORITY_CRITICAL,            /* ptt_stop / 释放 / air DEACTIVATE / link_request */
    TX_PRIORITY_LEVEL_COUNT
} tx_priority_t;

/* =====================================================================
 * 11. 发送出站队列（TX 侧全部模块共用）
 * ===================================================================== */

/*
 * 纯 C 模块不直接调用 esp_now_send()，而是把待发包写入 outbox，
 * 由 glue 统一按优先级排空：CRITICAL > CONTROL > REALTIME_AUDIO。
 * 同级按入队顺序（FIFO）。
 *
 * 队列溢出策略（详设 §7.3）：
 *   CRITICAL 槽位预留、禁止被覆盖；PTT stop/释放必须始终有槽位。
 *   鼠标移动合并覆盖为最新值；PC 音频丢弃过期帧。
 */
#define TX_OUTBOX_SIZE              24u
#define TX_OUTBOX_CRITICAL_RESERVED 4u   /* CRITICAL 预留槽位数 */

typedef struct {
    bool used;
    tx_priority_t priority;
    uint8_t message_type;
    bool reliable;            /* true = 占用可靠窗口、需要 ack */
    uint32_t sequence;        /* reliable 为 true 时有效，非零 */
    uint32_t motion_epoch;    /* AIR 门控用；非 AIR 包为 0 */
    bool mergeable_move;      /* true = 可被同类型新包覆盖（鼠标移动） */
    bool sticky;              /* true = 禁止被覆盖/丢弃（CRITICAL） */
    uint8_t packet[AGENT_PROTOCOL_MAX_PACKET_SIZE];
    size_t size;
} tx_outbox_entry_t;

typedef struct {
    tx_outbox_entry_t entries[TX_OUTBOX_SIZE];
    size_t count;
    uint32_t enqueued;
    uint32_t dropped;         /* 溢出丢弃计数 */
    uint32_t merged;          /* 鼠标移动合并计数 */
    uint32_t critical_reject; /* CRITICAL 槽位不足被拒计数（设计上不应发生） */
} tx_outbox_t;

void tx_outbox_init(tx_outbox_t *outbox);
void tx_outbox_clear(tx_outbox_t *outbox);

/*
 * 入队。返回 true 表示成功。
 * 语义：
 *   sticky（CRITICAL）：只在 count < TX_OUTBOX_SIZE − TX_OUTBOX_CRITICAL_RESERVED
 *     之外仍必须成功；若确实无空位，丢弃优先级最低的非 sticky 项腾位。
 *   mergeable_move：若队列中已存在同 message_type + 同 motion_epoch 的
 *     mergeable_move 项，就地覆盖为最新值并计 merged，不新增条目。
 *   其余：无空位则丢弃新包并计 dropped。
 */
bool tx_outbox_push(tx_outbox_t *outbox, const tx_outbox_entry_t *entry);

/* 取当前最高优先级、最旧的条目；不删除。返回 NULL 表示空。 */
const tx_outbox_entry_t *tx_outbox_peek(const tx_outbox_t *outbox);

/* 删除 peek 返回的那一条（glue 发送成功后调用）。 */
void tx_outbox_pop(tx_outbox_t *outbox);

/* 发送失败时把条目放回队首（保持优先级与顺序）。 */
void tx_outbox_requeue_front(tx_outbox_t *outbox, const tx_outbox_entry_t *entry);

/* 清空所有 motion_epoch ≤ watermark 的 AIR 包（epoch 失效水位 D）。
 * 详设 §15.33：清除所有 ≤ D 的 AIR 队列与待 ACK 滚轮副本。 */
void tx_outbox_purge_air(tx_outbox_t *outbox, uint32_t watermark);

/* =====================================================================
 * 12. 通用小工具
 * ===================================================================== */

/* CRC-16/CCITT-FALSE，用于 resp_crc 与 journal_crc。 */
uint16_t tx_crc16_ccitt(const uint8_t *data, size_t length, uint16_t seed);

/* 未注入 random32 时的退化 LCG，仅用于主机测试兜底，禁止用于密钥材料。 */
uint32_t tx_lcg_next(uint32_t *state);

/* 单调时间差（处理 uint32 回绕）。 */
uint32_t tx_elapsed_ms(uint32_t now_ms, uint32_t since_ms);

/* 恒定时间比较，用于 MAC / LMK 比对，禁止用 memcmp 提前返回。 */
bool tx_secure_equal(const uint8_t *a, const uint8_t *b, size_t length);

#ifdef __cplusplus
}
#endif

#endif /* TX_COMMON_H */
