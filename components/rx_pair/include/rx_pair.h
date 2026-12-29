#ifndef RX_PAIR_H
#define RX_PAIR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "agent_protocol.h"
/* journal 结构与 §CRC-R 恢复算法与 TX 侧同源。
 * 协议 §6.9.3.1（6）禁止「另设第二套 journal CRC 恢复逻辑」，
 * 因此这里直接复用 tx_core 的 tx_bond_journal_t 类型与 tx_bond_recover()，
 * 而不是在 RX 侧另写一套判定表。 */
#include "tx_bond.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * RX-PAIR：简化 LMK 配对与 Bond 管理（协议 §6.9 / §6.9.1 / §6.9.2 / §6.9.3，
 * 详设 §15.20 / §16.19 / §16.26）。
 *
 * 本文件为纯 C，不依赖任何 ESP-IDF 头，可在主机测试与目标构建之间共享。
 * NVS 读写与 esp_now_add_peer/del_peer 属副作用，本模块**不直接执行**，
 * 而是产出有序的 rx_pair_op_t 计划，由目标侧 glue 顺序执行并在第一个失败处
 * 停止，然后用 rx_pair_apply_ops_result() 回报，本模块据此推进或回滚。
 *
 * 强制口径（协议 §6.9.1 确定性换钥顺序）：
 *   写 pending → nvs_commit() → esp_now_del_peer → esp_now_add_peer(新 LMK)
 *   nvs_commit() 失败时**不得触碰 peer**，回 AGENT_AIR_ERR_NVS_FAIL。
 */

/* 随机数与时间的注入点，便于主机测试确定性复现。
 * 必须在 rx_pair_t 之前定义：该结构体内嵌 rx_pair_hooks_t 字段，
 * 此前 typedef 位于结构体之后会导致 unknown type name 编译错误。 */
typedef struct {
    uint32_t (*now_ms)(void *user);
    uint32_t (*random32)(void *user);
    void (*fill_lmk)(void *user, uint8_t lmk[AGENT_PROTOCOL_LMK_SIZE]);
    void *user;
} rx_pair_hooks_t;

/* 未绑定时的配对窗口：常开，不超时 */
#define RX_PAIR_WINDOW_FOREVER_MS UINT32_MAX
/* 已绑定时由 CDC `PAIR` 命令或合法 rebind_request 开启的窗口 */
#define RX_PAIR_WINDOW_REBIND_MS 60000u
/* 不同 tx_nonce 的新 transaction 冷却 */
#define RX_PAIR_COOLDOWN_MS 5000u
/* pair_advertise 广播周期上限 */
#define RX_PAIR_ADVERTISE_PERIOD_MS 1000u
/* transaction 缓存响应负载的保留时间 */
#define RX_PAIR_TXN_CACHE_MS 5000u
/* R7：pair_response 发送完成失败/超时后的同 sequence 重试预算。 */
#define RX_PAIR_RESPONSE_RETRY_MS 100u
#define RX_PAIR_RESPONSE_MAX_RETRIES 3u
/* R4 的 t_abs 与 R7 的 t_resp_1 分别驱动绝对/相对候选保留窗口。
 * 方案 B（§6.9.1.1 备选方案 B / §4.1.3）：T_PAIR_CANDIDATE = 10500 ms、
 * T_PAIR_CANDIDATE_ABS = 14500 ms；RX 自 t_R6 起保持 PEER_PLAIN
 * T_PAIR_PLAIN_WINDOW = 2000 ms 后才切 PEER_CANDIDATE。 */
#define RX_PAIR_CANDIDATE_MS 10500u
#define RX_PAIR_CANDIDATE_ABS_MS 14500u
#define RX_PAIR_PLAIN_WINDOW_MS 2000u
/* 已绑定换绑窗口：rebind_request 的加密 ACK 先发完，再把 RX peer 切到
 * PEER_PLAIN 监听首个明文 pair_request；150 ms 远小于 TX 的 2000 ms 自动确认等待。 */
#define RX_PAIR_WINDOW_PLAIN_ACK_DELAY_MS 150u
/* pair_confirm 总轮次与每轮次数。
 * 协议 V1.8 §6.9.1.9 与 TX 侧 `TX_PAIR_CONFIRM_ROUNDS/PER_ROUND` 均为
 * **3 轮 × 4 次 = 12 次**；此处原为 3 轮 × 3 次 = 9 次，与协议和 TX 侧都不一致，
 * 会使 RX 对 confirm 轮次的期望比 TX 实际发送少一轮，已更正为 4。 */
#define RX_PAIR_CONFIRM_ROUNDS 3u
#define RX_PAIR_CONFIRM_PER_ROUND 4u

/* 同时保留的 Bond 槽位：1 个 active + 1 个 pending/backup */
#define RX_PAIR_BOND_SLOTS 2u

/* T_VERIFY_UNCONFIRMED = 8000 ms（协议 §6.9.1.6 行 4/5/10/14/16）。
 * 到期且 bond_verified 仍为 false → 执行 J4 DISCARD_ACTIVE。 */
#define RX_PAIR_T_VERIFY_UNCONFIRMED_MS 8000u
/* T_TX_PURGE_DELAY = 9000 ms，J3 删除旧备份的唯一时间门控。
 * 硬不等式：T_TX_PURGE_DELAY ≥ T_VERIFY_UNCONFIRMED + D_RB。 */
#define RX_PAIR_T_TX_PURGE_DELAY_MS 9000u
/* T_PV_TTL = 5000 ms（V1.8 §6.9.3.1（4）清除点③）：自响应发出（S5B 落盘）
 * 时刻起 5 s，与协议 4.2 响应缓存 TTL 同值、同一起点。到期若 R12 仍未置位、
 * J2/J4 也未改写 journal，则清零 journal + resp_ctx（role=ACTIVE_UNVERIFIED
 * 与 T_VERIFY_UNCONFIRMED 定时器不受影响，R11 仍按原时刻触发）。 */
#define RX_PAIR_T_PV_TTL_MS 5000u

/*
 * 副作用计划（协议 §6.9.1 顺序、§6.9.3.1 不变量 I7）。
 *
 * 槽位显式化：RX 只有两个持久化槽（slot0 = active、slot2 = pending/backup），
 * 「标记待删」与「物理回收」必须指明是哪个槽，否则 glue 无法区分 J3（删备份）
 * 与 J4（删 active）。两阶段顺序不可颠倒：先 MARK_DELETE_PENDING + COMMIT
 * （可逆点已落盘），再 RECYCLE（不可逆）。
 */
typedef enum {
    RX_PAIR_OP_NONE = 0,
    RX_PAIR_OP_NVS_WRITE_PENDING,          /* 写 slot2 的 PENDING 候选（MAC/LMK/世代） */
    RX_PAIR_OP_NVS_COMMIT,                 /* nvs_commit()；失败即中止整个计划 */
    RX_PAIR_OP_ESPNOW_DEL_PEER,            /* 删除同 MAC 旧 peer */
    RX_PAIR_OP_ESPNOW_ADD_PEER,            /* 用 pending/active LMK 添加 peer */
    RX_PAIR_OP_NVS_PROMOTE_ACTIVE,         /* J1 S3/S4：slot2(PENDING) → slot0(ACTIVE_UNVERIFIED) */
    RX_PAIR_OP_NVS_DEMOTE_ACTIVE,          /* J1 S2/S4：旧 slot0 → slot2(ROLLBACK_BACKUP)；无旧代则清空 slot2 */
    RX_PAIR_OP_NVS_PROMOTE_BACKUP,         /* 行 2 / 行 11 回滚续作：slot2(ROLLBACK_BACKUP) → slot0(ACTIVE_UNVERIFIED) */
    RX_PAIR_OP_NVS_MARK_DELETE_PENDING,    /* I7 第 1 步（可逆）：slot2 → DELETE_PENDING */
    RX_PAIR_OP_NVS_RECYCLE_SLOT2,          /* 第 2 步（不可逆）：物理清除 slot2 并回收槽位 */
    RX_PAIR_OP_NVS_MARK_ACTIVE_DELETE_PENDING, /* J4/行 2/行 10：slot0 → DELETE_PENDING */
    RX_PAIR_OP_NVS_RECYCLE_ACTIVE,         /* slot0 物理清除，active_gen ← 0 */
    /* 掉电恢复前滚的 journal 清零（协议 §6.9.1.6 行 4–10、§6.9.3.2 动作 E）。
     * glue 只清**内存** journal，**不得**在此单独 nvs_commit()：必须让紧随其后
     * 的 NVS_COMMIT 把「槽位推进」与「journal 清零」在同一次 commit 内原子落盘。
     * 否则 NVS 里的 journal 会永远停在旧步骤，行 4/5 每次重启都重跑一次指针
     * 交换，使 active_gen 在 target/source 两代之间来回翻转（永不收敛）。 */
    RX_PAIR_OP_NVS_CLEAR_JOURNAL,
    /* R5：显式建立 encrypt=false 的 Peer；不得由发送路径隐式换钥。 */
    RX_PAIR_OP_ESPNOW_ADD_PLAIN_PEER,
    /* R7/R10：只把当前 PENDING 候选标为 DELETE_PENDING（区别于 J3 的旧备份）。 */
    RX_PAIR_OP_NVS_MARK_PENDING_DELETE,
    /* R12：把当前 active 的 ACTIVE_VERIFIED 角色重新封存写入 slot0。
     * 必须追加在枚举末尾，保持既有 op 数值与实板日志解释不变。 */
    RX_PAIR_OP_NVS_WRITE_ACTIVE,
} rx_pair_op_t;

#define RX_PAIR_MAX_OPS 8u

/* 未结算计划类型（rx_pair_t.plan_kind）：决定 apply_ops_result 的推进/回滚语义。
 * 暴露给 glue 仅用于诊断打点（POC-8 D_PVL_COMMIT / D_RB 分型），不得据此绕过
 * 计划执行或自行解释槽位。 */
typedef enum {
    RX_PAIR_PLAN_NONE = 0,
    RX_PAIR_PLAN_KEY_SWITCH = 1,       /* 确定性换钥（J1/R8 + 提升 active） */
    RX_PAIR_PLAN_DELETE_BACKUP = 2,    /* 旧备份两阶段删除（J3） */
    RX_PAIR_PLAN_PERSIST_PENDING = 3,  /* pair_request 接受时仅落盘 PENDING */
    RX_PAIR_PLAN_DISCARD_ACTIVE = 4,   /* J4：T_VERIFY 到期且 backup_gen == 0 */
    RX_PAIR_PLAN_RECOVERY = 5,         /* 掉电恢复表前滚计划 */
    RX_PAIR_PLAN_JOURNAL_FLUSH = 6,    /* 被放弃事务 journal 清零 */
    RX_PAIR_PLAN_PVL_COMMIT = 7,       /* J0 PVL_COMMIT（journal 停在 S5_DONE） */
    RX_PAIR_PLAN_PLAIN_PEER = 8,       /* R5 切 PEER_PLAIN */
    RX_PAIR_PLAN_CANDIDATE_PEER = 9,   /* R7 切 PEER_CANDIDATE */
    RX_PAIR_PLAN_CANDIDATE_CLEANUP = 10, /* 两阶段删除 PENDING 并回退 Peer */
    RX_PAIR_PLAN_ACTIVE_ROLE_FLUSH = 11, /* R12 ACTIVE_VERIFIED 角色写回 */
    RX_PAIR_PLAN_WINDOW_PLAIN_PEER = 12, /* 换绑窗口切 PEER_PLAIN */
    RX_PAIR_PLAN_WINDOW_RESTORE_PEER = 13, /* 窗口关闭恢复 PEER_ACTIVE */
    RX_PAIR_PLAN_ROLLBACK_SWAP = 14,   /* J2：R11 到期且 backup_gen != 0 回滚旧代 */
} rx_pair_plan_kind_t;

typedef enum {
    RX_PAIR_STATE_IDLE = 0,       /* 无进行中的 transaction */
    RX_PAIR_STATE_AWAIT_CONFIRM,  /* 已下发 pair_response，等待 pair_confirm */
    RX_PAIR_STATE_COMMITTING,     /* 已收到 pair_confirm，副作用计划执行中 */
    RX_PAIR_STATE_BONDED,         /* 换钥完成，等待 bond_verified 判据 */
} rx_pair_state_t;

/* RX 侧 Peer 配置状态（协议 §6.9.1 R4–R10）。该状态描述本模块计划并确认的
 * 配置，不把 esp_now_get_peer() 的配置查询误称为独立的逐帧解密证明。 */
typedef enum {
    RX_PAIR_PEER_NONE = 0,
    RX_PAIR_PEER_PLAIN,
    RX_PAIR_PEER_CANDIDATE,
    RX_PAIR_PEER_ACTIVE,
} rx_pair_peer_state_t;

/* 一个 Bond 槽位。lmk 属敏感材料，禁止进入任何日志/CDC 输出。 */
typedef struct {
    bool valid;
    /*
     * V1.8 §6.9.1.6 修正：role / erase_state / prev_gen 必须**持久化**。
     * 原实现用一个 `bool obsolete` 兼作 DELETE_PENDING 标记，既无法表达
     * ERASED（行 15 的判定条件），也无法区分 slot2 里躺的是 PENDING 还是
     * ROLLBACK_BACKUP —— 后者使掉电后旧代备份丢失，J2 回滚与稳定态
     * ST-3/ST-4/ST-6 在 RX 侧全部不可达。
     */
    uint8_t role;               /* tx_bond_role_t */
    uint8_t erase_state;        /* tx_erase_state_t */
    bool bond_verified;         /* 运行时标志，重启重置为 false（§6.9.3） */
    uint8_t mac[AGENT_PROTOCOL_MAC_SIZE];
    uint8_t lmk[AGENT_PROTOCOL_LMK_SIZE];
    uint32_t generation;
    uint32_t prev_gen;          /* pending_prev_gen = 提交前的 active_gen（I5） */
    uint8_t channel;
    /* ---- V1.8 裁定：记录级 resp_* 已废止 ----
     * 协议 grep `resp_valid/resp_session_id/resp_crc` 零命中；J0 响应的掉电
     * 恢复上下文一律由 bond_journal.resp_ctx（tx_resp_ctx_t 五元组）唯一承载，
     * 完整性由 journal_crc 覆盖，不再在每个 Bond 记录上重复存一份。
     * 迟到的 pair_confirm 幂等键由事务内的 4.2 去重缓存（内存）与 journal
     * 恢复路径共同覆盖，不依赖记录字段。 */
    /*
     * 记录级 CRC-16（与 resp_crc 同一算法），覆盖本结构除 record_crc 之外的
     * 全部字节。glue 从 NVS 读回时必须先校验：失败则该记录**一律不可信**、
     * 不得读取任何字段，触发协议 §6.9.1.6 行 1 / 行 2（P0 记录级损坏分流）。
     */
    uint16_t record_crc;
} rx_pair_bond_t;

/* 单轮响应去重键：(rx_mac, tx_nonce, sequence) -> 缓存的完整响应包体 */
typedef struct {
    bool valid;
    uint32_t sequence;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t packet_size;
    uint32_t cached_at_ms;
} rx_pair_response_cache_t;

typedef struct {
    /* ---- Bond 存储 ---- */
    rx_pair_bond_t active;
    rx_pair_bond_t pending;

    /* ---- 配对窗口 ---- */
    bool window_open;
    bool window_forever;      /* true = 未绑定常开 */
    uint32_t window_deadline_ms;
    uint32_t advertise_sequence;   /* 每次开窗从 1 重新计数 */
    uint32_t last_advertise_ms;

    /* ---- transaction 状态键 (rx_mac, tx_nonce) ---- */
    bool txn_valid;
    uint8_t txn_mac[AGENT_PROTOCOL_MAC_SIZE];
    uint32_t txn_nonce;
    uint32_t txn_started_ms;
    uint32_t txn_link_session;     /* pair_response 下发的会话 */
    uint8_t txn_lmk[AGENT_PROTOCOL_LMK_SIZE];
    uint32_t txn_generation;
    uint8_t confirm_rounds_seen;   /* 已见到的 pair_confirm 轮次 */

    /* ---- 单轮响应去重缓存 ---- */
    rx_pair_response_cache_t resp_cache;

    /* ---- 节流与状态 ---- */
    rx_pair_state_t state;
    uint32_t pairing_busy_until_ms;
    bool commit_failed;
    uint16_t last_error;           /* agent_air_error_t */

    /* ---- 统计 ---- */
    uint32_t pair_request_count;
    uint32_t pair_response_count;
    uint32_t pair_confirm_count;
    uint32_t dup_replay_count;     /* 命中单轮响应键的逐字节回放次数 */
    uint32_t rejected_count;
    uint32_t nvs_fail_count;
    uint32_t rebind_count;

    /*
     * ---- 以下为实现内部字段（追加在末尾，未改动上方任何既有声明）----
     * glue 需在 rx_pair_init()/rx_pair_load_bond() 之后按实际设备身份填写
     * self_mac / firmware_version / capability_bitmap / channel，
     * 它们只出现在 pair_response / pair_advertise 负载里（协议 §6.9 表）。
     */
    rx_pair_hooks_t hooks;         /* 注入的时间与随机源 */
    uint32_t rng_state;            /* 未注入 random32 时的退化 LCG 状态 */
    uint32_t fallback_ms;          /* 未注入 now_ms 时的退化时钟 */
    uint8_t self_mac[AGENT_PROTOCOL_MAC_SIZE];
    uint32_t firmware_version;
    uint16_t capability_bitmap;
    uint8_t channel;
    uint32_t response_sequence;    /* RX 配对响应序号空间（非零，禁止产生 0） */
    bool advertise_due;            /* 开窗后首帧立即广播 */
    bool cooldown_armed;           /* pairing_busy_until_ms 是否有效（避免 0 哨兵歧义） */
    uint32_t window_close_count;   /* 窗口关闭次数（配对成功只应关一次） */
    uint32_t promote_count;        /* pending 提升为 active 的次数（幂等断言用） */
    uint32_t discard_count;        /* J4 DISCARD_ACTIVE 执行次数（幂等断言用） */
    uint32_t rollback_count;       /* J2 ROLLBACK_SWAP 执行次数（幂等断言用） */
    uint32_t pending_write_count;  /* 产出 WRITE_PENDING 计划的次数（幂等断言用） */
    rx_pair_bond_t backup;         /* 提升后保留的上一代备份（§6.9.3 删除对象） */
    uint8_t plan_kind;             /* 当前未结算计划的类型 */
    /* pair_confirm 幂等回放缓存：键 = (src_mac, link_session_id, tx_nonce) */
    bool confirm_cache_valid;
    uint8_t confirm_cache_mac[AGENT_PROTOCOL_MAC_SIZE];
    uint32_t confirm_cache_session;
    uint32_t confirm_cache_nonce;
    uint32_t confirm_cache_sequence;   /* 缓存包对应的 pair_confirm.sequence */
    uint8_t confirm_cache_result;
    uint32_t confirm_cache_generation;
    uint8_t confirm_ack_packet[AGENT_PROTOCOL_HEADER_SIZE + 12u];
    size_t confirm_ack_size;

    /* ---- 协议 V1.8 §6.9.3.1 CRC-R3 恢复状态 ----
     * safe_recovery：进入 SAFE_RECOVERY 安全恢复态后置位，**只能**由上位机经
     *   现有 CDC `PAIR` 命令显式重新配对授权后清除，不得自动清除。
     * journal_recovery_needed：journal 级 CRC 失败（全部字段不可信）时置位，
     *   用于 CDC `STATS` 输出 `JOURNAL_RECOVERY_NEEDED=1`。
     * 两者均须经 CDC `STATS` 上报，**Release 构建同样输出**。 */
    bool safe_recovery;
    bool journal_recovery_needed;
    /* V1.8 S5B：PENDING 候选已成功落盘（pair_request 接受时）。
     * 掉电恢复时据此区分「有 PENDING 记忆」与「无 PENDING 记忆」。 */
    bool pending_persisted;
    /* ---- V1.8 §6.9.3.1（4）清除点③：T_PV_TTL 运行态计时 ----
     * 记录级 resp_* 已废止，J0 恢复上下文唯一来源是 journal.resp_ctx。
     * pv_armed：响应已发出（S5B/S6/S7 落盘）后为 true；pv_sent_at_ms 为
     * 起算时刻。rx_pair_tick() 在 now − pv_sent_at_ms ≥ RX_PAIR_T_PV_TTL_MS
     * 且 R12 未置位、J2/J4 未改写 journal 时产出 {CLEAR_JOURNAL, COMMIT}
     * 落盘（journal_clear_pending），role/t_uv 定时器不受影响。 */
    bool pv_armed;
    uint32_t pv_sent_at_ms;

    /* ---- 协议 V1.8 §6.9.1.6 bond_journal ----
     * journal 的职责：「掉电时判定 J0～J4 事务停在哪个步骤」+ 承载 J0 的
     * resp_ctx（V1.8 唯一的响应恢复上下文来源，记录级 resp_* 已废止）。
     * J1～J4 事务完成即清零；J0 例外——动作 E 后保持
     * txn_kind=J0 / txn_step=S7_REGISTERED + resp_ctx 不清零，直至三个
     * 清除点之一（① R12 置位；② J2/J4 intent 首写覆盖；③ T_PV_TTL 到期）。
     * 判定顺序按 §6.9.1.6 的固定优先级：P0(CRC) → P1(journal 中间态) →
     * P2(待删) → P3(PENDING 残留) → P4(稳定态) → P5(残留槽位)，先判先出。
     * 类型与 TX 侧共用，恢复算法复用 tx_bond_recover()。 */
    tx_bond_journal_t journal;
    /* 掉电恢复后需要执行的前滚动作，由 glue 在启动时消费。
     * 取值即 tx_crc_r_result_t；NONE 表示无需动作。 */
    uint8_t recovery_action;
    /* T_VERIFY_UNCONFIRMED = 8000 ms：ACTIVE_UNVERIFIED 的验证窗口。
     * 掉电恢复时一律以「恢复完成时刻」重新启动，不得沿用掉电前剩余时长。 */
    bool verify_timer_armed;
    uint32_t verify_deadline_ms;

    /* ---- T_TX_PURGE_DELAY 门控（J3 唯一落点，协议 §6.9.3.1 R12/T8） ----
     * 删除旧备份的唯一判据 = (新 Bond role ∈ {ACTIVE_UNVERIFIED, ACTIVE_VERIFIED})
     * AND (bond_verified == true) 且 now_ms − verified_at_ms ≥ 9000 ms。
     * verified_at_* 是运行时量，**不持久化**：重启后必须重新满足 bond_verified，
     * 因此「重启后立即删备份」在本设计下天然不可达（§6.9.1.6 行 9 的硬要求）。 */
    bool verified_at_valid;
    uint32_t verified_at_ms;
    bool purge_in_progress;      /* J3 计划已产出未结算，防止重复触发 */

    /* ---- §6.9.1.6 十六行掉电恢复表的判定结果 ----
     * recovery_row ∈ [1,16]，0 表示未命中任何行（无 Bond 现场）。
     * glue 只需按 rx_pair_recovery_ops() 产出的计划落盘，不得自行解释行号。 */
    uint8_t recovery_row;
    /* recovery_slot 指明本次恢复计划作用于哪个持久化槽位：
     *   0 = 不涉及槽位、1 = slot0（active）、2 = slot2（pending/backup）。
     * RX 只有两个槽，行 1/11/15 这类「删除某个记录」的判定必须显式指明槽位，
     * 否则 glue 无法区分该清 active 还是清 pending/backup。 */
    uint8_t recovery_slot;
    /* recovery_swapped：掉电前 active_gen 是否**已指向** journal.target_gen
     * （即 S4_POINTERS_SWAPPED 已落盘）。行 4–8 的前滚计划必须据此分流：
     *   false → 仍需交换指针（PROMOTE_ACTIVE+DEMOTE_ACTIVE / PROMOTE_BACKUP）；
     *   true  → 指针已交换，只做「清 journal + peer 指向 target + 起 T_VERIFY」，
     *           **绝不得再交换一次**（否则世代每次重启翻一次，永不收敛）。
     * 判定只能在 rx_pair_recover() 里做：CLEAR_JOURNAL 执行后 target_gen 已被
     * 清零，recovery_apply_slots() 再回头读 journal 就拿不到证据了。 */
    bool recovery_swapped;
    /* journal_clear_pending：有一个「已被放弃的事务」的 journal 中间态等待落盘清零。
     * drop_candidate()（窗口超时 / confirm 超时 / NVS 失败 / peer 失败）只标记，
     * **不当场清内存**：内存与 NVS 必须同步推进，否则又造出「内存说没有事务、
     * NVS 说事务停在 S5B」的分叉 —— 重启后 P1 照样命中，把已取消的配对前滚回来。
     * 真正的清零由 glue 取 rx_pair_journal_flush_ops() 的 {CLEAR_JOURNAL, COMMIT}
     * 计划落盘成功后，在 rx_pair_apply_ops_result() 里一次做完。 */
    bool journal_clear_pending;
    uint32_t record_crc_fail_count;

    /* ---- R4–R10：初始明文响应、候选 Peer 与候选清理 ----
     * peer_state 只表示已经由副作用计划确认的配置；接收 glue 仍须用
     * esp_now_get_peer() 核对实际配置，且不得把它包装成逐帧解密证明。 */
    rx_pair_peer_state_t peer_state;
    bool candidate_abs_armed;       /* R4 commit 成功起算，绝不刷新 */
    uint32_t candidate_abs_deadline_ms;
    bool candidate_rel_armed;       /* R7 匹配的成功发送完成事件起算 */
    uint32_t candidate_rel_deadline_ms;
    bool candidate_cleanup_pending; /* R5/R7/R8 失败、重试耗尽或 R10 到期 */
    /* 方案 B：t_R6 起保持 PEER_PLAIN 2000 ms，
     * 到期由 tick 回报 candidate_install_due，glue 再切 PEER_CANDIDATE。 */
    bool plain_window_armed;
    uint32_t plain_window_deadline_ms;
    bool candidate_install_pending;
    /* 已绑定换绑窗口的明文监听：POC-7 已证明 encrypt=true peer 会过滤同 MAC
     * 明文单播，因此开窗后必须在重绑 ACK 发出后把 peer 切到 PEER_PLAIN，
     * 否则首个明文 pair_request 永远进不了接收回调。active Bond 原样保留。 */
    bool window_plain_armed;
    uint32_t window_plain_deadline_ms;

    /* R12 已把运行时 role 提升为 ACTIVE_VERIFIED，但 slot0 尚未确认写回。
     * 该标志只驱动持久化计划，不持久化 bond_verified；成功前掉电仍按旧的
     * ACTIVE_UNVERIFIED 记录保守恢复并重新执行 8 s 验证窗。 */
    bool active_role_flush_pending;
} rx_pair_t;

/* 副作用计划的执行结果，由 glue 回报。 */
typedef struct {
    bool all_ok;
    rx_pair_op_t failed_op;   /* all_ok=false 时有效 */
    int error_code;           /* ESP-IDF 错误码，仅日志用 */
} rx_pair_op_result_t;

/* rx_pair_hooks_t 已前移至本文件头部（rx_pair_t 内嵌该类型）。 */

void rx_pair_init(rx_pair_t *pair, const rx_pair_hooks_t *hooks);

/*
 * 上电加载 Bond。slot0/slot2 两个记录由 NVS glue 提供，任一可为 NULL。
 * slot2 按持久化的 role 自动分流：PENDING → pair->pending，
 * ROLLBACK_BACKUP → pair->backup（原实现一律填 pending，使备份跨重启丢失）。
 * bond_verified / verified_at_* 一律重置（协议 §6.9.3：运行时标志，重启重置），
 * 因此 T_TX_PURGE_DELAY 必须重新起算，「重启后立即删备份」不可达。
 * 未绑定时自动开启常开配对窗口；已绑定时不开窗。
 */
void rx_pair_load_bond(rx_pair_t *pair,
                       const rx_pair_bond_t *slot0_or_null,
                       const rx_pair_bond_t *slot2_or_null);

bool rx_pair_is_bonded(const rx_pair_t *pair);
bool rx_pair_window_is_open(const rx_pair_t *pair);
const uint8_t *rx_pair_active_mac(const rx_pair_t *pair);
const uint8_t *rx_pair_active_lmk(const rx_pair_t *pair);
uint32_t rx_pair_bond_generation(const rx_pair_t *pair);

/*
 * ESPNOW_DEL_PEER / ESPNOW_ADD_PEER 的目标记录（协议 §6.9.1 ③④、§6.9.1.6 各行）。
 *
 * glue **必须**用本函数取 MAC/LMK，不得自行读 s_pair.active：
 * rx_pair_apply_ops_result() 在整个计划执行完之后才在内存里提升 active / 降级
 * backup，所以跑 peer 操作时槽位仍是旧布局，自行推断会选错世代 ——
 * 换钥期会注册旧代 LMK（新 Bond 永远收不到包），行 8 回滚会注册新代 LMK
 * （违反「peer 切回旧代」）。返回 NULL 表示 peer = PEER_NONE，不得注册。
 */
const rx_pair_bond_t *rx_pair_peer_target(const rx_pair_t *pair);
/* 清理计划的 DEL 目标是候选 MAC，而 ADD 目标是 pending_prev_gen 对应的旧
 * active；其余计划沿用 rx_pair_peer_target()。glue 必须按当前 op 调用本接口。 */
const rx_pair_bond_t *rx_pair_peer_target_for_op(const rx_pair_t *pair,
                                                 rx_pair_op_t op);

/* R5：R4 已成功落盘后，显式产出 DEL_PEER → ADD_PLAIN_PEER。
 * 已处于 PEER_PLAIN 时返回 true 且 op_count=0；PEER_CANDIDATE 下返回 false
 * （方案 B 已删除 R9 的候选态明文回放）。 */
bool rx_pair_prepare_plain_peer(rx_pair_t *pair,
                                rx_pair_op_t *ops, size_t *op_count);

/* R7（方案 B）：仅由 rx_link 在匹配的成功 PAIR_RESPONSE 完成事件后调用。
 * t_resp_ms 为 t_resp_1/t_resp_k（发送完成回调时间戳）。本函数不立即切 peer：
 * 它刷新相对候选窗口（自 t_resp_k 起 10500 ms，受 t_abs 封顶），并在首个成功
 * 回调时开启 T_PAIR_PLAIN_WINDOW(2000 ms) 明文响应窗口，保持 PEER_PLAIN 供
 * pair_request 明文重发回放；窗口到期由 rx_pair_tick 回报 candidate_install_due，
 * glue 再调用 rx_pair_install_candidate() 切 PEER_CANDIDATE。 */
bool rx_pair_note_response_sent(rx_pair_t *pair, uint32_t t_resp_ms,
                                rx_pair_op_t *ops, size_t *op_count);

/* R7：方案 B 明文窗口到期后由 glue 调用。done_ms 为切换时刻；
 * 本函数只产出 DEL_PEER → ADD_PEER(候选 LMK)，实际进入 PEER_CANDIDATE
 * 要等 glue 回报整个计划成功。 */
bool rx_pair_install_candidate(rx_pair_t *pair, uint32_t done_ms,
                               rx_pair_op_t *ops, size_t *op_count);

/* R7 重试耗尽 / R10 到期 / R5、R7、R8 失败：请求统一清理。
 * 真正的两阶段 PENDING 删除与 Peer 回退由 rx_pair_candidate_cleanup_ops()
 * 产出，glue 执行成功后本模块才丢弃内存候选。 */
void rx_pair_request_candidate_cleanup(rx_pair_t *pair);
bool rx_pair_candidate_cleanup_ops(rx_pair_t *pair,
                                   rx_pair_op_t *ops, size_t *op_count);

/* CDC `PAIR` 命令或合法 rebind_request 触发：已绑定时开 60 s 窗口。 */
/* SAFE_RECOVERY 的显式重新配对授权：清除 safe_recovery 并开 60 s 窗口。
 * 这是协议 V1.8 §6.9.3.1 规定的唯一退出路径。 */
void rx_pair_authorize_repair(rx_pair_t *pair);

/* ---- bond_journal 操作（协议 §6.9.1.6 / §6.9.3.1） ----
 * 三个函数都只更新内存里的 journal 并产出「写 journal 到 NVS」的副作用，
 * 真正的落盘由 glue 执行（glue 的 NVS_COMMIT 总是先写 journal blob 再 commit，
 * 所以 journal 的内存修改会随计划里紧随的 COMMIT 一起落盘）。
 * journal 的 CRC 在每次修改后重算。
 * J1～J4 事务完成时 journal 清零；J0 动作 E 后**不清零**，保留
 * txn_kind=J0 / S7_REGISTERED + resp_ctx 至三个清除点（§6.9.3.1（4））。 */
void rx_pair_journal_begin(rx_pair_t *pair, tx_txn_kind_t kind,
                           uint32_t target_gen, uint32_t source_gen);
void rx_pair_journal_advance(rx_pair_t *pair, tx_txn_step_t step);
void rx_pair_journal_clear(rx_pair_t *pair);

/*
 * V1.8 §6.9.1.8(4) 动作 A0（I9 发送武装不变量）：
 * 把 link_ack(ACCEPT) 的恢复上下文五元组写入 journal.resp_ctx 并推进
 * txn_step=S5B_RESP_ARMED——两者是**同一次内存修改**，由调用方计划里紧随的
 * NVS_COMMIT 一次落盘。落盘成功之前**不得**调用 esp_now_send()。
 * 同时武装 T_PV_TTL（清除点③，pv_armed/pv_sent_at_ms）。
 * 仅允许在 txn_kind=J0 且当前 step==S5_DONE 时调用，否则返回 false。
 */
bool rx_pair_journal_arm_resp(rx_pair_t *pair, const tx_resp_ctx_t *ctx);

/*
 * J0 事务是否处于「响应已武装且未完成清除」状态（step ∈ {S5B,S6,S7}）。
 * 供 rx_link 判定掉电恢复行 5 的幂等重发窗口与 SGL 沿用判定。
 */
bool rx_pair_journal_resp_armed(const rx_pair_t *pair);
/* 只读访问 journal.resp_ctx；未武装时返回 NULL。 */
const tx_resp_ctx_t *rx_pair_journal_resp_ctx(const rx_pair_t *pair);

/* ---- 记录级 CRC（协议 §6.9.1.6 P0 行 1/行 2 的判定前提） ----
 * rx_pair_bond_record_crc() 覆盖除 record_crc 之外的全部字节；
 * rx_pair_bond_seal() 就地重算并写回 record_crc，glue 在每次 nvs_set_blob()
 * 之前必须调用；rx_pair_bond_crc_ok() 供 glue 读回后校验。
 * 三者与 resp_crc 使用同一 CRC-16/CCITT-FALSE 算法。 */
uint16_t rx_pair_bond_record_crc(const rx_pair_bond_t *record);
void rx_pair_bond_seal(rx_pair_bond_t *record);
bool rx_pair_bond_crc_ok(const rx_pair_bond_t *record);

/*
 * 掉电恢复入口：按协议 §6.9.1.6 的固定优先级
 *   P0(CRC 行 1–3) → P1(journal 中间态 行 4–10) → P2(待删 行 11) →
 *   P3(PENDING 残留 行 12–13) → P4(稳定态 行 14/16) → P5(残留槽位 行 15)
 * 先判先出，一行命中即返回。本函数**只更新内存态**（指针、role、erase_state、
 * 窗口、定时器、journal），不产生任何 NVS/peer 副作用；落盘计划由
 * rx_pair_recovery_ops() 产出，判定依据是 pair->recovery_row。
 *
 * 行 3（journal CRC 损坏）一律转 §CRC-R：全部字段不可信、不得读取任何字段，
 * 复用 tx_bond_recover() 的 R0→R1→R2→R3，返回值即其结果。
 */
tx_crc_r_result_t rx_pair_recover(rx_pair_t *pair);

/*
 * 取 rx_pair_recover() 判定结果对应的落盘计划。返回 false 表示该行无需副作用
 * （例如行 14 只切 peer、行 16 只恢复 session）。ops 为 NULL 时只回报是否需要。
 */
bool rx_pair_recovery_ops(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count);

/*
 * J4 DISCARD_ACTIVE（协议 §6.9.3.2）：T_VERIFY_UNCONFIRMED 到期且
 * bond_verified 仍为 false 时的唯一动作。
 * 丢弃 active_gen 指向的 ACTIVE_UNVERIFIED 记录（DELETE_PENDING → ERASED →
 * 回收槽位）、active_gen ← 0、esp_now_del_peer()、peer = PEER_NONE、
 * bond_verified = false、pairing_window = OPEN、pair_advertise 常开。
 * **backup_gen 全程保持 0，不得改写（I6/I8）**。
 * 由 glue 在 rx_pair_tick() 回报 verify_expired 后调用。
 */
bool rx_pair_discard_active(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count);

/*
 * J2 ROLLBACK_SWAP（协议 §6.9.1.1 R11 / §6.9.3.2）：T_VERIFY_UNCONFIRMED
 * 到期且 bond_verified 仍为 false、且 backup_gen != 0（pair->backup.valid）
 * 时的唯一动作。当前未验证 active（新代）降级并删除，旧备份（旧代）重新提升
 * 为 ACTIVE_UNVERIFIED；backup_gen ← 0（I6 第二处）、journal 清零、peer 切到
 * active_gen 指向的世代（旧代）、回 PAIR_CLOSED、bond_verified 保持 false。
 * backup_gen == 0 时本函数返回 false，由 glue 改走 rx_pair_discard_active()
 * （J4），二者按 backup_gen 唯一二选一（J2/J4 互斥）。
 */
bool rx_pair_rollback_swap(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count);

/*
 * J3 PURGE_BACKUP 的时间门控（协议 §6.9.3.1 R12/T8）。
 * 判据：新 Bond role ∈ {ACTIVE_UNVERIFIED, ACTIVE_VERIFIED} 且
 * bond_verified == true 且 now_ms − verified_at_ms ≥ T_TX_PURGE_DELAY。
 * 返回 false 时把原因写入 *blocked_reason（"no_backup"/"not_verified"/
 * "purge_delay"/"in_progress"）。窗口内必须同时保留新旧两代 LMK 上下文。
 */
bool rx_pair_purge_allowed(const rx_pair_t *pair, const char **blocked_reason);

/* J3 两阶段删除计划：MARK_DELETE_PENDING → COMMIT → RECYCLE_SLOT2 → COMMIT。
 * 第 1 步可逆、第 2 步不可逆；① 之后 ② 之前掉电，重启按行 11 幂等续作。 */
bool rx_pair_purge_backup(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count);

/*
 * 被放弃事务的 journal 清零计划：CLEAR_JOURNAL → COMMIT（两步，紧贴落盘）。
 * 只有 journal_clear_pending 为真时才产出；无待清项返回 false。
 *
 * 存在意义：drop_candidate() 是运行时放弃配对（窗口超时 / confirm 超时 /
 * NVS 失败 / peer 失败）的唯一收口，它必须让「事务已取消」这件事**落到 NVS**，
 * 否则下次重启会按残留的 journal 中间态把一个已经取消的事务前滚成 active Bond。
 */
bool rx_pair_journal_flush_ops(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count);

void rx_pair_open_window(rx_pair_t *pair, bool forever);
void rx_pair_close_window(rx_pair_t *pair);

/* 已绑定换绑窗口的明文监听（方案 B 前置条件）：
 * 开窗后等待 delay_ms（让加密 REBIND_REQUEST 的 ACK 先发出），再把 peer 从
 * PEER_ACTIVE 切到 PEER_PLAIN，使同 MAC TX 的首个明文 pair_request 能进入
 * 接收回调；active Bond 与旧代 LMK 不变。窗口关闭且无候选事务时，由
 * rx_pair_restore_active_peer_ops() 切回 PEER_ACTIVE。 */
void rx_pair_arm_window_plain_peer(rx_pair_t *pair, uint32_t now_ms, uint32_t delay_ms);
bool rx_pair_window_plain_peer_ops(rx_pair_t *pair, uint32_t now_ms,
                                   rx_pair_op_t *ops, size_t *op_count);
bool rx_pair_restore_active_peer_ops(rx_pair_t *pair,
                                     rx_pair_op_t *ops, size_t *op_count);
/* peer 当前为 PEER_PLAIN（换绑窗口或配对事务中）时，禁止发送加密业务/status。 */
bool rx_pair_plain_peer_active(const rx_pair_t *pair);

/*
 * 周期驱动：推进窗口超时、冷却、transaction 缓存过期、T_VERIFY_UNCONFIRMED
 * 与 T_TX_PURGE_DELAY 两个定时器，并告知调用方是否需要广播一帧 pair_advertise。
 *
 * verify_expired：T_VERIFY_UNCONFIRMED 到期且 bond_verified 仍为 false。
 *   glue 必须随即按 backup_gen 二选一：backup_gen != 0 调
 *   rx_pair_rollback_swap() 取 J2 计划；backup_gen == 0 调
 *   rx_pair_discard_active() 取 J4 计划并执行 —— 本模块只判定到期，不自行
 *   改动 active/backup 槽（副作用一律走计划）。
 * purge_backup_due：T_TX_PURGE_DELAY 到期且 J3 判据齐备。
 *   glue 必须随即调用 rx_pair_purge_backup() 取两阶段删除计划并执行。
 * active_role_flush_due：R12 后的 ACTIVE_VERIFIED 角色等待写回 slot0。
 *   glue 必须调用 rx_pair_active_role_flush_ops() 取 {WRITE_ACTIVE, COMMIT}
 *   计划并执行；该计划独立于 journal 清零，失败保留下一轮重试依据。
 * journal_flush_due：有被放弃事务的 journal 中间态等待落盘清零。
 *   glue 必须随即调用 rx_pair_journal_flush_ops() 取 {CLEAR_JOURNAL, COMMIT}
 *   计划并执行；J4/J3 与 active 角色写回优先。
 */
typedef struct {
    bool send_advertise;
    bool window_closed;
    bool verify_expired;
    bool purge_backup_due;
    bool journal_flush_due;
    bool candidate_cleanup_due;    /* 必须执行两阶段 PENDING 删除并回退 Peer */
    bool candidate_install_due;    /* 方案 B：明文响应窗口到期，切 PEER_CANDIDATE */
    bool active_role_flush_due;
} rx_pair_tick_result_t;

rx_pair_tick_result_t rx_pair_tick(rx_pair_t *pair);

/*
 * 处理 pair_request（未加密单播，flags=0x0003）。
 * out_packet 为完整空口包（含 18 B 公共头），按协议 §4.3 填写
 * session/sequence/ack/flags。返回 true 表示需要发送 out_packet。
 *
 * V1.8 修正（§6.9.1.9 S5B / PVL）：原签名无 ops 出参，导致新 transaction 的
 * PENDING 候选**只驻留内存**、在发 ACCEPT 响应之前不落盘。一旦此时掉电，
 * RX 没有 PENDING 记忆而 TX 已进入 J1 事务，双端 Bond 状态必然分叉。
 * 现增加 ops/op_count：新 transaction 被接受时产出
 * NVS_WRITE_PENDING → NVS_COMMIT，**调用方必须先执行该计划、
 * 回报成功后再发送 pair_response(ACCEPT)**；计划执行失败时不得发 ACCEPT。
 */
bool rx_pair_handle_pair_request(rx_pair_t *pair,
                                 const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                 const agent_packet_header_t *header,
                                 const agent_pair_request_payload_t *payload,
                                 uint8_t *out_packet,
                                 size_t out_capacity,
                                 size_t *out_size,
                                 rx_pair_op_t *ops,
                                 size_t *op_count);

/*
 * 处理 pair_confirm（配对流程中唯一加密包，flags=0x0003）。
 * 幂等键为负载 (link_session_id, tx_nonce)。
 * 返回 true 表示需要发送 out_packet（ack）；ops 为待执行副作用计划。
 */
bool rx_pair_handle_pair_confirm(rx_pair_t *pair,
                                 const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                 const agent_packet_header_t *header,
                                 const agent_pair_confirm_payload_t *payload,
                                 uint8_t *out_packet,
                                 size_t out_capacity,
                                 size_t *out_size,
                                 rx_pair_op_t *ops,
                                 size_t *op_count);

/* ---- V1.8 §6.9.1.8 PVL/J0：前提交候选建链事务 ----
 * 由 rx_link 在收到「role=PENDING 候选 + 来源 MAC + 候选 LMK 解密成功 +
 * 世代 == gen_candidate + link_session_id == 0」的 link_request 时驱动。
 * tx_nonce 不参与识别（V1.7 正式定义）。 */
/* PVL 识别条件①③④（②由 rx_link 依据「candidate peer 解密成功」判定）。 */
bool rx_pair_pvl_match(const rx_pair_t *pair,
                       const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                       uint32_t gen_candidate);
/* SGL 识别条件①③（②④由 rx_link 判定：peer∈{CANDIDATE,ACTIVE}、session==0）。 */
bool rx_pair_sgl_match(const rx_pair_t *pair,
                       const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                       uint32_t gen_active);
/*
 * J0 事务开始（S1 intent → S5_DONE）：产出 pending→active /
 * old active→rollback_backup 的槽位迁移计划。与 J1 同构，但：
 *   - 不写 PENDING（已在 pair_request 阶段落盘，pending_persisted=true）；
 *   - **不清零 journal**（J0 要保留至三个清除点）。
 * 首步 COMMIT 落实 journal intent（I7），末步 COMMIT 原子落盘槽位迁移。
 * apply 回报全部成功后，journal 内存推进到 S5_DONE，等待动作 A0。
 */
bool rx_pair_pvl_begin(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count);
/*
 * 动作 A0：把 resp_ctx 五元组与 S5B_RESP_ARMED 同一次内存写入，并产出
 * 一步 COMMIT 计划落盘（I9：落盘返回成功后调用方才允许 esp_now_send）。
 * 仅允许 J0/S5_DONE，重复调用拒绝。
 */
bool rx_pair_pvl_arm_resp(rx_pair_t *pair, const tx_resp_ctx_t *ctx,
                          rx_pair_op_t *ops, size_t *op_count);
/* 动作 C：esp_now_send() 返回 ESP_OK（成功入队）→ 置 S6_RESP_SENT 并产出落盘计划；
 * 去重键两把由 rx_link 在同一次调用内登记（V1.8 统一口径：只在动作 C 登记）。 */
bool rx_pair_pvl_note_enqueued(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count);
/* 动作 D：发送完成回调（无论成功失败）→ 置 S7_REGISTERED 并产出落盘计划。
 * 回调只投递事件，journal 写入由 rx_link 单任务串行调用本函数完成。 */
bool rx_pair_pvl_note_sent(rx_pair_t *pair, rx_pair_op_t *ops, size_t *op_count);

/* glue 执行完计划后回报；失败时本模块回滚（不触碰 peer 若失败发生在 COMMIT 之前）。 */
void rx_pair_apply_ops_result(rx_pair_t *pair, const rx_pair_op_result_t *result);

/*
 * 处理 rebind_request（走通用 64 项窗口，本模块只判定是否允许开窗）。
 * 返回 true 表示已开窗，调用方需回 ack(ACCEPT)。
 */
bool rx_pair_handle_rebind_request(rx_pair_t *pair,
                                   const uint8_t src_mac[AGENT_PROTOCOL_MAC_SIZE],
                                   const agent_rebind_request_payload_t *payload,
                                   uint8_t *result_out);

/*
 * bond_verified 判据推进：新 Bond 已 active，且 RX 收到同 Bond、同业务
 * session 的首个合法 TX 业务包。由 rx_link 在加密、MAC、session 与负载门禁
 * 全部通过后调用；link_request/link_ack 与 pair 家族本身不构成 R12。
 *
 * 本函数只更新运行时状态并标记 active 角色待写回，不直接执行 NVS。
 * ACTIVE_VERIFIED 由后续 active_role_flush_due 计划持久化；bond_verified
 * 仍为运行时标志，重启必须清零。删除备份不在此处当场产出。原实现一置位
 * 就立刻两阶段删备份，直接违反 §6.9.3.1 的
 * T_TX_PURGE_DELAY ≥ T_VERIFY_UNCONFIRMED + D_RB 硬不等式（备份必须至少再保留
 * 9 s，期间同时接受新旧两代合法包），也使「重启后不得立即删备份」失效。
 * 删除计划改由 rx_pair_tick() 到期回报 purge_backup_due、再经
 * rx_pair_purge_backup() 产出。
 */
bool rx_pair_notify_link_verified(rx_pair_t *pair, uint32_t generation);

/* R12 后的 ACTIVE_VERIFIED 角色写回计划：WRITE_ACTIVE → COMMIT。
 * 仅 active_role_flush_pending 为真且当前 active 仍为 ACTIVE_VERIFIED 时产出。
 * glue 必须原样封存当前 active；rx_pair_bond_seal() 会在持久化副本中清除
 * bond_verified，但保留 role。失败结算后 pending 保持为真，供下一 tick 重试。 */
bool rx_pair_active_role_flush_ops(rx_pair_t *pair,
                                   rx_pair_op_t *ops, size_t *op_count);

uint16_t rx_pair_last_error(const rx_pair_t *pair);

#ifdef __cplusplus
}
#endif

#endif
