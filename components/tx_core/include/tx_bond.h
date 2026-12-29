#ifndef TX_BOND_H
#define TX_BOND_H

#include "tx_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TX-BOND：Bond journal 与 Bond 记录存储（协议 §6.9.1 / §6.9.3，详设 §16.13）。
 *
 * 纯 C，不含任何 ESP-IDF 头。NVS 读写与 esp_now peer 操作属副作用，
 * 本模块只产出有序 tx_op_plan_t，由 glue 执行后用 tx_op_result_t 回报。
 *
 * 关键口径：
 *   - 记录级 CRC 失败 = 「不可信」≠「不存在」：槽位占用但内容未知，
 *     禁止复用、禁止擦除、禁止改写。
 *   - journal 级 CRC 失败：全部字段不可信、不得读取其任何字段，
 *     置 journal_recovery_needed = true。
 *   - 唯一可用的记录级硬证据是 erase_state == DELETE_PENDING。
 *   - ACTIVE_UNVERIFIED 单独、ACTIVE_* + ROLLBACK_BACKUP(KEEP) 单独，
 *     都不得作为「事务未完成」的证据。
 *   - 判定不出唯一事务时一律进入 SAFE_RECOVERY，禁止猜测。
 *   - bond_verified 是运行时标志，重启一律重置 false。
 *   - I6：只有三处允许改写 backup_gen —— J0/J1 的 S4、J2 的 S4、J3 的 S3。
 *   - I7：BACKUP_KEEP → DEL_PENDING 必须先写 journal step=S1_TARGET_WRITTEN，
 *     再置 erase_state → DELETE_PENDING，本步即不可逆点。
 *   - I8：active_gen 只允许三处改写 —— J2 的 S4、J4 的 S4、配对提交路径。
 *     J3 不改写 active_gen。
 *   - 动作 E「清零 journal」：J1/J2/J3/J4 完成即整条归零；J0 完成（S7）
 *     **必须保留 txn_kind=J0 / step=S7 / resp_ctx**，直至三个清除点
 *     （① R12 置位；② 新事务 intent 首写覆盖；③ T_PV_TTL 到期）先命中先清
 *     （协议 V1.8 §6.9.1.6 行 4/5、§6.9.3.1（4））。
 *   - V1.8 权威文档已废止记录级 resp_*：恢复证据一律来自 journal 的
 *     resp_ctx（纳入 journal_crc 覆盖范围），Bond 记录不再携带 resp_* 字段。
 */

#define TX_BOND_SLOTS 2u
#define TX_BOND_CRC_SEED 0xFFFFu

/* §CRC-R 唯一恢复算法的判定结果，编号对应协议 §6.9.3.1（6）的八行硬证据表。
 * 协议强制：R0 → R1 → R2 → R3 是唯一恢复路径，有限、互斥、完备；
 * 禁止另设第二套 journal CRC 恢复逻辑，禁止任何启发式猜测。 */
typedef enum {
    TX_CRC_R_OK = 0,          /* journal 与记录均可信，无需恢复动作 */
    TX_CRC_R_J3_RESUME,       /* R2 序 1：J3 PURGE_BACKUP 中断，前滚至 S4 后完成擦除 */
    TX_CRC_R_J2_RESUME,       /* R2 序 2：J2 ROLLBACK_SWAP 中断，前滚至 S5_DONE */
    TX_CRC_R_J4_RESUME,       /* R2 序 3：J4 DISCARD_ACTIVE 中断，前滚至 S5_DONE */
    TX_CRC_R_CONFLICT,        /* R2 序 4：≥ 2 条 DELETE_PENDING，证据矛盾 */
    TX_CRC_R_ST6,             /* R2 序 5：命中 ST-6 但不满足序 1 的指针条件 */
    TX_CRC_R_AMBIGUOUS,       /* R2 序 6：IN_TXN + KEEP，不可唯一判定 */
    TX_CRC_R_STABLE_CONVERGE, /* R2 序 7：命中 ST-0～ST-5 中恰好一个，稳定态收敛 */
    TX_CRC_R_SAFE_RECOVERY,   /* R2 序 8 / CRC-R3：SAFE_RECOVERY 安全恢复态 */
    /*
     * V1.8 §6.9.1.6 第 3 行 / §6.9.3 规则 3 重写：journal_crc 损坏不再
     * 「视同 NONE 后重入分支表」，也不委托 CRC-R2 推断事务——journal 字段
     * 一律不可读，只能按**记录自身字段**收敛为下列四个确定分支之一
     * （先判先出，绝不重建、绝不前滚任何事务）。①② 同时置持久化标志
     * journal_recovery_needed = true，由上位机经 CDC 查询后提示重新配对。
     */
    TX_CRC_R_R0_POINTER_ROLLBACK, /* R0①：指针违反 I1–I4 且存在可用 ROLLBACK_BACKUP → 等同第 2 行「有备份回滚」 */
    TX_CRC_R_R0_POINTER_UNBIND,   /* R0①：指针违反 I1–I4 且无可用备份 → 等同第 2 行「回未绑定态」 */
    TX_CRC_R_R0_STABLE_UNVER,     /* R0②：指针完好且存在 ACTIVE_UNVERIFIED → 按第 14 行 P4 稳定态收敛（journal 清零） */
    TX_CRC_R_R0_PENDING_ONLY,     /* R0③：无 active、仅 PENDING 残留 → 按第 12–13 行丢弃 PENDING */
    TX_CRC_R_R0_CLEARED_RESCAN,   /* R0④：以上均不命中 → journal 清零，调用方按 P2–P5 继续判定 */
} tx_crc_r_result_t;

/* 合法稳定态白名单 ST-0 ～ ST-6（协议 §6.9.3.1（5），逐字对齐）。
 * 注意：协议白名单里**不存在** CANDIDATE 稳定态；此前实现的编号与协议不符，
 * 已按协议 L1834–L1840 重排，不得再改回。 */
typedef enum {
    TX_ST_NONE = -1,          /* 不在白名单内：交 CRC-R2 证据表判定 */
    TX_ST_0_EMPTY = 0,        /* 无任何 Bond 记录：未绑定 */
    TX_ST_1_PENDING,          /* 恰一条 PENDING(KEEP)：换绑中、候选尚未提交 */
    TX_ST_2_ACTIVE_UNVER_ONLY,/* 恰一条 ACTIVE_UNVERIFIED、无 BACKUP：首次配对已提交未验证 */
    TX_ST_3_UNVER_WITH_BACKUP,/* ACTIVE_UNVERIFIED + ROLLBACK_BACKUP(均 KEEP)：换绑已提交未验证 */
    TX_ST_4_VER_WITH_BACKUP,  /* ACTIVE_VERIFIED + ROLLBACK_BACKUP(KEEP)：已验证、旧备份待删 */
    TX_ST_5_ACTIVE_VER_ONLY,  /* 恰一条 ACTIVE_VERIFIED：已验证、无备份 */
    TX_ST_6_DEL_PENDING,      /* 一条 ROLLBACK_BACKUP + DELETE_PENDING：擦除进行到一半 */
} tx_stable_state_t;

typedef struct {
    bool present;              /* 槽位是否被占用 */
    bool crc_valid;            /* 记录级 CRC 是否可信 */
    tx_bond_role_t role;
    tx_erase_state_t erase_state;
    uint32_t generation;
    uint8_t mac[AGENT_PROTOCOL_MAC_SIZE];
    uint8_t lmk[AGENT_PROTOCOL_LMK_SIZE];
    uint32_t link_session;     /* 该世代提交时下发的业务 session */
    uint32_t prev_gen;         /* pending_prev_gen：提交前的 active_gen，无则 0（I5） */
    uint16_t record_crc;
} tx_bond_record_t;

/*
 * V1.8 §6.9.3.1（1）新增：J0 响应的恢复上下文（resp_ctx）。
 * 仅 txn_kind=J0 且 txn_step >= S5B_RESP_ARMED 时有效；其余事务恒为 0。
 * 动作 A0 与 S5B_RESP_ARMED 同一次 nvs_commit() 写入；掉电恢复按它
 * 恢复业务 session 并按需幂等重发一次 link_ack(ACCEPT)。
 * 清除点唯一三处（§6.9.3.1（4））：① R12 置位；② J2/J4 intent 改写；
 * ③ T_PV_TTL（响应发出后 5 s）到期。先命中先清。
 * 实现细化：协议规定「响应负载可由 session+generation+sequence 确定性重建」，
 * 但 link_ack 负载还有 tx_nonce 回显字段（TX 侧 handle_link_ack 首查、
 * 不符即丢），恢复重发若无该值必然被 TX 判为陈旧响应，故「响应负载摘要」
 * 取 {session, sequence, gen, result, tx_nonce} 五元组（候选冻结稿的
 * 工程化收紧，空中字节布局零变更）。
 */
typedef struct {
    uint32_t link_session_id;  /* 动作 A0 生成的业务 session（非 0） */
    uint16_t sequence;         /* 被应答请求的公共头 sequence（ack 回显用） */
    uint32_t gen;              /* 应答时的 gen_active */
    uint8_t result;            /* AGENT_RESULT_ACCEPT（响应载荷可确定性重建） */
    uint32_t tx_nonce;         /* 回显给 TX 的请求 nonce（重发必需） */
} tx_resp_ctx_t;

typedef struct {
    bool crc_valid;            /* journal 级 CRC 是否可信 */
    tx_txn_kind_t txn_kind;
    tx_txn_step_t txn_step;
    uint32_t target_gen;
    uint32_t source_gen;
    tx_resp_ctx_t resp_ctx;    /* V1.8 新增：纳入 journal CRC 覆盖范围 */
    uint16_t journal_crc;
} tx_bond_journal_t;

typedef struct {
    tx_bond_record_t slots[TX_BOND_SLOTS];
    tx_bond_journal_t journal;
    bool txn_phase_in;         /* false = IDLE，true = IN_TXN */
    uint32_t active_gen;
    uint32_t backup_gen;
    uint32_t gen_candidate;
    bool bond_verified;        /* 运行时标志，重启一律重置 false */
    bool safe_recovery;
    bool journal_recovery_needed;
    /* 世代分叉证据：出现后 purge 门控永久关闭，必须回退旧代、不得执行 J3。 */
    bool generation_diverged;
    bool pairing_window_open;
    uint32_t pairing_window_deadline_ms;
    uint16_t last_error;       /* agent_air_error_t */

    /* 本地持久化的 C_pc（T3 写入 pair_response.channel） */
    uint8_t channel_pc;

    /* T_TX_PURGE_DELAY 门控：bond_verified 置位的时刻 */
    bool verified_at_valid;
    uint32_t verified_at_ms;

    /* 统计 */
    uint32_t record_crc_fail_count;
    uint32_t journal_crc_fail_count;
    uint32_t txn_begin_count;
    uint32_t txn_complete_count;
    uint32_t txn_abort_count;
    uint32_t rollback_count;
    uint32_t purge_count;
    uint32_t purge_blocked_count;
    uint32_t safe_recovery_count;

    tx_hooks_t hooks;
    uint32_t rng_state;
} tx_bond_t;

void tx_bond_init(tx_bond_t *bond, const tx_hooks_t *hooks);

/*
 * 由 glue 在 NVS 读取完成后回填原始槽位与 journal（含各自 CRC 字段）。
 * 本函数不访问 NVS，只负责：重算 CRC → 标 crc_valid → 执行 §CRC-R →
 * 归一化 active_gen/backup_gen → bond_verified 一律重置 false。
 * 返回 §CRC-R 的判定结果。
 */
tx_crc_r_result_t tx_bond_load(tx_bond_t *bond);

/* 单独执行 §CRC-R0 ～ CRC-R3（tx_bond_load 内部会调用）。 */
tx_crc_r_result_t tx_bond_recover(tx_bond_t *bond);

/* 识别当前处于哪个合法稳定态；不属于白名单时返回 TX_ST_NONE。 */
tx_stable_state_t tx_bond_stable_state(const tx_bond_t *bond);

/* 按世代查找记录；未找到返回 NULL。 */
const tx_bond_record_t *tx_bond_find(const tx_bond_t *bond, uint32_t generation);
tx_bond_record_t *tx_bond_find_mut(tx_bond_t *bond, uint32_t generation);
const tx_bond_record_t *tx_bond_active(const tx_bond_t *bond);

bool tx_bond_is_bonded(const tx_bond_t *bond);
uint32_t tx_bond_active_generation(const tx_bond_t *bond);
const uint8_t *tx_bond_active_mac(const tx_bond_t *bond);
const uint8_t *tx_bond_active_lmk(const tx_bond_t *bond);

/* ---------------- J0 ～ J4 事务驱动 ---------------- */

/*
 * 开启一个事务。plan 写入 S1 所需的 NVS 副作用。
 * 前置：txn_phase 必须为 IDLE，且 txn_kind 互斥（不得嵌套）。
 * J2 前置条件 backup_gen != 0；== 0 时返回 false，调用方必须改走 J4。
 * txn_step 起始值一律 TX_TXN_S1_TARGET_WRITTEN（废止 S0_IDLE 作为起始值）。
 */
bool tx_bond_txn_begin(tx_bond_t *bond,
                       tx_txn_kind_t kind,
                       uint32_t target_gen,
                       uint32_t source_gen,
                       tx_op_plan_t *plan);

/*
 * 推进事务到 next_step，并把该步所需的 NVS 副作用写入 plan。
 * 单调性：next_step 必须 > 当前 txn_step（枚举序 S1<S2<S3<S4<S5<S5B<S6<S7）。
 * 唯一例外说明：S5B_RESP_ARMED 位于 S5_DONE 与 S6_RESP_SENT 之间。
 * J3 只有 S1 ～ S4，掉电一律前滚至 S4。
 */
bool tx_bond_txn_advance(tx_bond_t *bond,
                         tx_txn_step_t next_step,
                         tx_op_plan_t *plan);

/*
 * 返回当前进行中事务的下一个应推进步骤；事务已到终态或空闲返回
 * TX_TXN_S0_IDLE。TX 运行时只驱动 J2/J3/J4（J0 由 RX 发起、J1 由
 * tx_bond_promote_candidate() 一次性完成），其他事务类型返回 S0_IDLE。
 */
tx_txn_step_t tx_bond_txn_next_step(const tx_bond_t *bond);

/* 事务中止：按 kind 逆序恢复易失态；已落盘的 NVS 副作用由调用方决定回滚计划。 */
void tx_bond_txn_abort(tx_bond_t *bond, tx_op_plan_t *plan);

/* glue 执行完 plan 后回报；失败时本模块回滚易失态并置 last_error。 */
void tx_bond_apply_op_result(tx_bond_t *bond, const tx_op_result_t *result);

/* ---------------- T3 配对提交路径 ---------------- */

/*
 * T3 NVS 先行：写 PENDING 记录（LMK + rx_mac + pending_link_session +
 * bond_generation = gen_candidate + pending_prev_gen + C_pc）。
 * plan 内容为 WRITE_PENDING → COMMIT。commit 失败时不得触碰 peer。
 */
bool tx_bond_write_pending(tx_bond_t *bond,
                           const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE],
                           const uint8_t lmk[AGENT_PROTOCOL_LMK_SIZE],
                           uint32_t pending_link_session,
                           uint32_t gen_candidate,
                           uint8_t channel_pc,
                           tx_op_plan_t *plan);

/*
 * 提升前废弃候选（非 journal 事务）。每次调用只推进一段可结算计划：
 *   PENDING(KEEP) → DELETE_PENDING + COMMIT；
 *   PENDING(DELETE_PENDING) → ERASED + 回收槽位 + COMMIT。
 * 不创建/改写 bond_journal，不改 active_gen/backup_gen；旧 active 保持原样。
 * 候选不存在或已 ERASED 时返回 true 且 plan 为空。其他角色或 CRC 不可信记录
 * 一律拒绝处理，避免把已提交 Bond 当成预提交候选误删。
 */
bool tx_bond_discard_pending(tx_bond_t *bond, uint32_t generation,
                             tx_op_plan_t *plan);

/*
 * T6：收到 ack(ACCEPT, bond_generation = 同代) 后把 PENDING 提升为
 * ACTIVE_UNVERIFIED，并按 J1 COMMIT_CANDIDATE 迁移指针。
 * 终态 S5_DONE。
 */
bool tx_bond_promote_candidate(tx_bond_t *bond, uint32_t generation,
                               tx_op_plan_t *plan);

/* ---------------- T8 / T9 / L4 回滚 ---------------- */

/*
 * 回滚：backup_gen != 0 → J2 ROLLBACK_SWAP；backup_gen == 0 → J4 DISCARD_ACTIVE。
 * 本函数负责分派并写入对应事务的 S1 计划。
 * 在 backup_gen == 0 时进入 J2 是非法的（协议 V1.8 明写）。
 * 返回实际选用的 txn_kind；调用失败返回 TX_TXN_NONE。
 */
tx_txn_kind_t tx_bond_rollback(tx_bond_t *bond, tx_op_plan_t *plan);

/* ---------------- R12 ----------------
 * V1.8 权威文档已废止记录级 resp_*（TX/RX 同口径）：J0 掉电恢复证据一律
 * 来自 journal 的 resp_ctx（tx_resp_ctx_t），Bond 记录不再携带 resp_* 字段，
 * 原 tx_bond_write_resp()/tx_bond_clear_resp() 随之删除。
 */

/*
 * bond_verified 置位（T8：校验 link_ack(ACCEPT) 且 bond_generation 等于本端新代）。
 * 同时记录 verified_at_ms，供 T_TX_PURGE_DELAY 门控使用。
 */
void tx_bond_set_verified(tx_bond_t *bond, uint32_t generation, uint32_t now_ms);

/* ---------------- T_TX_PURGE_DELAY 门控（J3 唯一落点） ---------------- */

/*
 * 删除旧备份的唯一判据：
 *   (新 Bond role ∈ {ACTIVE_UNVERIFIED, ACTIVE_VERIFIED}) AND (bond_verified == true)
 * 且 T_TX_PURGE_DELAY 已到期（now_ms − verified_at_ms ≥ 9000 ms）。
 * 硬不等式：T_TX_PURGE_DELAY ≥ T_VERIFY_UNCONFIRMED + D_RB。
 *
 * 返回 true 表示可以开始 J3；返回 false 时把原因写入 *blocked_reason。
 * 窗口内必须同时保留新代与旧代两套 LMK 上下文并同时接受两代合法包。
 */
bool tx_bond_purge_allowed(const tx_bond_t *bond, uint32_t now_ms,
                           uint32_t purge_delay_ms, const char **blocked_reason);

/*
 * 世代分叉证据：出现「新代业务包连续无响应 且 旧代可解密到 RX 响应」时，
 * 必须放弃新代、回退旧代、不得执行 J3。
 * 由 glue 在观察到该证据时调用，本函数把 purge 门控永久关闭并置回滚标记。
 */
void tx_bond_report_generation_divergence(tx_bond_t *bond);
bool tx_bond_generation_diverged(const tx_bond_t *bond);

/* ---------------- 配对窗口 ---------------- */

void tx_bond_open_pairing_window(tx_bond_t *bond, uint32_t now_ms,
                                 uint32_t window_ms);
void tx_bond_close_pairing_window(tx_bond_t *bond);
bool tx_bond_pairing_window_is_open(const tx_bond_t *bond, uint32_t now_ms);

uint16_t tx_bond_last_error(const tx_bond_t *bond);

/* 记录级 CRC 计算（供 glue 落盘与主机测试共用）。 */
uint16_t tx_bond_record_crc(const tx_bond_record_t *record);
uint16_t tx_bond_journal_crc(const tx_bond_journal_t *journal);

#ifdef __cplusplus
}
#endif

#endif /* TX_BOND_H */
