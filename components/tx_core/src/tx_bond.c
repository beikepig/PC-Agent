/*
 * TX-BOND 实现：Bond journal、Bond 记录存储与 §CRC-R 唯一恢复算法
 * （协议 V1.8 §6.9.1/§6.9.3，详设 V2.7 §16.13）。
 *
 * 纯 C，不含任何 ESP-IDF 头。NVS 读写与 esp_now peer 操作属副作用，
 * 本模块只产出有序 tx_op_plan_t，由 glue 执行后用 tx_op_result_t 回报。
 *
 * 不变量落实：
 *   I6：只有三处允许改写 backup_gen —— J0/J1 的 S4、J2 的 S4、J3 的 S3。
 *   I7：BACKUP_KEEP → DEL_PENDING 必须先写 journal step = S1_TARGET_WRITTEN，
 *       再置 erase_state → DELETE_PENDING，本步即不可逆点。
 *   I8：active_gen 只允许三处改写 —— J2 的 S4、J4 的 S4、配对提交路径；
 *       J3 不改写 active_gen。
 */

#include "tx_bond.h"

#include <string.h>

/* ---------------- CRC ---------------- */

uint16_t tx_bond_record_crc(const tx_bond_record_t *record)
{
    /* 对除 record_crc 自身以外的全部字段计算 CRC-16/CCITT。
     * 直接按内存布局取前缀：record_crc 是结构体最后一个字段。 */
    if (record == NULL) {
        return 0u;
    }
    return tx_crc16_ccitt((const uint8_t *)record,
                          offsetof(tx_bond_record_t, record_crc),
                          TX_BOND_CRC_SEED);
}

uint16_t tx_bond_journal_crc(const tx_bond_journal_t *journal)
{
    if (journal == NULL) {
        return 0u;
    }
    return tx_crc16_ccitt((const uint8_t *)journal,
                          offsetof(tx_bond_journal_t, journal_crc),
                          TX_BOND_CRC_SEED);
}

/*
 * 记录级 CRC 封装。**必须**先置 crc_valid = true 再计算 record_crc。
 *
 * crc_valid 是 tx_bond_record_t 的第二个字段，位于 record_crc 之前，因此
 * 它本身被记录级 CRC 覆盖。旧写法一律是「先算 CRC、后置 crc_valid = true」：
 * 新建槽位时 crc_valid 还是 memset 后的 false，算出的 CRC 覆盖的是 false，
 * 落盘的却是 true —— 重启后 tx_bond_load() 按落盘内容重算必然失配，于是
 * **每一条**记录都被判成「记录级 CRC 失败」，直接触发 §CRC-R1 → SAFE_RECOVERY，
 * 设备永久锁死在恢复态。这里统一封装，杜绝写入点各自拼顺序。
 */
static void bond_record_seal(tx_bond_record_t *record)
{
    if (record == NULL) {
        return;
    }
    record->crc_valid = true;
    record->record_crc = tx_bond_record_crc(record);
}

/*
 * 按世代定位槽位。tx_bond 的槽位分配是「首个空槽，或当前 CANDIDATE/PENDING 槽」，
 * 索引随记录生命周期变化，因此本模块与 glue **都不得**写死 slots[0]/slots[1]。
 * 这里刻意不要求 crc_valid：擦除路径要能处置 CRC 不可信的残留记录。
 */
static tx_bond_record_t *bond_slot_by_gen(tx_bond_t *bond, uint32_t generation)
{
    if (bond == NULL || generation == 0u) {
        return NULL;
    }
    for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
        if (bond->slots[i].present &&
            bond->slots[i].generation == generation) {
            return &bond->slots[i];
        }
    }
    return NULL;
}

/* ---------------- plan 辅助 ---------------- */

static void bond_plan_clear(tx_op_plan_t *plan)
{
    if (plan != NULL) {
        memset(plan, 0, sizeof(*plan));
    }
}

static tx_op_plan_entry_t *bond_plan_alloc(tx_op_plan_t *plan, tx_op_t op)
{
    if (plan == NULL || plan->count >= TX_MAX_OPS) {
        return NULL;
    }
    tx_op_plan_entry_t *entry = &plan->entries[plan->count];
    memset(entry, 0, sizeof(*entry));
    entry->op = op;
    plan->count++;
    return entry;
}

/* 把 journal 当前内容写进 plan，供 glue 落盘。 */
static bool bond_plan_journal(tx_bond_t *bond, tx_op_plan_t *plan)
{
    tx_op_plan_entry_t *entry = bond_plan_alloc(plan, TX_OP_NVS_WRITE_JOURNAL);
    if (entry == NULL) {
        return false;
    }
    entry->txn_kind = (uint8_t)bond->journal.txn_kind;
    entry->txn_step = (uint8_t)bond->journal.txn_step;
    entry->target_gen = bond->journal.target_gen;
    entry->source_gen = bond->journal.source_gen;
    return true;
}

/* ---------------- 查询 ---------------- */

const tx_bond_record_t *tx_bond_find(const tx_bond_t *bond, uint32_t generation)
{
    if (bond == NULL || generation == 0u) {
        return NULL;
    }
    for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
        if (bond->slots[i].present && bond->slots[i].crc_valid &&
            bond->slots[i].generation == generation) {
            return &bond->slots[i];
        }
    }
    return NULL;
}

tx_bond_record_t *tx_bond_find_mut(tx_bond_t *bond, uint32_t generation)
{
    if (bond == NULL || generation == 0u) {
        return NULL;
    }
    for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
        if (bond->slots[i].present && bond->slots[i].crc_valid &&
            bond->slots[i].generation == generation) {
            return &bond->slots[i];
        }
    }
    return NULL;
}

const tx_bond_record_t *tx_bond_active(const tx_bond_t *bond)
{
    if (bond == NULL) {
        return NULL;
    }
    return tx_bond_find(bond, bond->active_gen);
}

bool tx_bond_is_bonded(const tx_bond_t *bond)
{
    const tx_bond_record_t *active = tx_bond_active(bond);
    return active != NULL &&
           (active->role == TX_BOND_ROLE_ACTIVE_UNVERIFIED ||
            active->role == TX_BOND_ROLE_ACTIVE_VERIFIED);
}

uint32_t tx_bond_active_generation(const tx_bond_t *bond)
{
    if (bond == NULL) {
        return 0u;
    }
    return bond->active_gen;
}

const uint8_t *tx_bond_active_mac(const tx_bond_t *bond)
{
    const tx_bond_record_t *active = tx_bond_active(bond);
    return (active != NULL) ? active->mac : NULL;
}

const uint8_t *tx_bond_active_lmk(const tx_bond_t *bond)
{
    const tx_bond_record_t *active = tx_bond_active(bond);
    return (active != NULL) ? active->lmk : NULL;
}

/* ---------------- 稳定态识别 ---------------- */

/*
 * 合法稳定态白名单判定（协议 §6.9.3.1（5），ST-0～ST-6）。
 *
 * 强制口径：
 *   「role == ACTIVE_UNVERIFIED 单独、或 role ∈ {ACTIVE_UNVERIFIED,
 *   ACTIVE_VERIFIED} 且 erase_state == KEEP 单独，都不得作为『事务未完成』的
 *   证据——它们是 ST-2 / ST-3 / ST-4 / ST-5 四种合法稳定态。唯一可用的记录级
 *   硬证据是 erase_state == DELETE_PENDING。」
 *
 * 白名单里**没有** CANDIDATE 稳定态：出现 CANDIDATE 一律 TX_ST_NONE，
 * 交由 CRC-R2 的证据表判定，不得在此猜测。
 * 记录级 CRC 失败的记录「不可信 ≠ 不存在」：占槽位但内容未知，同样返回 NONE，
 * 由 CRC-R1 的记录级前置门直接拦截到 SAFE_RECOVERY。
 */
tx_stable_state_t tx_bond_stable_state(const tx_bond_t *bond)
{
    uint32_t present = 0u;
    uint32_t pending = 0u;
    uint32_t active_unver = 0u;
    uint32_t active_ver = 0u;
    uint32_t backup_keep = 0u;
    uint32_t backup_del = 0u;

    if (bond == NULL) {
        return TX_ST_NONE;
    }

    for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
        const tx_bond_record_t *r = &bond->slots[i];
        if (!r->present) {
            continue;
        }
        present++;
        if (!r->crc_valid) {
            /* 不可信记录：不参与任何稳定态判定。 */
            return TX_ST_NONE;
        }
        switch (r->role) {
        case TX_BOND_ROLE_PENDING:
            if (r->erase_state == TX_ERASE_KEEP) {
                pending++;
            }
            break;
        case TX_BOND_ROLE_ACTIVE_UNVERIFIED:
            if (r->erase_state == TX_ERASE_KEEP) {
                active_unver++;
            }
            break;
        case TX_BOND_ROLE_ACTIVE_VERIFIED:
            if (r->erase_state == TX_ERASE_KEEP) {
                active_ver++;
            }
            break;
        case TX_BOND_ROLE_ROLLBACK_BACKUP:
            if (r->erase_state == TX_ERASE_DELETE_PENDING) {
                backup_del++;
            } else if (r->erase_state == TX_ERASE_KEEP) {
                backup_keep++;
            }
            break;
        case TX_BOND_ROLE_CANDIDATE:
        case TX_BOND_ROLE_NONE:
        default:
            /* CANDIDATE / NONE 不属于任何合法稳定态。 */
            return TX_ST_NONE;
        }
    }

    /* ST-0：无任何 Bond 记录。 */
    if (present == 0u) {
        return TX_ST_0_EMPTY;
    }
    /* ST-6：一条 ROLLBACK_BACKUP + DELETE_PENDING（擦除进行到一半）。
     * 此时允许另有 active/无 active，归位由 CRC-R2 序 1 的指针条件细分。 */
    if (backup_del == 1u && pending == 0u && active_unver + active_ver <= 1u &&
        backup_keep == 0u) {
        return TX_ST_6_DEL_PENDING;
    }
    /* 其余含 DELETE_PENDING 的组合都不是白名单内的合法稳定态。 */
    if (backup_del != 0u) {
        return TX_ST_NONE;
    }

    if (present == 1u) {
        if (pending == 1u) {
            return TX_ST_1_PENDING;              /* 恰一条 PENDING(KEEP) */
        }
        if (active_unver == 1u) {
            return TX_ST_2_ACTIVE_UNVER_ONLY;    /* 首次配对已提交、未验证 */
        }
        if (active_ver == 1u) {
            return TX_ST_5_ACTIVE_VER_ONLY;      /* 已验证、无备份 */
        }
        return TX_ST_NONE;
    }

    if (present == 2u && backup_keep == 1u) {
        if (active_unver == 1u) {
            return TX_ST_3_UNVER_WITH_BACKUP;    /* 换绑已提交、未验证 */
        }
        if (active_ver == 1u) {
            return TX_ST_4_VER_WITH_BACKUP;      /* 已验证、旧备份待删 */
        }
    }
    return TX_ST_NONE;
}

/* ---------------- §CRC-R 唯一恢复算法 ---------------- */

/* 进入 SAFE_RECOVERY 的唯一动作序列（协议 §6.9.3.1 CRC-R3）。
 * 1. 置全局持久化标志 safe_recovery = 1（独立 NV 键，由 glue 单次 commit）；
 * 2. 不擦除、不改写、不复用任何 Bond 记录槽位与 journal 槽位（保留现场）；
 * 3. 停止一切配对、建链、Bond 事务与业务收发；peer 不切换；
 * 4. 经现有 CDC STATS 输出两行（Release 同样输出）；
 * 5. 唯一退出路径是上位机 CDC PAIR 的显式重新配对授权。
 * 注意「能上报 ≠ 恢复动作已正确」：两行输出只证明上报通道可用。 */
static tx_crc_r_result_t bond_enter_safe_recovery(tx_bond_t *bond)
{
    bond->safe_recovery = true;
    bond->safe_recovery_count++;
    bond->txn_phase_in = false; /* 不再推进任何事务，但保留 journal 现场 */
    return TX_CRC_R_SAFE_RECOVERY;
}

/*
 * CRC-R2 硬证据表：按序短路、命中即停，**只用 role / erase_state / 三个指针，
 * 不用 journal 字段**。禁止推断「最可能」的未完成事务。
 */
static tx_crc_r_result_t bond_crc_r2_evidence(tx_bond_t *bond)
{
    uint32_t unver_count = 0u;
    uint32_t backup_keep = 0u;
    uint32_t backup_del = 0u;
    uint32_t del_total = 0u;
    uint32_t unver_gen = 0u;
    bool in_txn_keep = false;

    for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
        const tx_bond_record_t *r = &bond->slots[i];
        if (!r->present) {
            continue;
        }
        if (r->erase_state == TX_ERASE_DELETE_PENDING) {
            del_total++;
        }
        if (r->role == TX_BOND_ROLE_ACTIVE_UNVERIFIED) {
            unver_count++;
            unver_gen = r->generation;
        }
        if (r->role == TX_BOND_ROLE_ROLLBACK_BACKUP) {
            if (r->erase_state == TX_ERASE_DELETE_PENDING) {
                backup_del++;
            } else if (r->erase_state == TX_ERASE_KEEP) {
                backup_keep++;
            }
        }
        /* R2 序 6：记录级 txn_phase 由本模块的 txn_phase_in 表达（IN_TXN）。 */
        if (bond->txn_phase_in && r->erase_state == TX_ERASE_KEEP) {
            in_txn_keep = true;
        }
    }

    /* 序 1：恰一条 ROLLBACK_BACKUP + DELETE_PENDING 且 backup_gen != 0
     * → J3 PURGE_BACKUP 中断，前滚至 S4（backup_gen ← 0）后完成擦除。 */
    if (backup_del == 1u && bond->backup_gen != 0u && del_total == 1u) {
        return TX_CRC_R_J3_RESUME;
    }
    /* 序 2：一条 ACTIVE_UNVERIFIED + 一条 ROLLBACK_BACKUP（均 KEEP）
     * 且 backup_gen != 0 → J2 ROLLBACK_SWAP 中断，前滚至 S5_DONE。 */
    if (unver_count == 1u && backup_keep == 1u && bond->backup_gen != 0u) {
        return TX_CRC_R_J2_RESUME;
    }
    /* 序 3：一条 ACTIVE_UNVERIFIED 且 backup_gen == 0 且 active_gen == 该记录世代
     * → J4 DISCARD_ACTIVE 中断，前滚至 S5_DONE（active_gen ← 0）。
     *
     * 文档歧义记录：该条件与合法稳定态 ST-2（恰一条 ACTIVE_UNVERIFIED）在字面上
     * 重叠，而序 3 又先于序 7 判定，会使 ST-2 几乎不可达。本实现按协议字面顺序
     * 执行（序 3 优先），此歧义已回写文档待澄清，不得自行改判。 */
    if (unver_count == 1u && bond->backup_gen == 0u && bond->active_gen == unver_gen) {
        return TX_CRC_R_J4_RESUME;
    }
    /* 序 4：≥ 2 条 DELETE_PENDING → 证据矛盾。 */
    if (del_total >= 2u) {
        return TX_CRC_R_CONFLICT;
    }
    /* 序 5：命中 ST-6 但不满足序 1 的指针条件 → 证据矛盾。 */
    if (backup_del == 1u && bond->backup_gen == 0u) {
        return TX_CRC_R_ST6;
    }
    /* 序 6：IN_TXN + KEEP → 不可唯一判定（J0～J4 都可能停在此状态）。 */
    if (in_txn_keep) {
        return TX_CRC_R_AMBIGUOUS;
    }
    /* 序 7：记录组合命中 ST-0～ST-5 中恰好一个 → 稳定态收敛。 */
    tx_stable_state_t stable = tx_bond_stable_state(bond);
    if (stable >= TX_ST_0_EMPTY && stable <= TX_ST_5_ACTIVE_VER_ONLY) {
        bond->journal_recovery_needed = false;
        return TX_CRC_R_STABLE_CONVERGE;
    }
    /* 序 8：其余一切情形 → SAFE_RECOVERY。 */
    return bond_enter_safe_recovery(bond);
}

/*
 * CRC-R0 有限可判定证据表（协议 V1.8 §6.9.1.6 第 3 行 / §6.9.3 规则 3）。
 *
 * journal_crc 损坏 = 「不可信但非空」：**绝不读取 journal 任何字段、绝不重建、
 * 绝不前滚任何事务**，一律按记录自身字段收敛为四个确定分支（先判先出）：
 *   ① 指针违反 I1–I4 → 等同第 2 行（有备份回滚、无备份回未绑定）；
 *   ② 指针完好且存在 ACTIVE_UNVERIFIED → 按第 14 行 P4 稳定态收敛；
 *   ③ 无 active、仅 PENDING 残留 → 按第 12–13 行处理；
 *   ④ 均不命中 → 清零 journal 后由调用方按 P2–P5 继续判定。
 * ①② 同时置持久化标志 journal_recovery_needed = true（上位机经 CDC
 * 查询后提示用户重新配对）。②④ 在内存中把 journal 归一为已清零态，
 * 落盘清零由调用方的计划（CLEAR_JOURNAL + COMMIT）完成。
 */
static tx_crc_r_result_t bond_crc_r0_evidence(tx_bond_t *bond)
{
    uint32_t unver_count = 0u;
    uint32_t ver_count = 0u;
    uint32_t pending_count = 0u;
    uint32_t backup_count = 0u;
    const tx_bond_record_t *backup_rec = NULL;
    const tx_bond_record_t *active_rec = NULL;
    bool pointers_ok;

    /* R0 前置门：记录字段也不可信时无任何证据可用 → 保留现场走 CRC-R3。
     * （journal 与记录双损坏的组合下，「按记录自身字段」无从谈起。） */
    for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
        const tx_bond_record_t *r = &bond->slots[i];
        if (r->present && !r->crc_valid) {
            return bond_enter_safe_recovery(bond);
        }
    }

    for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
        const tx_bond_record_t *r = &bond->slots[i];
        if (!r->present || r->erase_state == TX_ERASE_ERASED) {
            /* 行 15 口径：ERASED 残留不参与指针解析，交 P5 回收。 */
            continue;
        }
        switch (r->role) {
        case TX_BOND_ROLE_ACTIVE_UNVERIFIED:
            unver_count++;
            if (r->generation == bond->active_gen) {
                active_rec = r;
            }
            break;
        case TX_BOND_ROLE_ACTIVE_VERIFIED:
            ver_count++;
            if (r->generation == bond->active_gen) {
                active_rec = r;
            }
            break;
        case TX_BOND_ROLE_PENDING:
            pending_count++;
            break;
        case TX_BOND_ROLE_ROLLBACK_BACKUP:
            backup_count++;
            if (r->generation == bond->backup_gen) {
                backup_rec = r;
            }
            break;
        default:
            /* CANDIDATE / NONE：不属于任何合法稳定态，不满足②的「指针完好」
             * 前提之外的证据 → 交④清零后 P2–P5（多为残留，行 15 处理）。 */
            break;
        }
    }

    /* I1：active_gen == 0 ⟺ 无 ACTIVE_* 记录；active_gen != 0 必须指向一条
     *     ACTIVE_* 记录。
     * I2：backup_gen == 0 ⟺ 无 ROLLBACK_BACKUP 记录；!= 0 必须指向一条。
     * I3：backup_gen != 0 ⟹ backup_gen != active_gen。
     * I4 并入 I2 的存在性判定。 */
    pointers_ok = true;
    if (bond->active_gen != 0u) {
        if (active_rec == NULL) {
            pointers_ok = false; /* 指针指向不存在/非 active 角色的记录 */
        }
    } else if (unver_count + ver_count > 0u) {
        pointers_ok = false; /* I1 的 ⟸ 方向：有 ACTIVE_* 记录却 active_gen == 0 */
    }
    if (bond->backup_gen != 0u) {
        if (backup_rec == NULL || bond->backup_gen == bond->active_gen) {
            pointers_ok = false; /* I2/I3/I4 */
        }
    } else if (backup_count > 0u) {
        pointers_ok = false; /* I2 的 ⟸ 方向：有备份记录却 backup_gen == 0 */
    }

    /* ① 指针违反 I1–I4：等同第 2 行「有备份回滚 / 无备份回未绑定」。 */
    if (!pointers_ok) {
        bond->journal_recovery_needed = true;
        if (bond->backup_gen != 0u && backup_rec != NULL &&
            backup_rec->generation != bond->active_gen) {
            return TX_CRC_R_R0_POINTER_ROLLBACK;
        }
        return TX_CRC_R_R0_POINTER_UNBIND;
    }

    /* ② 指针完好且存在 ACTIVE_UNVERIFIED（无论是否伴 IN_TXN / PENDING /
     *    ROLLBACK_BACKUP）：按第 14 行 P4 稳定态收敛。journal 归一为清零态。 */
    if (unver_count >= 1u) {
        bond->journal_recovery_needed = true;
        memset(&bond->journal, 0, sizeof(bond->journal));
        bond->journal.txn_step = TX_TXN_S0_IDLE;
        bond->journal.crc_valid = true;
        bond->journal.journal_crc = tx_bond_journal_crc(&bond->journal);
        bond->txn_phase_in = false;
        return TX_CRC_R_R0_STABLE_UNVER;
    }

    /* ③ 无 active、仅**恰一条** PENDING 残留：按第 12–13 行丢弃（现场保留
     *    journal，与行 1 的「P0 优先、两次重启收敛」裁定同口径）。
     *    两条 PENDING 不属于第 12–13 行的证据形态（行 12/13 都是单条 PENDING
     *    场景），落入 ④ 清零后重扫，由 R2 序 8 收敛为 SAFE_RECOVERY。 */
    if (unver_count + ver_count == 0u && pending_count == 1u &&
        bond->active_gen == 0u) {
        return TX_CRC_R_R0_PENDING_ONLY;
    }

    /* ④ 以上均不命中：清零 journal，调用方按 P2–P5 继续判定。 */
    memset(&bond->journal, 0, sizeof(bond->journal));
    bond->journal.txn_step = TX_TXN_S0_IDLE;
    bond->journal.crc_valid = true;
    bond->journal.journal_crc = tx_bond_journal_crc(&bond->journal);
    bond->txn_phase_in = false;
    return TX_CRC_R_R0_CLEARED_RESCAN;
}

tx_crc_r_result_t tx_bond_recover(tx_bond_t *bond)
{
    if (bond == NULL) {
        return TX_CRC_R_SAFE_RECOVERY;
    }

    /* CRC-R3 第 6 条（双端同口径，rx_pair_recover 同构）：safe_recovery 是
     * 持久化标志，任何证据表都不得在无 CDC PAIR 显式授权的情况下把它清除或
     * 绕过——上电先短路，直接维持安全态。 */
    if (bond->safe_recovery) {
        return TX_CRC_R_SAFE_RECOVERY;
    }

    /* ---- CRC-R0：journal 丢弃（V1.8 有限可判定证据表）----
     * journal_crc 校验失败 → 全部字段不可信、不得读取其任何字段。
     * **废止**旧口径中「R0 委托 CRC-R2 硬证据表」的部分：R0 有自己的
     * 四分支收敛算法（见 bond_crc_r0_evidence），绝不重建、绝不前滚。
     * 仅 ④（均不命中）在把 journal 归一为可信清零态后**继续**按正常流程
     * （R1 → journal NONE → P2–P5 等价的稳定态判定）收敛。 */
    if (!bond->journal.crc_valid) {
        tx_crc_r_result_t r0;
        bond->journal_crc_fail_count++;
        r0 = bond_crc_r0_evidence(bond);
        if (r0 != TX_CRC_R_R0_CLEARED_RESCAN) {
            return r0;
        }
    }

    /* ---- CRC-R1：记录级 CRC 前置门 ----
     * 只要存在任意一条记录级 CRC 失败的记录 → 直接跳转 CRC-R3，
     * 不得进入 CRC-R2（R2 的证据表全部依赖记录字段的可信性）。 */
    for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
        if (bond->slots[i].present && !bond->slots[i].crc_valid) {
            return bond_enter_safe_recovery(bond);
        }
    }

    /* journal 可信且记录全部可信：journal 为 NONE 时按稳定态收敛，
     * 否则按 journal 的 txn_step 恢复（6.9.1.6 的掉电分支表）。 */
    if (bond->journal.txn_kind == TX_TXN_NONE ||
        bond->journal.txn_step == TX_TXN_S0_IDLE) {
        bond->txn_phase_in = false;
        tx_stable_state_t stable = tx_bond_stable_state(bond);
        if (stable == TX_ST_6_DEL_PENDING) {
            /* 记录级硬证据表明擦除进行到一半，即使 journal 已清也要前滚。 */
            return bond_crc_r2_evidence(bond);
        }
        if (stable == TX_ST_NONE) {
            /* journal 空闲但记录组合不在白名单内 → 交证据表，禁止猜测。 */
            return bond_crc_r2_evidence(bond);
        }
        return TX_CRC_R_OK;
    }

    /* journal 显示有未完成事务：按事务类型恢复（前滚，全部 forward-only）。 */
    bond->txn_phase_in = true;
    switch (bond->journal.txn_kind) {
    case TX_TXN_PURGE_BACKUP:
        /* J3 只有 S1～S4，掉电一律前滚至 S4。 */
        if (bond->journal.txn_step < TX_TXN_S4_POINTERS_SWAPPED) {
            return TX_CRC_R_J3_RESUME;
        }
        return TX_CRC_R_OK;

    case TX_TXN_ROLLBACK_SWAP:
        if (bond->journal.txn_step < TX_TXN_S5_DONE) {
            return TX_CRC_R_J2_RESUME;
        }
        return TX_CRC_R_OK;

    case TX_TXN_DISCARD_ACTIVE:
        if (bond->journal.txn_step < TX_TXN_S5_DONE) {
            return TX_CRC_R_J4_RESUME;
        }
        return TX_CRC_R_OK;

    case TX_TXN_PVL_COMMIT:
    case TX_TXN_COMMIT_CANDIDATE:
        /* J0/J1：st = S4 之前可由 PENDING 记录与 prev_gen 重放；
         * 记录侧证据与 journal 矛盾则 CONFLICT。 */
        if (tx_bond_stable_state(bond) == TX_ST_NONE) {
            return TX_CRC_R_CONFLICT;
        }
        return TX_CRC_R_STABLE_CONVERGE;

    case TX_TXN_NONE:
    default:
        /* IN_TXN 但事务类型不可唯一判定。 */
        return TX_CRC_R_AMBIGUOUS;
    }
}

void tx_bond_init(tx_bond_t *bond, const tx_hooks_t *hooks)
{
    if (bond == NULL) {
        return;
    }
    memset(bond, 0, sizeof(*bond));
    bond->journal.txn_step = TX_TXN_S0_IDLE;
    bond->channel_pc = TX_CHANNEL_PC_DEFAULT;
    if (hooks != NULL) {
        bond->hooks = *hooks;
    }
    bond->rng_state = 0xA5A5A5A5u;
}

tx_crc_r_result_t tx_bond_load(tx_bond_t *bond)
{
    if (bond == NULL) {
        return TX_CRC_R_SAFE_RECOVERY;
    }

    /* 重算记录级 CRC 并标记可信度。 */
    for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
        tx_bond_record_t *r = &bond->slots[i];
        if (!r->present) {
            r->crc_valid = false;
            continue;
        }
        r->crc_valid = (tx_bond_record_crc(r) == r->record_crc);
        if (!r->crc_valid) {
            bond->record_crc_fail_count++;
        }
    }
    /* journal 级 CRC。 */
    bond->journal.crc_valid =
        (tx_bond_journal_crc(&bond->journal) == bond->journal.journal_crc);
    /* journal 全零（首次烧录）视为可信空闲态。 */
    if (bond->journal.txn_kind == TX_TXN_NONE &&
        bond->journal.target_gen == 0u && bond->journal.source_gen == 0u &&
        bond->journal.journal_crc == 0u) {
        bond->journal.crc_valid = true;
        bond->journal.txn_step = TX_TXN_S0_IDLE;
        bond->txn_phase_in = false;
    }

    /* bond_verified 是运行时标志，重启一律重置 false（协议 §6.9.3）。 */
    bond->bond_verified = false;
    bond->verified_at_valid = false;
    bond->verified_at_ms = 0u;
    /* safe_recovery **不得**在此清零：协议 CRC-R3 第 6 条强制「safe_recovery
     * 不得自动清除：连续重启、超时、心跳恢复一律不得把它清零」。
     * 它由 glue 从独立 NVS 键读回后保持，唯一清除路径是 CDC PAIR 显式授权。 */

    /* 重启后 active_gen/backup_gen 不持久化，须由记录角色回填，CRC-R2 证据表
     * 的序 1–3 才具备指针判据（例如 journal 已清的 ST-6 需要 backup_gen != 0
     * 才能命中 J3 前滚）。仅在指针仍为 0 且角色唯一可辨时预填；J2 中断态
     * S1/S2 可能同时存在两条 ACTIVE_UNVERIFIED（active_count == 2），此时
     * 保持 0，由 recover 之后的 journal 规则给出确定指针。 */
    if (bond->active_gen == 0u && bond->backup_gen == 0u) {
        uint32_t active_count = 0u;
        uint32_t backup_count = 0u;
        uint32_t active_found = 0u;
        uint32_t backup_found = 0u;
        for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
            const tx_bond_record_t *r = &bond->slots[i];
            if (!r->present || !r->crc_valid) {
                continue;
            }
            if (r->role == TX_BOND_ROLE_ACTIVE_UNVERIFIED ||
                r->role == TX_BOND_ROLE_ACTIVE_VERIFIED) {
                active_count++;
                active_found = r->generation;
            } else if (r->role == TX_BOND_ROLE_ROLLBACK_BACKUP) {
                backup_count++;
                backup_found = r->generation;
            }
        }
        if (active_count == 1u) {
            bond->active_gen = active_found;
        }
        if (backup_count == 1u) {
            bond->backup_gen = backup_found;
        }
    }

    tx_crc_r_result_t result = tx_bond_recover(bond);

    /* V1.8：记录级 resp_* 已废止，TX 侧不存在「按 resp_session_id 恢复
     * link_session_id」的加载校验。J0（含 resp_ctx）只发生在 RX 侧，
     * 由 rx_pair 按 §6.9.1.6 行 4/5/16 消费 journal resp_ctx。 */

    /* 归一化 active_gen / backup_gen。
     * - OK / STABLE_CONVERGE / J3·J4 中断态：按记录角色回填（J3/J4 的 active
     *   记录角色始终可辨识）。
     * - J2 中断态：S1 已把 target（旧备份）改成 ACTIVE_UNVERIFIED，与 source
     *   （被回滚的新代）角色相同，无法按角色区分新旧代 → 指针以 journal 为准：
     *   S4 之前 active_gen = source_gen、backup_gen = target_gen；
     *   S4 之后（含 S4）active_gen = target_gen、backup_gen = 0。 */
    if (result == TX_CRC_R_OK || result == TX_CRC_R_STABLE_CONVERGE ||
        result == TX_CRC_R_J3_RESUME || result == TX_CRC_R_J4_RESUME) {
        for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
            const tx_bond_record_t *r = &bond->slots[i];
            if (!r->present || !r->crc_valid) {
                continue;
            }
            if (r->role == TX_BOND_ROLE_ACTIVE_UNVERIFIED ||
                r->role == TX_BOND_ROLE_ACTIVE_VERIFIED) {
                bond->active_gen = r->generation;
            } else if (r->role == TX_BOND_ROLE_ROLLBACK_BACKUP) {
                bond->backup_gen = r->generation;
            }
        }
    }
    if (result == TX_CRC_R_J2_RESUME) {
        if (bond->journal.txn_step >= TX_TXN_S4_POINTERS_SWAPPED) {
            bond->active_gen = bond->journal.target_gen;
            bond->backup_gen = 0u;
        } else {
            bond->active_gen = bond->journal.source_gen;
            bond->backup_gen = bond->journal.target_gen;
        }
    } else if (result == TX_CRC_R_J3_RESUME) {
        if (bond->journal.txn_step >= TX_TXN_S3_SOURCE_ERASED) {
            bond->backup_gen = 0u;
        } else if (bond->journal.source_gen != 0u) {
            bond->backup_gen = bond->journal.source_gen;
        }
    } else if (result == TX_CRC_R_J4_RESUME) {
        bond->backup_gen = 0u;
    }
    return result;
}

/* ---------------- J0～J4 事务驱动 ---------------- */

bool tx_bond_txn_begin(tx_bond_t *bond, tx_txn_kind_t kind,
                       uint32_t target_gen, uint32_t source_gen,
                       tx_op_plan_t *plan)
{
    if (bond == NULL || kind == TX_TXN_NONE) {
        return false;
    }
    /* 前置：txn_phase 必须为 IDLE，五类事务互斥、不得嵌套。 */
    if (bond->txn_phase_in) {
        bond->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }
    /* J2 前置条件 backup_gen != 0；== 0 时调用方必须改走 J4。 */
    if (kind == TX_TXN_ROLLBACK_SWAP && bond->backup_gen == 0u) {
        bond->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }

    bond_plan_clear(plan);
    bond->txn_phase_in = true;
    bond->journal.txn_kind = kind;
    /* 起始值一律 S1_TARGET_WRITTEN，废止 S0_IDLE 作为起始值。 */
    bond->journal.txn_step = TX_TXN_S1_TARGET_WRITTEN;
    /*
     * V1.8 §6.9.3.1（1）与 §6.9.3.2 权威表是 `target_gen` 的**唯一口径**：
     *   J3 PURGE_BACKUP  ：source_gen = backup_gen、target_gen = **0**
     *     （被保留的 active 世代由 `active_gen` 自身表达）；
     *   J4 DISCARD_ACTIVE：source_gen = active_gen、target_gen = **0**
     *     （被丢弃世代由 `source_gen` 记录）。
     * V1.8 变更点 #9（P1-7）明写「J3 / J4 一律 target_gen = 0，废止
     * 『J3 = 被保留 active』『J4 = source_gen』的第二套写法」。
     * 「事务完成后 active_gen 一律指向 target_gen」的通用规则只适用
     * J0 / J1 / J2；J3 / J4 是指针规则的例外（J3 不改 active_gen、J4 清 0）。
     * 调用方传入的 target_gen 对 J3 / J4 一律不生效，强制取 0，
     * 避免调用方与权威表分叉。
     */
    if (kind == TX_TXN_PURGE_BACKUP) {
        bond->journal.source_gen = bond->backup_gen;
        bond->journal.target_gen = 0u;
    } else if (kind == TX_TXN_DISCARD_ACTIVE) {
        bond->journal.source_gen = bond->active_gen;
        bond->journal.target_gen = 0u;
    } else {
        bond->journal.source_gen = source_gen;
        bond->journal.target_gen = target_gen;
    }
    /* V1.8 清除点②：J2/J4（含一切新事务）intent 首写直接覆盖旧 J0 记录，
     * resp_ctx 随之清零。 */
    memset(&bond->journal.resp_ctx, 0, sizeof(bond->journal.resp_ctx));
    bond->journal.crc_valid = true;
    bond->journal.journal_crc = tx_bond_journal_crc(&bond->journal);
    bond->txn_begin_count++;

    /* I7：BACKUP_KEEP → DEL_PENDING 必须先写 journal step = S1，
     * 再置 erase_state → DELETE_PENDING，本步即不可逆点。 */
    if (!bond_plan_journal(bond, plan)) {
        bond->txn_phase_in = false;
        return false;
    }
    if (kind == TX_TXN_PURGE_BACKUP) {
        tx_op_plan_entry_t *mark =
            bond_plan_alloc(plan, TX_OP_NVS_MARK_DELETE_PENDING);
        if (mark == NULL) {
            bond->txn_phase_in = false;
            return false;
        }
        /* J3 的源就是 backup_gen，取权威表覆写后的值，不取调用方入参。 */
        mark->generation = bond->journal.source_gen;
        /* I7 的「再置 erase_state → DELETE_PENDING」由本模块完成：状态归纯逻辑，
         * glue 只按 generation 落盘。改写 erase_state 会破坏记录级 CRC，
         * 必须当场重新封装，否则重启后该记录被判损坏 → §CRC-R1 → SAFE_RECOVERY。 */
        {
            tx_bond_record_t *source =
                bond_slot_by_gen(bond, bond->journal.source_gen);
            if (source != NULL) {
                source->erase_state = TX_ERASE_DELETE_PENDING;
                bond_record_seal(source);
            }
        }
    } else if (kind == TX_TXN_DISCARD_ACTIVE) {
        /* J4 S1：先写 journal，再把源（active）记录置 DELETE_PENDING 并落盘。 */
        tx_bond_record_t *source =
            tx_bond_find_mut(bond, bond->journal.source_gen);
        if (source != NULL) {
            tx_op_plan_entry_t *mark =
                bond_plan_alloc(plan, TX_OP_NVS_MARK_DELETE_PENDING);
            if (mark == NULL) {
                bond->txn_phase_in = false;
                return false;
            }
            mark->generation = bond->journal.source_gen;
            source->erase_state = TX_ERASE_DELETE_PENDING;
            bond_record_seal(source);
        }
    } else if (kind == TX_TXN_ROLLBACK_SWAP) {
        /* J2 S1：先写 journal，再把目标（旧代 backup）role → ACTIVE_UNVERIFIED
         * 并落盘（协议 §6.9.3.2 J2 行 S1）。 */
        tx_bond_record_t *target =
            tx_bond_find_mut(bond, bond->journal.target_gen);
        if (target != NULL) {
            tx_op_plan_entry_t *promote =
                bond_plan_alloc(plan, TX_OP_NVS_PROMOTE_ACTIVE);
            if (promote == NULL) {
                bond->txn_phase_in = false;
                return false;
            }
            promote->generation = target->generation;
            promote->target_gen = bond->journal.target_gen;
            promote->source_gen = bond->journal.source_gen;
            target->role = TX_BOND_ROLE_ACTIVE_UNVERIFIED;
            target->erase_state = TX_ERASE_KEEP;
            bond_record_seal(target);
        }
    }
    /* 每一步都必须 nvs_commit() 落盘（协议 §6.9.3.2）。 */
    if (bond_plan_alloc(plan, TX_OP_NVS_COMMIT) == NULL) {
        bond->txn_phase_in = false;
        return false;
    }
    return true;
}

bool tx_bond_txn_advance(tx_bond_t *bond, tx_txn_step_t next_step,
                         tx_op_plan_t *plan)
{
    bool terminal = false;
    tx_op_plan_t ops;
    size_t i;

    if (bond == NULL || !bond->txn_phase_in) {
        return false;
    }
    /* 单调性：next_step 必须 > 当前 txn_step。
     * 枚举序 S1<S2<S3<S4<S5<S5B<S6<S7 已保证可直接比较。 */
    if (next_step <= bond->journal.txn_step) {
        bond->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }

    /* 记录级副作用先收集到局部计划：非终态步骤必须先落盘 journal（I7
     * 「intent 首写」），再写记录，因此最终顺序固定为
     * [WRITE_JOURNAL, 记录操作…, COMMIT]。 */
    memset(&ops, 0, sizeof(ops));
    bond->journal.txn_step = next_step;
    bond->journal.journal_crc = tx_bond_journal_crc(&bond->journal);

    switch (next_step) {
    case TX_TXN_S2_SOURCE_MARKED:
        /* J2 S2 / J4 S2：源记录 erase_state → DELETE_PENDING。
         * J4 已在 S1 标记、J3 已在 S1 标记（本步仅幂等确认），只有 J2 在此首次标记。 */
        if (bond->journal.txn_kind == TX_TXN_ROLLBACK_SWAP ||
            bond->journal.txn_kind == TX_TXN_DISCARD_ACTIVE) {
            tx_bond_record_t *source =
                bond_slot_by_gen(bond, bond->journal.source_gen);
            if (source != NULL &&
                source->erase_state != TX_ERASE_DELETE_PENDING) {
                tx_op_plan_entry_t *mark =
                    bond_plan_alloc(&ops, TX_OP_NVS_MARK_DELETE_PENDING);
                if (mark == NULL) {
                    return false;
                }
                mark->generation = bond->journal.source_gen;
                source->erase_state = TX_ERASE_DELETE_PENDING;
                bond_record_seal(source);
            }
        }
        break;

    case TX_TXN_S3_SOURCE_ERASED:
        /* S3：擦除 source_gen 指向的记录（§6.9.3.2 的 J3 S3 / J4 S3）。
         * J3 与 J4 的动作同构 —— 「擦除 lmk 与元数据、置 erase_state → ERASED」，
         * 差别只在 J3 顺带 backup_gen ← 0（I6 第三处），J4 的 backup_gen 全程不动。
         * J2 的 S3 是源降级确认：source（未验证新代）role → ROLLBACK_BACKUP，
         * 记录仍保持 DELETE_PENDING 等待 S5 擦除。 */
        if (bond->journal.txn_kind == TX_TXN_PURGE_BACKUP ||
            bond->journal.txn_kind == TX_TXN_DISCARD_ACTIVE) {
            tx_op_plan_entry_t *erase =
                bond_plan_alloc(&ops, TX_OP_NVS_ERASE_BACKUP);
            if (erase == NULL) {
                return false;
            }
            erase->generation = bond->journal.source_gen;
            /* 先在内存里完成「擦除 lmk 与元数据 + 置 ERASED」并重新封装 CRC，
             * glue 随后把这条 ERASED 记录落盘（可持久化的中间态，令 §6.9.1.6
             * 行 15 / P5 可判定），再物理回收槽位。 */
            {
                tx_bond_record_t *source =
                    bond_slot_by_gen(bond, bond->journal.source_gen);
                if (source != NULL) {
                    memset(source->lmk, 0, sizeof(source->lmk));
                    memset(source->mac, 0, sizeof(source->mac));
                    source->link_session = 0u;
                    source->prev_gen = 0u;
                    source->role = TX_BOND_ROLE_NONE;
                    source->erase_state = TX_ERASE_ERASED;
                    bond_record_seal(source);
                }
            }
            if (bond->journal.txn_kind == TX_TXN_PURGE_BACKUP) {
                bond->backup_gen = 0u;
                bond->purge_count++;
            }
        } else if (bond->journal.txn_kind == TX_TXN_ROLLBACK_SWAP) {
            tx_bond_record_t *source =
                bond_slot_by_gen(bond, bond->journal.source_gen);
            if (source != NULL) {
                tx_op_plan_entry_t *save =
                    bond_plan_alloc(&ops, TX_OP_NVS_MARK_DELETE_PENDING);
                if (save == NULL) {
                    return false;
                }
                save->generation = bond->journal.source_gen;
                source->role = TX_BOND_ROLE_ROLLBACK_BACKUP;
                source->erase_state = TX_ERASE_DELETE_PENDING;
                bond_record_seal(source);
            }
        }
        break;

    case TX_TXN_S4_POINTERS_SWAPPED:
        /* I6 / I8 的指针迁移点。 */
        if (bond->journal.txn_kind == TX_TXN_ROLLBACK_SWAP) {
            /* J2 S4：指针迁移 + 备份清零，不是互换（协议 I6 ② / I8 ②）。
             *   active_gen ← target_gen（旧代回滚提升）
             *   backup_gen ← 0（旧代已不再是备份，被删的新代也不成为备份）
             * source_gen 是待删除的未验证新代，绝不能把 active_gen 指向它。
             * 若写成互换会使 backup_gen == active_gen，直接违反 I3。
             * 枚举名 S4_POINTERS_SWAPPED 只是沿用 J0/J1 的命名。 */
            bond->active_gen = bond->journal.target_gen;
            bond->backup_gen = 0u;
            bond->rollback_count++;
        } else if (bond->journal.txn_kind == TX_TXN_DISCARD_ACTIVE) {
            /* J4 S4：只丢弃 active（active_gen ← 0），backup_gen 保持不变。
             * I6 只允许 J0/J1 的 S4、J2 的 S4、J3 的 S3 改写 backup_gen，
             * J4 不在其列，因此这里绝不能顺带写 backup_gen。 */
            bond->active_gen = 0u;
        } else if (bond->journal.txn_kind == TX_TXN_PURGE_BACKUP) {
            /* J3 S4：journal 清零收尾；active_gen 保持不变（I8 明写 J3
             * 不改写 active_gen），backup_gen 已在 S3 清零（I6 ③）。 */
            terminal = true;
            break;
        } else {
            /* J0/J1 S4：active_gen ← target，backup_gen ← source
             * （I6 ① / I8 ①）。 */
            bond->active_gen = bond->journal.target_gen;
            bond->backup_gen = bond->journal.source_gen;
        }
        {
            tx_op_plan_entry_t *promote =
                bond_plan_alloc(&ops, TX_OP_NVS_PROMOTE_ACTIVE);
            if (promote == NULL) {
                return false;
            }
            promote->generation = bond->active_gen;
            promote->target_gen = bond->journal.target_gen;
            promote->source_gen = bond->journal.source_gen;
        }
        break;

    case TX_TXN_S5B_RESP_ARMED:
        /* S5B：resp_ctx 与 txn_step=S5B 同一次 nvs_commit() 落盘（I9，
         * 由调用方经 bond_plan_journal 一并写入）。V1.8 已废止记录级
         * resp_*——TX 侧不发起 J0，本步仅在 RX 的 J0 路径出现。 */
        break;

    case TX_TXN_S5_DONE:
        /* J2 S5：完成源擦除（§6.9.3.2 J2 行「S5 完成源擦除 erase_state → ERASED」）。
         * source_gen 是被回滚掉的未验证新代，其 lmk 必须从 NVS 抹除。
         * J4 S5：回收槽位与 journal 清零收尾（擦除已在 S3 完成）。 */
        if (bond->journal.txn_kind == TX_TXN_ROLLBACK_SWAP) {
            tx_op_plan_entry_t *erase =
                bond_plan_alloc(&ops, TX_OP_NVS_ERASE_BACKUP);
            tx_bond_record_t *source =
                bond_slot_by_gen(bond, bond->journal.source_gen);
            if (erase == NULL) {
                return false;
            }
            erase->generation = bond->journal.source_gen;
            if (source != NULL) {
                memset(source->lmk, 0, sizeof(source->lmk));
                memset(source->mac, 0, sizeof(source->mac));
                source->link_session = 0u;
                source->prev_gen = 0u;
                source->role = TX_BOND_ROLE_NONE;
                source->erase_state = TX_ERASE_ERASED;
                bond_record_seal(source);
            }
            terminal = true;
        } else if (bond->journal.txn_kind == TX_TXN_DISCARD_ACTIVE) {
            terminal = true;
        }
        break;

    case TX_TXN_S6_RESP_SENT:
    case TX_TXN_S7_REGISTERED:
        break;

    case TX_TXN_S1_TARGET_WRITTEN:
    case TX_TXN_S0_IDLE:
    default:
        break;
    }

    if (terminal) {
        /* 动作 E：J2/J3/J4 终态清零 journal 并结束事务。先追加 CLEAR_JOURNAL
         * 再追加 COMMIT，glue 按序落盘；内存 journal 同步归零。 */
        memset(&bond->journal, 0, sizeof(bond->journal));
        bond->journal.txn_step = TX_TXN_S0_IDLE;
        bond->journal.crc_valid = true;
        bond->txn_phase_in = false;
        bond->txn_complete_count++;
        for (i = 0; i < ops.count; ++i) {
            tx_op_plan_entry_t *entry = bond_plan_alloc(plan, ops.entries[i].op);
            if (entry == NULL) {
                return false;
            }
            *entry = ops.entries[i];
        }
        if (bond_plan_alloc(plan, TX_OP_NVS_CLEAR_JOURNAL) == NULL) {
            return false;
        }
    } else {
        if (!bond_plan_journal(bond, plan)) {
            return false;
        }
        for (i = 0; i < ops.count; ++i) {
            tx_op_plan_entry_t *entry = bond_plan_alloc(plan, ops.entries[i].op);
            if (entry == NULL) {
                return false;
            }
            *entry = ops.entries[i];
        }
    }
    return bond_plan_alloc(plan, TX_OP_NVS_COMMIT) != NULL;
}

tx_txn_step_t tx_bond_txn_next_step(const tx_bond_t *bond)
{
    if (bond == NULL || !bond->txn_phase_in) {
        return TX_TXN_S0_IDLE;
    }
    switch (bond->journal.txn_kind) {
    case TX_TXN_ROLLBACK_SWAP:
    case TX_TXN_DISCARD_ACTIVE:
        switch (bond->journal.txn_step) {
        case TX_TXN_S1_TARGET_WRITTEN:
            return TX_TXN_S2_SOURCE_MARKED;
        case TX_TXN_S2_SOURCE_MARKED:
            return TX_TXN_S3_SOURCE_ERASED;
        case TX_TXN_S3_SOURCE_ERASED:
            return TX_TXN_S4_POINTERS_SWAPPED;
        case TX_TXN_S4_POINTERS_SWAPPED:
            return TX_TXN_S5_DONE;
        default:
            return TX_TXN_S0_IDLE;
        }
    case TX_TXN_PURGE_BACKUP:
        switch (bond->journal.txn_step) {
        case TX_TXN_S1_TARGET_WRITTEN:
            return TX_TXN_S2_SOURCE_MARKED;
        case TX_TXN_S2_SOURCE_MARKED:
            return TX_TXN_S3_SOURCE_ERASED;
        case TX_TXN_S3_SOURCE_ERASED:
            return TX_TXN_S4_POINTERS_SWAPPED;
        default:
            return TX_TXN_S0_IDLE;
        }
    default:
        return TX_TXN_S0_IDLE;
    }
}

void tx_bond_txn_abort(tx_bond_t *bond, tx_op_plan_t *plan)
{
    if (bond == NULL) {
        return;
    }
    bond->txn_abort_count++;
    bond->txn_phase_in = false;
    memset(&bond->journal, 0, sizeof(bond->journal));
    bond->journal.txn_step = TX_TXN_S0_IDLE;
    if (plan != NULL) {
        tx_op_plan_entry_t *entry = bond_plan_alloc(plan, TX_OP_NVS_CLEAR_JOURNAL);
        (void)entry;
    }
}

void tx_bond_apply_op_result(tx_bond_t *bond, const tx_op_result_t *result)
{
    if (bond == NULL || result == NULL) {
        return;
    }
    if (!result->all_ok) {
        bond->last_error = AGENT_AIR_ERR_NVS_FAIL;
        /* glue 已在第一个失败处停止；这里只回滚易失态，
         * 已落盘的 NVS 副作用由 §CRC-R 在下次上电时收敛。 */
    }
}

/* ---------------- T3 配对提交路径 ---------------- */

bool tx_bond_write_pending(tx_bond_t *bond,
                           const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE],
                           const uint8_t lmk[AGENT_PROTOCOL_LMK_SIZE],
                           uint32_t pending_link_session,
                           uint32_t gen_candidate, uint8_t channel_pc,
                           tx_op_plan_t *plan)
{
    tx_bond_record_t *slot = NULL;

    if (bond == NULL || rx_mac == NULL || lmk == NULL || gen_candidate == 0u) {
        return false;
    }
    bond_plan_clear(plan);

    /* 找一个可复用槽位：空槽，或当前 PENDING/CANDIDATE 槽。
     * CRC 不可信的槽位禁止复用。 */
    for (uint32_t i = 0; i < TX_BOND_SLOTS; i++) {
        tx_bond_record_t *r = &bond->slots[i];
        if (!r->present) {
            slot = r;
            break;
        }
        if (r->crc_valid && (r->role == TX_BOND_ROLE_CANDIDATE ||
                             r->role == TX_BOND_ROLE_PENDING)) {
            slot = r;
            break;
        }
    }
    if (slot == NULL) {
        bond->last_error = AGENT_AIR_ERR_NVS_FAIL;
        return false;
    }

    memset(slot, 0, sizeof(*slot));
    slot->present = true;
    slot->role = TX_BOND_ROLE_PENDING;
    /* 协议 §6.9.3.1（5）白名单全部以 erase_state == KEEP 为前提，
     * 新记录必须显式置 KEEP，不能用 memset 后的 TX_ERASE_NONE(0) 充数。 */
    slot->erase_state = TX_ERASE_KEEP;
    slot->generation = gen_candidate;
    memcpy(slot->mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    memcpy(slot->lmk, lmk, AGENT_PROTOCOL_LMK_SIZE);
    slot->link_session = pending_link_session;
    slot->prev_gen = bond->active_gen; /* I5：提交前的 active_gen，无则 0 */
    bond_record_seal(slot);
    bond->gen_candidate = gen_candidate;
    bond->channel_pc = channel_pc;

    tx_op_plan_entry_t *write = bond_plan_alloc(plan, TX_OP_NVS_WRITE_PENDING);
    if (write == NULL) {
        return false;
    }
    write->generation = gen_candidate;
    memcpy(write->mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    write->lmk = slot->lmk;
    write->channel = channel_pc;
    write->target_gen = gen_candidate;
    write->source_gen = slot->prev_gen;

    /* NVS_COMMIT 失败时不得触碰 peer（由 glue 保证在第一个失败处停止）。 */
    return bond_plan_alloc(plan, TX_OP_NVS_COMMIT) != NULL;
}

bool tx_bond_discard_pending(tx_bond_t *bond, uint32_t generation,
                             tx_op_plan_t *plan)
{
    tx_bond_record_t *pending;
    tx_op_plan_entry_t *entry;

    if (bond == NULL || generation == 0u || plan == NULL) {
        return false;
    }
    bond_plan_clear(plan);
    pending = bond_slot_by_gen(bond, generation);
    if (pending == NULL) {
        if (bond->gen_candidate == generation) {
            bond->gen_candidate = 0u;
        }
        return true;
    }
    if (!pending->crc_valid) {
        /* CRC 不可信 ≠ 可擦除空槽；绝不能借预提交清理绕过 CRC-R 门禁。 */
        bond->last_error = AGENT_AIR_ERR_NVS_FAIL;
        return false;
    }
    if (pending->role == TX_BOND_ROLE_NONE &&
        pending->erase_state == TX_ERASE_ERASED) {
        /* 主机测试不执行 glue 的物理槽位回收；ERASED 已表示逻辑删除完成。 */
        if (bond->gen_candidate == generation) {
            bond->gen_candidate = 0u;
        }
        return true;
    }
    if (pending->role != TX_BOND_ROLE_PENDING) {
        /* ACTIVE/BACKUP 只能走提交后的 J2/J3/J4，不在此误删。 */
        bond->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }

    if (pending->erase_state == TX_ERASE_KEEP ||
        pending->erase_state == TX_ERASE_NONE) {
        /* 第一段只持久化 DELETE_PENDING，物理擦除必须等本段提交成功。 */
        pending->erase_state = TX_ERASE_DELETE_PENDING;
        bond_record_seal(pending);
        entry = bond_plan_alloc(plan, TX_OP_NVS_MARK_DELETE_PENDING);
        if (entry == NULL) {
            return false;
        }
        entry->generation = generation;
        return bond_plan_alloc(plan, TX_OP_NVS_COMMIT) != NULL;
    }

    if (pending->erase_state != TX_ERASE_DELETE_PENDING) {
        bond->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }

    /* 第二段先形成完整计划，再改易失记录；glue 会先落盘 ERASED 证据，
     * 再擦除 NVS 键并回收槽位，最后由紧随的 COMMIT 固化删除。 */
    entry = bond_plan_alloc(plan, TX_OP_NVS_ERASE_BACKUP);
    if (entry == NULL) {
        return false;
    }
    entry->generation = generation;
    if (bond_plan_alloc(plan, TX_OP_NVS_COMMIT) == NULL) {
        return false;
    }
    memset(pending->lmk, 0, sizeof(pending->lmk));
    memset(pending->mac, 0, sizeof(pending->mac));
    pending->link_session = 0u;
    pending->prev_gen = 0u;
    pending->role = TX_BOND_ROLE_NONE;
    pending->erase_state = TX_ERASE_ERASED;
    bond_record_seal(pending);
    if (bond->gen_candidate == generation) {
        bond->gen_candidate = 0u;
    }
    return true;
}

bool tx_bond_promote_candidate(tx_bond_t *bond, uint32_t generation,
                               tx_op_plan_t *plan)
{
    tx_bond_record_t *pending;

    if (bond == NULL || generation == 0u) {
        return false;
    }
    bond_plan_clear(plan);
    pending = tx_bond_find_mut(bond, generation);
    if (pending == NULL || pending->role != TX_BOND_ROLE_PENDING) {
        bond->last_error = AGENT_AIR_ERR_PROTOCOL_VALUE;
        return false;
    }

    /* T6：PENDING → ACTIVE_UNVERIFIED，并按 J1 COMMIT_CANDIDATE 迁移指针。
     * 这是 I8 允许的第三处 active_gen 改写（配对提交路径）。 */
    uint32_t prev = pending->prev_gen;
    pending->role = TX_BOND_ROLE_ACTIVE_UNVERIFIED;
    bond_record_seal(pending);

    /* 旧 active 降级为 ROLLBACK_BACKUP(KEEP)。 */
    if (prev != 0u) {
        tx_bond_record_t *old = tx_bond_find_mut(bond, prev);
        if (old != NULL) {
            old->role = TX_BOND_ROLE_ROLLBACK_BACKUP;
            old->erase_state = TX_ERASE_KEEP;
            bond_record_seal(old);
        }
    }
    bond->active_gen = generation;
    bond->backup_gen = prev;
    bond->gen_candidate = 0u;

    tx_op_plan_entry_t *promote = bond_plan_alloc(plan, TX_OP_NVS_PROMOTE_ACTIVE);
    if (promote == NULL) {
        return false;
    }
    promote->generation = generation;
    promote->target_gen = generation;
    promote->source_gen = prev;
    return bond_plan_alloc(plan, TX_OP_NVS_COMMIT) != NULL;
}

/* ---------------- 回滚 ---------------- */

tx_txn_kind_t tx_bond_rollback(tx_bond_t *bond, tx_op_plan_t *plan)
{
    if (bond == NULL) {
        return TX_TXN_NONE;
    }
    if (bond->backup_gen != 0u) {
        /* 有旧代：J2 ROLLBACK_SWAP。 */
        if (tx_bond_txn_begin(bond, TX_TXN_ROLLBACK_SWAP, bond->backup_gen,
                              bond->active_gen, plan)) {
            return TX_TXN_ROLLBACK_SWAP;
        }
        return TX_TXN_NONE;
    }
    /* 无旧代：J4 DISCARD_ACTIVE。在 backup_gen == 0 时进入 J2 是非法的。
     * V1.8 §6.9.3.2 权威表：J4 无目标代，target_gen 一律为 0（tx_bond_txn_begin
     * 对 J3/J4 强制覆写为 0），待丢弃世代由 source_gen = active_gen 表达。 */
    if (tx_bond_txn_begin(bond, TX_TXN_DISCARD_ACTIVE, bond->active_gen,
                          bond->active_gen, plan)) {
        return TX_TXN_DISCARD_ACTIVE;
    }
    return TX_TXN_NONE;
}

/* ---------------- resp_* 已废止（V1.8） ----------------
 * 记录级 resp_* 与 tx_bond_write_resp()/tx_bond_clear_resp() 一并删除：
 * J0 的掉电恢复证据一律来自 journal 的 resp_ctx（tx_resp_ctx_t，纳入
 * journal_crc 覆盖范围），清除点唯一三处（§6.9.3.1（4））：
 * ① R12 置位；② 新事务 intent 首写覆盖（见 tx_bond_txn_begin）；
 * ③ T_PV_TTL 到期。TX 侧不发起 J0，故本模块只维护 resp_ctx 的结构与
 * CRC 覆盖，不涉及记录级字段。 */

void tx_bond_set_verified(tx_bond_t *bond, uint32_t generation, uint32_t now_ms)
{
    tx_bond_record_t *record;

    if (bond == NULL) {
        return;
    }
    /* T8：校验 link_ack(ACCEPT) 且 bond_generation 等于本端新代。 */
    if (generation != bond->active_gen) {
        return;
    }
    bond->bond_verified = true;
    bond->verified_at_valid = true;
    bond->verified_at_ms = now_ms;

    record = tx_bond_find_mut(bond, generation);
    if (record != NULL && record->role == TX_BOND_ROLE_ACTIVE_UNVERIFIED) {
        record->role = TX_BOND_ROLE_ACTIVE_VERIFIED;
        bond_record_seal(record);
    }
}

/* ---------------- T_TX_PURGE_DELAY 门控 ---------------- */

bool tx_bond_purge_allowed(const tx_bond_t *bond, uint32_t now_ms,
                           uint32_t purge_delay_ms, const char **blocked_reason)
{
    const tx_bond_record_t *active;

    if (blocked_reason != NULL) {
        *blocked_reason = NULL;
    }
    if (bond == NULL) {
        return false;
    }
    if (bond->generation_diverged) {
        /* 世代分叉证据：必须放弃新代、回退旧代、不得执行 J3。 */
        if (blocked_reason != NULL) {
            *blocked_reason = "generation_diverged";
        }
        return false;
    }
    active = tx_bond_active(bond);
    if (active == NULL ||
        (active->role != TX_BOND_ROLE_ACTIVE_UNVERIFIED &&
         active->role != TX_BOND_ROLE_ACTIVE_VERIFIED)) {
        if (blocked_reason != NULL) {
            *blocked_reason = "no_active";
        }
        return false;
    }
    if (!bond->bond_verified) {
        if (blocked_reason != NULL) {
            *blocked_reason = "not_verified";
        }
        return false;
    }
    if (bond->backup_gen == 0u) {
        if (blocked_reason != NULL) {
            *blocked_reason = "no_backup";
        }
        return false;
    }
    if (!bond->verified_at_valid ||
        tx_elapsed_ms(now_ms, bond->verified_at_ms) < purge_delay_ms) {
        /* T_TX_PURGE_DELAY 未到期。窗口内必须同时保留新代与旧代两套
         * LMK 上下文并同时接受两代合法包。 */
        if (blocked_reason != NULL) {
            *blocked_reason = "purge_delay";
        }
        return false;
    }
    return true;
}

void tx_bond_report_generation_divergence(tx_bond_t *bond)
{
    if (bond == NULL) {
        return;
    }
    bond->generation_diverged = true;
    bond->purge_blocked_count++;
}

bool tx_bond_generation_diverged(const tx_bond_t *bond)
{
    if (bond == NULL) {
        return false;
    }
    return bond->generation_diverged;
}

/* ---------------- 配对窗口 ---------------- */

void tx_bond_open_pairing_window(tx_bond_t *bond, uint32_t now_ms,
                                 uint32_t window_ms)
{
    if (bond == NULL) {
        return;
    }
    bond->pairing_window_open = true;
    bond->pairing_window_deadline_ms = now_ms + window_ms;
}

void tx_bond_close_pairing_window(tx_bond_t *bond)
{
    if (bond == NULL) {
        return;
    }
    bond->pairing_window_open = false;
    bond->pairing_window_deadline_ms = 0u;
}

bool tx_bond_pairing_window_is_open(const tx_bond_t *bond, uint32_t now_ms)
{
    if (bond == NULL || !bond->pairing_window_open) {
        return false;
    }
    return tx_elapsed_ms(now_ms, bond->pairing_window_deadline_ms) >=
           UINT32_MAX / 2u;
}

uint16_t tx_bond_last_error(const tx_bond_t *bond)
{
    if (bond == NULL) {
        return 0u;
    }
    return bond->last_error;
}
