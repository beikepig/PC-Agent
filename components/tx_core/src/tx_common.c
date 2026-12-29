#include "tx_common.h"

/*
 * TX 侧纯 C 模块的公共实现。
 * 只包含与协议常量直接绑定的纯函数，不含任何 ESP-IDF 依赖。
 */

uint32_t tx_rollback_retry_count(uint32_t s_ms)
{
    /* N_min(S) = floor((6500 + S) / 1500) + 3。
     * S 超界（≥ 5500 ms）判本时间轴不成立，返回 0 让调用方显式失败。 */
    if (s_ms >= 5500u) {
        return 0u;
    }
    return (TX_MARGIN_ANCHOR_MS + s_ms) / TX_ROLLBACK_RETRY_PERIOD_MS + 3u;
}

int32_t tx_rollback_margin_ms(uint32_t k, uint32_t s_ms)
{
    /* M_k = 1500k − 6500 − S（k 从 0 起），可为负。 */
    int32_t lhs = (int32_t)(TX_ROLLBACK_RETRY_PERIOD_MS * k);
    return lhs - (int32_t)TX_MARGIN_ANCHOR_MS - (int32_t)s_ms;
}

bool tx_rollback_coverage_ok(uint32_t n, uint32_t s_ms)
{
    /* 覆盖判据：M_{N-2} > 0 且 M_{N-1} > 0（严格大于，等号即不满足）。
     * N = 8 时 M_6 = 2500 − S、M_7 = 4000 − S，故 S = 2500 时 N = 8 不成立。 */
    if (n < 2u) {
        return false;
    }
    return tx_rollback_margin_ms(n - 2u, s_ms) > 0 &&
           tx_rollback_margin_ms(n - 1u, s_ms) > 0;
}

uint32_t tx_rollback_retry_offset_ms(uint32_t k)
{
    /* T9 分支（t_rb = t0 + 4600）以 t0 为原点的时刻表：t0 + 4600 + 1500k。
     * N = 7 时为 t0 + {4600, 6100, 7600, 9100, 10600, 12100, 13600}。
     * 实际调度一律以 t_rb 为原点（见 tx_pair.c 的 ROLLBACK_RETRY 分支），
     * 本函数只用于校验协议 §4.1.3（3）给出的这张 t0 原点表。 */
    return TX_ROLLBACK_RETRY_FIRST_MS + TX_ROLLBACK_RETRY_PERIOD_MS * k;
}

uint16_t tx_crc16_ccitt(const uint8_t *data, size_t length, uint16_t seed)
{
    uint16_t crc = seed;

    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0; i < length; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int bit = 0; bit < 8; bit++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint32_t tx_lcg_next(uint32_t *state)
{
    if (state == NULL) {
        return 0u;
    }
    *state = (*state * 1664525u) + 1013904223u;
    return *state;
}

uint32_t tx_elapsed_ms(uint32_t now_ms, uint32_t since_ms)
{
    return now_ms - since_ms; /* uint32 自然回绕即正确差值 */
}

/* =====================================================================
 * 出站队列
 * ===================================================================== */

void tx_outbox_init(tx_outbox_t *outbox)
{
    if (outbox == NULL) {
        return;
    }
    for (size_t i = 0; i < TX_OUTBOX_SIZE; i++) {
        outbox->entries[i].used = false;
    }
    outbox->count = 0;
    outbox->enqueued = 0;
    outbox->dropped = 0;
    outbox->merged = 0;
    outbox->critical_reject = 0;
}

void tx_outbox_clear(tx_outbox_t *outbox)
{
    if (outbox == NULL) {
        return;
    }
    for (size_t i = 0; i < TX_OUTBOX_SIZE; i++) {
        outbox->entries[i].used = false;
    }
    outbox->count = 0;
}

static size_t outbox_find_free(const tx_outbox_t *outbox)
{
    for (size_t i = 0; i < TX_OUTBOX_SIZE; i++) {
        if (!outbox->entries[i].used) {
            return i;
        }
    }
    return TX_OUTBOX_SIZE;
}

/* 找到优先级最低、最旧的非 sticky 条目，供 CRITICAL 抢占。 */
static size_t outbox_find_victim(const tx_outbox_t *outbox)
{
    size_t victim = TX_OUTBOX_SIZE;
    int victim_priority = -1;

    for (size_t i = 0; i < TX_OUTBOX_SIZE; i++) {
        const tx_outbox_entry_t *entry = &outbox->entries[i];
        if (!entry->used || entry->sticky) {
            continue;
        }
        if ((int)entry->priority > victim_priority) {
            victim_priority = (int)entry->priority;
            victim = i;
        }
    }
    return victim;
}

void tx_outbox_pop(tx_outbox_t *outbox)
{
    const tx_outbox_entry_t *head;

    if (outbox == NULL) {
        return;
    }
    head = tx_outbox_peek(outbox);
    if (head == NULL) {
        return;
    }
    for (size_t i = 0; i < TX_OUTBOX_SIZE; i++) {
        if (&outbox->entries[i] == head) {
            outbox->entries[i].used = false;
            break;
        }
    }
    if (outbox->count > 0) {
        outbox->count--;
    }
}

const tx_outbox_entry_t *tx_outbox_peek(const tx_outbox_t *outbox)
{
    const tx_outbox_entry_t *best = NULL;

    if (outbox == NULL) {
        return NULL;
    }
    for (size_t i = 0; i < TX_OUTBOX_SIZE; i++) {
        const tx_outbox_entry_t *entry = &outbox->entries[i];
        if (!entry->used) {
            continue;
        }
        if (best == NULL) {
            best = entry;
            continue;
        }
        /* 优先级数值越小越优先；同级保持数组顺序即入队顺序。 */
        if ((int)entry->priority < (int)best->priority) {
            best = entry;
        }
    }
    return best;
}

void tx_outbox_requeue_front(tx_outbox_t *outbox, const tx_outbox_entry_t *entry)
{
    size_t slot;

    if (outbox == NULL || entry == NULL) {
        return;
    }
    slot = outbox_find_free(outbox);
    if (slot == TX_OUTBOX_SIZE) {
        slot = outbox_find_victim(outbox);
        if (slot == TX_OUTBOX_SIZE) {
            outbox->dropped++;
            return;
        }
        outbox->entries[slot].used = false;
        outbox->count--;
    }
    outbox->entries[slot] = *entry;
    outbox->entries[slot].used = true;
    outbox->count++;
}

bool tx_outbox_push(tx_outbox_t *outbox, const tx_outbox_entry_t *entry)
{
    size_t slot;

    if (outbox == NULL || entry == NULL || entry->size == 0 ||
        entry->size > AGENT_PROTOCOL_MAX_PACKET_SIZE) {
        return false;
    }

    /* 鼠标移动合并：就地覆盖同类型 + 同 epoch 的可合并项。 */
    if (entry->mergeable_move) {
        for (size_t i = 0; i < TX_OUTBOX_SIZE; i++) {
            tx_outbox_entry_t *existing = &outbox->entries[i];
            if (existing->used && existing->mergeable_move &&
                existing->message_type == entry->message_type &&
                existing->motion_epoch == entry->motion_epoch) {
                bool was_sticky = existing->sticky;
                *existing = *entry;
                existing->used = true;
                existing->sticky = was_sticky || entry->sticky;
                outbox->merged++;
                return true;
            }
        }
    }

    slot = outbox_find_free(outbox);
    if (slot == TX_OUTBOX_SIZE) {
        if (!entry->sticky) {
            outbox->dropped++;
            return false;
        }
        /* CRITICAL 抢占：丢弃一个优先级最低的非 sticky 项腾位。 */
        slot = outbox_find_victim(outbox);
        if (slot == TX_OUTBOX_SIZE) {
            outbox->critical_reject++;
            return false;
        }
        outbox->entries[slot].used = false;
        outbox->count--;
        outbox->dropped++;
    }

    outbox->entries[slot] = *entry;
    outbox->entries[slot].used = true;
    outbox->count++;
    outbox->enqueued++;
    return true;
}

void tx_outbox_purge_air(tx_outbox_t *outbox, uint32_t watermark)
{
    if (outbox == NULL) {
        return;
    }
    for (size_t i = 0; i < TX_OUTBOX_SIZE; i++) {
        tx_outbox_entry_t *entry = &outbox->entries[i];
        if (entry->used && entry->motion_epoch != 0 &&
            entry->motion_epoch != AGENT_MOTION_EPOCH_RESERVED &&
            entry->motion_epoch <= watermark) {
            entry->used = false;
            if (outbox->count > 0) {
                outbox->count--;
            }
            outbox->dropped++;
        }
    }
}

/* =====================================================================
 * 通用小工具
 * ===================================================================== */

bool tx_secure_equal(const uint8_t *a, const uint8_t *b, size_t length)
{
    uint8_t diff = 0;

    if (a == NULL || b == NULL) {
        return a == b;
    }
    for (size_t i = 0; i < length; i++) {
        diff |= (uint8_t)(a[i] ^ b[i]);
    }
    return diff == 0u;
}
