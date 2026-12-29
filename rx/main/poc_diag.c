/*
 * RX POC-7/POC-8 diagnostic probes (CONFIG_APP_POC_DIAG only).
 *
 * Goals:
 *   - POC-7: characterize ESP-NOW same-MAC peer filtering across
 *     PEER_PLAIN / PEER_CANDIDATE(equivalent) / PEER_ACTIVE and
 *     plaintext/encrypted unicast probes.
 *   - POC-8: measure peer-swap, NVS commit, scheduling and send-callback
 *     primitives and run deterministic peer-swap cycles.
 *
 * Constraints:
 *   - Never prints LMK or sensitive payload bytes.
 *   - Never writes the Bond/NVS journal; POC8 NVS uses a scratch namespace
 *     that is erased at the end of the measurement.
 *   - Probes use PAIR_REQUEST-shaped frames with tx_nonce=0 so the normal
 *     pairing state machine rejects them without side effects.
 */

#include "poc_diag.h"

#if CONFIG_APP_POC_DIAG

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "agent_protocol.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#define POC_TAG "poc_rx"
#define POC_NVS_NS "poc_diag"
#define POC_MAX_CYCLES 120u

static uint8_t s_mac[AGENT_PROTOCOL_MAC_SIZE];
static uint8_t s_lmk[AGENT_PROTOCOL_LMK_SIZE];
static uint8_t s_channel = 1u;
static bool s_initialized;
static bool s_suppress_peer_log;
static volatile bool s_diag_send_pending;

static volatile uint32_t s_recv_cb_total;
static volatile uint32_t s_recv_app_total;
static volatile uint32_t s_recv_type[256];
static volatile uint32_t s_send_cb_ok;
static volatile uint32_t s_send_cb_fail;
static volatile uint32_t s_send_done_seq;
static volatile bool s_send_done_valid;
static volatile bool s_send_done_ok;
static volatile uint64_t s_send_done_us;
static uint32_t s_sched_max_ms;
static uint32_t s_sched_sum_ms;
static uint32_t s_sched_samples;

/* D_PVL_COMMIT 打点：触发包在接收回调里的到达时刻（微秒，esp_timer 时钟）。 */
static volatile uint64_t s_last_pair_confirm_us;
static volatile uint64_t s_last_link_request_us;
/* D_air_resp 独立测量：AIR 命令等待 TX 回显期间由接收回调记录回显到达时刻。 */
static volatile bool s_air_waiting;
static volatile bool s_air_echo_valid;
static volatile uint64_t s_air_echo_us;
/* POC-8 D_RB 故障注入：HOLD 截止时刻（微秒）。窗口内丢弃 LINK_REQUEST。 */
static volatile uint64_t s_hold_link_until_us;

static const char *mode_name(uint8_t mode)
{
    switch (mode) {
    case 0u: return "PLAIN";
    case 1u: return "CAND";
    case 2u: return "ACTIVE";
    default: return "UNKNOWN";
    }
}

static esp_err_t set_peer(uint8_t mode)
{
    if (!s_initialized || mode > 2u) {
        return ESP_ERR_INVALID_STATE;
    }
    uint64_t t0 = esp_timer_get_time();
    if (esp_now_is_peer_exist(s_mac)) {
        esp_err_t err = esp_now_del_peer(s_mac);
        if (err != ESP_OK) {
            return err;
        }
    }
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, s_mac, AGENT_PROTOCOL_MAC_SIZE);
    peer.channel = s_channel;
    peer.ifidx = WIFI_IF_STA;
    if (mode != 0u) {
        peer.encrypt = true;
        memcpy(peer.lmk, s_lmk, AGENT_PROTOCOL_LMK_SIZE);
    }
    esp_err_t err = esp_now_add_peer(&peer);
    uint64_t t1 = esp_timer_get_time();
    if (!s_suppress_peer_log) {
        ESP_LOGI(POC_TAG, "peer_set mode=%s del_add_us=%llu rc=%s", mode_name(mode),
                 (unsigned long long)(t1 - t0), esp_err_to_name(err));
    }
    return err;
}

/* 构造 tx_nonce=0 的 PAIR_REQUEST 形状探针；不会修改本端或对端 Bond。 */
static size_t make_probe(uint32_t sequence, uint8_t packet[64])
{
    agent_packet_header_t header;
    memset(&header, 0, sizeof(header));
    header.version = AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = sequence != 0u ? sequence : 1u;
    header.payload_length = 16u;

    agent_pair_request_payload_t payload;
    memset(&payload, 0, sizeof(payload));

    size_t size = 0u;
    if (agent_protocol_encode(&header, (const uint8_t *)&payload,
                              packet, 64u, &size) != AGENT_PROTOCOL_OK) {
        return 0u;
    }
    return size;
}

bool poc_rx_is_probe_packet(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u) {
        return false;
    }
    agent_packet_header_t header;
    agent_payload_view_t view;
    if (agent_protocol_decode(data, len, &header, &view) != AGENT_PROTOCOL_OK) {
        return false;
    }
    if (header.message_type != AGENT_MSG_PAIR_REQUEST || view.length != 16u) {
        return false;
    }
    /* 探针 tx_nonce 为全 0（小端 4 字节）。正常 PAIR_REQUEST 解码器会拒绝
     * tx_nonce=0，因此这里按原始负载字节判断，不能走 decode_pair_request。 */
    return view.data[0] == 0u && view.data[1] == 0u &&
           view.data[2] == 0u && view.data[3] == 0u;
}

bool poc_rx_should_hold_link_request(const uint8_t *data, size_t len)
{
    if (s_hold_link_until_us == 0u || data == NULL || len < 2u) {
        return false;
    }
    if (esp_timer_get_time() >= s_hold_link_until_us) {
        return false;
    }
    return data[1] == (uint8_t)AGENT_MSG_LINK_REQUEST;
}

void poc_rx_init(const uint8_t active_mac[6], const uint8_t active_lmk[16],
                 uint8_t channel)
{
    memcpy(s_mac, active_mac, AGENT_PROTOCOL_MAC_SIZE);
    memcpy(s_lmk, active_lmk, AGENT_PROTOCOL_LMK_SIZE);
    s_channel = channel != 0u ? channel : 1u;
    s_initialized = true;
    ESP_LOGI(POC_TAG, "diag enabled; target peer configured from active bond");
}

void poc_rx_mark_diag_send(void)
{
    s_diag_send_pending = true;
}

bool poc_rx_consume_diag_send(void)
{
    bool pending = s_diag_send_pending;
    s_diag_send_pending = false;
    return pending;
}

void poc_rx_on_recv_cb(const uint8_t src[6], const uint8_t *data, int len,
                       uint32_t ts_ms)
{
    (void)src;
    (void)ts_ms;
    uint8_t type = (len >= 2 && data != NULL) ? data[1] : 0u;
    s_recv_cb_total++;
    s_recv_type[type]++;
    bool quiet = (type == AGENT_MSG_HEARTBEAT) || (type == AGENT_MSG_STATUS);
    if (type == AGENT_MSG_PAIR_CONFIRM) {
        s_last_pair_confirm_us = (uint64_t)esp_timer_get_time();
    } else if (type == AGENT_MSG_LINK_REQUEST) {
        s_last_link_request_us = (uint64_t)esp_timer_get_time();
    } else if (type == AGENT_MSG_PAIR_REQUEST && s_air_waiting) {
        /* TX 回显的探针：记录到达接收回调的微秒时刻用于 AIR RTT。 */
        s_air_echo_us = (uint64_t)esp_timer_get_time();
        s_air_echo_valid = true;
        quiet = true;
    }
    if (!quiet) {
        ESP_LOGI(POC_TAG, "recv_cb t=%lu len=%d type=0x%02X total=%lu",
                 (unsigned long)ts_ms, len, (unsigned)type,
                 (unsigned long)s_recv_cb_total);
    }
}

void poc_rx_on_send_cb(const uint8_t dst[6], uint8_t message_type,
                       uint32_t sequence, bool ok, uint32_t ts_ms)
{
    (void)dst;
    if (ok) {
        s_send_cb_ok++;
    } else {
        s_send_cb_fail++;
    }
    if (message_type == AGENT_MSG_PAIR_REQUEST) {
        s_send_done_seq = sequence;
        s_send_done_ok = ok;
        s_send_done_us = (uint64_t)esp_timer_get_time();
        s_send_done_valid = true;
    }
    if (sequence != 0u &&
        message_type != AGENT_MSG_HEARTBEAT && message_type != AGENT_MSG_STATUS &&
        !(message_type == AGENT_MSG_PAIR_REQUEST && s_air_waiting)) {
        ESP_LOGI(POC_TAG, "send_cb t=%lu type=0x%02X seq=%lu ok=%d",
                 (unsigned long)ts_ms, (unsigned)message_type,
                 (unsigned long)sequence, (int)ok);
    }
}

void poc_rx_on_event_processed(const uint8_t src[6], const uint8_t *data,
                               int len, uint32_t ts_ms)
{
    (void)src;
    (void)data;
    (void)len;
    s_recv_app_total++;
    uint32_t delay = (uint32_t)(esp_log_timestamp() - ts_ms);
    if (delay < 10000u) {
        if (delay > s_sched_max_ms) {
            s_sched_max_ms = delay;
        }
        s_sched_sum_ms += delay;
        s_sched_samples++;
    }
}

void poc_rx_on_op_timing(int op, uint64_t t0_us, uint64_t t1_us, esp_err_t err)
{
    ESP_LOGI(POC_TAG, "op_timing op=%d us=%llu rc=%s", op,
             (unsigned long long)(t1_us - t0_us), esp_err_to_name(err));
}

void poc_rx_on_pvl_timing(int kind, uint64_t plan_t0_us, uint64_t plan_t1_us,
                          bool ok)
{
    uint64_t recv_us = (kind == 0) ? s_last_link_request_us
                                   : s_last_pair_confirm_us;
    uint64_t plan_us = plan_t1_us - plan_t0_us;
    uint64_t sched_us = 0u;
    uint64_t total_us = plan_us;
    if (recv_us != 0u && plan_t0_us >= recv_us &&
        plan_t0_us - recv_us < 10000000ULL) {
        sched_us = plan_t0_us - recv_us;
        total_us = plan_t1_us - recv_us;
    }
    ESP_LOGI(POC_TAG,
             "RESULT D_PVL_COMMIT kind=%s total_us=%llu plan_us=%llu sched_us=%llu ok=%d",
             kind == 0 ? "PVL" : "R8", (unsigned long long)total_us,
             (unsigned long long)plan_us, (unsigned long long)sched_us, (int)ok);
}

void poc_rx_on_rollback_plan_timing(int kind, uint64_t plan_t0_us,
                                    uint64_t plan_t1_us, bool ok)
{
    ESP_LOGI(POC_TAG, "RESULT D_RB_PLAN kind=%s plan_us=%llu ok=%d",
             kind == 2 ? "J2" : "J4",
             (unsigned long long)(plan_t1_us - plan_t0_us), (int)ok);
}

void poc_rx_on_rollback_timing(int kind, uint64_t t0_us, uint64_t t1_us,
                               bool ok)
{
    ESP_LOGI(POC_TAG, "RESULT D_RB kind=%s total_us=%llu ok=%d",
             kind == 2 ? "J2" : "J4", (unsigned long long)(t1_us - t0_us),
             (int)ok);
}

static int parse_uint(const char *text, uint32_t *out)
{
    if (text == NULL || *text == '\0') {
        return -1;
    }
    char *end = NULL;
    unsigned long value = strtoul(text, &end, 10);
    if (end == text || *end != '\0' || value > UINT32_MAX) {
        return -1;
    }
    *out = (uint32_t)value;
    return 0;
}

static void cmd_stats(char *reply, size_t reply_size)
{
    uint32_t pr = s_recv_type[AGENT_MSG_PAIR_REQUEST];
    uint32_t sched_avg = s_sched_samples != 0u ? s_sched_sum_ms / s_sched_samples : 0u;
    snprintf(reply, reply_size,
             "OK STATS cb=%lu app=%lu pr_cb=%lu send_ok=%lu send_fail=%lu sched_avg_ms=%lu sched_max_ms=%lu\r\n",
             (unsigned long)s_recv_cb_total, (unsigned long)s_recv_app_total,
             (unsigned long)pr, (unsigned long)s_send_cb_ok,
             (unsigned long)s_send_cb_fail, (unsigned long)sched_avg,
             (unsigned long)s_sched_max_ms);
}

/* POC-8: 100 次 ACTIVE -> PLAIN -> probe -> ACTIVE 确定性 peer 切换循环，
 * 记录每次 del/add 耗时、发送完成回调延迟与错误码。 */
static void cmd_cycles(uint32_t count, char *reply, size_t reply_size)
{
    if (count == 0u || count > POC_MAX_CYCLES) {
        snprintf(reply, reply_size, "ERR RANGE\r\n");
        return;
    }
    uint8_t packet[64];
    size_t size = make_probe(1u, packet);
    if (size == 0u) {
        snprintf(reply, reply_size, "ERR ENCODE\r\n");
        return;
    }
    uint32_t failures = 0u;
    uint64_t del_plain_sum = 0u;
    uint64_t add_plain_sum = 0u;
    uint64_t del_enc_sum = 0u;
    uint64_t add_enc_sum = 0u;
    uint64_t cb_wait_sum = 0u;
    uint64_t cb_wait_max = 0u;
    uint32_t cb_ok = 0u;
    uint32_t cb_missing = 0u;

    s_suppress_peer_log = true;
    for (uint32_t i = 0u; i < count; i++) {
        uint64_t t0 = esp_timer_get_time();
        esp_err_t e0 = esp_now_is_peer_exist(s_mac) ? esp_now_del_peer(s_mac) : ESP_OK;
        uint64_t t1 = esp_timer_get_time();
        esp_err_t e1 = set_peer(0u);
        uint64_t t2 = esp_timer_get_time();

        s_send_done_valid = false;
        size = make_probe(i + 1u, packet);
        poc_rx_mark_diag_send();
        esp_err_t es = (size != 0u) ? esp_now_send(s_mac, packet, size)
                                    : ESP_ERR_INVALID_SIZE;
        uint64_t t3 = esp_timer_get_time();

        bool got_cb = false;
        for (uint32_t wait = 0u; wait < 30u; wait++) {
            if (s_send_done_valid) {
                got_cb = true;
                break;
            }
            vTaskDelay(1);
        }
        uint64_t t4 = esp_timer_get_time();
        esp_err_t e2 = esp_now_is_peer_exist(s_mac) ? esp_now_del_peer(s_mac) : ESP_OK;
        uint64_t t5 = esp_timer_get_time();
        esp_err_t e3 = set_peer(2u);
        uint64_t t6 = esp_timer_get_time();

        del_plain_sum += (t1 - t0);
        add_plain_sum += (t2 - t1);
        cb_wait_sum += (t4 - t3);
        if (t4 - t3 > cb_wait_max) {
            cb_wait_max = t4 - t3;
        }
        del_enc_sum += (t5 - t4);
        add_enc_sum += (t6 - t5);
        if (got_cb && s_send_done_ok) {
            cb_ok++;
        } else {
            cb_missing++;
        }
        if (e0 != ESP_OK || e1 != ESP_OK || e2 != ESP_OK || e3 != ESP_OK ||
            es != ESP_OK || !got_cb) {
            failures++;
        }
        vTaskDelay(2);
    }
    s_suppress_peer_log = false;
    ESP_LOGI(POC_TAG,
             "RESULT CYCLES n=%lu fail=%lu cb_ok=%lu cb_missing=%lu del_p_avg_us=%llu add_p_avg_us=%llu del_e_avg_us=%llu add_e_avg_us=%llu cb_wait_avg_us=%llu cb_wait_max_us=%llu",
             (unsigned long)count, (unsigned long)failures,
             (unsigned long)cb_ok, (unsigned long)cb_missing,
             (unsigned long long)(del_plain_sum / count),
             (unsigned long long)(add_plain_sum / count),
             (unsigned long long)(del_enc_sum / count),
             (unsigned long long)(add_enc_sum / count),
             (unsigned long long)(cb_wait_sum / count),
             (unsigned long long)cb_wait_max);
    snprintf(reply, reply_size,
             "OK CYCLES n=%lu fail=%lu cb_ok=%lu cb_missing=%lu del_p_avg_us=%llu add_p_avg_us=%llu del_e_avg_us=%llu add_e_avg_us=%llu cb_wait_avg_us=%llu cb_wait_max_us=%llu\r\n",
             (unsigned long)count, (unsigned long)failures,
             (unsigned long)cb_ok, (unsigned long)cb_missing,
             (unsigned long long)(del_plain_sum / count),
             (unsigned long long)(add_plain_sum / count),
             (unsigned long long)(del_enc_sum / count),
             (unsigned long long)(add_enc_sum / count),
             (unsigned long long)(cb_wait_sum / count),
             (unsigned long long)cb_wait_max);
}

/* POC-8: 独立暂存命名空间测量 nvs_commit() 原语耗时，绝不触碰 Bond 键。 */
static void cmd_nvs(uint32_t count, char *reply, size_t reply_size)
{
    if (count == 0u || count > POC_MAX_CYCLES) {
        snprintf(reply, reply_size, "ERR RANGE\r\n");
        return;
    }
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(POC_NVS_NS, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        snprintf(reply, reply_size, "ERR NVS_OPEN %s\r\n", esp_err_to_name(err));
        return;
    }
    uint64_t sum_us = 0u;
    uint64_t max_us = 0u;
    uint32_t failures = 0u;
    for (uint32_t i = 0u; i < count; i++) {
        uint64_t t0 = esp_timer_get_time();
        err = nvs_set_u32(handle, "probe", i);
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        uint64_t t1 = esp_timer_get_time();
        uint64_t dt = t1 - t0;
        sum_us += dt;
        if (dt > max_us) {
            max_us = dt;
        }
        if (err != ESP_OK) {
            failures++;
        }
        if (i % 10u == 0u || i + 1u == count) {
            ESP_LOGI(POC_TAG, "nvs_cycle=%lu commit_us=%llu rc=%s",
                     (unsigned long)i, (unsigned long long)dt,
                     esp_err_to_name(err));
        }
        vTaskDelay(1);
    }
    (void)nvs_erase_key(handle, "probe");
    (void)nvs_commit(handle);
    nvs_close(handle);
    snprintf(reply, reply_size,
             "OK NVS n=%lu fail=%lu avg_us=%llu max_us=%llu\r\n",
             (unsigned long)count, (unsigned long)failures,
             (unsigned long long)(sum_us / count),
             (unsigned long long)max_us);
}

/* POC-8: D_air_resp 独立测量。RX 发送 tx_nonce=0 的 34B 探针并记录入队时刻，
 * TX 处于 ECHO ON 时立即回显同形探针；RX 在接收回调记录回显到达时刻，得到
 * RTT。单程空口时延估计 = (RTT - TX proc_us)/2（TX proc_us 由 TX 日志给出）。
 * 探针比 62B 的 pair_response 短，因此结果对方案 B 正余量不等式是保守的。 */
static void cmd_air(uint32_t count, char *reply, size_t reply_size)
{
    if (count == 0u || count > POC_MAX_CYCLES) {
        snprintf(reply, reply_size, "ERR RANGE\r\n");
        return;
    }
    uint32_t ok = 0u;
    uint32_t timeout = 0u;
    uint64_t rtt_sum = 0u;
    uint64_t rtt_max = 0u;
    uint64_t rtt_min = UINT64_MAX;
    for (uint32_t i = 0u; i < count; i++) {
        uint8_t packet[64];
        size_t size = make_probe(i + 1u, packet);
        if (size == 0u) {
            timeout++;
            continue;
        }
        s_air_echo_valid = false;
        s_air_waiting = true;
        uint64_t t0 = esp_timer_get_time();
        poc_rx_mark_diag_send();
        esp_err_t err = esp_now_send(s_mac, packet, size);
        bool got = false;
        if (err == ESP_OK) {
            for (uint32_t wait = 0u; wait < 100u; wait++) {
                if (s_air_echo_valid) {
                    got = true;
                    break;
                }
                vTaskDelay(1);
            }
        }
        s_air_waiting = false;
        if (got) {
            uint64_t rtt = s_air_echo_us - t0;
            rtt_sum += rtt;
            if (rtt > rtt_max) {
                rtt_max = rtt;
            }
            if (rtt < rtt_min) {
                rtt_min = rtt;
            }
            ok++;
        } else {
            timeout++;
        }
        /* 100 ms 间隔：避免探针突发把 CDC 日志环（4 KB）打满导致 OK AIR 被丢。 */
        vTaskDelay(10);
    }
    uint64_t rtt_avg = ok != 0u ? rtt_sum / ok : 0u;
    if (ok == 0u) {
        rtt_min = 0u;
    }
    ESP_LOGI(POC_TAG,
             "RESULT AIR n=%lu ok=%lu timeout=%lu rtt_avg_us=%llu rtt_min_us=%llu rtt_max_us=%llu",
             (unsigned long)count, (unsigned long)ok, (unsigned long)timeout,
             (unsigned long long)rtt_avg, (unsigned long long)rtt_min,
             (unsigned long long)rtt_max);
    snprintf(reply, reply_size,
             "OK AIR n=%lu ok=%lu timeout=%lu rtt_avg_us=%llu rtt_min_us=%llu rtt_max_us=%llu\r\n",
             (unsigned long)count, (unsigned long)ok, (unsigned long)timeout,
             (unsigned long long)rtt_avg, (unsigned long long)rtt_min,
             (unsigned long long)rtt_max);
}

void poc_rx_handle_command(const char *cmd, char *reply, size_t reply_size)
{
    if (!s_initialized || cmd == NULL || reply == NULL || reply_size < 24u) {
        return;
    }
    char verb[24];
    char arg1[24];
    char arg2[24];
    char arg3[24];
    int n = sscanf(cmd, "%23s %23s %23s %23s", verb, arg1, arg2, arg3);
    if (n < 1) {
        snprintf(reply, reply_size, "ERR ARGS\r\n");
        return;
    }
    uint32_t count = 0u;
    if (strcmp(verb, "7") == 0) {
        if (n >= 2 && strcmp(arg1, "PLAIN") == 0) {
            esp_err_t err = set_peer(0u);
            snprintf(reply, reply_size, "OK PEER PLAIN %s\r\n", esp_err_to_name(err));
        } else if (n >= 2 && strcmp(arg1, "CAND") == 0) {
            esp_err_t err = set_peer(1u);
            snprintf(reply, reply_size, "OK PEER CAND(active-lmk-equiv) %s\r\n",
                     esp_err_to_name(err));
        } else if (n >= 2 && (strcmp(arg1, "ACTIVE") == 0 ||
                              strcmp(arg1, "RESTORE") == 0)) {
            esp_err_t err = set_peer(2u);
            snprintf(reply, reply_size, "OK PEER ACTIVE %s\r\n",
                     esp_err_to_name(err));
        } else if (n >= 2 && strcmp(arg1, "STATS") == 0) {
            cmd_stats(reply, reply_size);
        } else if (n >= 3 && strcmp(arg1, "SEND") == 0 &&
                   parse_uint(arg2, &count) == 0 && count <= POC_MAX_CYCLES) {
            uint8_t packet[64];
            uint32_t ok = 0u;
            for (uint32_t i = 0u; i < count; i++) {
                size_t size = make_probe(i + 1u, packet);
                poc_rx_mark_diag_send();
                esp_err_t err = (size != 0u) ? esp_now_send(s_mac, packet, size)
                                             : ESP_ERR_INVALID_SIZE;
                if (err == ESP_OK) {
                    ok++;
                }
                ESP_LOGI(POC_TAG, "tx_send seq=%lu us=%llu rc=%s",
                         (unsigned long)(i + 1u),
                         (unsigned long long)esp_timer_get_time(),
                         esp_err_to_name(err));
                vTaskDelay(2);
            }
            snprintf(reply, reply_size, "OK SEND n=%lu enqueued=%lu\r\n",
                     (unsigned long)count, (unsigned long)ok);
        } else {
            snprintf(reply, reply_size, "ERR POC7 CMD\r\n");
        }
    } else if (strcmp(verb, "8") == 0) {
        if (n >= 2 && strcmp(arg1, "CYCLES") == 0 && n >= 3 &&
            parse_uint(arg2, &count) == 0) {
            cmd_cycles(count, reply, reply_size);
        } else if (n >= 2 && strcmp(arg1, "NVS") == 0 && n >= 3 &&
                   parse_uint(arg2, &count) == 0) {
            cmd_nvs(count, reply, reply_size);
        } else {
            snprintf(reply, reply_size, "ERR POC8 CMD\r\n");
        }
    } else if (strcmp(verb, "9") == 0) {
        if (n >= 2 && strcmp(arg1, "AIR") == 0 && n >= 3 &&
            parse_uint(arg2, &count) == 0) {
            cmd_air(count, reply, reply_size);
        } else if (n >= 2 && strcmp(arg1, "HOLD") == 0 && n >= 3 &&
                   parse_uint(arg2, &count) == 0 && count <= 20u) {
            s_hold_link_until_us =
                count == 0u
                    ? 0u
                    : (uint64_t)esp_timer_get_time() +
                          (uint64_t)count * 1000000ULL;
            snprintf(reply, reply_size, "OK HOLD link_s=%lu\r\n",
                     (unsigned long)count);
        } else {
            snprintf(reply, reply_size, "ERR POC8 AIR CMD\r\n");
        }
    } else {
        snprintf(reply, reply_size, "ERR POC CMD\r\n");
    }
}

#else /* !CONFIG_APP_POC_DIAG */

void poc_rx_init(const uint8_t active_mac[6], const uint8_t active_lmk[16],
                 uint8_t channel)
{
    (void)active_mac;
    (void)active_lmk;
    (void)channel;
}

void poc_rx_on_recv_cb(const uint8_t src[6], const uint8_t *data, int len,
                       uint32_t ts_ms)
{
    (void)src;
    (void)data;
    (void)len;
    (void)ts_ms;
}

void poc_rx_on_send_cb(const uint8_t dst[6], uint8_t message_type,
                       uint32_t sequence, bool ok, uint32_t ts_ms)
{
    (void)dst;
    (void)message_type;
    (void)sequence;
    (void)ok;
    (void)ts_ms;
}

void poc_rx_on_event_processed(const uint8_t src[6], const uint8_t *data,
                               int len, uint32_t ts_ms)
{
    (void)src;
    (void)data;
    (void)len;
    (void)ts_ms;
}

void poc_rx_on_op_timing(int op, uint64_t t0_us, uint64_t t1_us, esp_err_t err)
{
    (void)op;
    (void)t0_us;
    (void)t1_us;
    (void)err;
}

void poc_rx_on_pvl_timing(int kind, uint64_t plan_t0_us, uint64_t plan_t1_us,
                          bool ok)
{
    (void)kind;
    (void)plan_t0_us;
    (void)plan_t1_us;
    (void)ok;
}

void poc_rx_on_rollback_plan_timing(int kind, uint64_t plan_t0_us,
                                    uint64_t plan_t1_us, bool ok)
{
    (void)kind;
    (void)plan_t0_us;
    (void)plan_t1_us;
    (void)ok;
}

void poc_rx_on_rollback_timing(int kind, uint64_t t0_us, uint64_t t1_us,
                               bool ok)
{
    (void)kind;
    (void)t0_us;
    (void)t1_us;
    (void)ok;
}

void poc_rx_handle_command(const char *cmd, char *reply, size_t reply_size)
{
    (void)cmd;
    if (reply != NULL && reply_size > 0u) {
        reply[0] = '\0';
    }
}

bool poc_rx_is_probe_packet(const uint8_t *data, size_t len)
{
    (void)data;
    (void)len;
    return false;
}

bool poc_rx_should_hold_link_request(const uint8_t *data, size_t len)
{
    (void)data;
    (void)len;
    return false;
}

#endif /* CONFIG_APP_POC_DIAG */
