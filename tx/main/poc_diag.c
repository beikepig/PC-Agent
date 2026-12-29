/*
 * TX POC-7/POC-8 diagnostic probes (CONFIG_APP_POC_DIAG only).
 * Uses the native USB Serial/JTAG COM port for diagnostic commands; no
 * production UART command interface, no Bond/NVS modification, no LMK output.
 */

#include "poc_diag.h"

#if CONFIG_APP_POC_DIAG

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "agent_protocol.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define POC_TAG "poc_tx"
#define POC_MAX_COUNT 120u
#define BROADCAST_MAC {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}

static uint8_t s_mac[AGENT_PROTOCOL_MAC_SIZE];
static uint8_t s_lmk[AGENT_PROTOCOL_LMK_SIZE];
static uint8_t s_channel = 1u;
static bool s_initialized;
static bool s_echo_enabled;
static volatile bool s_echo_pending;
static volatile uint64_t s_echo_recv_us;
static volatile uint32_t s_recv_cb_total;
static volatile uint32_t s_recv_type[256];
static volatile uint32_t s_send_cb_ok;
static volatile uint32_t s_send_cb_fail;
static volatile uint32_t s_send_done_seq;
static volatile bool s_send_done_valid;
static volatile bool s_send_done_ok;
static volatile uint64_t s_send_done_us;
/* POC-8 D_RB 故障注入：置位后丢弃入站 ACK/LINK_ACK，模拟确认应答丢失，
 * 使 TX 停在 CONFIRMING→FALLBACK→T9 回滚而不提升候选、不完成 R12 验证。
 * 仅诊断构建可用，默认关闭。 */
static volatile bool s_drop_ack;

bool poc_tx_should_drop_packet(const uint8_t *data, size_t len)
{
    if (!s_drop_ack || data == NULL || len == 0u) {
        return false;
    }
    agent_packet_header_t header;
    agent_payload_view_t view;
    if (agent_protocol_decode(data, len, &header, &view) != AGENT_PROTOCOL_OK) {
        return false;
    }
    if (header.message_type == AGENT_MSG_LINK_ACK) {
        return true;
    }
    if (header.message_type == AGENT_MSG_ACK) {
        agent_ack_payload_t ack;
        if (agent_protocol_decode_ack(view.data, view.length, &ack) !=
            AGENT_PROTOCOL_OK) {
            return false;
        }
        /* 只丢弃 pair_confirm 的 ACK；rebind_request 等握手 ACK 必须保留。 */
        return ack.original_message_type == AGENT_MSG_PAIR_CONFIRM;
    }
    return false;
}

static esp_err_t set_peer(bool plain)
{
    if (!s_initialized) {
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
    if (!plain) {
        peer.encrypt = true;
        memcpy(peer.lmk, s_lmk, AGENT_PROTOCOL_LMK_SIZE);
    }
    esp_err_t err = esp_now_add_peer(&peer);
    uint64_t t1 = esp_timer_get_time();
    ESP_LOGI(POC_TAG, "peer_set mode=%s del_add_us=%llu rc=%s",
             plain ? "PLAIN" : "ENC", (unsigned long long)(t1 - t0),
             esp_err_to_name(err));
    return err;
}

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

static esp_err_t ensure_broadcast_peer(void)
{
    const uint8_t bcast[AGENT_PROTOCOL_MAC_SIZE] = BROADCAST_MAC;
    if (esp_now_is_peer_exist(bcast)) {
        return ESP_OK;
    }
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, bcast, AGENT_PROTOCOL_MAC_SIZE);
    peer.channel = s_channel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    return esp_now_add_peer(&peer);
}

void poc_tx_init(const uint8_t peer_mac[6], const uint8_t active_lmk[16],
                 uint8_t channel)
{
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t usj_cfg =
            USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        esp_err_t usj_err = usb_serial_jtag_driver_install(&usj_cfg);
        if (usj_err != ESP_OK) {
            ESP_LOGE(POC_TAG, "usj driver install failed rc=%s",
                     esp_err_to_name(usj_err));
            return;
        }
    }
    memcpy(s_mac, peer_mac, AGENT_PROTOCOL_MAC_SIZE);
    memcpy(s_lmk, active_lmk, AGENT_PROTOCOL_LMK_SIZE);
    s_channel = channel != 0u ? channel : 1u;
    s_initialized = true;
    ESP_LOGI(POC_TAG, "diag enabled; target peer configured from active bond");
}

void poc_tx_on_recv_cb(const uint8_t src[6], const uint8_t *data, int len,
                       uint32_t ts_ms)
{
    (void)src;
    uint8_t type = (len >= 2 && data != NULL) ? data[1] : 0u;
    s_recv_cb_total++;
    s_recv_type[type]++;
    if (s_echo_enabled && type == AGENT_MSG_PAIR_REQUEST) {
        s_echo_recv_us = esp_timer_get_time();
        s_echo_pending = true;
    }
    ESP_LOGI(POC_TAG, "recv_cb t=%lu len=%d type=0x%02X total=%lu",
             (unsigned long)ts_ms, len, (unsigned)type,
             (unsigned long)s_recv_cb_total);
}

void poc_tx_on_send_cb(bool ok, uint32_t ts_ms)
{
    if (ok) {
        s_send_cb_ok++;
    } else {
        s_send_cb_fail++;
    }
    s_send_done_seq++;
    s_send_done_ok = ok;
    s_send_done_us = (uint64_t)esp_timer_get_time();
    s_send_done_valid = true;
    ESP_LOGI(POC_TAG, "send_cb t=%lu ok=%d total_ok=%lu total_fail=%lu",
             (unsigned long)ts_ms, (int)ok,
             (unsigned long)s_send_cb_ok, (unsigned long)s_send_cb_fail);
}

void poc_tx_on_op_timing(int op, uint64_t t0_us, uint64_t t1_us, esp_err_t err)
{
    ESP_LOGI(POC_TAG, "op_timing op=%d us=%llu rc=%s", op,
             (unsigned long long)(t1_us - t0_us), esp_err_to_name(err));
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

static void handle_command(const char *cmd)
{
    char verb[24], arg1[24], arg2[24], arg3[24];
    int n = sscanf(cmd, "%23s %23s %23s %23s", verb, arg1, arg2, arg3);
    if (n < 1 || !s_initialized) {
        ESP_LOGW(POC_TAG, "cmd invalid");
        return;
    }
    if (strcmp(verb, "7") == 0) {
        if (n >= 2 && strcmp(arg1, "PLAIN") == 0) {
            ESP_LOGI(POC_TAG, "RESULT PEER PLAIN %s",
                     esp_err_to_name(set_peer(true)));
        } else if (n >= 2 && (strcmp(arg1, "ENC") == 0 ||
                              strcmp(arg1, "RESTORE") == 0)) {
            ESP_LOGI(POC_TAG, "RESULT PEER ENC %s",
                     esp_err_to_name(set_peer(false)));
        } else if (n >= 2 && strcmp(arg1, "STATS") == 0) {
            ESP_LOGI(POC_TAG,
                     "RESULT STATS cb=%lu pr_cb=%lu send_ok=%lu send_fail=%lu",
                     (unsigned long)s_recv_cb_total,
                     (unsigned long)s_recv_type[AGENT_MSG_PAIR_REQUEST],
                     (unsigned long)s_send_cb_ok,
                     (unsigned long)s_send_cb_fail);
        } else if (n >= 4 && strcmp(arg1, "SEND") == 0) {
            char count_text[24] = {0};
            uint32_t count = 0u;
            bool plain = strcmp(arg2, "PLAIN") == 0;
            bool bcast = strcmp(arg3, "BCAST") == 0;
            if (sscanf(cmd, "%23s %23s %23s %23s %23s", verb, arg1, arg2,
                       arg3, count_text) == 5 &&
                parse_uint(count_text, &count) == 0 && count <= POC_MAX_COUNT &&
                (plain || strcmp(arg2, "ENC") == 0) &&
                (bcast || strcmp(arg3, "UNI") == 0)) {
                esp_err_t peer_err = ESP_OK;
                if (bcast) {
                    peer_err = ensure_broadcast_peer();
                } else {
                    peer_err = set_peer(plain);
                }
                const uint8_t bcast_mac[AGENT_PROTOCOL_MAC_SIZE] = BROADCAST_MAC;
                const uint8_t *dst = bcast ? bcast_mac : s_mac;
                for (uint32_t i = 0u; i < count; i++) {
                    uint8_t packet[64];
                    size_t size = make_probe(i + 1u, packet);
                    esp_err_t err = (size != 0u) ? esp_now_send(dst, packet, size)
                                                 : ESP_ERR_INVALID_SIZE;
                    ESP_LOGI(POC_TAG,
                             "tx_send mode=%s dst=%s seq=%lu us=%llu rc=%s",
                             bcast ? "BCAST" : (plain ? "PLAIN" : "ENC"),
                             bcast ? "BCAST" : "UNI", (unsigned long)(i + 1u),
                             (unsigned long long)esp_timer_get_time(),
                             esp_err_to_name(err));
                    vTaskDelay(2);
                }
                if (!bcast) {
                    (void)set_peer(false);
                }
                ESP_LOGI(POC_TAG, "RESULT SEND count=%lu peer_rc=%s",
                         (unsigned long)count, esp_err_to_name(peer_err));
            } else {
                ESP_LOGW(POC_TAG, "RESULT ERR SEND ARGS");
            }
        } else {
            ESP_LOGW(POC_TAG, "RESULT ERR POC7 CMD");
        }
    } else if (strcmp(verb, "8") == 0) {
        uint32_t count = 0u;
        if (n >= 2 && strcmp(arg1, "ECHO") == 0) {
            s_echo_enabled = (n >= 3 && strcmp(arg2, "ON") == 0);
            ESP_LOGI(POC_TAG, "RESULT ECHO=%d", (int)s_echo_enabled);
        } else if (n >= 3 && strcmp(arg1, "CYCLES") == 0 &&
                   parse_uint(arg2, &count) == 0 && count <= POC_MAX_COUNT) {
            uint8_t packet[64];
            size_t size = make_probe(1u, packet);
            uint32_t failures = 0u, cb_ok = 0u, cb_missing = 0u;
            uint64_t del_sum = 0u, add_sum = 0u, cb_wait_sum = 0u;
            for (uint32_t i = 0u; i < count; i++) {
                uint64_t t0 = esp_timer_get_time();
                esp_err_t e0 = esp_now_is_peer_exist(s_mac)
                                   ? esp_now_del_peer(s_mac) : ESP_OK;
                uint64_t t1 = esp_timer_get_time();
                esp_err_t e1 = set_peer(true);
                uint64_t t2 = esp_timer_get_time();
                s_send_done_valid = false;
                size = make_probe(i + 1u, packet);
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
                esp_err_t e2 = esp_now_is_peer_exist(s_mac)
                                   ? esp_now_del_peer(s_mac) : ESP_OK;
                uint64_t t5 = esp_timer_get_time();
                esp_err_t e3 = set_peer(false);
                uint64_t t6 = esp_timer_get_time();
                del_sum += (t1 - t0) + (t5 - t4);
                add_sum += (t2 - t1) + (t6 - t5);
                cb_wait_sum += (t4 - t3);
                if (got_cb && s_send_done_ok) {
                    cb_ok++;
                } else {
                    cb_missing++;
                }
                if (e0 != ESP_OK || e1 != ESP_OK || es != ESP_OK ||
                    e2 != ESP_OK || e3 != ESP_OK || !got_cb) {
                    failures++;
                }
                ESP_LOGI(POC_TAG,
                         "cycle=%lu del_us=%llu add_us=%llu cb_wait_us=%llu cb_ok=%d rc=%d/%d/%d/%d/%d",
                         (unsigned long)i,
                         (unsigned long long)((t1 - t0) + (t5 - t4)),
                         (unsigned long long)((t2 - t1) + (t6 - t5)),
                         (unsigned long long)(t4 - t3),
                         (int)(got_cb && s_send_done_ok),
                         (int)e0, (int)e1, (int)es, (int)e2, (int)e3);
                vTaskDelay(2);
            }
            ESP_LOGI(POC_TAG,
                     "RESULT CYCLES n=%lu fail=%lu cb_ok=%lu cb_missing=%lu del_avg_us=%llu add_avg_us=%llu cb_wait_avg_us=%llu",
                     (unsigned long)count, (unsigned long)failures,
                     (unsigned long)cb_ok, (unsigned long)cb_missing,
                     (unsigned long long)(del_sum / (2u * count)),
                     (unsigned long long)(add_sum / (2u * count)),
                     (unsigned long long)(cb_wait_sum / count));
        } else {
            ESP_LOGW(POC_TAG, "RESULT ERR POC8 CMD");
        }
    } else if (strcmp(verb, "9") == 0) {
        if (n >= 2 && strcmp(arg1, "DROPACK") == 0) {
            s_drop_ack = (n >= 3 && strcmp(arg2, "ON") == 0);
            ESP_LOGI(POC_TAG, "RESULT DROPACK=%d", (int)s_drop_ack);
        } else {
            ESP_LOGW(POC_TAG, "RESULT ERR POC9 CMD");
        }
    } else {
        ESP_LOGW(POC_TAG, "RESULT ERR POC CMD");
    }
}

void poc_tx_task(void *arg)
{
    (void)arg;
    char line[64];
    size_t length = 0u;
    uint32_t last_seq = 0u;
    while (true) {
        if (!s_initialized || !usb_serial_jtag_is_driver_installed()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        uint8_t bytes[32];
        int read = usb_serial_jtag_read_bytes(bytes, sizeof(bytes), pdMS_TO_TICKS(20));
        if (read > 0) {
            for (int i = 0; i < read; i++) {
                char ch = (char)bytes[i];
                if (ch == '\r' || ch == '\n') {
                    line[length] = '\0';
                    if (length > 0u) {
                        ESP_LOGI(POC_TAG, "CMD %s", line);
                        handle_command(line);
                    }
                    length = 0u;
                } else if (length + 1u < sizeof(line)) {
                    line[length++] = ch;
                } else {
                    length = 0u;
                }
            }
        }
        if (s_echo_pending) {
            s_echo_pending = false;
            uint64_t proc_us = esp_timer_get_time() - s_echo_recv_us;
            uint8_t packet[64];
            size_t size = make_probe(++last_seq, packet);
            esp_err_t err = (size != 0u) ? esp_now_send(s_mac, packet, size)
                                         : ESP_ERR_INVALID_SIZE;
            ESP_LOGI(POC_TAG, "echo_reply proc_us=%llu seq=%lu rc=%s",
                     (unsigned long long)proc_us, (unsigned long)last_seq,
                     esp_err_to_name(err));
        }
    }
}

#else /* !CONFIG_APP_POC_DIAG */

void poc_tx_init(const uint8_t peer_mac[6], const uint8_t active_lmk[16],
                 uint8_t channel)
{
    (void)peer_mac;
    (void)active_lmk;
    (void)channel;
}

void poc_tx_on_recv_cb(const uint8_t src[6], const uint8_t *data, int len,
                       uint32_t ts_ms)
{
    (void)src;
    (void)data;
    (void)len;
    (void)ts_ms;
}

void poc_tx_on_send_cb(bool ok, uint32_t ts_ms)
{
    (void)ok;
    (void)ts_ms;
}

void poc_tx_on_op_timing(int op, uint64_t t0_us, uint64_t t1_us, esp_err_t err)
{
    (void)op;
    (void)t0_us;
    (void)t1_us;
    (void)err;
}

void poc_tx_task(void *arg)
{
    (void)arg;
}

bool poc_tx_should_drop_packet(const uint8_t *data, size_t len)
{
    (void)data;
    (void)len;
    return false;
}

#endif /* CONFIG_APP_POC_DIAG */
