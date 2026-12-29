#ifndef TX_POC_DIAG_H
#define TX_POC_DIAG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* TX POC-7/POC-8 diagnostic probes (CONFIG_APP_POC_DIAG only). */

void poc_tx_init(const uint8_t peer_mac[6], const uint8_t active_lmk[16],
                 uint8_t channel);
void poc_tx_on_recv_cb(const uint8_t src[6], const uint8_t *data, int len,
                       uint32_t ts_ms);
void poc_tx_on_send_cb(bool ok, uint32_t ts_ms);
void poc_tx_on_op_timing(int op, uint64_t t0_us, uint64_t t1_us,
                         esp_err_t err);
void poc_tx_task(void *arg);
/* POC-8 故障注入：丢弃 pair_confirm 的 ACK 与 LINK_ACK（仅诊断构建，默认关闭）。 */
bool poc_tx_should_drop_packet(const uint8_t *data, size_t len);

#endif /* TX_POC_DIAG_H */
