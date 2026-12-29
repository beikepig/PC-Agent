#ifndef RX_POC_DIAG_H
#define RX_POC_DIAG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* POC-7/POC-8 实板诊断打点。仅 CONFIG_APP_POC_DIAG=y 时生效；
 * 生产构建中全部为空实现，不新增 CDC 命令，不触碰 Bond/NVS。 */

void poc_rx_init(const uint8_t active_mac[6], const uint8_t active_lmk[16],
                 uint8_t channel);
void poc_rx_on_recv_cb(const uint8_t src[6], const uint8_t *data, int len,
                       uint32_t ts_ms);
void poc_rx_on_send_cb(const uint8_t dst[6], uint8_t message_type,
                       uint32_t sequence, bool ok, uint32_t ts_ms);
void poc_rx_on_event_processed(const uint8_t src[6], const uint8_t *data,
                               int len, uint32_t ts_ms);
void poc_rx_on_op_timing(int op, uint64_t t0_us, uint64_t t1_us,
                         esp_err_t err);
/* POC-8 事务级打点：
 *   poc_rx_on_pvl_timing: kind 0=PVL/J0、1=R8/J1，测量触发包到达接收回调到
 *     提交计划 apply 完成的耗时（D_PVL_COMMIT）。
 *   poc_rx_on_rollback_plan_timing: kind 2=J2、4=J4，测量回滚计划执行耗时。
 *   poc_rx_on_rollback_timing: kind 2=J2、4=J4，测量 R11 定时器到期触发到
 *     回滚计划执行完成的整段耗时（D_RB）。 */
void poc_rx_on_pvl_timing(int kind, uint64_t plan_t0_us, uint64_t plan_t1_us,
                          bool ok);
void poc_rx_on_rollback_plan_timing(int kind, uint64_t plan_t0_us,
                                    uint64_t plan_t1_us, bool ok);
void poc_rx_on_rollback_timing(int kind, uint64_t t0_us, uint64_t t1_us,
                               bool ok);
/* 判断帧是否为 tx_nonce 全 0 的 POC 探针（正常 PAIR_REQUEST 使用随机 nonce）。 */
bool poc_rx_is_probe_packet(const uint8_t *data, size_t len);
/* POC-8 故障注入：HOLD 窗口内丢弃入站 LINK_REQUEST，模拟建链验证丢包，
 * 让 ACTIVE_UNVERIFIED 走到 T_VERIFY_UNCONFIRMED 到期（R11→J2/J4）。 */
bool poc_rx_should_hold_link_request(const uint8_t *data, size_t len);
void poc_rx_handle_command(const char *cmd, char *reply, size_t reply_size);
void poc_rx_mark_diag_send(void);
bool poc_rx_consume_diag_send(void);

#endif /* RX_POC_DIAG_H */
