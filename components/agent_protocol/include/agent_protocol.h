#ifndef AGENT_PROTOCOL_H
#define AGENT_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 对应文档：.trae/documents/esp32-1.85b-communication-protocol.md（V1.2 冻结）。
 * 本文件为纯 C，不依赖任何 ESP-IDF 头，可在主机测试与目标构建之间共享。
 */

#define AGENT_PROTOCOL_VERSION 1u
#define AGENT_PROTOCOL_HEADER_SIZE 18u
#define AGENT_PROTOCOL_MAX_PACKET_SIZE 250u
#define AGENT_PROTOCOL_MAX_PAYLOAD_SIZE \
    (AGENT_PROTOCOL_MAX_PACKET_SIZE - AGENT_PROTOCOL_HEADER_SIZE)

#define AGENT_MOTION_EPOCH_RESERVED UINT32_MAX
#define AGENT_PROTOCOL_FLAG_RELIABLE (1u << 0)
#define AGENT_PROTOCOL_FLAG_ACK_REQUEST (1u << 1)
#define AGENT_PROTOCOL_FLAG_ACK_RESPONSE (1u << 2)
#define AGENT_PROTOCOL_FLAG_KNOWN_MASK                                     \
    (AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST |     \
     AGENT_PROTOCOL_FLAG_ACK_RESPONSE)

/* 7.7 尺寸与容量常量 */
#define AGENT_PROTOCOL_AUDIO_HEADER_SIZE 4u
#define AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE 164u
#define AGENT_PROTOCOL_AUDIO_FRAME_SAMPLES 80u
#define AGENT_PROTOCOL_OTA_CHUNK_HEADER_SIZE 16u
#define AGENT_PROTOCOL_OTA_DATA_MAX_SIZE 216u
#define AGENT_PROTOCOL_MAC_SIZE 6u
#define AGENT_PROTOCOL_SHA256_SIZE 32u
#define AGENT_PROTOCOL_LMK_SIZE 16u

/* 7.2 capability_bitmap */
#define AGENT_CAP_AIR_MOUSE_EPOCH_V1 0x0001u
#define AGENT_CAP_UNIFIED_ACK_V1 0x0002u
#define AGENT_CAP_AUDIO_PCM_16K_5MS 0x0004u
#define AGENT_CAP_OTA_RELAY_V1 0x0008u
#define AGENT_CAP_PAIR_LMK_V1 0x0010u
#define AGENT_CAP_STATUS_V1 0x0020u
#define AGENT_CAP_KNOWN_MASK 0x003Fu
#define AGENT_CAP_RESERVED_MASK 0xFFC0u

/* 7.5 status.state_bitmap */
#define AGENT_STATUS_USB_CONFIGURED 0x00000001u
#define AGENT_STATUS_USB_SUSPENDED 0x00000002u
#define AGENT_STATUS_UAC_STREAMING 0x00000004u
#define AGENT_STATUS_HID_READY 0x00000008u
#define AGENT_STATUS_PTT_ACTIVE 0x00000010u
#define AGENT_STATUS_AIR_GATED_OPEN 0x00000020u
#define AGENT_STATUS_OTA_ACTIVE 0x00000040u
#define AGENT_STATUS_PAIR_WINDOW_OPEN 0x00000080u
#define AGENT_STATUS_BOND_ACTIVE 0x00000100u
#define AGENT_STATUS_FORCE_STOPPED 0x00000200u
#define AGENT_STATUS_KNOWN_MASK 0x000003FFu
#define AGENT_STATUS_RESERVED_MASK 0xFFFFFC00u

typedef enum {
    AGENT_MSG_LINK_REQUEST = 0x01,
    AGENT_MSG_LINK_ACK = 0x02,
    AGENT_MSG_STATUS = 0x03,
    AGENT_MSG_ACK = 0x04,
    AGENT_MSG_PAIR_ADVERTISE = 0x05,
    AGENT_MSG_PAIR_REQUEST = 0x06,
    AGENT_MSG_PAIR_RESPONSE = 0x07,
    AGENT_MSG_PAIR_CONFIRM = 0x08,
    AGENT_MSG_REBIND_REQUEST = 0x09,
    AGENT_MSG_PTT_START = 0x10,
    AGENT_MSG_PTT_STOP = 0x11,
    AGENT_MSG_AUDIO = 0x12,
    AGENT_MSG_SET_TARGET_APP = 0x13,
    AGENT_MSG_HEARTBEAT = 0x14,
    AGENT_MSG_AIR_MOTION_CONTROL = 0x20,
    AGENT_MSG_MOUSE_MOVE = 0x21,
    AGENT_MSG_MOUSE_CLICK = 0x22,
    AGENT_MSG_MOUSE_SCROLL = 0x23,
    AGENT_MSG_CONFIRM = 0x24,
    AGENT_MSG_CANCEL = 0x25,
    AGENT_MSG_OTA_BEGIN = 0x40,
    AGENT_MSG_OTA_CHUNK = 0x41,
    AGENT_MSG_OTA_ACK = 0x42,
    AGENT_MSG_OTA_END = 0x43,
    AGENT_MSG_OTA_ABORT = 0x44,
    AGENT_MSG_OTA_STATUS = 0x45,
    AGENT_MSG_OTA_MANIFEST_CHUNK = 0x46,
    AGENT_MSG_OTA_CHANNEL_PREPARE = 0x47,
    AGENT_MSG_OTA_CHANNEL_SWITCH = 0x48,
    AGENT_MSG_OTA_CHANNEL_RESTORE = 0x49,
    AGENT_MSG_REBOOT_ALLOWED = 0x4A,
    /* 4.1.1 ota_status_query -> ota_status；解决 OTA 异步实时包丢失后无恢复路径 */
    AGENT_MSG_OTA_STATUS_QUERY = 0x4B,
} agent_message_type_t;

typedef enum {
    AGENT_PROTOCOL_OK = 0,
    AGENT_PROTOCOL_ERR_ARG = -1,
    AGENT_PROTOCOL_ERR_LENGTH = -2,
    AGENT_PROTOCOL_ERR_VERSION = -3,
    AGENT_PROTOCOL_ERR_MESSAGE = -4,
    AGENT_PROTOCOL_ERR_FLAGS = -5,
    AGENT_PROTOCOL_ERR_VALUE = -6,
} agent_protocol_status_t;

/*
 * 10.1 空口错误码（非负 u16）。
 * status.last_error 与 ota_status.last_error 只能取本枚举的值；
 * agent_protocol_status_t 是本地 C 返回码，禁止直接写入空口字段。
 */
typedef enum {
    AGENT_AIR_ERR_NONE = 0,
    AGENT_AIR_ERR_PROTOCOL_LENGTH = 1,
    AGENT_AIR_ERR_PROTOCOL_VERSION = 2,
    AGENT_AIR_ERR_PROTOCOL_MESSAGE = 3,
    AGENT_AIR_ERR_PROTOCOL_FLAGS = 4,
    AGENT_AIR_ERR_PROTOCOL_VALUE = 5,
    AGENT_AIR_ERR_SESSION_MISMATCH = 6,
    AGENT_AIR_ERR_SEQUENCE_STALE = 7,
    AGENT_AIR_ERR_EPOCH_STALE = 8,
    AGENT_AIR_ERR_USB_NOT_READY = 9,
    AGENT_AIR_ERR_UAC_NOT_STREAMING = 10,
    AGENT_AIR_ERR_HID_NOT_READY = 11,
    AGENT_AIR_ERR_PTT_WATCHDOG = 12,
    AGENT_AIR_ERR_LINK_LOSS = 13,
    AGENT_AIR_ERR_BOND_MISSING = 14,
    AGENT_AIR_ERR_AUTH_FAIL = 15,
    AGENT_AIR_ERR_NVS_FAIL = 16,
    AGENT_AIR_ERR_OTA_HASH_FAIL = 17,
    AGENT_AIR_ERR_OTA_SIGN_FAIL = 18,
    AGENT_AIR_ERR_OTA_SLOT_FAIL = 19,
    AGENT_AIR_ERR_OTA_VERSION_ROLLBACK = 20,
    AGENT_AIR_ERR_AUDIO_UNDERRUN = 21,
    AGENT_AIR_ERR_QUEUE_OVERFLOW = 22,
    AGENT_AIR_ERR_TARGET_MISMATCH = 23,
} agent_air_error_t;

/* 10.2 本地返回码 -> 空口错误码，纯函数映射，禁止各处手写 (uint16_t)status。 */
uint16_t agent_air_error_from_status(agent_protocol_status_t status);

/* 4.1.2 result 枚举 */
typedef enum {
    AGENT_RESULT_ACCEPT = 0,
    AGENT_RESULT_BUSY = 1,
    AGENT_RESULT_BAD_STATE = 2,
    AGENT_RESULT_USB_NOT_READY = 3,
    AGENT_RESULT_EXPIRED = 4,
    /*
     * V1.2：值 5 保留占位，不得出现在空口。重复请求一律逐字节重发首次执行时
     * 缓存的原始响应（result 保持首次结果），本枚举仅供本地 dup_replay_count 统计。
     */
    AGENT_RESULT_DUPLICATE_RESERVED = 5,
    AGENT_RESULT_AUTH_FAIL = 6,
    AGENT_RESULT_INTERNAL = 7,
} agent_result_t;

/* 7.1 target / platform / reason */
typedef enum {
    AGENT_TARGET_WORKBUDDY = 0,
    AGENT_TARGET_TRAE = 1,
    AGENT_TARGET_MIC_ONLY = 2,
} agent_target_t;

typedef enum {
    AGENT_PLATFORM_WINDOWS = 0,
    AGENT_PLATFORM_MACOS = 1,
    AGENT_PLATFORM_LINUX = 2,
} agent_platform_t;

typedef enum {
    AGENT_PTT_REASON_UNSPECIFIED = 0,
    AGENT_PTT_REASON_USER_PRESS = 1,
    AGENT_PTT_REASON_USER_RELEASE = 2,
    AGENT_PTT_REASON_WATCHDOG_TIMEOUT = 3,
    AGENT_PTT_REASON_AIR_CONFLICT = 4,
    AGENT_PTT_REASON_OTA_INTERRUPT = 5,
    AGENT_PTT_REASON_LINK_LOSS = 6,
    AGENT_PTT_REASON_MODE_SWITCH = 7,
    AGENT_PTT_REASON_USER_CANCEL = 8,
} agent_ptt_reason_t;

/* 6.9 rebind_request.reason */
typedef enum {
    AGENT_REBIND_REASON_USER_REQUEST = 0,
    AGENT_REBIND_REASON_LOST_PEER = 1,
    AGENT_REBIND_REASON_FACTORY_RESET = 2,
} agent_rebind_reason_t;

/* 7.3 audio_format */
typedef enum {
    AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS = 0,
} agent_audio_format_t;

/* 7.6 ota_status.state */
typedef enum {
    AGENT_OTA_STATE_IDLE = 0,
    AGENT_OTA_STATE_MANIFEST = 1,
    AGENT_OTA_STATE_SLOT_PREPARED = 2,
    AGENT_OTA_STATE_RECEIVING = 3,
    AGENT_OTA_STATE_VERIFYING = 4,
    AGENT_OTA_STATE_READY_REBOOT = 5,
    AGENT_OTA_STATE_SELFTEST = 6,
    AGENT_OTA_STATE_VALID = 7,
    AGENT_OTA_STATE_ROLLED_BACK = 8,
    AGENT_OTA_STATE_FAILED = 9,
    AGENT_OTA_STATE_ABORTED = 10,
} agent_ota_state_t;

/* 6.13 ota_ack.window_state */
typedef enum {
    AGENT_OTA_WINDOW_OK = 0,
    AGENT_OTA_WINDOW_BACKPRESSURE = 1,
    AGENT_OTA_WINDOW_REQUEST_RESEND = 2,
} agent_ota_window_state_t;

/*
 * 6.13 ota_begin.target / ota_channel_prepare.target（固件目标设备）。
 * 与 7.1 的目标应用枚举 agent_target_t 是两个不同枚举，不得混用。
 * V1.2 起固定为 0=RX，1=TX 已废止（本协议不承载 TX 自身固件更新）。
 */
typedef enum {
    AGENT_OTA_TARGET_RX = 0,
} agent_ota_target_t;

/* 7.6.1 ota_begin.restart_policy */
typedef enum {
    AGENT_OTA_RESTART_NEVER_AUTO = 0,
    AGENT_OTA_RESTART_PREAUTHORIZED = 1,
} agent_ota_restart_policy_t;

/* 6.13 ota_begin.build_type */
typedef enum {
    AGENT_OTA_BUILD_DEBUG = 0,
    AGENT_OTA_BUILD_RELEASE = 1,
} agent_ota_build_type_t;

/* 6.10 heartbeat.sender_role */
typedef enum {
    AGENT_HEARTBEAT_SENDER_TX = 0,
    AGENT_HEARTBEAT_SENDER_RX = 1,
} agent_heartbeat_role_t;

/* 6.6 mouse_click.button */
typedef enum {
    AGENT_MOUSE_BUTTON_LEFT = 0,
    AGENT_MOUSE_BUTTON_RIGHT = 1,
} agent_mouse_button_t;

typedef struct {
    uint8_t version;
    uint8_t message_type;
    uint16_t flags;
    uint32_t session;
    uint32_t sequence;
    uint32_t ack;
    uint16_t payload_length;
} agent_packet_header_t;

typedef struct {
    const uint8_t *data;
    size_t length;
} agent_payload_view_t;

typedef enum {
    AGENT_AIR_DEACTIVATE = 0,
    AGENT_AIR_ACTIVATE = 1,
} agent_air_control_state_t;

typedef enum {
    AGENT_AIR_MODE_NONE = 0,
    AGENT_AIR_MODE_MOVE = 1,
    AGENT_AIR_MODE_SCROLL = 2,
} agent_air_mode_t;

typedef enum {
    AGENT_MOUSE_SOURCE_TOUCH = 0,
    AGENT_MOUSE_SOURCE_AIR = 1,
} agent_mouse_source_t;

typedef struct {
    uint8_t state;
    uint8_t submode;
    uint32_t motion_epoch;
} agent_air_control_payload_t;

typedef struct {
    int16_t dx;
    int16_t dy;
    uint8_t source;
    uint32_t motion_epoch;
} agent_mouse_move_payload_t;

typedef struct {
    int16_t steps;
    uint8_t source;
    uint32_t motion_epoch;
} agent_mouse_scroll_payload_t;

typedef struct {
    uint8_t button;
} agent_mouse_click_payload_t;

typedef struct {
    uint32_t stream_id;
    uint16_t target;
    uint16_t reason;
} agent_ptt_payload_t;

/* 6.7 ack：12 bytes */
typedef struct {
    uint8_t result;
    uint8_t original_message_type;
    uint32_t original_sequence;
    uint32_t generation;
} agent_ack_payload_t;

/* 6.8 link_request：24 bytes */
typedef struct {
    uint16_t protocol_version;
    uint16_t capability_bitmap;
    uint32_t tx_nonce;
    uint32_t link_session_id;
    uint8_t audio_format;
    uint8_t channel;
    uint32_t firmware_version;
    uint32_t bond_generation;
} agent_link_request_payload_t;

/* 6.8 link_ack：28 bytes（V1.2 由 24 bytes 扩展，新增 tx_nonce 回显） */
typedef struct {
    uint8_t result;
    uint8_t audio_format;
    uint8_t channel;
    uint32_t link_session_id;
    /* 逐字节回显 link_request.tx_nonce，供 TX 校验响应新鲜性；非 ACCEPT 时仍必须回显 */
    uint32_t tx_nonce;
    uint16_t capability_bitmap;
    uint16_t protocol_version;
    uint32_t firmware_version;
    uint32_t bond_generation;
    uint16_t ptt_watchdog_ms;
    uint16_t heartbeat_period_ms;
} agent_link_ack_payload_t;

/* 6.9 pair_advertise：16 bytes */
typedef struct {
    uint8_t device_mac[6];
    uint16_t protocol_version;
    uint16_t capability_bitmap;
    uint32_t firmware_version;
} agent_pair_advertise_payload_t;

/* 6.9 pair_request：16 bytes */
typedef struct {
    uint32_t tx_nonce;
    uint8_t device_mac[6];
    uint16_t protocol_version;
    uint16_t capability_bitmap;
} agent_pair_request_payload_t;

/* 6.9 pair_response：44 bytes（V1.2 由 40 bytes 扩展，新增 tx_nonce 回显） */
typedef struct {
    uint8_t result;
    uint8_t channel;
    /* 本次 transaction 一次性新生成的会话密钥；非 ACCEPT 时必须全 0 */
    uint8_t lmk[16];
    uint32_t link_session_id;
    /* 逐字节回显 pair_request.tx_nonce；任何 result 下都必须回显 */
    uint32_t tx_nonce;
    uint8_t device_mac[6];
    uint32_t firmware_version;
    uint32_t bond_generation;
} agent_pair_response_payload_t;

/* 6.9 pair_confirm：8 bytes */
typedef struct {
    uint32_t link_session_id;
    uint32_t tx_nonce;
} agent_pair_confirm_payload_t;

/* 6.9 rebind_request：4 bytes */
typedef struct {
    uint8_t reason;
} agent_rebind_request_payload_t;

/* 6.10 set_target_app：8 bytes */
typedef struct {
    uint8_t target;
    uint8_t platform;
    uint8_t persist;
    uint32_t link_session_id;
} agent_set_target_app_payload_t;

/* 6.10 heartbeat：8 bytes */
typedef struct {
    uint8_t sender_role;
    uint8_t link_quality;
    uint32_t link_session_id;
} agent_heartbeat_payload_t;

/* 6.11 status：24 bytes */
typedef struct {
    uint32_t state_bitmap;
    uint32_t active_stream_id;
    uint32_t active_motion_epoch;
    uint32_t link_session_id;
    uint16_t last_error;
    uint16_t dropped_packets;
    uint16_t plc_frames;
} agent_status_payload_t;

/* 6.12 audio：固定头 4 bytes + PCM */
typedef struct {
    uint32_t stream_id;
} agent_audio_header_t;

/* 6.13 ota_begin：96 bytes */
typedef struct {
    uint32_t ota_session_id;
    uint32_t image_size;
    uint8_t image_sha256[32];
    uint16_t manifest_length;
    /* 7.6.1：0=NEVER_AUTO（默认）、1=PREAUTHORIZED；其余拒绝 */
    uint8_t restart_policy;
    uint8_t manifest_sha256[32];
    uint32_t package_id;
    uint8_t target;
    uint8_t build_type;
    uint16_t hardware_id;
    uint32_t version;
    uint32_t security_version;
    uint16_t protocol_version_min;
    uint16_t protocol_version_max;
} agent_ota_begin_payload_t;

/* 6.13 ota_chunk：固定头 16 bytes + 数据 */
typedef struct {
    uint32_t ota_session_id;
    uint32_t offset;
    uint16_t length;
    uint32_t chunk_crc32;
} agent_ota_chunk_header_t;

/* 6.13 ota_manifest_chunk：固定头 16 bytes + 数据 */
typedef struct {
    uint32_t ota_session_id;
    uint32_t offset;
    uint16_t total_length;
    uint16_t length;
    uint32_t chunk_crc32;
} agent_ota_manifest_chunk_header_t;

/* 6.13 ota_ack：16 bytes */
typedef struct {
    uint32_t ota_session_id;
    uint32_t acked_offset;
    uint16_t acked_length;
    uint8_t result;
    uint8_t window_state;
    uint32_t next_offset;
} agent_ota_ack_payload_t;

/* 6.13 ota_end：8 bytes */
typedef struct {
    uint32_t ota_session_id;
    uint32_t image_size;
} agent_ota_end_payload_t;

/* 6.13 ota_abort：4 bytes */
typedef struct {
    uint32_t ota_session_id;
} agent_ota_abort_payload_t;

/* 6.13 ota_status：20 bytes */
typedef struct {
    uint32_t ota_session_id;
    uint8_t state;
    uint8_t result;
    uint8_t progress;
    uint32_t bytes_written;
    uint16_t last_error;
    uint8_t boot_slot;
    uint8_t pending_reboot;
    uint32_t image_version;
} agent_ota_status_payload_t;

/* 6.13 ota_status_query：4 bytes（V1.2 新增，响应为 ota_status 负载） */
typedef struct {
    uint32_t ota_session_id;
} agent_ota_status_query_payload_t;

/*
 * 6.13 ota_channel_prepare / ota_channel_restore / reboot_allowed：各 8 bytes。
 * V1.1 让三者共用一套布局，导致 reboot_allowed 无处携带 boot_slot、
 * ota_channel_restore 又被迫填无意义的 target；V1.2 拆分为三套独立布局。
 */
typedef struct {
    uint32_t ota_session_id;
    uint8_t channel;
    uint8_t target; /* 固定 0=RX，非 0 拒绝 */
} agent_ota_channel_prepare_payload_t;

typedef struct {
    uint32_t ota_session_id;
    uint8_t channel;
} agent_ota_channel_restore_payload_t;

typedef struct {
    uint32_t ota_session_id;
    uint8_t boot_slot; /* 必须与 ota_status.boot_slot 一致，否则 ack(BAD_STATE) */
} agent_reboot_allowed_payload_t;

/* 6.13 ota_channel_switch：8 bytes */
typedef struct {
    uint32_t ota_session_id;
    uint8_t channel;
    uint8_t link_ready;
} agent_ota_channel_switch_payload_t;

int agent_protocol_encode(const agent_packet_header_t *header,
                          const void *payload,
                          uint8_t *out,
                          size_t out_capacity,
                          size_t *out_size);

int agent_protocol_decode(const uint8_t *packet,
                          size_t packet_size,
                          agent_packet_header_t *out_header,
                          agent_payload_view_t *out_payload);

/* 命令值分类与长度表（返回 -1 表示可变长，-2 表示未分配命令）。 */
int agent_protocol_expected_payload_size(uint8_t type);
bool agent_protocol_is_response_message(uint8_t type);
bool agent_protocol_is_reliable_message(uint8_t type);
/* 4.1：唯一双形态消息（ota_status），异步 flags=0 / 响应 flags=0x0005。 */
bool agent_protocol_is_dual_form_message(uint8_t type);

int agent_protocol_encode_air_control(const agent_air_control_payload_t *input,
                                      uint8_t out[8]);
int agent_protocol_decode_air_control(const uint8_t *payload,
                                      size_t payload_size,
                                      agent_air_control_payload_t *out);
int agent_protocol_encode_mouse_move(const agent_mouse_move_payload_t *input,
                                     uint8_t out[12]);
int agent_protocol_decode_mouse_move(const uint8_t *payload,
                                     size_t payload_size,
                                     agent_mouse_move_payload_t *out);
int agent_protocol_encode_mouse_scroll(const agent_mouse_scroll_payload_t *input,
                                       uint8_t out[8]);
int agent_protocol_decode_mouse_scroll(const uint8_t *payload,
                                       size_t payload_size,
                                       agent_mouse_scroll_payload_t *out);
int agent_protocol_encode_mouse_click(const agent_mouse_click_payload_t *input,
                                      uint8_t out[4]);
int agent_protocol_decode_mouse_click(const uint8_t *payload,
                                      size_t payload_size,
                                      agent_mouse_click_payload_t *out);
int agent_protocol_encode_ptt(const agent_ptt_payload_t *input, uint8_t out[8]);
int agent_protocol_decode_ptt(const uint8_t *payload,
                              size_t payload_size,
                              agent_ptt_payload_t *out);
int agent_protocol_encode_ack(const agent_ack_payload_t *input,
                              uint8_t out[12]);
int agent_protocol_decode_ack(const uint8_t *payload,
                              size_t payload_size,
                              agent_ack_payload_t *out);
int agent_protocol_encode_link_request(
    const agent_link_request_payload_t *input, uint8_t out[24]);
int agent_protocol_decode_link_request(const uint8_t *payload,
                                       size_t payload_size,
                                       agent_link_request_payload_t *out);
int agent_protocol_encode_link_ack(const agent_link_ack_payload_t *input,
                                   uint8_t out[28]);
int agent_protocol_decode_link_ack(const uint8_t *payload,
                                   size_t payload_size,
                                   agent_link_ack_payload_t *out);
int agent_protocol_encode_pair_advertise(
    const agent_pair_advertise_payload_t *input, uint8_t out[16]);
int agent_protocol_decode_pair_advertise(const uint8_t *payload,
                                         size_t payload_size,
                                         agent_pair_advertise_payload_t *out);
int agent_protocol_encode_pair_request(const agent_pair_request_payload_t *input,
                                       uint8_t out[16]);
int agent_protocol_decode_pair_request(const uint8_t *payload,
                                       size_t payload_size,
                                       agent_pair_request_payload_t *out);
int agent_protocol_encode_pair_response(
    const agent_pair_response_payload_t *input, uint8_t out[44]);
int agent_protocol_decode_pair_response(const uint8_t *payload,
                                        size_t payload_size,
                                        agent_pair_response_payload_t *out);
int agent_protocol_encode_pair_confirm(const agent_pair_confirm_payload_t *input,
                                       uint8_t out[8]);
int agent_protocol_decode_pair_confirm(const uint8_t *payload,
                                       size_t payload_size,
                                       agent_pair_confirm_payload_t *out);
int agent_protocol_encode_rebind_request(
    const agent_rebind_request_payload_t *input, uint8_t out[4]);
int agent_protocol_decode_rebind_request(const uint8_t *payload,
                                         size_t payload_size,
                                         agent_rebind_request_payload_t *out);
int agent_protocol_encode_set_target_app(
    const agent_set_target_app_payload_t *input, uint8_t out[8]);
int agent_protocol_decode_set_target_app(const uint8_t *payload,
                                         size_t payload_size,
                                         agent_set_target_app_payload_t *out);
int agent_protocol_encode_heartbeat(const agent_heartbeat_payload_t *input,
                                    uint8_t out[8]);
int agent_protocol_decode_heartbeat(const uint8_t *payload,
                                    size_t payload_size,
                                    agent_heartbeat_payload_t *out);
int agent_protocol_encode_status(const agent_status_payload_t *input,
                                 uint8_t out[24]);
int agent_protocol_decode_status(const uint8_t *payload,
                                 size_t payload_size,
                                 agent_status_payload_t *out);
int agent_protocol_encode_audio_header(const agent_audio_header_t *input,
                                       uint8_t out[4]);
int agent_protocol_decode_audio_header(const uint8_t *payload,
                                       size_t payload_size,
                                       agent_audio_header_t *out);
int agent_protocol_encode_ota_begin(const agent_ota_begin_payload_t *input,
                                    uint8_t out[96]);
int agent_protocol_decode_ota_begin(const uint8_t *payload,
                                    size_t payload_size,
                                    agent_ota_begin_payload_t *out);
int agent_protocol_encode_ota_chunk_header(
    const agent_ota_chunk_header_t *input, uint8_t out[16]);
int agent_protocol_decode_ota_chunk_header(const uint8_t *payload,
                                           size_t payload_size,
                                           agent_ota_chunk_header_t *out);
int agent_protocol_encode_ota_manifest_chunk_header(
    const agent_ota_manifest_chunk_header_t *input, uint8_t out[16]);
int agent_protocol_decode_ota_manifest_chunk_header(
    const uint8_t *payload,
    size_t payload_size,
    agent_ota_manifest_chunk_header_t *out);
int agent_protocol_encode_ota_ack(const agent_ota_ack_payload_t *input,
                                  uint8_t out[16]);
int agent_protocol_decode_ota_ack(const uint8_t *payload,
                                  size_t payload_size,
                                  agent_ota_ack_payload_t *out);
int agent_protocol_encode_ota_end(const agent_ota_end_payload_t *input,
                                  uint8_t out[8]);
int agent_protocol_decode_ota_end(const uint8_t *payload,
                                  size_t payload_size,
                                  agent_ota_end_payload_t *out);
int agent_protocol_encode_ota_abort(const agent_ota_abort_payload_t *input,
                                    uint8_t out[4]);
int agent_protocol_decode_ota_abort(const uint8_t *payload,
                                    size_t payload_size,
                                    agent_ota_abort_payload_t *out);
int agent_protocol_encode_ota_status(const agent_ota_status_payload_t *input,
                                     uint8_t out[20]);
int agent_protocol_decode_ota_status(const uint8_t *payload,
                                     size_t payload_size,
                                     agent_ota_status_payload_t *out);
int agent_protocol_encode_ota_status_query(
    const agent_ota_status_query_payload_t *input, uint8_t out[4]);
int agent_protocol_decode_ota_status_query(const uint8_t *payload,
                                           size_t payload_size,
                                           agent_ota_status_query_payload_t *out);
int agent_protocol_encode_ota_channel_prepare(
    const agent_ota_channel_prepare_payload_t *input, uint8_t out[8]);
int agent_protocol_decode_ota_channel_prepare(
    const uint8_t *payload,
    size_t payload_size,
    agent_ota_channel_prepare_payload_t *out);
int agent_protocol_encode_ota_channel_restore(
    const agent_ota_channel_restore_payload_t *input, uint8_t out[8]);
int agent_protocol_decode_ota_channel_restore(
    const uint8_t *payload,
    size_t payload_size,
    agent_ota_channel_restore_payload_t *out);
int agent_protocol_encode_reboot_allowed(
    const agent_reboot_allowed_payload_t *input, uint8_t out[8]);
int agent_protocol_decode_reboot_allowed(const uint8_t *payload,
                                         size_t payload_size,
                                         agent_reboot_allowed_payload_t *out);
int agent_protocol_encode_ota_channel_switch(
    const agent_ota_channel_switch_payload_t *input, uint8_t out[8]);
int agent_protocol_decode_ota_channel_switch(
    const uint8_t *payload,
    size_t payload_size,
    agent_ota_channel_switch_payload_t *out);

static inline size_t agent_protocol_audio_sample_count(size_t payload_size)
{
    if (payload_size < AGENT_PROTOCOL_AUDIO_HEADER_SIZE) {
        return 0;
    }
    return (payload_size - AGENT_PROTOCOL_AUDIO_HEADER_SIZE) / 2u;
}

#ifdef __cplusplus
}
#endif

#endif
