#include "agent_protocol.h"

#include <string.h>

static void write_u16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)(value & 0xffu);
    out[1] = (uint8_t)((value >> 8) & 0xffu);
}

static void write_u32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value & 0xffu);
    out[1] = (uint8_t)((value >> 8) & 0xffu);
    out[2] = (uint8_t)((value >> 16) & 0xffu);
    out[3] = (uint8_t)((value >> 24) & 0xffu);
}

static uint16_t read_u16(const uint8_t *input)
{
    return (uint16_t)input[0] | ((uint16_t)input[1] << 8);
}

static uint32_t read_u32(const uint8_t *input)
{
    return (uint32_t)input[0] | ((uint32_t)input[1] << 8) |
           ((uint32_t)input[2] << 16) | ((uint32_t)input[3] << 24);
}

static bool reserved_is_zero(const uint8_t *bytes, size_t count)
{
    size_t i;

    for (i = 0; i < count; ++i) {
        if (bytes[i] != 0u) {
            return false;
        }
    }
    return true;
}

static bool valid_result(uint8_t value)
{
    /*
     * 4.1.2：值 5 是 V1.2 保留占位（原 DUPLICATE），不得出现在空口。
     * 重复请求一律逐字节重发首次执行时缓存的原始响应，因此协议层直接拒绝 5，
     * 避免实现方误把它当成可下发的结果码。
     */
    if (value == (uint8_t)AGENT_RESULT_DUPLICATE_RESERVED) {
        return false;
    }
    return value <= (uint8_t)AGENT_RESULT_INTERNAL;
}

static bool valid_target_u8(uint8_t value)
{
    return value <= (uint8_t)AGENT_TARGET_MIC_ONLY;
}

static bool valid_target_u16(uint16_t value)
{
    return value <= (uint16_t)AGENT_TARGET_MIC_ONLY;
}

static bool valid_platform(uint8_t value)
{
    return value <= (uint8_t)AGENT_PLATFORM_LINUX;
}

static bool valid_ptt_reason(uint16_t value)
{
    return value <= (uint16_t)AGENT_PTT_REASON_USER_CANCEL;
}

static bool valid_audio_format(uint8_t value)
{
    return value == (uint8_t)AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS;
}

static bool valid_capability_bitmap(uint16_t value)
{
    return (uint16_t)(value & (uint16_t)AGENT_CAP_RESERVED_MASK) == 0u;
}

static bool valid_state_bitmap(uint32_t value)
{
    return (value & AGENT_STATUS_RESERVED_MASK) == 0u;
}

static bool valid_ota_state(uint8_t value)
{
    return value <= (uint8_t)AGENT_OTA_STATE_ABORTED;
}

static bool valid_window_state(uint8_t value)
{
    return value <= (uint8_t)AGENT_OTA_WINDOW_REQUEST_RESEND;
}

static bool valid_ota_target(uint8_t value)
{
    /* 6.13：V1.2 起 OTA target 固定 0=RX，1=TX 已废止，非 0 一律拒绝。 */
    return value == (uint8_t)AGENT_OTA_TARGET_RX;
}

static bool valid_restart_policy(uint8_t value)
{
    return value <= (uint8_t)AGENT_OTA_RESTART_PREAUTHORIZED;
}

static bool valid_build_type(uint8_t value)
{
    return value <= (uint8_t)AGENT_OTA_BUILD_RELEASE;
}

static bool valid_rebind_reason(uint8_t value)
{
    return value <= (uint8_t)AGENT_REBIND_REASON_FACTORY_RESET;
}

static bool valid_sender_role(uint8_t value)
{
    return value <= (uint8_t)AGENT_HEARTBEAT_SENDER_RX;
}

static bool valid_channel(uint8_t value)
{
    return value <= 14u;
}

int agent_protocol_expected_payload_size(uint8_t type)
{
    switch (type) {
    case AGENT_MSG_LINK_REQUEST:
    case AGENT_MSG_STATUS:
        return 24;
    case AGENT_MSG_LINK_ACK:
        return 28;
    case AGENT_MSG_ACK:
        return 12;
    case AGENT_MSG_PAIR_ADVERTISE:
    case AGENT_MSG_PAIR_REQUEST:
        return 16;
    case AGENT_MSG_PAIR_RESPONSE:
        return 44;
    case AGENT_MSG_PAIR_CONFIRM:
    case AGENT_MSG_SET_TARGET_APP:
    case AGENT_MSG_HEARTBEAT:
    case AGENT_MSG_PTT_START:
    case AGENT_MSG_PTT_STOP:
    case AGENT_MSG_AIR_MOTION_CONTROL:
    case AGENT_MSG_MOUSE_SCROLL:
    case AGENT_MSG_OTA_END:
    case AGENT_MSG_OTA_CHANNEL_PREPARE:
    case AGENT_MSG_OTA_CHANNEL_SWITCH:
    case AGENT_MSG_OTA_CHANNEL_RESTORE:
    case AGENT_MSG_REBOOT_ALLOWED:
        return 8;
    case AGENT_MSG_REBIND_REQUEST:
    case AGENT_MSG_MOUSE_CLICK:
    case AGENT_MSG_OTA_ABORT:
    case AGENT_MSG_OTA_STATUS_QUERY:
        return 4;
    case AGENT_MSG_CONFIRM:
    case AGENT_MSG_CANCEL:
        return 0;
    case AGENT_MSG_MOUSE_MOVE:
        return 12;
    case AGENT_MSG_OTA_BEGIN:
        return 96;
    case AGENT_MSG_OTA_ACK:
        return 16;
    case AGENT_MSG_OTA_STATUS:
        return 20;
    case AGENT_MSG_AUDIO:
    case AGENT_MSG_OTA_CHUNK:
    case AGENT_MSG_OTA_MANIFEST_CHUNK:
        return -1;
    default:
        return -2;
    }
}

/* 可变长命令的最小长度与奇偶校验（6.12 / 6.13）。 */
static int validate_variable_payload(uint8_t type, uint16_t payload_length)
{
    switch (type) {
    case AGENT_MSG_AUDIO:
        /*
         * 6.12：首版只允许固定 5 ms 帧，负载必须严格等于 164 字节
         * （4 字节头 + 80 样本 × 2 字节）。其余长度一律 ERR_LENGTH 并整包丢弃。
         */
        if (payload_length != AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE) {
            return AGENT_PROTOCOL_ERR_LENGTH;
        }
        return AGENT_PROTOCOL_OK;
    case AGENT_MSG_OTA_CHUNK:
    case AGENT_MSG_OTA_MANIFEST_CHUNK:
        if (payload_length < AGENT_PROTOCOL_OTA_CHUNK_HEADER_SIZE + 1u) {
            return AGENT_PROTOCOL_ERR_LENGTH;
        }
        return AGENT_PROTOCOL_OK;
    default:
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
}

bool agent_protocol_is_response_message(uint8_t type)
{
    switch (type) {
    case AGENT_MSG_ACK:
    case AGENT_MSG_LINK_ACK:
    case AGENT_MSG_PAIR_RESPONSE:
    case AGENT_MSG_OTA_ACK:
        return true;
    default:
        return false;
    }
}

bool agent_protocol_is_dual_form_message(uint8_t type)
{
    /*
     * 4.1：ota_status 是唯一双形态消息。异步主动上报 flags=0；作为
     * ota_status_query 的响应时 flags=0x0005 且 ack=原请求 sequence。
     */
    return type == AGENT_MSG_OTA_STATUS;
}

bool agent_protocol_is_reliable_message(uint8_t type)
{
    switch (type) {
    case AGENT_MSG_STATUS:
    case AGENT_MSG_AUDIO:
    case AGENT_MSG_MOUSE_MOVE:
    case AGENT_MSG_PAIR_ADVERTISE:
    case AGENT_MSG_HEARTBEAT:
    /* ota_status 的异步形态是实时包；响应形态由 dual-form 分支单独校验。 */
    case AGENT_MSG_OTA_STATUS:
    case AGENT_MSG_OTA_CHANNEL_SWITCH:
        return false;
    default:
        return true;
    }
}

static int validate_header(const agent_packet_header_t *header)
{
    int expected;
    bool response;
    bool reliable;
    bool as_response;
    bool as_request;

    if (header->version != AGENT_PROTOCOL_VERSION) {
        return AGENT_PROTOCOL_ERR_VERSION;
    }
    expected = agent_protocol_expected_payload_size(header->message_type);
    if (expected == -2) {
        return AGENT_PROTOCOL_ERR_MESSAGE;
    }
    if ((header->flags & (uint16_t)~AGENT_PROTOCOL_FLAG_KNOWN_MASK) != 0u) {
        return AGENT_PROTOCOL_ERR_FLAGS;
    }
    if ((header->flags & AGENT_PROTOCOL_FLAG_ACK_REQUEST) != 0u &&
        (header->flags & AGENT_PROTOCOL_FLAG_ACK_RESPONSE) != 0u) {
        return AGENT_PROTOCOL_ERR_FLAGS;
    }
    response = agent_protocol_is_response_message(header->message_type);
    reliable = agent_protocol_is_reliable_message(header->message_type);
    as_response = response ||
                  (agent_protocol_is_dual_form_message(header->message_type) &&
                   (header->flags & AGENT_PROTOCOL_FLAG_ACK_RESPONSE) != 0u);
    as_request = !as_response && reliable;

    if ((as_response || as_request) && header->sequence == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    if (as_response) {
        if ((header->flags & AGENT_PROTOCOL_FLAG_ACK_RESPONSE) == 0u ||
            (header->flags & AGENT_PROTOCOL_FLAG_ACK_REQUEST) != 0u ||
            (header->flags & AGENT_PROTOCOL_FLAG_RELIABLE) == 0u ||
            header->ack == 0u) {
            return AGENT_PROTOCOL_ERR_FLAGS;
        }
    } else if (as_request) {
        if ((header->flags & AGENT_PROTOCOL_FLAG_ACK_REQUEST) == 0u ||
            (header->flags & AGENT_PROTOCOL_FLAG_RELIABLE) == 0u ||
            header->ack != 0u) {
            return AGENT_PROTOCOL_ERR_FLAGS;
        }
    } else if (header->flags != 0u || header->ack != 0u) {
        return AGENT_PROTOCOL_ERR_FLAGS;
    }
    if (header->payload_length > AGENT_PROTOCOL_MAX_PAYLOAD_SIZE) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (expected >= 0) {
        if (header->payload_length != (uint16_t)expected) {
            return AGENT_PROTOCOL_ERR_LENGTH;
        }
    } else {
        int status = validate_variable_payload(header->message_type,
                                               header->payload_length);
        if (status != AGENT_PROTOCOL_OK) {
            return status;
        }
    }
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode(const agent_packet_header_t *header,
                          const void *payload,
                          uint8_t *out,
                          size_t out_capacity,
                          size_t *out_size)
{
    int status;
    size_t packet_size;

    if (header == NULL || out == NULL || out_size == NULL ||
        (header->payload_length > 0u && payload == NULL)) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    *out_size = 0;
    status = validate_header(header);
    if (status != AGENT_PROTOCOL_OK) {
        return status;
    }
    packet_size = AGENT_PROTOCOL_HEADER_SIZE + header->payload_length;
    if (out_capacity < packet_size) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }

    out[0] = header->version;
    out[1] = header->message_type;
    write_u16(out + 2, header->flags);
    write_u32(out + 4, header->session);
    write_u32(out + 8, header->sequence);
    write_u32(out + 12, header->ack);
    write_u16(out + 16, header->payload_length);
    if (header->payload_length > 0u) {
        memcpy(out + AGENT_PROTOCOL_HEADER_SIZE, payload,
               header->payload_length);
    }
    *out_size = packet_size;
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode(const uint8_t *packet,
                          size_t packet_size,
                          agent_packet_header_t *out_header,
                          agent_payload_view_t *out_payload)
{
    int status;

    if (packet == NULL || out_header == NULL || out_payload == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (packet_size < AGENT_PROTOCOL_HEADER_SIZE ||
        packet_size > AGENT_PROTOCOL_MAX_PACKET_SIZE) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }

    out_header->version = packet[0];
    out_header->message_type = packet[1];
    out_header->flags = read_u16(packet + 2);
    out_header->session = read_u32(packet + 4);
    out_header->sequence = read_u32(packet + 8);
    out_header->ack = read_u32(packet + 12);
    out_header->payload_length = read_u16(packet + 16);

    status = validate_header(out_header);
    if (status != AGENT_PROTOCOL_OK) {
        return status;
    }
    if (packet_size != AGENT_PROTOCOL_HEADER_SIZE + out_header->payload_length) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }

    out_payload->data = packet + AGENT_PROTOCOL_HEADER_SIZE;
    out_payload->length = out_header->payload_length;
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_air_control(const agent_air_control_payload_t *input,
                                      uint8_t out[8])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->state > AGENT_AIR_ACTIVATE ||
        input->submode > AGENT_AIR_MODE_SCROLL || input->motion_epoch == 0u ||
        input->motion_epoch == AGENT_MOTION_EPOCH_RESERVED) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out[0] = input->state;
    out[1] = input->submode;
    out[2] = 0;
    out[3] = 0;
    write_u32(out + 4, input->motion_epoch);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_air_control(const uint8_t *payload,
                                      size_t payload_size,
                                      agent_air_control_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (payload[0] > AGENT_AIR_ACTIVATE ||
        payload[1] > AGENT_AIR_MODE_SCROLL || payload[2] != 0u ||
        payload[3] != 0u || read_u32(payload + 4) == 0u ||
        read_u32(payload + 4) == AGENT_MOTION_EPOCH_RESERVED) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->state = payload[0];
    out->submode = payload[1];
    out->motion_epoch = read_u32(payload + 4);
    return AGENT_PROTOCOL_OK;
}

static int validate_mouse(uint8_t source, uint32_t motion_epoch)
{
    if (source > AGENT_MOUSE_SOURCE_AIR) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    if ((source == AGENT_MOUSE_SOURCE_TOUCH && motion_epoch != 0u) ||
        (source == AGENT_MOUSE_SOURCE_AIR &&
         (motion_epoch == 0u || motion_epoch == AGENT_MOTION_EPOCH_RESERVED))) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_mouse_move(const agent_mouse_move_payload_t *input,
                                     uint8_t out[12])
{
    int status;

    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    status = validate_mouse(input->source, input->motion_epoch);
    if (status != AGENT_PROTOCOL_OK) {
        return status;
    }
    write_u16(out, (uint16_t)input->dx);
    write_u16(out + 2, (uint16_t)input->dy);
    out[4] = input->source;
    out[5] = 0;
    out[6] = 0;
    out[7] = 0;
    write_u32(out + 8, input->motion_epoch);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_mouse_move(const uint8_t *payload,
                                     size_t payload_size,
                                     agent_mouse_move_payload_t *out)
{
    int status;

    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 12u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (payload[5] != 0u || payload[6] != 0u || payload[7] != 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    status = validate_mouse(payload[4], read_u32(payload + 8));
    if (status != AGENT_PROTOCOL_OK) {
        return status;
    }
    out->dx = (int16_t)read_u16(payload);
    out->dy = (int16_t)read_u16(payload + 2);
    out->source = payload[4];
    out->motion_epoch = read_u32(payload + 8);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_mouse_scroll(const agent_mouse_scroll_payload_t *input,
                                       uint8_t out[8])
{
    int status;

    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    status = validate_mouse(input->source, input->motion_epoch);
    if (status != AGENT_PROTOCOL_OK) {
        return status;
    }
    write_u16(out, (uint16_t)input->steps);
    out[2] = input->source;
    out[3] = 0;
    write_u32(out + 4, input->motion_epoch);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_mouse_scroll(const uint8_t *payload,
                                       size_t payload_size,
                                       agent_mouse_scroll_payload_t *out)
{
    int status;

    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (payload[3] != 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    status = validate_mouse(payload[2], read_u32(payload + 4));
    if (status != AGENT_PROTOCOL_OK) {
        return status;
    }
    out->steps = (int16_t)read_u16(payload);
    out->source = payload[2];
    out->motion_epoch = read_u32(payload + 4);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_mouse_click(const agent_mouse_click_payload_t *input,
                                      uint8_t out[4])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->button > (uint8_t)AGENT_MOUSE_BUTTON_RIGHT) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out[0] = input->button;
    out[1] = 0;
    out[2] = 0;
    out[3] = 0;
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_mouse_click(const uint8_t *payload,
                                      size_t payload_size,
                                      agent_mouse_click_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 4u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (!reserved_is_zero(payload + 1, 3u) ||
        payload[0] > (uint8_t)AGENT_MOUSE_BUTTON_RIGHT) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->button = payload[0];
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ptt(const agent_ptt_payload_t *input, uint8_t out[8])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->stream_id == 0u || !valid_target_u16(input->target) ||
        !valid_ptt_reason(input->reason)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->stream_id);
    write_u16(out + 4, input->target);
    write_u16(out + 6, input->reason);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ptt(const uint8_t *payload,
                              size_t payload_size,
                              agent_ptt_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u || !valid_target_u16(read_u16(payload + 4)) ||
        !valid_ptt_reason(read_u16(payload + 6))) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->stream_id = read_u32(payload);
    out->target = read_u16(payload + 4);
    out->reason = read_u16(payload + 6);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ack(const agent_ack_payload_t *input, uint8_t out[12])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (!valid_result(input->result) || input->original_sequence == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out[0] = input->result;
    out[1] = input->original_message_type;
    out[2] = 0;
    out[3] = 0;
    write_u32(out + 4, input->original_sequence);
    write_u32(out + 8, input->generation);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ack(const uint8_t *payload,
                              size_t payload_size,
                              agent_ack_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 12u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (payload[2] != 0u || payload[3] != 0u || !valid_result(payload[0]) ||
        read_u32(payload + 4) == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->result = payload[0];
    out->original_message_type = payload[1];
    out->original_sequence = read_u32(payload + 4);
    out->generation = read_u32(payload + 8);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_link_request(const agent_link_request_payload_t *input,
                                       uint8_t out[24])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->protocol_version != AGENT_PROTOCOL_VERSION ||
        !valid_capability_bitmap(input->capability_bitmap) ||
        input->tx_nonce == 0u ||
        !valid_audio_format(input->audio_format) ||
        !valid_channel(input->channel)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u16(out, input->protocol_version);
    write_u16(out + 2, input->capability_bitmap);
    write_u32(out + 4, input->tx_nonce);
    write_u32(out + 8, input->link_session_id);
    out[12] = input->audio_format;
    out[13] = input->channel;
    out[14] = 0;
    out[15] = 0;
    write_u32(out + 16, input->firmware_version);
    write_u32(out + 20, input->bond_generation);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_link_request(const uint8_t *payload,
                                       size_t payload_size,
                                       agent_link_request_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 24u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u16(payload) != (uint16_t)AGENT_PROTOCOL_VERSION ||
        !valid_capability_bitmap(read_u16(payload + 2)) ||
        read_u32(payload + 4) == 0u || payload[14] != 0u ||
        payload[15] != 0u || !valid_audio_format(payload[12]) ||
        !valid_channel(payload[13])) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->protocol_version = read_u16(payload);
    out->capability_bitmap = read_u16(payload + 2);
    out->tx_nonce = read_u32(payload + 4);
    out->link_session_id = read_u32(payload + 8);
    out->audio_format = payload[12];
    out->channel = payload[13];
    out->firmware_version = read_u32(payload + 16);
    out->bond_generation = read_u32(payload + 20);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_link_ack(const agent_link_ack_payload_t *input,
                                   uint8_t out[28])
{
    bool accepted;

    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (!valid_result(input->result) ||
        !valid_audio_format(input->audio_format) ||
        !valid_channel(input->channel) || input->tx_nonce == 0u ||
        !valid_capability_bitmap(input->capability_bitmap) ||
        input->protocol_version != AGENT_PROTOCOL_VERSION) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    /* 6.8：非 ACCEPT 时 link_session_id 必须填 0，但 tx_nonce 仍必须回显。 */
    accepted = input->result == (uint8_t)AGENT_RESULT_ACCEPT;
    if (accepted ? (input->link_session_id == 0u)
                 : (input->link_session_id != 0u)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out[0] = input->result;
    out[1] = input->audio_format;
    out[2] = input->channel;
    out[3] = 0;
    write_u32(out + 4, input->link_session_id);
    write_u32(out + 8, input->tx_nonce);
    write_u16(out + 12, input->capability_bitmap);
    write_u16(out + 14, input->protocol_version);
    write_u32(out + 16, input->firmware_version);
    write_u32(out + 20, input->bond_generation);
    write_u16(out + 24, input->ptt_watchdog_ms);
    write_u16(out + 26, input->heartbeat_period_ms);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_link_ack(const uint8_t *payload,
                                   size_t payload_size,
                                   agent_link_ack_payload_t *out)
{
    bool accepted;

    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 28u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (!valid_result(payload[0]) || !valid_audio_format(payload[1]) ||
        !valid_channel(payload[2]) || payload[3] != 0u ||
        read_u32(payload + 8) == 0u ||
        !valid_capability_bitmap(read_u16(payload + 12)) ||
        read_u16(payload + 14) != (uint16_t)AGENT_PROTOCOL_VERSION) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    accepted = payload[0] == (uint8_t)AGENT_RESULT_ACCEPT;
    if (accepted ? (read_u32(payload + 4) == 0u)
                 : (read_u32(payload + 4) != 0u)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->result = payload[0];
    out->audio_format = payload[1];
    out->channel = payload[2];
    out->link_session_id = read_u32(payload + 4);
    out->tx_nonce = read_u32(payload + 8);
    out->capability_bitmap = read_u16(payload + 12);
    out->protocol_version = read_u16(payload + 14);
    out->firmware_version = read_u32(payload + 16);
    out->bond_generation = read_u32(payload + 20);
    out->ptt_watchdog_ms = read_u16(payload + 24);
    out->heartbeat_period_ms = read_u16(payload + 26);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_pair_advertise(
    const agent_pair_advertise_payload_t *input, uint8_t out[16])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->protocol_version != AGENT_PROTOCOL_VERSION ||
        !valid_capability_bitmap(input->capability_bitmap)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    memcpy(out, input->device_mac, AGENT_PROTOCOL_MAC_SIZE);
    out[6] = 0;
    out[7] = 0;
    write_u16(out + 8, input->protocol_version);
    write_u16(out + 10, input->capability_bitmap);
    write_u32(out + 12, input->firmware_version);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_pair_advertise(const uint8_t *payload,
                                         size_t payload_size,
                                         agent_pair_advertise_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 16u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (payload[6] != 0u || payload[7] != 0u ||
        read_u16(payload + 8) != (uint16_t)AGENT_PROTOCOL_VERSION ||
        !valid_capability_bitmap(read_u16(payload + 10))) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    memcpy(out->device_mac, payload, AGENT_PROTOCOL_MAC_SIZE);
    out->protocol_version = read_u16(payload + 8);
    out->capability_bitmap = read_u16(payload + 10);
    out->firmware_version = read_u32(payload + 12);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_pair_request(const agent_pair_request_payload_t *input,
                                       uint8_t out[16])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->tx_nonce == 0u ||
        input->protocol_version != AGENT_PROTOCOL_VERSION ||
        !valid_capability_bitmap(input->capability_bitmap)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->tx_nonce);
    memcpy(out + 4, input->device_mac, AGENT_PROTOCOL_MAC_SIZE);
    out[10] = 0;
    out[11] = 0;
    write_u16(out + 12, input->protocol_version);
    write_u16(out + 14, input->capability_bitmap);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_pair_request(const uint8_t *payload,
                                       size_t payload_size,
                                       agent_pair_request_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 16u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u || payload[10] != 0u || payload[11] != 0u ||
        read_u16(payload + 12) != (uint16_t)AGENT_PROTOCOL_VERSION ||
        !valid_capability_bitmap(read_u16(payload + 14))) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->tx_nonce = read_u32(payload);
    memcpy(out->device_mac, payload + 4, AGENT_PROTOCOL_MAC_SIZE);
    out->protocol_version = read_u16(payload + 12);
    out->capability_bitmap = read_u16(payload + 14);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_pair_response(const agent_pair_response_payload_t *input,
                                        uint8_t out[44])
{
    bool accepted;

    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (!valid_result(input->result) || !valid_channel(input->channel) ||
        input->tx_nonce == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    /* 6.9：非 ACCEPT 时 lmk 全 0、link_session_id=0，但 tx_nonce 仍必须回显。 */
    accepted = input->result == (uint8_t)AGENT_RESULT_ACCEPT;
    if (accepted) {
        if (input->link_session_id == 0u ||
            reserved_is_zero(input->lmk, AGENT_PROTOCOL_LMK_SIZE)) {
            return AGENT_PROTOCOL_ERR_VALUE;
        }
    } else if (input->link_session_id != 0u ||
               !reserved_is_zero(input->lmk, AGENT_PROTOCOL_LMK_SIZE)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out[0] = input->result;
    out[1] = input->channel;
    out[2] = 0;
    out[3] = 0;
    memcpy(out + 4, input->lmk, AGENT_PROTOCOL_LMK_SIZE);
    write_u32(out + 20, input->link_session_id);
    write_u32(out + 24, input->tx_nonce);
    memcpy(out + 28, input->device_mac, AGENT_PROTOCOL_MAC_SIZE);
    out[34] = 0;
    out[35] = 0;
    write_u32(out + 36, input->firmware_version);
    write_u32(out + 40, input->bond_generation);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_pair_response(const uint8_t *payload,
                                        size_t payload_size,
                                        agent_pair_response_payload_t *out)
{
    bool accepted;

    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 44u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (!valid_result(payload[0]) || !valid_channel(payload[1]) ||
        payload[2] != 0u || payload[3] != 0u ||
        read_u32(payload + 24) == 0u ||
        !reserved_is_zero(payload + 34, 2u)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    accepted = payload[0] == (uint8_t)AGENT_RESULT_ACCEPT;
    if (accepted) {
        if (read_u32(payload + 20) == 0u ||
            reserved_is_zero(payload + 4, AGENT_PROTOCOL_LMK_SIZE)) {
            return AGENT_PROTOCOL_ERR_VALUE;
        }
    } else if (read_u32(payload + 20) != 0u ||
               !reserved_is_zero(payload + 4, AGENT_PROTOCOL_LMK_SIZE)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->result = payload[0];
    out->channel = payload[1];
    memcpy(out->lmk, payload + 4, AGENT_PROTOCOL_LMK_SIZE);
    out->link_session_id = read_u32(payload + 20);
    out->tx_nonce = read_u32(payload + 24);
    memcpy(out->device_mac, payload + 28, AGENT_PROTOCOL_MAC_SIZE);
    out->firmware_version = read_u32(payload + 36);
    out->bond_generation = read_u32(payload + 40);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_pair_confirm(const agent_pair_confirm_payload_t *input,
                                       uint8_t out[8])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->link_session_id == 0u || input->tx_nonce == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->link_session_id);
    write_u32(out + 4, input->tx_nonce);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_pair_confirm(const uint8_t *payload,
                                       size_t payload_size,
                                       agent_pair_confirm_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u || read_u32(payload + 4) == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->link_session_id = read_u32(payload);
    out->tx_nonce = read_u32(payload + 4);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_rebind_request(
    const agent_rebind_request_payload_t *input, uint8_t out[4])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (!valid_rebind_reason(input->reason)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out[0] = input->reason;
    out[1] = 0;
    out[2] = 0;
    out[3] = 0;
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_rebind_request(const uint8_t *payload,
                                         size_t payload_size,
                                         agent_rebind_request_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 4u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (!reserved_is_zero(payload + 1, 3u) || !valid_rebind_reason(payload[0])) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->reason = payload[0];
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_set_target_app(
    const agent_set_target_app_payload_t *input, uint8_t out[8])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (!valid_target_u8(input->target) || !valid_platform(input->platform) ||
        input->persist > 1u || input->link_session_id == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out[0] = input->target;
    out[1] = input->platform;
    out[2] = input->persist;
    out[3] = 0;
    write_u32(out + 4, input->link_session_id);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_set_target_app(const uint8_t *payload,
                                         size_t payload_size,
                                         agent_set_target_app_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (!valid_target_u8(payload[0]) || !valid_platform(payload[1]) ||
        payload[2] > 1u || payload[3] != 0u || read_u32(payload + 4) == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->target = payload[0];
    out->platform = payload[1];
    out->persist = payload[2];
    out->link_session_id = read_u32(payload + 4);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_heartbeat(const agent_heartbeat_payload_t *input,
                                    uint8_t out[8])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (!valid_sender_role(input->sender_role) || input->link_quality > 100u ||
        input->link_session_id == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out[0] = input->sender_role;
    out[1] = input->link_quality;
    out[2] = 0;
    out[3] = 0;
    write_u32(out + 4, input->link_session_id);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_heartbeat(const uint8_t *payload,
                                    size_t payload_size,
                                    agent_heartbeat_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (!valid_sender_role(payload[0]) || payload[1] > 100u ||
        payload[2] != 0u || payload[3] != 0u || read_u32(payload + 4) == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->sender_role = payload[0];
    out->link_quality = payload[1];
    out->link_session_id = read_u32(payload + 4);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_status(const agent_status_payload_t *input,
                                 uint8_t out[24])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (!valid_state_bitmap(input->state_bitmap)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->state_bitmap);
    write_u32(out + 4, input->active_stream_id);
    write_u32(out + 8, input->active_motion_epoch);
    write_u32(out + 12, input->link_session_id);
    write_u16(out + 16, input->last_error);
    write_u16(out + 18, input->dropped_packets);
    write_u16(out + 20, input->plc_frames);
    out[22] = 0;
    out[23] = 0;
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_status(const uint8_t *payload,
                                 size_t payload_size,
                                 agent_status_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 24u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (!valid_state_bitmap(read_u32(payload)) || payload[22] != 0u ||
        payload[23] != 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->state_bitmap = read_u32(payload);
    out->active_stream_id = read_u32(payload + 4);
    out->active_motion_epoch = read_u32(payload + 8);
    out->link_session_id = read_u32(payload + 12);
    out->last_error = read_u16(payload + 16);
    out->dropped_packets = read_u16(payload + 18);
    out->plc_frames = read_u16(payload + 20);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_audio_header(const agent_audio_header_t *input,
                                       uint8_t out[4])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->stream_id == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->stream_id);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_audio_header(const uint8_t *payload,
                                       size_t payload_size,
                                       agent_audio_header_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    /* 6.12：首版严格固定 164 字节，其余长度一律 ERR_LENGTH。 */
    if (payload_size != AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->stream_id = read_u32(payload);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_begin(const agent_ota_begin_payload_t *input,
                                    uint8_t out[96])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u || !valid_ota_target(input->target) ||
        !valid_build_type(input->build_type) ||
        !valid_restart_policy(input->restart_policy)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    write_u32(out + 4, input->image_size);
    memcpy(out + 8, input->image_sha256, AGENT_PROTOCOL_SHA256_SIZE);
    write_u16(out + 40, input->manifest_length);
    out[42] = input->restart_policy;
    out[43] = 0;
    memcpy(out + 44, input->manifest_sha256, AGENT_PROTOCOL_SHA256_SIZE);
    write_u32(out + 76, input->package_id);
    out[80] = input->target;
    out[81] = input->build_type;
    write_u16(out + 82, input->hardware_id);
    write_u32(out + 84, input->version);
    write_u32(out + 88, input->security_version);
    write_u16(out + 92, input->protocol_version_min);
    write_u16(out + 94, input->protocol_version_max);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_begin(const uint8_t *payload,
                                    size_t payload_size,
                                    agent_ota_begin_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 96u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u || payload[43] != 0u ||
        !valid_restart_policy(payload[42]) ||
        !valid_ota_target(payload[80]) || !valid_build_type(payload[81])) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->ota_session_id = read_u32(payload);
    out->image_size = read_u32(payload + 4);
    memcpy(out->image_sha256, payload + 8, AGENT_PROTOCOL_SHA256_SIZE);
    out->manifest_length = read_u16(payload + 40);
    out->restart_policy = payload[42];
    memcpy(out->manifest_sha256, payload + 44, AGENT_PROTOCOL_SHA256_SIZE);
    out->package_id = read_u32(payload + 76);
    out->target = payload[80];
    out->build_type = payload[81];
    out->hardware_id = read_u16(payload + 82);
    out->version = read_u32(payload + 84);
    out->security_version = read_u32(payload + 88);
    out->protocol_version_min = read_u16(payload + 92);
    out->protocol_version_max = read_u16(payload + 94);
    return AGENT_PROTOCOL_OK;
}

static int validate_chunk_data_length(uint16_t length, size_t payload_size)
{
    if (length == 0u || length > (uint16_t)AGENT_PROTOCOL_OTA_DATA_MAX_SIZE ||
        payload_size < AGENT_PROTOCOL_OTA_CHUNK_HEADER_SIZE + 1u ||
        (size_t)length !=
            payload_size - AGENT_PROTOCOL_OTA_CHUNK_HEADER_SIZE) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_chunk_header(
    const agent_ota_chunk_header_t *input, uint8_t out[16])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u || input->length == 0u ||
        input->length > (uint16_t)AGENT_PROTOCOL_OTA_DATA_MAX_SIZE) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    write_u32(out + 4, input->offset);
    write_u16(out + 8, input->length);
    out[10] = 0;
    out[11] = 0;
    write_u32(out + 12, input->chunk_crc32);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_chunk_header(const uint8_t *payload,
                                           size_t payload_size,
                                           agent_ota_chunk_header_t *out)
{
    int status;

    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size < AGENT_PROTOCOL_OTA_CHUNK_HEADER_SIZE + 1u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (payload[10] != 0u || payload[11] != 0u || read_u32(payload) == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    status = validate_chunk_data_length(read_u16(payload + 8), payload_size);
    if (status != AGENT_PROTOCOL_OK) {
        return status;
    }
    out->ota_session_id = read_u32(payload);
    out->offset = read_u32(payload + 4);
    out->length = read_u16(payload + 8);
    out->chunk_crc32 = read_u32(payload + 12);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_manifest_chunk_header(
    const agent_ota_manifest_chunk_header_t *input, uint8_t out[16])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u || input->length == 0u ||
        input->length > (uint16_t)AGENT_PROTOCOL_OTA_DATA_MAX_SIZE) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    write_u32(out + 4, input->offset);
    write_u16(out + 8, input->total_length);
    write_u16(out + 10, input->length);
    write_u32(out + 12, input->chunk_crc32);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_manifest_chunk_header(
    const uint8_t *payload,
    size_t payload_size,
    agent_ota_manifest_chunk_header_t *out)
{
    int status;

    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size < AGENT_PROTOCOL_OTA_CHUNK_HEADER_SIZE + 1u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    status = validate_chunk_data_length(read_u16(payload + 10), payload_size);
    if (status != AGENT_PROTOCOL_OK) {
        return status;
    }
    out->ota_session_id = read_u32(payload);
    out->offset = read_u32(payload + 4);
    out->total_length = read_u16(payload + 8);
    out->length = read_u16(payload + 10);
    out->chunk_crc32 = read_u32(payload + 12);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_ack(const agent_ota_ack_payload_t *input,
                                  uint8_t out[16])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u || !valid_result(input->result) ||
        !valid_window_state(input->window_state) ||
        input->acked_length > (uint16_t)AGENT_PROTOCOL_OTA_DATA_MAX_SIZE) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    write_u32(out + 4, input->acked_offset);
    write_u16(out + 8, input->acked_length);
    out[10] = input->result;
    out[11] = input->window_state;
    write_u32(out + 12, input->next_offset);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_ack(const uint8_t *payload,
                                  size_t payload_size,
                                  agent_ota_ack_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 16u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u ||
        read_u16(payload + 8) > (uint16_t)AGENT_PROTOCOL_OTA_DATA_MAX_SIZE ||
        !valid_result(payload[10]) || !valid_window_state(payload[11])) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->ota_session_id = read_u32(payload);
    out->acked_offset = read_u32(payload + 4);
    out->acked_length = read_u16(payload + 8);
    out->result = payload[10];
    out->window_state = payload[11];
    out->next_offset = read_u32(payload + 12);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_end(const agent_ota_end_payload_t *input,
                                  uint8_t out[8])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    write_u32(out + 4, input->image_size);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_end(const uint8_t *payload,
                                  size_t payload_size,
                                  agent_ota_end_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->ota_session_id = read_u32(payload);
    out->image_size = read_u32(payload + 4);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_abort(const agent_ota_abort_payload_t *input,
                                    uint8_t out[4])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_abort(const uint8_t *payload,
                                    size_t payload_size,
                                    agent_ota_abort_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 4u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->ota_session_id = read_u32(payload);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_status(const agent_ota_status_payload_t *input,
                                     uint8_t out[20])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u || !valid_ota_state(input->state) ||
        !valid_result(input->result) || input->progress > 100u ||
        input->boot_slot > 1u || input->pending_reboot > 1u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    out[4] = input->state;
    out[5] = input->result;
    out[6] = input->progress;
    out[7] = 0;
    write_u32(out + 8, input->bytes_written);
    write_u16(out + 12, input->last_error);
    out[14] = input->boot_slot;
    out[15] = input->pending_reboot;
    write_u32(out + 16, input->image_version);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_status(const uint8_t *payload,
                                     size_t payload_size,
                                     agent_ota_status_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 20u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u || !valid_ota_state(payload[4]) ||
        !valid_result(payload[5]) || payload[6] > 100u || payload[7] != 0u ||
        payload[14] > 1u || payload[15] > 1u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->ota_session_id = read_u32(payload);
    out->state = payload[4];
    out->result = payload[5];
    out->progress = payload[6];
    out->bytes_written = read_u32(payload + 8);
    out->last_error = read_u16(payload + 12);
    out->boot_slot = payload[14];
    out->pending_reboot = payload[15];
    out->image_version = read_u32(payload + 16);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_status_query(
    const agent_ota_status_query_payload_t *input, uint8_t out[4])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_status_query(const uint8_t *payload,
                                           size_t payload_size,
                                           agent_ota_status_query_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 4u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->ota_session_id = read_u32(payload);
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_channel_prepare(
    const agent_ota_channel_prepare_payload_t *input, uint8_t out[8])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u || !valid_channel(input->channel) ||
        !valid_ota_target(input->target)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    out[4] = input->channel;
    out[5] = input->target;
    out[6] = 0;
    out[7] = 0;
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_channel_prepare(
    const uint8_t *payload,
    size_t payload_size,
    agent_ota_channel_prepare_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u || !valid_channel(payload[4]) ||
        !valid_ota_target(payload[5]) || payload[6] != 0u || payload[7] != 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->ota_session_id = read_u32(payload);
    out->channel = payload[4];
    out->target = payload[5];
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_channel_restore(
    const agent_ota_channel_restore_payload_t *input, uint8_t out[8])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u || !valid_channel(input->channel)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    out[4] = input->channel;
    out[5] = 0;
    out[6] = 0;
    out[7] = 0;
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_channel_restore(
    const uint8_t *payload,
    size_t payload_size,
    agent_ota_channel_restore_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u || !valid_channel(payload[4]) ||
        !reserved_is_zero(payload + 5, 3u)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->ota_session_id = read_u32(payload);
    out->channel = payload[4];
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_reboot_allowed(
    const agent_reboot_allowed_payload_t *input, uint8_t out[8])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    out[4] = input->boot_slot;
    out[5] = 0;
    out[6] = 0;
    out[7] = 0;
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_reboot_allowed(const uint8_t *payload,
                                         size_t payload_size,
                                         agent_reboot_allowed_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u || !reserved_is_zero(payload + 5, 3u)) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->ota_session_id = read_u32(payload);
    out->boot_slot = payload[4];
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_encode_ota_channel_switch(
    const agent_ota_channel_switch_payload_t *input, uint8_t out[8])
{
    if (input == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (input->ota_session_id == 0u || input->link_ready > 1u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    write_u32(out, input->ota_session_id);
    out[4] = input->channel;
    out[5] = input->link_ready;
    out[6] = 0;
    out[7] = 0;
    return AGENT_PROTOCOL_OK;
}

int agent_protocol_decode_ota_channel_switch(
    const uint8_t *payload,
    size_t payload_size,
    agent_ota_channel_switch_payload_t *out)
{
    if (payload == NULL || out == NULL) {
        return AGENT_PROTOCOL_ERR_ARG;
    }
    if (payload_size != 8u) {
        return AGENT_PROTOCOL_ERR_LENGTH;
    }
    if (read_u32(payload) == 0u || payload[5] > 1u || payload[6] != 0u ||
        payload[7] != 0u) {
        return AGENT_PROTOCOL_ERR_VALUE;
    }
    out->ota_session_id = read_u32(payload);
    out->channel = payload[4];
    out->link_ready = payload[5];
    return AGENT_PROTOCOL_OK;
}

/*
 * 10.2 本地返回码 -> 空口错误码。
 * 本地码为负数，空口 last_error 为 u16 非负；必须经本纯函数映射，
 * 禁止各处手写 (uint16_t)status 造成 65534 之类的值。
 */
uint16_t agent_air_error_from_status(agent_protocol_status_t status)
{
    switch (status) {
    case AGENT_PROTOCOL_OK:
        return (uint16_t)AGENT_AIR_ERR_NONE;
    case AGENT_PROTOCOL_ERR_LENGTH:
        return (uint16_t)AGENT_AIR_ERR_PROTOCOL_LENGTH;
    case AGENT_PROTOCOL_ERR_VERSION:
        return (uint16_t)AGENT_AIR_ERR_PROTOCOL_VERSION;
    case AGENT_PROTOCOL_ERR_MESSAGE:
        return (uint16_t)AGENT_AIR_ERR_PROTOCOL_MESSAGE;
    case AGENT_PROTOCOL_ERR_FLAGS:
        return (uint16_t)AGENT_AIR_ERR_PROTOCOL_FLAGS;
    case AGENT_PROTOCOL_ERR_ARG:
    case AGENT_PROTOCOL_ERR_VALUE:
    default:
        return (uint16_t)AGENT_AIR_ERR_PROTOCOL_VALUE;
    }
}
