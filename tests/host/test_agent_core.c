#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "agent_protocol.h"
#include "boot_gesture.h"
#include "rx_audio.h"
#include "rx_session.h"
#include "rx_hid.h"
#include "rx_usb_descriptors.h"
#include "rx_link.h"
#include "rx_pair.h"
#include "tx_common.h"
#include "tx_input.h"
#include "tx_audio.h"
#include "tx_bond.h"
#include "tx_link.h"
#include "tx_pair.h"
#include "tx_power.h"
#include "tx_ui_simple.h"

#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) {                                                    \
            printf("FAIL %s:%d: %s\n", __func__, __LINE__, #condition);       \
            return false;                                                      \
        }                                                                      \
    } while (0)

#define CHECK_EQ(expected, actual)                                             \
    do {                                                                       \
        long long check_expected = (long long)(expected);                      \
        long long check_actual = (long long)(actual);                          \
        if (check_expected != check_actual) {                                  \
            printf("FAIL %s:%d: expected %lld, got %lld\n", __func__,        \
                   __LINE__, check_expected, check_actual);                    \
            return false;                                                      \
        }                                                                      \
    } while (0)

static bool test_protocol_roundtrip(void)
{
    agent_air_control_payload_t air = {AGENT_AIR_ACTIVATE, AGENT_AIR_MODE_MOVE,
                                       0x12345678u};
    agent_air_control_payload_t decoded_air;
    agent_packet_header_t header = {AGENT_PROTOCOL_VERSION, AGENT_MSG_AIR_MOTION_CONTROL,
                                    AGENT_PROTOCOL_FLAG_RELIABLE |
                                        AGENT_PROTOCOL_FLAG_ACK_REQUEST,
                                    0x01020304u, 0xa0b0c0d0u, 0u, 8u};
    agent_packet_header_t decoded_header;
    agent_payload_view_t payload_view;
    uint8_t payload[8];
    uint8_t packet[AGENT_PROTOCOL_MAX_PACKET_SIZE];
    size_t packet_size = 0;

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_air_control(&air, payload));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &packet_size));
    CHECK_EQ(26u, packet_size);
    CHECK_EQ(0x04u, packet[4]);
    CHECK_EQ(0x03u, packet[5]);
    CHECK_EQ(0x02u, packet[6]);
    CHECK_EQ(0x01u, packet[7]);
    CHECK_EQ(0xd0u, packet[8]);
    CHECK_EQ(0xc0u, packet[9]);
    CHECK_EQ(0xb0u, packet[10]);
    CHECK_EQ(0xa0u, packet[11]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, packet_size, &decoded_header,
                                   &payload_view));
    CHECK_EQ(header.session, decoded_header.session);
    CHECK_EQ(header.sequence, decoded_header.sequence);
    CHECK_EQ(8u, payload_view.length);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_air_control(payload_view.data,
                                               payload_view.length,
                                               &decoded_air));
    CHECK_EQ(air.state, decoded_air.state);
    CHECK_EQ(air.submode, decoded_air.submode);
    CHECK_EQ(air.motion_epoch, decoded_air.motion_epoch);
    return true;
}

static bool test_protocol_mouse_and_ptt(void)
{
    agent_mouse_move_payload_t move = {-32768, 12345, AGENT_MOUSE_SOURCE_AIR, 9u};
    agent_mouse_move_payload_t decoded_move;
    agent_mouse_scroll_payload_t scroll = {-3, AGENT_MOUSE_SOURCE_TOUCH, 0u};
    agent_mouse_scroll_payload_t decoded_scroll;
    agent_ptt_payload_t ptt = {0x89abcdefu, 2u, 1u};
    agent_ptt_payload_t decoded_ptt;
    uint8_t move_data[12];
    uint8_t scroll_data[8];
    uint8_t ptt_data[8];

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_mouse_move(&move, move_data));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_mouse_move(move_data, sizeof(move_data),
                                              &decoded_move));
    CHECK_EQ(move.dx, decoded_move.dx);
    CHECK_EQ(move.dy, decoded_move.dy);
    CHECK_EQ(move.source, decoded_move.source);
    CHECK_EQ(move.motion_epoch, decoded_move.motion_epoch);

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_mouse_scroll(&scroll, scroll_data));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_mouse_scroll(scroll_data, sizeof(scroll_data),
                                                &decoded_scroll));
    CHECK_EQ(scroll.steps, decoded_scroll.steps);
    CHECK_EQ(scroll.source, decoded_scroll.source);
    CHECK_EQ(0u, decoded_scroll.motion_epoch);

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ptt(&ptt, ptt_data));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ptt(ptt_data, sizeof(ptt_data), &decoded_ptt));
    CHECK_EQ(ptt.stream_id, decoded_ptt.stream_id);
    CHECK_EQ(ptt.target, decoded_ptt.target);
    CHECK_EQ(ptt.reason, decoded_ptt.reason);

    move.source = AGENT_MOUSE_SOURCE_TOUCH;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_mouse_move(&move, move_data));
    ptt.stream_id = 0;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ptt(&ptt, ptt_data));
    return true;
}

static bool test_protocol_rejects_malformed_packets(void)
{
    agent_air_control_payload_t air = {AGENT_AIR_ACTIVATE, AGENT_AIR_MODE_SCROLL, 7u};
    agent_packet_header_t header = {AGENT_PROTOCOL_VERSION, AGENT_MSG_AIR_MOTION_CONTROL,
                                    AGENT_PROTOCOL_FLAG_RELIABLE |
                                        AGENT_PROTOCOL_FLAG_ACK_REQUEST,
                                    1u, 2u, 0u, 8u};
    agent_packet_header_t decoded_header;
    agent_payload_view_t payload_view;
    uint8_t payload[8];
    uint8_t packet[26];
    uint8_t modified[26];
    size_t packet_size;

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_air_control(&air, payload));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_encode(&header, payload, packet, 25u, &packet_size));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &packet_size));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode(packet, 17u, &decoded_header, &payload_view));

    memcpy(modified, packet, sizeof(packet));
    modified[0] = 2;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VERSION,
             agent_protocol_decode(modified, sizeof(modified), &decoded_header,
                                   &payload_view));
    memcpy(modified, packet, sizeof(packet));
    modified[1] = 0xff;
    CHECK_EQ(AGENT_PROTOCOL_ERR_MESSAGE,
             agent_protocol_decode(modified, sizeof(modified), &decoded_header,
                                   &payload_view));
    memcpy(modified, packet, sizeof(packet));
    modified[2] = 0x80;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_decode(modified, sizeof(modified), &decoded_header,
                                   &payload_view));
    memcpy(modified, packet, sizeof(packet));
    modified[16] = 9;
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode(modified, sizeof(modified), &decoded_header,
                                   &payload_view));
    memcpy(modified, packet, sizeof(packet));
    modified[18 + 2] = 1;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_air_control(modified + 18, 8u, &air));
    return true;
}

static uint32_t fuzz_next(uint32_t *state)
{
    uint32_t value = *state;
    value ^= value << 13;
    value ^= value >> 17;
    value ^= value << 5;
    *state = value;
    return value;
}

static bool test_protocol_random_and_oversize_inputs(void)
{
    uint32_t random_state = 0x13579bdfu;
    uint8_t packet[300];
    size_t iteration;

    for (iteration = 0; iteration < 4096u; ++iteration) {
        agent_packet_header_t header;
        agent_payload_view_t payload;
        size_t packet_size = fuzz_next(&random_state) % sizeof(packet);
        size_t i;
        int status;

        for (i = 0; i < packet_size; ++i) {
            packet[i] = (uint8_t)fuzz_next(&random_state);
        }
        status = agent_protocol_decode(packet, packet_size, &header, &payload);
        if (status == AGENT_PROTOCOL_OK) {
            CHECK(packet_size >= AGENT_PROTOCOL_HEADER_SIZE);
            CHECK(packet_size <= AGENT_PROTOCOL_MAX_PACKET_SIZE);
            CHECK(header.payload_length <= AGENT_PROTOCOL_MAX_PAYLOAD_SIZE);
            CHECK_EQ(packet_size,
                     AGENT_PROTOCOL_HEADER_SIZE + header.payload_length);
            CHECK_EQ(header.payload_length, payload.length);
        } else {
            CHECK(status < 0);
        }
    }
    return true;
}

typedef struct {
    uint8_t type;
    int length;
} command_length_t;

static const command_length_t kCommandLengths[] = {
    {AGENT_MSG_LINK_REQUEST, 24},
    {AGENT_MSG_LINK_ACK, 28},
    {AGENT_MSG_STATUS, 24},
    {AGENT_MSG_ACK, 12},
    {AGENT_MSG_PAIR_ADVERTISE, 16},
    {AGENT_MSG_PAIR_REQUEST, 16},
    {AGENT_MSG_PAIR_RESPONSE, 44},
    {AGENT_MSG_PAIR_CONFIRM, 8},
    {AGENT_MSG_REBIND_REQUEST, 4},
    {AGENT_MSG_PTT_START, 8},
    {AGENT_MSG_PTT_STOP, 8},
    {AGENT_MSG_AUDIO, -1},
    {AGENT_MSG_SET_TARGET_APP, 8},
    {AGENT_MSG_HEARTBEAT, 8},
    {AGENT_MSG_AIR_MOTION_CONTROL, 8},
    {AGENT_MSG_MOUSE_MOVE, 12},
    {AGENT_MSG_MOUSE_CLICK, 4},
    {AGENT_MSG_MOUSE_SCROLL, 8},
    {AGENT_MSG_CONFIRM, 0},
    {AGENT_MSG_CANCEL, 0},
    {AGENT_MSG_OTA_BEGIN, 96},
    {AGENT_MSG_OTA_CHUNK, -1},
    {AGENT_MSG_OTA_ACK, 16},
    {AGENT_MSG_OTA_END, 8},
    {AGENT_MSG_OTA_ABORT, 4},
    {AGENT_MSG_OTA_STATUS, 20},
    {AGENT_MSG_OTA_MANIFEST_CHUNK, -1},
    {AGENT_MSG_OTA_CHANNEL_PREPARE, 8},
    {AGENT_MSG_OTA_CHANNEL_SWITCH, 8},
    {AGENT_MSG_OTA_CHANNEL_RESTORE, 8},
    {AGENT_MSG_REBOOT_ALLOWED, 8},
    {AGENT_MSG_OTA_STATUS_QUERY, 4},
};

#define COMMAND_COUNT (sizeof(kCommandLengths) / sizeof(kCommandLengths[0]))

/* 按 V1.2 类别规则构造一个 flags/sequence/ack 合法的头。 */
static void make_command_header(agent_packet_header_t *header,
                                uint8_t type,
                                uint16_t payload_length)
{
    memset(header, 0, sizeof(*header));
    header->version = AGENT_PROTOCOL_VERSION;
    header->message_type = type;
    header->session = 0x20251217u;
    header->sequence = 0x77u;
    header->payload_length = payload_length;
    if (!agent_protocol_is_reliable_message(type)) {
        return;
    }
    header->flags = AGENT_PROTOCOL_FLAG_RELIABLE;
    if (agent_protocol_is_response_message(type)) {
        header->flags |= AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
        header->ack = 0x77u;
    } else {
        header->flags |= AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    }
}

/* 可变长命令的最小合法长度。 */
static uint16_t variable_min_length(uint8_t type)
{
    if (type == AGENT_MSG_AUDIO) {
        /* V1.2：audio 严格固定 164 字节，不再是可变长。 */
        return AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE;
    }
    return 17u;
}

static bool test_protocol_length_table_all_commands(void)
{
    uint8_t payload[AGENT_PROTOCOL_MAX_PAYLOAD_SIZE];
    uint8_t packet[AGENT_PROTOCOL_MAX_PACKET_SIZE];
    agent_packet_header_t header;
    agent_packet_header_t decoded;
    agent_payload_view_t view;
    size_t size = 0;
    size_t i;

    CHECK_EQ(32u, COMMAND_COUNT);
    memset(payload, 0xA5, sizeof(payload));

    for (i = 0; i < COMMAND_COUNT; ++i) {
        uint8_t type = kCommandLengths[i].type;
        int expected = kCommandLengths[i].length;
        uint16_t base;

        CHECK_EQ(expected, agent_protocol_expected_payload_size(type));

        if (expected < 0) {
            base = variable_min_length(type);
        } else {
            base = (uint16_t)expected;
        }

        make_command_header(&header, type, base);
        CHECK_EQ(AGENT_PROTOCOL_OK,
                 agent_protocol_encode(&header, base == 0u ? NULL : payload,
                                       packet, sizeof(packet), &size));
        CHECK_EQ(AGENT_PROTOCOL_HEADER_SIZE + base, size);
        CHECK_EQ(AGENT_PROTOCOL_OK,
                 agent_protocol_decode(packet, size, &decoded, &view));
        CHECK_EQ(type, decoded.message_type);
        CHECK_EQ(base, view.length);

        /* 固定长度命令：+1 / -1 字节均被拒 */
        if (expected >= 0) {
            make_command_header(&header, type, (uint16_t)(base + 1u));
            CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            if (base > 0u) {
                make_command_header(&header, type, (uint16_t)(base - 1u));
                CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                         agent_protocol_encode(&header, payload, packet,
                                               sizeof(packet), &size));
            }
        } else if (type == AGENT_MSG_AUDIO) {
            /* V1.2：audio 严格等于 164，其余长度一律 ERR_LENGTH */
            make_command_header(&header, type, (uint16_t)(base + 1u));
            CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            make_command_header(&header, type, (uint16_t)(base - 1u));
            CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            make_command_header(&header, type, (uint16_t)(base + 2u));
            CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            make_command_header(&header, type, 4u);
            CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            make_command_header(&header, type, 232u);
            CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
        } else {
            /* ota_chunk / ota_manifest_chunk：16 字节头 + 至少 1 字节数据 */
            make_command_header(&header, type, (uint16_t)(base + 1u));
            CHECK_EQ(AGENT_PROTOCOL_OK,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            make_command_header(&header, type, (uint16_t)(base - 1u));
            CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            make_command_header(&header, type, 232u);
            CHECK_EQ(AGENT_PROTOCOL_OK,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
        }
        /* 超出上限 */
        make_command_header(&header, type,
                            (uint16_t)(AGENT_PROTOCOL_MAX_PAYLOAD_SIZE + 1u));
        CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                 agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                       &size));
    }

    /* 未分配命令值 */
    CHECK_EQ(-2, agent_protocol_expected_payload_size(0x00u));
    CHECK_EQ(-2, agent_protocol_expected_payload_size(0x0Au));
    CHECK_EQ(-2, agent_protocol_expected_payload_size(0x15u));
    CHECK_EQ(-2, agent_protocol_expected_payload_size(0x26u));
    /* V1.2：0x4B 已分配为 ota_status_query(4)，保留段改为 0x4C-0x4F */
    CHECK_EQ(4, agent_protocol_expected_payload_size(0x4Bu));
    CHECK_EQ(-2, agent_protocol_expected_payload_size(0x4Cu));
    CHECK_EQ(-2, agent_protocol_expected_payload_size(0x4Fu));
    CHECK_EQ(-2, agent_protocol_expected_payload_size(0xffu));
    make_command_header(&header, 0xffu, 0u);
    CHECK_EQ(AGENT_PROTOCOL_ERR_MESSAGE,
             agent_protocol_encode(&header, NULL, packet, sizeof(packet),
                                   &size));
    return true;
}

static bool test_protocol_ack_codec(void)
{
    agent_ack_payload_t ack = {AGENT_RESULT_ACCEPT, AGENT_MSG_PTT_START,
                               0x11223344u, 0x55667788u};
    agent_ack_payload_t decoded;
    uint8_t payload[12];

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ack(&ack, payload));
    CHECK_EQ(0u, payload[2]);
    CHECK_EQ(0u, payload[3]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ack(payload, sizeof(payload), &decoded));
    CHECK_EQ(ack.result, decoded.result);
    CHECK_EQ(ack.original_message_type, decoded.original_message_type);
    CHECK_EQ(ack.original_sequence, decoded.original_sequence);
    CHECK_EQ(ack.generation, decoded.generation);

    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ack(payload, 11u, &decoded));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ack(payload, 13u, &decoded));

    payload[2] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ack(payload, sizeof(payload), &decoded));
    payload[2] = 0u;
    payload[3] = 0xffu;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ack(payload, sizeof(payload), &decoded));
    payload[3] = 0u;

    ack.result = (uint8_t)AGENT_RESULT_INTERNAL + 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE, agent_protocol_encode_ack(&ack, payload));
    ack.result = AGENT_RESULT_ACCEPT;
    ack.original_sequence = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE, agent_protocol_encode_ack(&ack, payload));
    CHECK_EQ(AGENT_PROTOCOL_ERR_ARG, agent_protocol_encode_ack(NULL, payload));
    CHECK_EQ(AGENT_PROTOCOL_ERR_ARG,
             agent_protocol_decode_ack(payload, sizeof(payload), NULL));
    return true;
}

static bool test_protocol_ack_header_redundancy(void)
{
    agent_ack_payload_t ack = {AGENT_RESULT_BUSY, AGENT_MSG_MOUSE_CLICK, 0x9u,
                               0x1u};
    agent_ack_payload_t decoded_ack;
    agent_packet_header_t header;
    agent_packet_header_t decoded_header;
    agent_payload_view_t view;
    uint8_t payload[12];
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 12];
    size_t size = 0;

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ack(&ack, payload));
    make_command_header(&header, AGENT_MSG_ACK, 12u);
    header.sequence = 0x21u;
    header.ack = ack.original_sequence;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ack(view.data, view.length, &decoded_ack));
    /* 负载中的 original_sequence 与公共头 ack 冗余一致 */
    CHECK_EQ(decoded_header.ack, decoded_ack.original_sequence);
    CHECK_EQ(AGENT_MSG_MOUSE_CLICK, decoded_ack.original_message_type);

    /* 头 ack 与负载 original_sequence 不一致时应用层可检出 */
    header.ack = ack.original_sequence + 1u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ack(view.data, view.length, &decoded_ack));
    CHECK(decoded_header.ack != decoded_ack.original_sequence);
    return true;
}

static bool test_protocol_ack_flag_rules(void)
{
    uint8_t payload[40];
    uint8_t packet[AGENT_PROTOCOL_MAX_PACKET_SIZE];
    agent_packet_header_t header;
    size_t size = 0;
    size_t i;

    memset(payload, 0, sizeof(payload));

    /* 响应命令：ack / link_ack / pair_response / ota_ack */
    CHECK(agent_protocol_is_response_message(AGENT_MSG_ACK));
    CHECK(agent_protocol_is_response_message(AGENT_MSG_LINK_ACK));
    CHECK(agent_protocol_is_response_message(AGENT_MSG_PAIR_RESPONSE));
    CHECK(agent_protocol_is_response_message(AGENT_MSG_OTA_ACK));
    CHECK(!agent_protocol_is_response_message(AGENT_MSG_LINK_REQUEST));
    CHECK(!agent_protocol_is_response_message(AGENT_MSG_AIR_MOTION_CONTROL));
    CHECK(!agent_protocol_is_response_message(AGENT_MSG_OTA_CHUNK));

    for (i = 0; i < COMMAND_COUNT; ++i) {
        uint8_t type = kCommandLengths[i].type;
        int expected = kCommandLengths[i].length;
        uint16_t length = expected < 0 ? variable_min_length(type)
                                       : (uint16_t)expected;
        bool response = agent_protocol_is_response_message(type);

        if (response) {
            /* 缺 ACK_RESPONSE */
            make_command_header(&header, type, length);
            header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                           AGENT_PROTOCOL_FLAG_ACK_REQUEST;
            header.ack = 0u;
            CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            /* 裸 flags=0：sequence=0 先触发 ERR_VALUE，恢复序号后触发 ERR_FLAGS */
            make_command_header(&header, type, length);
            header.flags = 0u;
            header.sequence = 0u;
            header.ack = 0u;
            CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            header.sequence = 0x77u;
            CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            /* ACK_RESPONSE 但头 ack 为 0 */
            make_command_header(&header, type, length);
            header.ack = 0u;
            CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            /* 同时置请求位与响应位 */
            make_command_header(&header, type, length);
            header.flags |= AGENT_PROTOCOL_FLAG_ACK_REQUEST;
            CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
        } else if (agent_protocol_is_reliable_message(type)) {
            /* 可靠请求缺 ACK_REQUEST */
            make_command_header(&header, type, length);
            header.flags = AGENT_PROTOCOL_FLAG_RELIABLE;
            CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            /* 可靠请求误带 ACK_RESPONSE（V1.1 起必须拒绝） */
            make_command_header(&header, type, length);
            header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                           AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
            header.ack = 0x77u;
            CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            /* 请求位与响应位同时置位 */
            make_command_header(&header, type, length);
            header.flags |= AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
            header.ack = 0x77u;
            CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
        } else {
            /* 实时命令必须 flags==0 */
            CHECK(!agent_protocol_is_reliable_message(type));
            make_command_header(&header, type, length);
            CHECK_EQ(0u, header.flags);
            header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                           AGENT_PROTOCOL_FLAG_ACK_REQUEST;
            CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
        }
    }
    return true;
}

static bool test_protocol_link_codec(void)
{
    agent_link_request_payload_t request = {
        1u,     0x003fu, 0xdeadbeefu, 0u,        0u, 6u,
        0x0100u, 3u};
    agent_link_request_payload_t decoded_request;
    /* V1.2：link_ack 新增 tx_nonce 回显（偏移 8），负载 24 -> 28 字节 */
    agent_link_ack_payload_t link_ack = {AGENT_RESULT_ACCEPT, 0u,  6u,
                                         0x2au,  0x11223344u, 0x003fu,
                                         1u,     0x0100u,     3u,
                                         500u,   250u};
    agent_link_ack_payload_t decoded_ack;
    uint8_t request_data[24];
    uint8_t ack_data[28];

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_link_request(&request, request_data));
    CHECK_EQ(0u, request_data[14]);
    CHECK_EQ(0u, request_data[15]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_link_request(request_data,
                                                sizeof(request_data),
                                                &decoded_request));
    CHECK_EQ(request.protocol_version, decoded_request.protocol_version);
    CHECK_EQ(request.capability_bitmap, decoded_request.capability_bitmap);
    CHECK_EQ(request.tx_nonce, decoded_request.tx_nonce);
    CHECK_EQ(request.link_session_id, decoded_request.link_session_id);
    CHECK_EQ(request.audio_format, decoded_request.audio_format);
    CHECK_EQ(request.channel, decoded_request.channel);
    CHECK_EQ(request.firmware_version, decoded_request.firmware_version);
    CHECK_EQ(request.bond_generation, decoded_request.bond_generation);

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_link_ack(&link_ack, ack_data));
    CHECK_EQ(0u, ack_data[3]);
    /* 11.1：偏移 4..7 为 link_session_id，8..11 为 tx_nonce 回显，均小端 */
    CHECK_EQ(0x2au, ack_data[4]);
    CHECK_EQ(0x00u, ack_data[5]);
    CHECK_EQ(0x44u, ack_data[8]);
    CHECK_EQ(0x33u, ack_data[9]);
    CHECK_EQ(0x22u, ack_data[10]);
    CHECK_EQ(0x11u, ack_data[11]);
    CHECK_EQ(0x3fu, ack_data[12]);
    CHECK_EQ(0x00u, ack_data[13]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_link_ack(ack_data, sizeof(ack_data),
                                            &decoded_ack));
    CHECK_EQ(link_ack.result, decoded_ack.result);
    CHECK_EQ(link_ack.link_session_id, decoded_ack.link_session_id);
    CHECK_EQ(link_ack.tx_nonce, decoded_ack.tx_nonce);
    CHECK_EQ(link_ack.capability_bitmap, decoded_ack.capability_bitmap);
    CHECK_EQ(link_ack.ptt_watchdog_ms, decoded_ack.ptt_watchdog_ms);
    CHECK_EQ(link_ack.heartbeat_period_ms, decoded_ack.heartbeat_period_ms);

    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_link_request(request_data, 23u,
                                                &decoded_request));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_link_ack(ack_data, 27u, &decoded_ack));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_link_ack(ack_data, 29u, &decoded_ack));

    request.protocol_version = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_link_request(&request, request_data));
    request.protocol_version = 1u;
    request.tx_nonce = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_link_request(&request, request_data));
    request.tx_nonce = 0xdeadbeefu;
    request.audio_format = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_link_request(&request, request_data));
    request.audio_format = 0u;
    request.channel = 15u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_link_request(&request, request_data));
    request.channel = 6u;

    request_data[14] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_link_request(request_data,
                                                sizeof(request_data),
                                                &decoded_request));
    request_data[14] = 0u;
    /* 6.8：ACCEPT 时 session 必须非零 */
    link_ack.link_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_link_ack(&link_ack, ack_data));
    link_ack.link_session_id = 0x2au;
    /* 6.8：非 ACCEPT 时 session 必须为 0，但 tx_nonce 仍必须回显 */
    link_ack.result = AGENT_RESULT_BAD_STATE;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_link_ack(&link_ack, ack_data));
    link_ack.link_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_link_ack(&link_ack, ack_data));
    CHECK_EQ(0x44u, ack_data[8]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_link_ack(ack_data, sizeof(ack_data),
                                            &decoded_ack));
    CHECK_EQ(0x11223344u, decoded_ack.tx_nonce);
    CHECK_EQ(0u, decoded_ack.link_session_id);
    /* tx_nonce=0 无法证明新鲜性，任何 result 下都拒绝 */
    link_ack.tx_nonce = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_link_ack(&link_ack, ack_data));
    link_ack.tx_nonce = 0x11223344u;
    link_ack.result = 8u;
    link_ack.link_session_id = 0x2au;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_link_ack(&link_ack, ack_data));
    return true;
}

static bool test_protocol_pairing_codec(void)
{
    agent_pair_advertise_payload_t advertise = {{0x11, 0x22, 0x33, 0x44, 0x55,
                                                 0x66},
                                                1u,
                                                0x003fu,
                                                0x0100u};
    agent_pair_advertise_payload_t decoded_advertise;
    agent_pair_request_payload_t request = {0xa1b2c3d4u,
                                            {0xaa, 0xbb, 0xcc, 0xdd, 0xee,
                                             0xff},
                                            1u,
                                            0x0003u};
    agent_pair_request_payload_t decoded_request;
    agent_pair_response_payload_t response;
    agent_pair_response_payload_t decoded_response;
    agent_pair_confirm_payload_t confirm = {0x2au, 0xa1b2c3d4u};
    agent_pair_confirm_payload_t decoded_confirm;
    uint8_t advertise_data[16];
    uint8_t request_data[16];
    uint8_t response_data[44];
    uint8_t confirm_data[8];
    size_t i;

    memset(&response, 0, sizeof(response));
    response.result = AGENT_RESULT_ACCEPT;
    response.channel = 6u;
    response.link_session_id = 0x2au;
    /* 6.9：pair_response 必须逐字节回显 pair_request.tx_nonce */
    response.tx_nonce = request.tx_nonce;
    response.device_mac[0] = 0x11u;
    response.device_mac[5] = 0x66u;
    response.firmware_version = 0x0100u;
    response.bond_generation = 4u;
    for (i = 0; i < sizeof(response.lmk); ++i) {
        response.lmk[i] = (uint8_t)(0x30u + i);
    }

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_pair_advertise(&advertise, advertise_data));
    CHECK_EQ(0u, advertise_data[6]);
    CHECK_EQ(0u, advertise_data[7]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_pair_advertise(advertise_data,
                                                  sizeof(advertise_data),
                                                  &decoded_advertise));
    CHECK_EQ(0, memcmp(advertise.device_mac, decoded_advertise.device_mac,
                       sizeof(advertise.device_mac)));
    CHECK_EQ(advertise.protocol_version, decoded_advertise.protocol_version);
    CHECK_EQ(advertise.capability_bitmap, decoded_advertise.capability_bitmap);
    CHECK_EQ(advertise.firmware_version, decoded_advertise.firmware_version);

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_pair_request(&request, request_data));
    CHECK_EQ(0u, request_data[10]);
    CHECK_EQ(0u, request_data[11]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_pair_request(request_data,
                                                sizeof(request_data),
                                                &decoded_request));
    CHECK_EQ(request.tx_nonce, decoded_request.tx_nonce);
    CHECK_EQ(0, memcmp(request.device_mac, decoded_request.device_mac,
                       sizeof(request.device_mac)));
    CHECK_EQ(request.protocol_version, decoded_request.protocol_version);
    CHECK_EQ(request.capability_bitmap, decoded_request.capability_bitmap);

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_pair_response(&response, response_data));
    CHECK_EQ(0u, response_data[2]);
    CHECK_EQ(0u, response_data[3]);
    /* V1.2：偏移 24..27 为 tx_nonce 回显，34..35 为保留 */
    CHECK_EQ(0xd4u, response_data[24]);
    CHECK_EQ(0xc3u, response_data[25]);
    CHECK_EQ(0xb2u, response_data[26]);
    CHECK_EQ(0xa1u, response_data[27]);
    CHECK_EQ(0u, response_data[34]);
    CHECK_EQ(0u, response_data[35]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_pair_response(response_data,
                                                 sizeof(response_data),
                                                 &decoded_response));
    CHECK_EQ(response.result, decoded_response.result);
    CHECK_EQ(response.channel, decoded_response.channel);
    CHECK_EQ(0, memcmp(response.lmk, decoded_response.lmk,
                       sizeof(response.lmk)));
    CHECK_EQ(response.link_session_id, decoded_response.link_session_id);
    CHECK_EQ(request.tx_nonce, decoded_response.tx_nonce);
    CHECK_EQ(0, memcmp(response.device_mac, decoded_response.device_mac,
                       sizeof(response.device_mac)));
    CHECK_EQ(response.firmware_version, decoded_response.firmware_version);
    CHECK_EQ(response.bond_generation, decoded_response.bond_generation);

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_pair_confirm(&confirm, confirm_data));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_pair_confirm(confirm_data,
                                                sizeof(confirm_data),
                                                &decoded_confirm));
    CHECK_EQ(confirm.link_session_id, decoded_confirm.link_session_id);
    CHECK_EQ(confirm.tx_nonce, decoded_confirm.tx_nonce);

    advertise.protocol_version = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_pair_advertise(&advertise, advertise_data));
    advertise.protocol_version = 1u;
    advertise.capability_bitmap = 0x0040u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_pair_advertise(&advertise, advertise_data));
    advertise.capability_bitmap = 0x003fu;
    request.protocol_version = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_pair_request(&request, request_data));
    request.protocol_version = 1u;
    request_data[10] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_pair_request(request_data,
                                                sizeof(request_data),
                                                &decoded_request));
    request_data[10] = 0u;

    /*
     * 6.9：非 ACCEPT 时 lmk 必须全 0、link_session_id 必须为 0，
     * 但 tx_nonce 与 bond_generation 仍必须填有效值。
     */
    response.result = AGENT_RESULT_BUSY;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_pair_response(&response, response_data));
    memset(response.lmk, 0, sizeof(response.lmk));
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_pair_response(&response, response_data));
    response.link_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_pair_response(&response, response_data));
    CHECK_EQ(0xd4u, response_data[24]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_pair_response(response_data,
                                                 sizeof(response_data),
                                                 &decoded_response));
    CHECK_EQ(request.tx_nonce, decoded_response.tx_nonce);
    CHECK_EQ(0u, decoded_response.link_session_id);
    CHECK_EQ(4u, decoded_response.bond_generation);
    response_data[4] = 0x99u; /* 非 ACCEPT 时 lmk 必须全 0 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_pair_response(response_data,
                                                 sizeof(response_data),
                                                 &decoded_response));
    response_data[4] = 0u;
    response_data[20] = 0x2au; /* 非 ACCEPT 时 session 必须为 0 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_pair_response(response_data,
                                                 sizeof(response_data),
                                                 &decoded_response));
    response_data[20] = 0u;
    /* tx_nonce 任何 result 下都必须非零（必须把偏移 24..27 整体清零） */
    memset(response_data + 24, 0, 4u);
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_pair_response(response_data,
                                                 sizeof(response_data),
                                                 &decoded_response));
    response_data[24] = 0xd4u;
    response_data[25] = 0xc3u;
    response_data[26] = 0xb2u;
    response_data[27] = 0xa1u;

    /* ACCEPT：session 与 lmk 均必须非零 */
    response.result = AGENT_RESULT_ACCEPT;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_pair_response(&response, response_data));
    response.link_session_id = 0x2au;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_pair_response(&response, response_data));
    for (i = 0; i < sizeof(response.lmk); ++i) {
        response.lmk[i] = (uint8_t)(0x30u + i);
    }
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_pair_response(&response, response_data));
    response_data[3] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_pair_response(response_data,
                                                 sizeof(response_data),
                                                 &decoded_response));
    response_data[3] = 0u;
    response_data[34] = 1u; /* 偏移 34..35 保留必须为 0 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_pair_response(response_data,
                                                 sizeof(response_data),
                                                 &decoded_response));
    response_data[34] = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_pair_response(response_data, 43u,
                                                 &decoded_response));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_pair_response(response_data, 45u,
                                                 &decoded_response));
    /* 信道非法（0 或 >14）必须拒绝 */
    response.channel = 15u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_pair_response(&response, response_data));
    response.channel = 6u;

    confirm.tx_nonce = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_pair_confirm(&confirm, confirm_data));
    return true;
}

static bool test_protocol_rebind_and_set_target_app_codec(void)
{
    agent_rebind_request_payload_t rebind = {AGENT_REBIND_REASON_LOST_PEER};
    agent_rebind_request_payload_t decoded_rebind;
    agent_set_target_app_payload_t target_app = {AGENT_TARGET_TRAE,
                                                 AGENT_PLATFORM_MACOS, 1u,
                                                 0x2au};
    agent_set_target_app_payload_t decoded_target_app;
    uint8_t rebind_data[4];
    uint8_t target_data[8];

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_rebind_request(&rebind, rebind_data));
    CHECK_EQ(0u, rebind_data[1]);
    CHECK_EQ(0u, rebind_data[2]);
    CHECK_EQ(0u, rebind_data[3]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_rebind_request(rebind_data,
                                                  sizeof(rebind_data),
                                                  &decoded_rebind));
    CHECK_EQ(rebind.reason, decoded_rebind.reason);

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_set_target_app(&target_app, target_data));
    CHECK_EQ(0u, target_data[3]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_set_target_app(target_data,
                                                  sizeof(target_data),
                                                  &decoded_target_app));
    CHECK_EQ(target_app.target, decoded_target_app.target);
    CHECK_EQ(target_app.platform, decoded_target_app.platform);
    CHECK_EQ(target_app.persist, decoded_target_app.persist);
    CHECK_EQ(target_app.link_session_id, decoded_target_app.link_session_id);

    rebind.reason = 3u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_rebind_request(&rebind, rebind_data));
    rebind.reason = AGENT_REBIND_REASON_FACTORY_RESET;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_rebind_request(&rebind, rebind_data));
    rebind_data[3] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_rebind_request(rebind_data,
                                                  sizeof(rebind_data),
                                                  &decoded_rebind));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_rebind_request(rebind_data, 3u,
                                                  &decoded_rebind));

    target_app.target = 3u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_set_target_app(&target_app, target_data));
    target_app.target = AGENT_TARGET_MIC_ONLY;
    target_app.platform = 3u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_set_target_app(&target_app, target_data));
    target_app.platform = AGENT_PLATFORM_LINUX;
    target_app.persist = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_set_target_app(&target_app, target_data));
    target_app.persist = 1u;
    target_app.link_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_set_target_app(&target_app, target_data));
    target_app.link_session_id = 0x2au;
    target_data[3] = 0xffu;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_set_target_app(target_data,
                                                  sizeof(target_data),
                                                  &decoded_target_app));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_set_target_app(target_data, 9u,
                                                  &decoded_target_app));
    return true;
}

static bool test_protocol_heartbeat_codec(void)
{
    agent_heartbeat_payload_t heartbeat = {AGENT_HEARTBEAT_SENDER_TX, 87u,
                                           0x2au};
    agent_heartbeat_payload_t decoded;
    uint8_t data[8];

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_heartbeat(&heartbeat, data));
    CHECK_EQ(0u, data[2]);
    CHECK_EQ(0u, data[3]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_heartbeat(data, sizeof(data), &decoded));
    CHECK_EQ(heartbeat.sender_role, decoded.sender_role);
    CHECK_EQ(heartbeat.link_quality, decoded.link_quality);
    CHECK_EQ(heartbeat.link_session_id, decoded.link_session_id);

    heartbeat.sender_role = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_heartbeat(&heartbeat, data));
    heartbeat.sender_role = AGENT_HEARTBEAT_SENDER_RX;
    heartbeat.link_quality = 100u;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_heartbeat(&heartbeat, data));
    heartbeat.link_quality = 101u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_heartbeat(&heartbeat, data));
    heartbeat.link_quality = 87u;
    data[2] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_heartbeat(data, sizeof(data), &decoded));
    data[2] = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_heartbeat(data, 7u, &decoded));
    return true;
}

static bool test_protocol_status_codec(void)
{
    agent_status_payload_t status = {
        AGENT_STATUS_USB_CONFIGURED | AGENT_STATUS_UAC_STREAMING |
            AGENT_STATUS_PTT_ACTIVE | AGENT_STATUS_BOND_ACTIVE,
        0x1234u, 0x77u, 0x2au, 0x0005u, 3u, 1u};
    agent_status_payload_t decoded;
    uint8_t data[24];

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_status(&status, data));
    CHECK_EQ(0u, data[22]);
    CHECK_EQ(0u, data[23]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_status(data, sizeof(data), &decoded));
    CHECK_EQ(status.state_bitmap, decoded.state_bitmap);
    CHECK_EQ(status.active_stream_id, decoded.active_stream_id);
    CHECK_EQ(status.active_motion_epoch, decoded.active_motion_epoch);
    CHECK_EQ(status.link_session_id, decoded.link_session_id);
    CHECK_EQ(status.last_error, decoded.last_error);
    CHECK_EQ(status.dropped_packets, decoded.dropped_packets);
    CHECK_EQ(status.plc_frames, decoded.plc_frames);

    /* 全部已定义状态位合法 */
    status.state_bitmap = AGENT_STATUS_KNOWN_MASK;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_status(&status, data));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_status(data, sizeof(data), &decoded));
    /* bit10 起为保留位 */
    status.state_bitmap = 0x00000400u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_status(&status, data));
    status.state_bitmap = AGENT_STATUS_RESERVED_MASK;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_status(&status, data));
    status.state_bitmap = AGENT_STATUS_FORCE_STOPPED;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_status(&status, data));
    data[0] = 0x00u;
    data[1] = 0x04u; /* bit10 置位 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_status(data, sizeof(data), &decoded));
    data[1] = 0x00u;
    data[22] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_status(data, sizeof(data), &decoded));
    data[22] = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_status(data, 23u, &decoded));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_status(data, 25u, &decoded));
    return true;
}

static bool test_protocol_audio_codec(void)
{
    agent_audio_header_t audio = {0x1234u};
    agent_audio_header_t decoded_audio;
    agent_packet_header_t header;
    agent_packet_header_t decoded_header;
    agent_payload_view_t view;
    uint8_t payload[AGENT_PROTOCOL_MAX_PAYLOAD_SIZE];
    uint8_t packet[AGENT_PROTOCOL_MAX_PACKET_SIZE];
    size_t size = 0;
    size_t i;

    for (i = 0; i < sizeof(payload); ++i) {
        payload[i] = (uint8_t)(i & 0xffu);
    }
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_audio_header(&audio, payload));
    CHECK_EQ(80u, agent_protocol_audio_sample_count(
                      AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE));
    CHECK_EQ(0u, agent_protocol_audio_sample_count(3u));
    CHECK_EQ(1u, agent_protocol_audio_sample_count(6u));
    CHECK_EQ(114u, agent_protocol_audio_sample_count(
                       AGENT_PROTOCOL_MAX_PAYLOAD_SIZE));

    /* 标准 5ms 帧：4 字节头 + 160 字节 PCM = 164 */
    make_command_header(&header, AGENT_MSG_AUDIO,
                        (uint16_t)AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE);
    CHECK_EQ(0u, header.flags);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(182u, size);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(AGENT_MSG_AUDIO, decoded_header.message_type);
    CHECK_EQ(AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE, view.length);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_audio_header(view.data, view.length,
                                                &decoded_audio));
    CHECK_EQ(audio.stream_id, decoded_audio.stream_id);
    CHECK_EQ(80u, agent_protocol_audio_sample_count(view.length));
    CHECK_EQ(4u, view.data[AGENT_PROTOCOL_AUDIO_HEADER_SIZE]);

    /*
     * V1.2（6.12）：audio 首版只允许固定 5ms 帧，payload_length 必须严格等于
     * 164。少 1 字节、多 1 字节、只有头、超上限一律 ERR_LENGTH 并整包丢弃。
     */
    {
        static const uint16_t kBadAudioLengths[] = {0u, 1u, 2u,   4u,   5u,
                                                    6u, 7u, 163u, 165u, 166u,
                                                    231u, 232u, 233u};
        size_t k;

        for (k = 0; k < sizeof(kBadAudioLengths) / sizeof(kBadAudioLengths[0]);
             ++k) {
            uint16_t bad = kBadAudioLengths[k];

            if (bad > AGENT_PROTOCOL_MAX_PAYLOAD_SIZE) {
                /* 超上限的长度由 encode 侧的容量检查兜住，这里只验头校验。 */
                make_command_header(&header, AGENT_MSG_AUDIO, bad);
                CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                         agent_protocol_encode(&header, payload, packet,
                                               sizeof(packet), &size));
                continue;
            }
            make_command_header(&header, AGENT_MSG_AUDIO, bad);
            CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                     agent_protocol_encode(&header, payload, packet,
                                           sizeof(packet), &size));
            CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
                     agent_protocol_decode_audio_header(payload, bad,
                                                        &decoded_audio));
        }
    }
    /* 233 超出单包上限，encode 直接拒绝 */
    make_command_header(&header, AGENT_MSG_AUDIO, 233u);
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    /* audio 是实时命令，带任何 flag 都被拒 */
    make_command_header(&header, AGENT_MSG_AUDIO, 164u);
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));

    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_audio_header(payload, 5u, &decoded_audio));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_audio_header(payload, 233u, &decoded_audio));
    audio.stream_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_audio_header(&audio, packet));
    memset(packet, 0, 4);
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_audio_header(packet, 164u, &decoded_audio));
    CHECK_EQ(AGENT_PROTOCOL_ERR_ARG, agent_protocol_encode_audio_header(NULL, packet));
    return true;
}

static bool test_protocol_ptt_and_mouse_click_codec(void)
{
    agent_ptt_payload_t ptt = {0x1234u, AGENT_TARGET_MIC_ONLY,
                               AGENT_PTT_REASON_USER_CANCEL};
    agent_ptt_payload_t decoded_ptt;
    agent_mouse_click_payload_t click = {AGENT_MOUSE_BUTTON_RIGHT};
    agent_mouse_click_payload_t decoded_click;
    uint8_t ptt_data[8];
    uint8_t click_data[4];

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ptt(&ptt, ptt_data));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ptt(ptt_data, sizeof(ptt_data),
                                       &decoded_ptt));
    CHECK_EQ(ptt.stream_id, decoded_ptt.stream_id);
    CHECK_EQ(ptt.target, decoded_ptt.target);
    CHECK_EQ(ptt.reason, decoded_ptt.reason);

    ptt.target = 3u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE, agent_protocol_encode_ptt(&ptt, ptt_data));
    ptt.target = AGENT_TARGET_WORKBUDDY;
    ptt.reason = 9u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE, agent_protocol_encode_ptt(&ptt, ptt_data));
    ptt.reason = AGENT_PTT_REASON_WATCHDOG_TIMEOUT;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ptt(&ptt, ptt_data));
    ptt_data[5] = 3u; /* target = 3 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ptt(ptt_data, sizeof(ptt_data),
                                       &decoded_ptt));
    ptt_data[5] = 0u;
    ptt_data[7] = 9u; /* reason = 9 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ptt(ptt_data, sizeof(ptt_data),
                                       &decoded_ptt));
    ptt_data[7] = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ptt(ptt_data, 7u, &decoded_ptt));

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_mouse_click(&click, click_data));
    CHECK_EQ(0u, click_data[1]);
    CHECK_EQ(0u, click_data[2]);
    CHECK_EQ(0u, click_data[3]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_mouse_click(click_data, sizeof(click_data),
                                               &decoded_click));
    CHECK_EQ(click.button, decoded_click.button);
    click.button = AGENT_MOUSE_BUTTON_LEFT;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_mouse_click(&click, click_data));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_mouse_click(click_data, sizeof(click_data),
                                               &decoded_click));
    CHECK_EQ(0u, decoded_click.button);
    click.button = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_mouse_click(&click, click_data));
    click.button = AGENT_MOUSE_BUTTON_LEFT;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_mouse_click(&click, click_data));
    click_data[1] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_mouse_click(click_data, sizeof(click_data),
                                               &decoded_click));
    click_data[1] = 0u;
    click_data[0] = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_mouse_click(click_data, sizeof(click_data),
                                               &decoded_click));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_mouse_click(click_data, 3u, &decoded_click));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_mouse_click(click_data, 5u, &decoded_click));
    return true;
}

static bool test_protocol_capability_bitmap_reserved_bits(void)
{
    uint16_t bitmap;

    for (bitmap = 0u; bitmap <= AGENT_CAP_KNOWN_MASK; ++bitmap) {
        agent_link_request_payload_t request = {1u,      bitmap, 0x1u, 0u,
                                                0u,      6u,     0x1u, 0u};
        agent_pair_advertise_payload_t advertise = {{1, 2, 3, 4, 5, 6},
                                                    1u,
                                                    bitmap,
                                                    0x1u};
        agent_pair_request_payload_t request_pair = {0x1u, {1, 2, 3, 4, 5, 6},
                                                     1u, bitmap};
        agent_link_ack_payload_t link_ack = {AGENT_RESULT_ACCEPT, 0u, 6u, 0x1u,
                                             0x2u, bitmap, 1u, 0x1u, 0u, 500u,
                                             250u};
        uint8_t data[40];

        CHECK_EQ(AGENT_PROTOCOL_OK,
                 agent_protocol_encode_link_request(&request, data));
        CHECK_EQ(AGENT_PROTOCOL_OK,
                 agent_protocol_encode_pair_advertise(&advertise, data));
        CHECK_EQ(AGENT_PROTOCOL_OK,
                 agent_protocol_encode_pair_request(&request_pair, data));
        CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_link_ack(&link_ack, data));
    }

    /* bit6–bit15 为保留位，置位必须被拒 */
    for (bitmap = 0x0040u; bitmap != 0u; bitmap = (uint16_t)(bitmap << 1)) {
        agent_link_request_payload_t request = {1u,      bitmap, 0x1u, 0u,
                                                0u,      6u,     0x1u, 0u};
        agent_pair_advertise_payload_t advertise = {{1, 2, 3, 4, 5, 6},
                                                    1u,
                                                    bitmap,
                                                    0x1u};
        agent_pair_request_payload_t request_pair = {0x1u, {1, 2, 3, 4, 5, 6},
                                                     1u, bitmap};
        agent_link_ack_payload_t link_ack = {AGENT_RESULT_ACCEPT, 0u, 6u, 0x1u,
                                             0x2u, bitmap, 1u, 0x1u, 0u, 500u,
                                             250u};
        uint8_t data[40];

        CHECK(bitmap <= 0x8000u);
        CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
                 agent_protocol_encode_link_request(&request, data));
        CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
                 agent_protocol_encode_pair_advertise(&advertise, data));
        CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
                 agent_protocol_encode_pair_request(&request_pair, data));
        CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
                 agent_protocol_encode_link_ack(&link_ack, data));
    }

    /* 解码侧同样拒绝保留位 */
    {
        agent_pair_advertise_payload_t advertise = {{1, 2, 3, 4, 5, 6}, 1u,
                                                    0x0020u, 0x1u};
        agent_pair_advertise_payload_t decoded;
        uint8_t data[16];

        CHECK_EQ(AGENT_PROTOCOL_OK,
                 agent_protocol_encode_pair_advertise(&advertise, data));
        data[10] = 0x40u; /* capability_bitmap |= bit6 */
        CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
                 agent_protocol_decode_pair_advertise(data, sizeof(data),
                                                      &decoded));
    }
    return true;
}

static bool test_protocol_ota_begin_codec(void)
{
    agent_ota_begin_payload_t begin;
    agent_ota_begin_payload_t decoded;
    uint8_t data[96];
    size_t i;

    memset(&begin, 0, sizeof(begin));
    begin.ota_session_id = 0x5150u;
    begin.image_size = 0x00040000u;
    begin.manifest_length = 512u;
    begin.package_id = 0x00c0ffeeu;
    /* V1.2（6.13）：OTA target 固定 0=RX，1=TX 已废止。 */
    begin.target = AGENT_OTA_TARGET_RX;
    begin.build_type = AGENT_OTA_BUILD_RELEASE;
    begin.hardware_id = 1u;
    begin.version = 0x00010203u;
    begin.security_version = 2u;
    begin.protocol_version_min = 1u;
    begin.protocol_version_max = 1u;
    begin.restart_policy = AGENT_OTA_RESTART_NEVER_AUTO;
    for (i = 0; i < sizeof(begin.image_sha256); ++i) {
        begin.image_sha256[i] = (uint8_t)(0xa0u + i);
        begin.manifest_sha256[i] = (uint8_t)(0x10u + i);
    }

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ota_begin(&begin, data));
    /* 偏移 42 = restart_policy，43 = 保留位必须为 0。 */
    CHECK_EQ(0u, data[42]);
    CHECK_EQ(0u, data[43]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_begin(data, sizeof(data), &decoded));
    CHECK_EQ(begin.ota_session_id, decoded.ota_session_id);
    CHECK_EQ(begin.image_size, decoded.image_size);
    CHECK_EQ(0, memcmp(begin.image_sha256, decoded.image_sha256,
                       sizeof(begin.image_sha256)));
    CHECK_EQ(begin.manifest_length, decoded.manifest_length);
    CHECK_EQ(0, memcmp(begin.manifest_sha256, decoded.manifest_sha256,
                       sizeof(begin.manifest_sha256)));
    CHECK_EQ(begin.package_id, decoded.package_id);
    CHECK_EQ(begin.target, decoded.target);
    CHECK_EQ(begin.build_type, decoded.build_type);
    CHECK_EQ(begin.hardware_id, decoded.hardware_id);
    CHECK_EQ(begin.version, decoded.version);
    CHECK_EQ(begin.security_version, decoded.security_version);
    CHECK_EQ(begin.protocol_version_min, decoded.protocol_version_min);
    CHECK_EQ(begin.protocol_version_max, decoded.protocol_version_max);
    CHECK_EQ(begin.restart_policy, decoded.restart_policy);

    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_begin(data, 95u, &decoded));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_begin(data, 97u, &decoded));

    begin.ota_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_begin(&begin, data));
    begin.ota_session_id = 0x5150u;

    /* 7.6.1：restart_policy 只有 0/1 合法，2-255 必须拒绝。 */
    begin.restart_policy = AGENT_OTA_RESTART_PREAUTHORIZED;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ota_begin(&begin, data));
    CHECK_EQ(1u, data[42]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_begin(data, sizeof(data), &decoded));
    CHECK_EQ(AGENT_OTA_RESTART_PREAUTHORIZED, decoded.restart_policy);
    begin.restart_policy = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_begin(&begin, data));
    begin.restart_policy = 0xffu;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_begin(&begin, data));
    begin.restart_policy = AGENT_OTA_RESTART_NEVER_AUTO;

    /* target=1(TX) 与 2 均非法：V1.2 只允许 0。 */
    begin.target = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_begin(&begin, data));
    begin.target = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_begin(&begin, data));
    begin.target = AGENT_OTA_TARGET_RX;
    begin.build_type = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_begin(&begin, data));
    begin.build_type = AGENT_OTA_BUILD_DEBUG;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ota_begin(&begin, data));
    /* 解码侧独立校验：restart_policy=2、保留位非 0、target=1、build_type=2。 */
    data[42] = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_begin(data, sizeof(data), &decoded));
    data[42] = 0u;
    data[43] = 1u; /* 保留位必须为 0 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_begin(data, sizeof(data), &decoded));
    data[43] = 0u;
    data[80] = 1u; /* target=TX 已废止 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_begin(data, sizeof(data), &decoded));
    data[80] = 3u; /* target 非法 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_begin(data, sizeof(data), &decoded));
    data[80] = 0u;
    data[81] = 2u; /* build_type 非法 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_begin(data, sizeof(data), &decoded));
    return true;
}

static bool test_protocol_ota_chunk_codec(void)
{
    agent_ota_chunk_header_t chunk = {0x5150u, 0x00001000u,
                                      (uint16_t)AGENT_PROTOCOL_OTA_DATA_MAX_SIZE,
                                      0xabcd1234u};
    agent_ota_chunk_header_t decoded;
    agent_packet_header_t header;
    agent_packet_header_t decoded_header;
    agent_payload_view_t view;
    uint8_t payload[AGENT_PROTOCOL_MAX_PAYLOAD_SIZE];
    uint8_t packet[AGENT_PROTOCOL_MAX_PACKET_SIZE];
    size_t size = 0;
    size_t i;

    CHECK_EQ(216u, AGENT_PROTOCOL_OTA_DATA_MAX_SIZE);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_chunk_header(&chunk, payload));
    CHECK_EQ(0u, payload[10]);
    CHECK_EQ(0u, payload[11]);
    for (i = AGENT_PROTOCOL_OTA_CHUNK_HEADER_SIZE; i < sizeof(payload); ++i) {
        payload[i] = (uint8_t)(i & 0xffu);
    }

    /* 16 字节头 + 216 字节数据 = 232，正好是负载上限 */
    make_command_header(&header, AGENT_MSG_OTA_CHUNK, 232u);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_MAX_PACKET_SIZE, size);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(232u, view.length);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_chunk_header(view.data, view.length,
                                                    &decoded));
    CHECK_EQ(chunk.ota_session_id, decoded.ota_session_id);
    CHECK_EQ(chunk.offset, decoded.offset);
    CHECK_EQ(chunk.length, decoded.length);
    CHECK_EQ(chunk.chunk_crc32, decoded.chunk_crc32);
    CHECK_EQ(216u, view.length - AGENT_PROTOCOL_OTA_CHUNK_HEADER_SIZE);
    CHECK_EQ(payload[16], view.data[16]);

    /* 233 字节超上限 */
    make_command_header(&header, AGENT_MSG_OTA_CHUNK, 233u);
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    /* 16 字节头无数据 */
    make_command_header(&header, AGENT_MSG_OTA_CHUNK, 16u);
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    /* 最小 17 字节 */
    chunk.length = 1u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_chunk_header(&chunk, payload));
    make_command_header(&header, AGENT_MSG_OTA_CHUNK, 17u);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_chunk_header(view.data, view.length,
                                                    &decoded));
    CHECK_EQ(1u, decoded.length);

    /* length 字段与负载不符 / 越界 / 保留位非 0 / session 为 0 */
    chunk.length = 216u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_chunk_header(&chunk, payload));
    payload[8] = 200u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_chunk_header(payload, 232u, &decoded));
    payload[8] = 0xd8u; /* 216 低字节 */
    payload[10] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_chunk_header(payload, 232u, &decoded));
    payload[10] = 0u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_chunk_header(payload, 232u, &decoded));
    memset(payload, 0, 4);
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_chunk_header(payload, 232u, &decoded));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_chunk_header(payload, 16u, &decoded));

    chunk.length = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_chunk_header(&chunk, payload));
    chunk.length = 217u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_chunk_header(&chunk, payload));
    chunk.length = 216u;
    chunk.ota_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_chunk_header(&chunk, payload));
    return true;
}

static bool test_protocol_ota_manifest_chunk_codec(void)
{
    agent_ota_manifest_chunk_header_t manifest = {0x5150u, 0u,    512u,
                                                  216u,    0x99u};
    agent_ota_manifest_chunk_header_t decoded;
    uint8_t payload[AGENT_PROTOCOL_MAX_PAYLOAD_SIZE];
    size_t i;

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_manifest_chunk_header(&manifest,
                                                             payload));
    for (i = AGENT_PROTOCOL_OTA_CHUNK_HEADER_SIZE; i < 232u; ++i) {
        payload[i] = (uint8_t)i;
    }
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_manifest_chunk_header(payload, 232u,
                                                             &decoded));
    CHECK_EQ(manifest.ota_session_id, decoded.ota_session_id);
    CHECK_EQ(manifest.offset, decoded.offset);
    CHECK_EQ(manifest.total_length, decoded.total_length);
    CHECK_EQ(manifest.length, decoded.length);
    CHECK_EQ(manifest.chunk_crc32, decoded.chunk_crc32);

    /* 最小 17 字节（16 字节头 + 1 字节数据） */
    manifest.length = 1u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_manifest_chunk_header(&manifest,
                                                             payload));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_manifest_chunk_header(payload, 17u,
                                                             &decoded));
    CHECK_EQ(1u, decoded.length);
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_manifest_chunk_header(payload, 16u,
                                                             &decoded));

    manifest.length = 216u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_manifest_chunk_header(&manifest,
                                                             payload));
    payload[10] = 200u; /* length 与负载不符 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_manifest_chunk_header(payload, 232u,
                                                             &decoded));
    payload[10] = 0xd8u;
    manifest.length = 217u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_manifest_chunk_header(&manifest,
                                                             payload));
    manifest.length = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_manifest_chunk_header(&manifest,
                                                             payload));
    manifest.length = 216u;
    manifest.ota_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_manifest_chunk_header(&manifest,
                                                             payload));
    return true;
}

static bool test_protocol_ota_ack_end_abort_codec(void)
{
    agent_ota_ack_payload_t ack = {0x5150u, 0x00001000u, 216u,
                                   AGENT_RESULT_ACCEPT,
                                   AGENT_OTA_WINDOW_BACKPRESSURE, 0x000010d8u};
    agent_ota_ack_payload_t decoded_ack;
    agent_ota_end_payload_t end = {0x5150u, 0x00040000u};
    agent_ota_end_payload_t decoded_end;
    agent_ota_abort_payload_t abort_request = {0x5150u};
    agent_ota_abort_payload_t decoded_abort;
    uint8_t ack_data[16];
    uint8_t end_data[8];
    uint8_t abort_data[4];

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ota_ack(&ack, ack_data));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_ack(ack_data, sizeof(ack_data),
                                           &decoded_ack));
    CHECK_EQ(ack.ota_session_id, decoded_ack.ota_session_id);
    CHECK_EQ(ack.acked_offset, decoded_ack.acked_offset);
    CHECK_EQ(ack.acked_length, decoded_ack.acked_length);
    CHECK_EQ(ack.result, decoded_ack.result);
    CHECK_EQ(ack.window_state, decoded_ack.window_state);
    CHECK_EQ(ack.next_offset, decoded_ack.next_offset);

    ack.window_state = 3u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_ack(&ack, ack_data));
    ack.window_state = AGENT_OTA_WINDOW_REQUEST_RESEND;
    ack.result = 8u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_ack(&ack, ack_data));
    ack.result = AGENT_RESULT_ACCEPT;
    ack.acked_length = 217u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_ack(&ack, ack_data));
    ack.acked_length = 216u;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ota_ack(&ack, ack_data));
    ack_data[11] = 4u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_ack(ack_data, sizeof(ack_data),
                                           &decoded_ack));
    ack_data[11] = (uint8_t)AGENT_OTA_WINDOW_REQUEST_RESEND;
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_ack(ack_data, 15u, &decoded_ack));

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ota_end(&end, end_data));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_end(end_data, sizeof(end_data),
                                           &decoded_end));
    CHECK_EQ(end.ota_session_id, decoded_end.ota_session_id);
    CHECK_EQ(end.image_size, decoded_end.image_size);
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_end(end_data, 9u, &decoded_end));
    end.ota_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_end(&end, end_data));

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_abort(&abort_request, abort_data));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_abort(abort_data, sizeof(abort_data),
                                             &decoded_abort));
    CHECK_EQ(abort_request.ota_session_id, decoded_abort.ota_session_id);
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_abort(abort_data, 3u, &decoded_abort));
    memset(abort_data, 0, sizeof(abort_data));
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_abort(abort_data, sizeof(abort_data),
                                             &decoded_abort));
    return true;
}

static bool test_protocol_ota_status_codec(void)
{
    agent_ota_status_payload_t status = {0x5150u,
                                         AGENT_OTA_STATE_READY_REBOOT,
                                         AGENT_RESULT_ACCEPT,
                                         100u,
                                         0x00040000u,
                                         0u,
                                         1u,
                                         1u,
                                         0x00010203u};
    agent_ota_status_payload_t decoded;
    uint8_t data[20];

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ota_status(&status, data));
    CHECK_EQ(0u, data[7]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_status(data, sizeof(data), &decoded));
    CHECK_EQ(status.ota_session_id, decoded.ota_session_id);
    CHECK_EQ(status.state, decoded.state);
    CHECK_EQ(status.result, decoded.result);
    CHECK_EQ(status.progress, decoded.progress);
    CHECK_EQ(status.bytes_written, decoded.bytes_written);
    CHECK_EQ(status.last_error, decoded.last_error);
    CHECK_EQ(status.boot_slot, decoded.boot_slot);
    CHECK_EQ(status.pending_reboot, decoded.pending_reboot);
    CHECK_EQ(status.image_version, decoded.image_version);

    status.state = AGENT_OTA_STATE_ABORTED;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ota_status(&status, data));
    status.state = 11u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_status(&status, data));
    status.state = AGENT_OTA_STATE_IDLE;
    status.result = 8u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_status(&status, data));
    status.result = AGENT_RESULT_INTERNAL;
    status.progress = 101u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_status(&status, data));
    status.progress = 0u;
    status.boot_slot = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_status(&status, data));
    status.boot_slot = 0u;
    status.pending_reboot = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_status(&status, data));
    status.pending_reboot = 0u;
    status.ota_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_status(&status, data));
    status.ota_session_id = 0x5150u;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ota_status(&status, data));
    data[7] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_status(data, sizeof(data), &decoded));
    data[7] = 0u;
    data[4] = 12u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_status(data, sizeof(data), &decoded));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_status(data, 19u, &decoded));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_status(data, 21u, &decoded));
    return true;
}

/*
 * 4.1：ota_status 是唯一双形态消息。
 * 异步主动上报 flags=0 / ack=0；作为 ota_status_query 的响应时
 * flags=RELIABLE|ACK_RESPONSE(0x0005) 且 ack=原请求 sequence。
 */
static bool test_protocol_ota_status_dual_form(void)
{
    agent_ota_status_payload_t status = {0x5150u,
                                         AGENT_OTA_STATE_READY_REBOOT,
                                         AGENT_RESULT_ACCEPT,
                                         100u,
                                         0x00040000u,
                                         0u,
                                         1u,
                                         1u,
                                         0x00010203u};
    agent_ota_status_query_payload_t query = {0x5150u};
    agent_packet_header_t header;
    agent_packet_header_t decoded_header;
    agent_payload_view_t view;
    uint8_t data[20];
    uint8_t query_data[4];
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 20];
    size_t size = 0;

    CHECK(agent_protocol_is_dual_form_message(AGENT_MSG_OTA_STATUS));
    CHECK(!agent_protocol_is_dual_form_message(AGENT_MSG_STATUS));
    CHECK(!agent_protocol_is_dual_form_message(AGENT_MSG_OTA_ACK));

    /* 形态一：异步实时包，flags 必须为 0 */
    CHECK(!agent_protocol_is_reliable_message(AGENT_MSG_OTA_STATUS));
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ota_status(&status, data));
    make_command_header(&header, AGENT_MSG_OTA_STATUS, 20u);
    CHECK_EQ(0u, header.flags);
    CHECK_EQ(0u, header.ack);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(0u, decoded_header.flags);

    /* 异步形态带上任何 flag 都必须被拒 */
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));
    header.flags = AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));

    /* 形态二：作为 ota_status_query 的响应，flags=0x0005 且 ack 非 0 */
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                   AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    header.ack = 0x2au;
    CHECK_EQ(0x0005u, header.flags);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(0x0005u, decoded_header.flags);
    CHECK_EQ(0x2au, decoded_header.ack);
    CHECK_EQ(0x77u, decoded_header.sequence);

    /* 响应形态缺 RELIABLE、缺 ack、sequence=0、或混入 ACK_REQUEST 均被拒 */
    header.flags = AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                   AGENT_PROTOCOL_FLAG_ACK_RESPONSE |
                   AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                   AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    header.ack = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));
    header.ack = 0x2au;
    header.sequence = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));

    /* ota_status_query 本身是可靠请求：flags=RELIABLE|ACK_REQUEST */
    CHECK(agent_protocol_is_reliable_message(AGENT_MSG_OTA_STATUS_QUERY));
    CHECK(!agent_protocol_is_response_message(AGENT_MSG_OTA_STATUS_QUERY));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_status_query(&query, query_data));
    make_command_header(&header, AGENT_MSG_OTA_STATUS_QUERY, 4u);
    CHECK_EQ((uint16_t)(AGENT_PROTOCOL_FLAG_RELIABLE |
                        AGENT_PROTOCOL_FLAG_ACK_REQUEST),
             header.flags);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, query_data, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_HEADER_SIZE + 4u, size);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(AGENT_MSG_OTA_STATUS_QUERY, decoded_header.message_type);
    CHECK_EQ(4u, view.length);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_status_query(view.data, view.length,
                                                    &query));
    CHECK_EQ(0x5150u, query.ota_session_id);
    return true;
}

static bool test_protocol_ota_channel_codec(void)
{
    /*
     * V1.2（6.13）：ota_channel_prepare / ota_channel_restore / reboot_allowed
     * 各自拥有独立的 8 字节布局，不再共用一个结构体。字段语义由 message_type
     * 决定，负载解码器只负责字段范围与保留位校验。
     */
    agent_ota_channel_prepare_payload_t prepare = {0x5150u, 9u,
                                                   AGENT_OTA_TARGET_RX};
    agent_ota_channel_prepare_payload_t decoded_prepare;
    agent_ota_channel_restore_payload_t restore = {0x5150u, 1u};
    agent_ota_channel_restore_payload_t decoded_restore;
    agent_reboot_allowed_payload_t reboot = {0x5150u, 1u};
    agent_reboot_allowed_payload_t decoded_reboot;
    agent_ota_status_query_payload_t query = {0x5150u};
    agent_ota_status_query_payload_t decoded_query;
    agent_ota_channel_switch_payload_t switch_payload = {0x5150u, 1u, 1u};
    agent_ota_channel_switch_payload_t decoded_switch;
    agent_packet_header_t header;
    agent_packet_header_t decoded_header;
    agent_payload_view_t view;
    uint8_t data[8];
    uint8_t query_data[4];
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 8];
    size_t size = 0;

    /* ---- ota_channel_prepare: session u32 / channel u8 / target u8 / 2 保留 ---- */
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_channel_prepare(&prepare, data));
    CHECK_EQ(0x50u, data[0]);
    CHECK_EQ(0x51u, data[1]);
    CHECK_EQ(9u, data[4]);
    CHECK_EQ(0u, data[5]); /* target 固定 0=RX */
    CHECK_EQ(0u, data[6]);
    CHECK_EQ(0u, data[7]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_channel_prepare(data, sizeof(data),
                                                       &decoded_prepare));
    CHECK_EQ(prepare.ota_session_id, decoded_prepare.ota_session_id);
    CHECK_EQ(prepare.channel, decoded_prepare.channel);
    CHECK_EQ(prepare.target, decoded_prepare.target);

    prepare.target = 1u; /* TX 已废止，只允许 0 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_channel_prepare(&prepare, data));
    prepare.target = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_channel_prepare(&prepare, data));
    prepare.target = AGENT_OTA_TARGET_RX;
    prepare.channel = 15u; /* 信道合法范围 0-14 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_channel_prepare(&prepare, data));
    prepare.channel = 9u;
    prepare.ota_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_channel_prepare(&prepare, data));
    prepare.ota_session_id = 0x5150u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_channel_prepare(&prepare, data));
    data[6] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_channel_prepare(data, sizeof(data),
                                                       &decoded_prepare));
    data[6] = 0u;
    data[7] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_channel_prepare(data, sizeof(data),
                                                       &decoded_prepare));
    data[7] = 0u;
    data[5] = 9u; /* target 非法 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_channel_prepare(data, sizeof(data),
                                                       &decoded_prepare));
    data[5] = 0u;
    data[4] = 20u; /* channel 非法 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_channel_prepare(data, sizeof(data),
                                                       &decoded_prepare));
    data[4] = 9u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_channel_prepare(data, 7u,
                                                       &decoded_prepare));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_channel_prepare(data, 9u,
                                                       &decoded_prepare));

    /* ---- ota_channel_restore: session u32 / channel u8 / 3 保留 ---- */
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_channel_restore(&restore, data));
    CHECK_EQ(1u, data[4]);
    CHECK_EQ(0u, data[5]);
    CHECK_EQ(0u, data[6]);
    CHECK_EQ(0u, data[7]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_channel_restore(data, sizeof(data),
                                                       &decoded_restore));
    CHECK_EQ(restore.ota_session_id, decoded_restore.ota_session_id);
    CHECK_EQ(restore.channel, decoded_restore.channel);

    restore.channel = 15u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_channel_restore(&restore, data));
    restore.channel = 1u;
    restore.ota_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_channel_restore(&restore, data));
    restore.ota_session_id = 0x5150u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_channel_restore(&restore, data));
    data[5] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_channel_restore(data, sizeof(data),
                                                       &decoded_restore));
    data[5] = 0u;
    data[7] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_channel_restore(data, sizeof(data),
                                                       &decoded_restore));
    data[7] = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_channel_restore(data, 7u,
                                                       &decoded_restore));

    /* ---- reboot_allowed: session u32 / boot_slot u8 / 3 保留 ---- */
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_reboot_allowed(&reboot, data));
    CHECK_EQ(1u, data[4]);
    CHECK_EQ(0u, data[5]);
    CHECK_EQ(0u, data[6]);
    CHECK_EQ(0u, data[7]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_reboot_allowed(data, sizeof(data),
                                                  &decoded_reboot));
    CHECK_EQ(reboot.ota_session_id, decoded_reboot.ota_session_id);
    CHECK_EQ(reboot.boot_slot, decoded_reboot.boot_slot);

    /* boot_slot 透传：不受信道 0-14 约束，这是它与 restore 布局的唯一可判读差异。 */
    reboot.boot_slot = 200u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_reboot_allowed(&reboot, data));
    CHECK_EQ(200u, data[4]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_reboot_allowed(data, sizeof(data),
                                                  &decoded_reboot));
    CHECK_EQ(200u, decoded_reboot.boot_slot);
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_channel_restore(data, sizeof(data),
                                                       &decoded_restore));
    reboot.boot_slot = 1u;
    reboot.ota_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_reboot_allowed(&reboot, data));
    reboot.ota_session_id = 0x5150u;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_reboot_allowed(&reboot, data));
    data[6] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_reboot_allowed(data, sizeof(data),
                                                  &decoded_reboot));
    data[6] = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_reboot_allowed(data, 9u, &decoded_reboot));

    /* ---- ota_status_query: session u32，4 字节 ---- */
    CHECK_EQ(4, agent_protocol_expected_payload_size(AGENT_MSG_OTA_STATUS_QUERY));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_status_query(&query, query_data));
    CHECK_EQ(0x50u, query_data[0]);
    CHECK_EQ(0x00u, query_data[3]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_status_query(query_data,
                                                    sizeof(query_data),
                                                    &decoded_query));
    CHECK_EQ(query.ota_session_id, decoded_query.ota_session_id);
    query.ota_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_status_query(&query, query_data));
    query.ota_session_id = 0x5150u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_status_query(&query, query_data));
    memset(query_data, 0, sizeof(query_data));
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_status_query(query_data,
                                                    sizeof(query_data),
                                                    &decoded_query));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_status_query(&query, query_data));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_status_query(query_data, 3u,
                                                    &decoded_query));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_status_query(query_data, 5u,
                                                    &decoded_query));

    /* ---- ota_channel_switch: session u32 / channel u8 / link_ready u8 / 2 保留 ---- */
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_channel_switch(&switch_payload, data));
    CHECK_EQ(0u, data[6]);
    CHECK_EQ(0u, data[7]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_channel_switch(data, sizeof(data),
                                                      &decoded_switch));
    CHECK_EQ(switch_payload.ota_session_id, decoded_switch.ota_session_id);
    CHECK_EQ(switch_payload.channel, decoded_switch.channel);
    CHECK_EQ(switch_payload.link_ready, decoded_switch.link_ready);
    switch_payload.link_ready = 2u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_channel_switch(&switch_payload, data));
    switch_payload.link_ready = 1u;
    switch_payload.ota_session_id = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_channel_switch(&switch_payload, data));
    switch_payload.ota_session_id = 0x5150u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_channel_switch(&switch_payload, data));
    data[7] = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ota_channel_switch(data, sizeof(data),
                                                      &decoded_switch));
    CHECK_EQ(AGENT_PROTOCOL_ERR_LENGTH,
             agent_protocol_decode_ota_channel_switch(data, 9u,
                                                      &decoded_switch));

    /* ota_channel_switch 是实时命令，另外三条是可靠请求 */
    CHECK(!agent_protocol_is_reliable_message(AGENT_MSG_OTA_CHANNEL_SWITCH));
    CHECK(agent_protocol_is_reliable_message(AGENT_MSG_OTA_CHANNEL_PREPARE));
    CHECK(agent_protocol_is_reliable_message(AGENT_MSG_OTA_CHANNEL_RESTORE));
    CHECK(agent_protocol_is_reliable_message(AGENT_MSG_REBOOT_ALLOWED));
    CHECK(agent_protocol_is_reliable_message(AGENT_MSG_OTA_STATUS_QUERY));

    /* 三条 8 字节命令都能走完包头编解码，且期望长度由命令表锁定为 8 */
    CHECK_EQ(8, agent_protocol_expected_payload_size(AGENT_MSG_OTA_CHANNEL_PREPARE));
    CHECK_EQ(8, agent_protocol_expected_payload_size(AGENT_MSG_OTA_CHANNEL_RESTORE));
    CHECK_EQ(8, agent_protocol_expected_payload_size(AGENT_MSG_REBOOT_ALLOWED));
    CHECK_EQ(8, agent_protocol_expected_payload_size(AGENT_MSG_OTA_CHANNEL_SWITCH));

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_channel_prepare(&prepare, data));
    make_command_header(&header, AGENT_MSG_OTA_CHANNEL_PREPARE, 8u);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(AGENT_MSG_OTA_CHANNEL_PREPARE, decoded_header.message_type);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_channel_prepare(view.data, view.length,
                                                       &decoded_prepare));

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_channel_restore(&restore, data));
    make_command_header(&header, AGENT_MSG_OTA_CHANNEL_RESTORE, 8u);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(AGENT_MSG_OTA_CHANNEL_RESTORE, decoded_header.message_type);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ota_channel_restore(view.data, view.length,
                                                       &decoded_restore));

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_reboot_allowed(&reboot, data));
    make_command_header(&header, AGENT_MSG_REBOOT_ALLOWED, 8u);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(AGENT_MSG_REBOOT_ALLOWED, decoded_header.message_type);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_reboot_allowed(view.data, view.length,
                                                  &decoded_reboot));

    /* switch 走实时通道：flags 必须为 0 */
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_channel_switch(&switch_payload, data));
    make_command_header(&header, AGENT_MSG_OTA_CHANNEL_SWITCH, 8u);
    CHECK_EQ(0u, header.flags);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, data, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(packet, size, &decoded_header, &view));
    CHECK_EQ(AGENT_MSG_OTA_CHANNEL_SWITCH, decoded_header.message_type);
    CHECK_EQ(0u, decoded_header.flags);
    return true;
}

/* 用随机字节驱动对应命令的负载解码器，返回其状态码（不得崩溃）。 */
static int decode_any_payload(uint8_t type, const uint8_t *data, size_t length)
{
    agent_ack_payload_t ack;
    agent_link_request_payload_t link_request;
    agent_link_ack_payload_t link_ack;
    agent_pair_advertise_payload_t advertise;
    agent_pair_request_payload_t pair_request;
    agent_pair_response_payload_t pair_response;
    agent_pair_confirm_payload_t pair_confirm;
    agent_rebind_request_payload_t rebind;
    agent_set_target_app_payload_t target_app;
    agent_heartbeat_payload_t heartbeat;
    agent_status_payload_t status_payload;
    agent_audio_header_t audio;
    agent_ota_begin_payload_t begin;
    agent_ota_chunk_header_t chunk;
    agent_ota_manifest_chunk_header_t manifest;
    agent_ota_ack_payload_t ota_ack;
    agent_ota_end_payload_t ota_end;
    agent_ota_abort_payload_t ota_abort;
    agent_ota_status_payload_t ota_status;
    agent_ota_status_query_payload_t status_query;
    agent_ota_channel_prepare_payload_t prepare;
    agent_ota_channel_restore_payload_t restore;
    agent_reboot_allowed_payload_t reboot_allowed;
    agent_ota_channel_switch_payload_t channel_switch;
    agent_mouse_click_payload_t click;
    agent_mouse_move_payload_t move;
    agent_mouse_scroll_payload_t scroll;
    agent_ptt_payload_t ptt;
    agent_air_control_payload_t air;

    switch (type) {
    case AGENT_MSG_ACK:
        return agent_protocol_decode_ack(data, length, &ack);
    case AGENT_MSG_LINK_REQUEST:
        return agent_protocol_decode_link_request(data, length, &link_request);
    case AGENT_MSG_LINK_ACK:
        return agent_protocol_decode_link_ack(data, length, &link_ack);
    case AGENT_MSG_PAIR_ADVERTISE:
        return agent_protocol_decode_pair_advertise(data, length, &advertise);
    case AGENT_MSG_PAIR_REQUEST:
        return agent_protocol_decode_pair_request(data, length, &pair_request);
    case AGENT_MSG_PAIR_RESPONSE:
        return agent_protocol_decode_pair_response(data, length, &pair_response);
    case AGENT_MSG_PAIR_CONFIRM:
        return agent_protocol_decode_pair_confirm(data, length, &pair_confirm);
    case AGENT_MSG_REBIND_REQUEST:
        return agent_protocol_decode_rebind_request(data, length, &rebind);
    case AGENT_MSG_SET_TARGET_APP:
        return agent_protocol_decode_set_target_app(data, length, &target_app);
    case AGENT_MSG_HEARTBEAT:
        return agent_protocol_decode_heartbeat(data, length, &heartbeat);
    case AGENT_MSG_STATUS:
        return agent_protocol_decode_status(data, length, &status_payload);
    case AGENT_MSG_AUDIO:
        return agent_protocol_decode_audio_header(data, length, &audio);
    case AGENT_MSG_MOUSE_CLICK:
        return agent_protocol_decode_mouse_click(data, length, &click);
    case AGENT_MSG_MOUSE_MOVE:
        return agent_protocol_decode_mouse_move(data, length, &move);
    case AGENT_MSG_MOUSE_SCROLL:
        return agent_protocol_decode_mouse_scroll(data, length, &scroll);
    case AGENT_MSG_PTT_START:
    case AGENT_MSG_PTT_STOP:
        return agent_protocol_decode_ptt(data, length, &ptt);
    case AGENT_MSG_AIR_MOTION_CONTROL:
        return agent_protocol_decode_air_control(data, length, &air);
    case AGENT_MSG_OTA_BEGIN:
        return agent_protocol_decode_ota_begin(data, length, &begin);
    case AGENT_MSG_OTA_CHUNK:
        return agent_protocol_decode_ota_chunk_header(data, length, &chunk);
    case AGENT_MSG_OTA_MANIFEST_CHUNK:
        return agent_protocol_decode_ota_manifest_chunk_header(data, length,
                                                               &manifest);
    case AGENT_MSG_OTA_ACK:
        return agent_protocol_decode_ota_ack(data, length, &ota_ack);
    case AGENT_MSG_OTA_END:
        return agent_protocol_decode_ota_end(data, length, &ota_end);
    case AGENT_MSG_OTA_ABORT:
        return agent_protocol_decode_ota_abort(data, length, &ota_abort);
    case AGENT_MSG_OTA_STATUS:
        return agent_protocol_decode_ota_status(data, length, &ota_status);
    case AGENT_MSG_OTA_STATUS_QUERY:
        return agent_protocol_decode_ota_status_query(data, length,
                                                      &status_query);
    case AGENT_MSG_OTA_CHANNEL_PREPARE:
        return agent_protocol_decode_ota_channel_prepare(data, length, &prepare);
    case AGENT_MSG_OTA_CHANNEL_RESTORE:
        return agent_protocol_decode_ota_channel_restore(data, length, &restore);
    case AGENT_MSG_REBOOT_ALLOWED:
        return agent_protocol_decode_reboot_allowed(data, length,
                                                    &reboot_allowed);
    case AGENT_MSG_OTA_CHANNEL_SWITCH:
        return agent_protocol_decode_ota_channel_switch(data, length,
                                                        &channel_switch);
    default:
        return AGENT_PROTOCOL_OK;
    }
}

static bool test_protocol_fuzz_all_commands(void)
{
    uint8_t payload[AGENT_PROTOCOL_MAX_PAYLOAD_SIZE];
    uint8_t packet[AGENT_PROTOCOL_MAX_PACKET_SIZE];
    agent_packet_header_t header;
    agent_packet_header_t decoded_header;
    agent_payload_view_t view;
    uint32_t random_state = 0x0badf00du;
    size_t iteration;
    size_t accepted = 0;
    size_t rejected = 0;

    for (iteration = 0; iteration < 4096u; ++iteration) {
        uint8_t type = kCommandLengths[fuzz_next(&random_state) %
                                       COMMAND_COUNT].type;
        int expected = agent_protocol_expected_payload_size(type);
        uint16_t base = expected >= 0 ? (uint16_t)expected
                                      : variable_min_length(type);
        uint16_t length;
        size_t size = 0;
        size_t i;
        int status;

        switch (fuzz_next(&random_state) % 5u) {
        case 0u:
            length = base;
            break;
        case 1u:
            length = (uint16_t)(base + 1u);
            break;
        case 2u:
            length = base > 0u ? (uint16_t)(base - 1u) : 0u;
            break;
        default:
            length = (uint16_t)(fuzz_next(&random_state) % 234u);
            break;
        }
        for (i = 0; i < sizeof(payload); ++i) {
            payload[i] = (uint8_t)fuzz_next(&random_state);
        }

        make_command_header(&header, type, length);
        status = agent_protocol_encode(&header, length == 0u ? NULL : payload,
                                       packet, sizeof(packet), &size);
        if (status != AGENT_PROTOCOL_OK) {
            CHECK(status == AGENT_PROTOCOL_ERR_LENGTH ||
                  status == AGENT_PROTOCOL_ERR_FLAGS ||
                  status == AGENT_PROTOCOL_ERR_VALUE ||
                  status == AGENT_PROTOCOL_ERR_MESSAGE);
            ++rejected;
            continue;
        }
        CHECK_EQ(AGENT_PROTOCOL_HEADER_SIZE + length, size);
        CHECK_EQ(AGENT_PROTOCOL_OK,
                 agent_protocol_decode(packet, size, &decoded_header, &view));
        CHECK_EQ(type, decoded_header.message_type);
        CHECK_EQ(length, view.length);
        CHECK(view.data == packet + AGENT_PROTOCOL_HEADER_SIZE);

        status = decode_any_payload(type, view.data, view.length);
        CHECK(status == AGENT_PROTOCOL_OK ||
              status == AGENT_PROTOCOL_ERR_LENGTH ||
              status == AGENT_PROTOCOL_ERR_VALUE);
        ++accepted;
    }
    CHECK(accepted > 100u);
    CHECK(rejected > 100u);
    return true;
}

/*
 * 10.2：本地 C 返回码是负数，空口错误码是非负 u16，二者只能通过纯函数
 * agent_air_error_from_status() 转换。禁止在业务代码里手写 (uint16_t)status，
 * 否则会把 -1..-6 变成 65535..65530 这种未定义语义的值发上空口。
 */
static bool test_air_error_code_mapping(void)
{
    /* 10.1：空口错误码必须非负、连续、编号与文档一致 */
    CHECK_EQ(0, AGENT_AIR_ERR_NONE);
    CHECK_EQ(1, AGENT_AIR_ERR_PROTOCOL_LENGTH);
    CHECK_EQ(2, AGENT_AIR_ERR_PROTOCOL_VERSION);
    CHECK_EQ(3, AGENT_AIR_ERR_PROTOCOL_MESSAGE);
    CHECK_EQ(4, AGENT_AIR_ERR_PROTOCOL_FLAGS);
    CHECK_EQ(5, AGENT_AIR_ERR_PROTOCOL_VALUE);
    CHECK_EQ(6, AGENT_AIR_ERR_SESSION_MISMATCH);
    CHECK_EQ(7, AGENT_AIR_ERR_SEQUENCE_STALE);
    CHECK_EQ(8, AGENT_AIR_ERR_EPOCH_STALE);
    CHECK_EQ(9, AGENT_AIR_ERR_USB_NOT_READY);
    CHECK_EQ(10, AGENT_AIR_ERR_UAC_NOT_STREAMING);
    CHECK_EQ(11, AGENT_AIR_ERR_HID_NOT_READY);
    CHECK_EQ(12, AGENT_AIR_ERR_PTT_WATCHDOG);
    CHECK_EQ(13, AGENT_AIR_ERR_LINK_LOSS);
    CHECK_EQ(14, AGENT_AIR_ERR_BOND_MISSING);
    CHECK_EQ(15, AGENT_AIR_ERR_AUTH_FAIL);
    CHECK_EQ(16, AGENT_AIR_ERR_NVS_FAIL);
    CHECK_EQ(17, AGENT_AIR_ERR_OTA_HASH_FAIL);
    CHECK_EQ(18, AGENT_AIR_ERR_OTA_SIGN_FAIL);
    CHECK_EQ(19, AGENT_AIR_ERR_OTA_SLOT_FAIL);
    CHECK_EQ(20, AGENT_AIR_ERR_OTA_VERSION_ROLLBACK);
    CHECK_EQ(21, AGENT_AIR_ERR_AUDIO_UNDERRUN);
    CHECK_EQ(22, AGENT_AIR_ERR_QUEUE_OVERFLOW);
    CHECK_EQ(23, AGENT_AIR_ERR_TARGET_MISMATCH);

    /* 10.2：映射表逐项核对 */
    CHECK_EQ(AGENT_AIR_ERR_NONE,
             agent_air_error_from_status(AGENT_PROTOCOL_OK));
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_LENGTH,
             agent_air_error_from_status(AGENT_PROTOCOL_ERR_LENGTH));
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_VERSION,
             agent_air_error_from_status(AGENT_PROTOCOL_ERR_VERSION));
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_MESSAGE,
             agent_air_error_from_status(AGENT_PROTOCOL_ERR_MESSAGE));
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_FLAGS,
             agent_air_error_from_status(AGENT_PROTOCOL_ERR_FLAGS));
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_VALUE,
             agent_air_error_from_status(AGENT_PROTOCOL_ERR_VALUE));
    /* ERR_ARG 是本地参数错误，空口侧统一归为 PROTOCOL_VALUE */
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_VALUE,
             agent_air_error_from_status(AGENT_PROTOCOL_ERR_ARG));

    /* 越界/未来新增的返回码必须收敛到 PROTOCOL_VALUE，绝不能透出负数 */
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_VALUE,
             agent_air_error_from_status((agent_protocol_status_t)-7));
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_VALUE,
             agent_air_error_from_status((agent_protocol_status_t)-1000));
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_VALUE,
             agent_air_error_from_status((agent_protocol_status_t)INT32_MIN));
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_VALUE,
             agent_air_error_from_status((agent_protocol_status_t)1));

    /* 映射结果必须能合法写入 u16 空口字段（非负且不越界） */
    {
        static const agent_protocol_status_t kAll[] = {
            AGENT_PROTOCOL_OK,          AGENT_PROTOCOL_ERR_ARG,
            AGENT_PROTOCOL_ERR_LENGTH,  AGENT_PROTOCOL_ERR_VERSION,
            AGENT_PROTOCOL_ERR_MESSAGE, AGENT_PROTOCOL_ERR_FLAGS,
            AGENT_PROTOCOL_ERR_VALUE};
        size_t i;

        for (i = 0; i < sizeof(kAll) / sizeof(kAll[0]); ++i) {
            uint16_t air = agent_air_error_from_status(kAll[i]);

            CHECK(air <= (uint16_t)AGENT_AIR_ERR_TARGET_MISMATCH);
        }
    }
    return true;
}

/*
 * 4.1.2：result 值 5 在 V1.2 被降为保留占位。重复请求必须逐字节重发首次执行
 * 时缓存的原始响应，因此 5 不得出现在任何空口 result 字段上，编解码层直接拒绝。
 */
static bool test_result_duplicate_reserved_rejected(void)
{
    agent_ack_payload_t ack = {AGENT_RESULT_DUPLICATE_RESERVED,
                               AGENT_MSG_MOUSE_CLICK, 0x77u, 0u};
    agent_link_ack_payload_t link_ack;
    agent_ota_status_payload_t ota_status;
    uint8_t data[44];

    CHECK_EQ(5, AGENT_RESULT_DUPLICATE_RESERVED);
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE, agent_protocol_encode_ack(&ack, data));
    ack.result = AGENT_RESULT_INTERNAL;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ack(&ack, data));
    data[0] = 5u; /* 绕过 encode 直接篡改空口字节，decode 侧同样必须拒绝 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ack(data, 12u, &ack));
    data[0] = 8u; /* 超出枚举上界同样拒绝 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_ack(data, 12u, &ack));

    /* link_ack / pair_response / ota_status 的 result 字段共用同一套校验 */
    memset(&link_ack, 0, sizeof(link_ack));
    link_ack.result = AGENT_RESULT_DUPLICATE_RESERVED;
    link_ack.audio_format = AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS;
    link_ack.channel = 6u;
    link_ack.link_session_id = 0x2au;
    link_ack.tx_nonce = 0x11223344u;
    link_ack.capability_bitmap = AGENT_CAP_KNOWN_MASK;
    link_ack.protocol_version = AGENT_PROTOCOL_VERSION;
    link_ack.firmware_version = 1u;
    link_ack.bond_generation = 3u;
    link_ack.ptt_watchdog_ms = 500u;
    link_ack.heartbeat_period_ms = 250u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_link_ack(&link_ack, data));
    link_ack.result = AGENT_RESULT_ACCEPT;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_link_ack(&link_ack, data));
    data[0] = 5u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_decode_link_ack(data, 28u, &link_ack));

    memset(&ota_status, 0, sizeof(ota_status));
    ota_status.ota_session_id = 0x5150u;
    ota_status.state = AGENT_OTA_STATE_IDLE;
    ota_status.result = AGENT_RESULT_DUPLICATE_RESERVED;
    ota_status.boot_slot = 1u;
    ota_status.pending_reboot = 1u;
    ota_status.image_version = 0x00010203u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_ota_status(&ota_status, data));
    ota_status.result = AGENT_RESULT_AUTH_FAIL;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_ota_status(&ota_status, data));
    return true;
}

static bool stable_press(boot_gesture_t *gesture, uint32_t raw_time)
{
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE,
             boot_gesture_feed(gesture, true, raw_time));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE,
             boot_gesture_feed(gesture, true, raw_time + 30u));
    return true;
}

static int stable_release(boot_gesture_t *gesture, uint32_t raw_time)
{
    if (boot_gesture_feed(gesture, false, raw_time) != BOOT_GESTURE_EVENT_NONE ||
        boot_gesture_feed(gesture, false, raw_time + 29u) !=
            BOOT_GESTURE_EVENT_NONE) {
        printf("FAIL %s:%d: unexpected release event\n", __func__, __LINE__);
        return -1;
    }
    return (int)boot_gesture_feed(gesture, false, raw_time + 30u);
}

static bool test_boot_single_click_and_debounce(void)
{
    boot_gesture_t gesture;
    boot_gesture_init(&gesture);
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, boot_gesture_feed(&gesture, true, 0));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, boot_gesture_feed(&gesture, true, 29));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, boot_gesture_feed(&gesture, true, 30));
    CHECK_EQ(BOOT_GESTURE_PRESS_ACTIVE, gesture.state);
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, stable_release(&gesture, 100));
    CHECK_EQ(BOOT_GESTURE_WAIT_DOUBLE, gesture.state);
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, boot_gesture_feed(&gesture, false, 629));
    CHECK_EQ(BOOT_GESTURE_EVENT_ENTER, boot_gesture_feed(&gesture, false, 630));
    CHECK_EQ(BOOT_GESTURE_RELEASED, gesture.state);
    return true;
}

static bool test_boot_double_click_boundaries(void)
{
    boot_gesture_t gesture;

    boot_gesture_init(&gesture);
    CHECK(stable_press(&gesture, 0));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, stable_release(&gesture, 30));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, boot_gesture_feed(&gesture, true, 559));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, boot_gesture_feed(&gesture, true, 589));
    CHECK_EQ(BOOT_GESTURE_EVENT_ESC, stable_release(&gesture, 600));

    boot_gesture_init(&gesture);
    CHECK(stable_press(&gesture, 0));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, stable_release(&gesture, 30));
    CHECK_EQ(BOOT_GESTURE_EVENT_ENTER, boot_gesture_feed(&gesture, true, 560));
    CHECK_EQ(BOOT_GESTURE_RELEASED, gesture.state);

    boot_gesture_init(&gesture);
    CHECK(stable_press(&gesture, 0));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, stable_release(&gesture, 30));
    CHECK_EQ(BOOT_GESTURE_EVENT_ENTER, boot_gesture_feed(&gesture, true, 561));
    return true;
}

static bool test_boot_long_press_boundaries(void)
{
    boot_gesture_t gesture;

    boot_gesture_init(&gesture);
    CHECK(stable_press(&gesture, 0));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, boot_gesture_feed(&gesture, true, 1029));
    CHECK_EQ(BOOT_GESTURE_EVENT_PTT_START,
             boot_gesture_feed(&gesture, true, 1030));
    CHECK_EQ(BOOT_GESTURE_PTT_ACTIVE, gesture.state);
    CHECK_EQ(BOOT_GESTURE_EVENT_PTT_STOP, stable_release(&gesture, 1100));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, boot_gesture_feed(&gesture, false, 2000));

    boot_gesture_init(&gesture);
    CHECK(stable_press(&gesture, 0));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, stable_release(&gesture, 1029));
    CHECK_EQ(BOOT_GESTURE_WAIT_DOUBLE, gesture.state);
    CHECK_EQ(BOOT_GESTURE_EVENT_ENTER, boot_gesture_feed(&gesture, false, 1559));

    boot_gesture_init(&gesture);
    CHECK(stable_press(&gesture, 0));
    CHECK_EQ(BOOT_GESTURE_EVENT_PTT_START,
             boot_gesture_feed(&gesture, true, 1031));
    return true;
}

static bool test_boot_second_long_cancels_pending_click(void)
{
    boot_gesture_t gesture;
    boot_gesture_init(&gesture);
    CHECK(stable_press(&gesture, 0));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, stable_release(&gesture, 30));
    CHECK(stable_press(&gesture, 100));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, boot_gesture_feed(&gesture, true, 1129));
    CHECK_EQ(BOOT_GESTURE_EVENT_PTT_START,
             boot_gesture_feed(&gesture, true, 1130));
    CHECK_EQ(BOOT_GESTURE_EVENT_PTT_STOP, stable_release(&gesture, 1200));
    CHECK_EQ(BOOT_GESTURE_EVENT_NONE, boot_gesture_feed(&gesture, false, 2000));
    return true;
}

static rx_session_event_t session_event(uint32_t session,
                                        rx_session_event_type_t type,
                                        uint32_t sequence)
{
    rx_session_event_t event;
    memset(&event, 0, sizeof(event));
    event.session = session;
    event.type = type;
    event.sequence = sequence;
    return event;
}

static bool ready_session(rx_session_t *session, uint32_t link, bool air_capable)
{
    rx_session_init(session);
    CHECK_EQ(true, rx_session_begin_link(session, link, air_capable));
    rx_session_set_ready(session, true, true);
    return true;
}

static rx_session_decision_t air_control(rx_session_t *session,
                                         uint32_t sequence,
                                         uint8_t state,
                                         uint8_t mode,
                                         uint32_t epoch)
{
    rx_session_event_t event = session_event(session->link_session,
                                             RX_SESSION_EVENT_AIR_CONTROL,
                                             sequence);
    event.control_state = state;
    event.air_mode = mode;
    event.motion_epoch = epoch;
    return rx_session_handle(session, &event);
}

static bool test_rx_air_epoch_and_out_of_order_control(void)
{
    rx_session_t session;
    rx_session_event_t event;
    rx_session_decision_t result;
    CHECK(ready_session(&session, 1u, true));

    event = session_event(1u, RX_SESSION_EVENT_MOUSE_MOVE, 1u);
    event.source = AGENT_MOUSE_SOURCE_AIR;
    event.motion_epoch = 10u;
    CHECK_EQ(RX_SESSION_STALE_EPOCH, rx_session_handle(&session, &event).code);

    result = air_control(&session, 100u, AGENT_AIR_ACTIVATE, AGENT_AIR_MODE_MOVE, 10u);
    CHECK_EQ(RX_SESSION_ACCEPT, result.code);
    CHECK((result.actions & RX_SESSION_ACTION_AIR_GATE_OPEN) != 0u);
    CHECK_EQ(RX_SESSION_ACCEPT, rx_session_handle(&session, &event).code);
    CHECK_EQ(RX_SESSION_STALE_SEQUENCE, rx_session_handle(&session, &event).code);

    event.sequence = 2;
    CHECK_EQ(RX_SESSION_ACCEPT, rx_session_handle(&session, &event).code);
    event.motion_epoch = 9;
    CHECK_EQ(RX_SESSION_STALE_EPOCH, rx_session_handle(&session, &event).code);

    result = air_control(&session, 101u, AGENT_AIR_ACTIVATE, AGENT_AIR_MODE_MOVE, 11u);
    CHECK_EQ(RX_SESSION_BUSY, result.code);
    CHECK_EQ(10u, session.active_epoch);

    result = air_control(&session, 102u, AGENT_AIR_DEACTIVATE,
                         AGENT_AIR_MODE_NONE, 10u);
    CHECK_EQ(RX_SESSION_STALE_EPOCH, result.code);
    CHECK_EQ(10u, session.active_epoch);

    result = air_control(&session, 103u, AGENT_AIR_DEACTIVATE,
                         AGENT_AIR_MODE_NONE, 11u);
    CHECK_EQ(RX_SESSION_ACCEPT, result.code);
    CHECK_EQ(11u, result.drop_air_through);
    CHECK_EQ(0u, session.active_epoch);

    result = air_control(&session, 100u, AGENT_AIR_ACTIVATE, AGENT_AIR_MODE_MOVE, 10u);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    CHECK_EQ(0u, (result.actions & RX_SESSION_ACTION_AIR_GATE_OPEN));
    CHECK_EQ(0u, session.active_epoch);

    CHECK_EQ(RX_SESSION_ACCEPT,
             air_control(&session, 104u, AGENT_AIR_ACTIVATE,
                         AGENT_AIR_MODE_MOVE, 12u).code);
    result = air_control(&session, 103u, AGENT_AIR_DEACTIVATE,
                         AGENT_AIR_MODE_NONE, 11u);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    CHECK_EQ(0u, (result.actions & RX_SESSION_ACTION_AIR_GATE_CLOSE));
    CHECK_EQ(12u, session.active_epoch);
    return true;
}

static bool test_rx_scroll_dedup_and_safety_resume(void)
{
    rx_session_t session;
    rx_session_event_t scroll;
    rx_session_decision_t result;
    CHECK(ready_session(&session, 1u, true));

    CHECK_EQ(RX_SESSION_ACCEPT,
             air_control(&session, 100u, AGENT_AIR_ACTIVATE,
                         AGENT_AIR_MODE_SCROLL, 12u).code);
    scroll = session_event(1u, RX_SESSION_EVENT_MOUSE_SCROLL, 200u);
    scroll.source = AGENT_MOUSE_SOURCE_AIR;
    scroll.motion_epoch = 12u;
    result = rx_session_handle(&session, &scroll);
    CHECK_EQ(RX_SESSION_ACCEPT, result.code);
    CHECK((result.actions & RX_SESSION_ACTION_HID_SCROLL) != 0u);

    result = rx_session_handle(&session, &scroll);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    CHECK_EQ(0u, (result.actions & RX_SESSION_ACTION_HID_SCROLL));
    scroll.steps = 2;
    CHECK_EQ(RX_SESSION_INVALID, rx_session_handle(&session, &scroll).code);
    scroll.steps = 0;
    scroll.motion_epoch = 11u;
    CHECK_EQ(RX_SESSION_INVALID, rx_session_handle(&session, &scroll).code);
    scroll.motion_epoch = 12u;

    result = rx_session_force_stop(&session, 0x44u);
    CHECK((result.actions & RX_SESSION_ACTION_FORCE_STOP) != 0u);
    CHECK_EQ(12u, result.drop_air_through);
    CHECK_EQ(0x44u, session.stop_reason);
    (void)rx_session_force_stop(&session, 0x99u);
    CHECK_EQ(0x44u, session.stop_reason);
    result = rx_session_handle(&session, &scroll);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    CHECK_EQ(RX_SESSION_ACCEPT, result.original_code);
    CHECK_EQ(0u, (result.actions & RX_SESSION_ACTION_HID_SCROLL));
    scroll.sequence = 201u;
    result = rx_session_handle(&session, &scroll);
    CHECK_EQ(RX_SESSION_STALE_EPOCH, result.code);
    CHECK_EQ(0u, (result.actions & RX_SESSION_ACTION_HID_SCROLL));

    result = air_control(&session, 100u, AGENT_AIR_ACTIVATE,
                         AGENT_AIR_MODE_SCROLL, 12u);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    CHECK_EQ(0u, session.active_epoch);
    result = air_control(&session, 202u, AGENT_AIR_ACTIVATE,
                         AGENT_AIR_MODE_SCROLL, 13u);
    CHECK_EQ(RX_SESSION_ACCEPT, result.code);
    CHECK_EQ(13u, session.active_epoch);
    return true;
}

static bool test_rx_ptt_stream_and_dedup(void)
{
    rx_session_t session;
    rx_session_event_t event;
    rx_session_decision_t result;
    CHECK(ready_session(&session, 1u, true));
    CHECK_EQ(RX_SESSION_ACCEPT,
             air_control(&session, 100u, AGENT_AIR_ACTIVATE,
                         AGENT_AIR_MODE_MOVE, 20u).code);

    event = session_event(1u, RX_SESSION_EVENT_PTT_START, 300u);
    event.stream_id = 55u;
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_ACCEPT, result.code);
    CHECK((result.actions & RX_SESSION_ACTION_PTT_START) != 0u);
    CHECK_EQ(20u, result.drop_air_through);
    CHECK_EQ(0u, session.active_epoch);
    CHECK_EQ(55u, session.ptt_stream);

    event.type = RX_SESSION_EVENT_MOUSE_MOVE;
    event.source = AGENT_MOUSE_SOURCE_TOUCH;
    event.motion_epoch = 0;
    CHECK_EQ(RX_SESSION_NOT_READY, rx_session_handle(&session, &event).code);

    event = session_event(1u, RX_SESSION_EVENT_PTT_STOP, 301u);
    event.stream_id = 44u;
    CHECK_EQ(RX_SESSION_STALE_STREAM, rx_session_handle(&session, &event).code);
    CHECK_EQ(true, session.ptt_active);

    event.sequence = 302u;
    event.stream_id = 55u;
    CHECK_EQ(RX_SESSION_ACCEPT, rx_session_handle(&session, &event).code);
    CHECK_EQ(false, session.ptt_active);

    event = session_event(1u, RX_SESSION_EVENT_PTT_STOP, 303u);
    event.stream_id = 44u;
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_STALE_STREAM, result.code);
    CHECK((result.actions & RX_SESSION_ACTION_FORCE_STOP) != 0u);
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    CHECK((result.actions & RX_SESSION_ACTION_FORCE_STOP) != 0u);

    event = session_event(1u, RX_SESSION_EVENT_PTT_START, 300u);
    event.stream_id = 55u;
    event.target = 1u;
    CHECK_EQ(RX_SESSION_INVALID, rx_session_handle(&session, &event).code);
    event.target = 0u;
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    CHECK_EQ(false, session.ptt_active);
    return true;
}

static bool test_rx_session_reset_and_simple_dedup(void)
{
    rx_session_t session;
    rx_session_event_t event;
    rx_session_decision_t result;
    CHECK(ready_session(&session, 1u, true));
    CHECK_EQ(RX_SESSION_ACCEPT,
             air_control(&session, 1u, AGENT_AIR_ACTIVATE,
                         AGENT_AIR_MODE_MOVE, 1u).code);

    event = session_event(1u, RX_SESSION_EVENT_MOUSE_CLICK, 10u);
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_ACCEPT, result.code);
    CHECK((result.actions & RX_SESSION_ACTION_HID_CLICK) != 0u);
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    CHECK_EQ(0u, (result.actions & RX_SESSION_ACTION_HID_CLICK));
    event.button = 1u;
    CHECK_EQ(RX_SESSION_INVALID, rx_session_handle(&session, &event).code);
    event.button = 0u;

    CHECK(ready_session(&session, 2u, true));
    CHECK_EQ(RX_SESSION_STALE_SESSION, rx_session_handle(&session, &event).code);
    event = session_event(2u, RX_SESSION_EVENT_MOUSE_MOVE, 1u);
    event.source = AGENT_MOUSE_SOURCE_AIR;
    event.motion_epoch = 1u;
    CHECK_EQ(RX_SESSION_STALE_EPOCH, rx_session_handle(&session, &event).code);
    CHECK_EQ(RX_SESSION_ACCEPT,
             air_control(&session, 1u, AGENT_AIR_ACTIVATE,
                         AGENT_AIR_MODE_MOVE, 1u).code);

    CHECK(ready_session(&session, 3u, false));
    CHECK_EQ(RX_SESSION_INVALID,
             air_control(&session, 1u, AGENT_AIR_ACTIVATE,
                         AGENT_AIR_MODE_MOVE, 1u).code);
    CHECK_EQ(false, rx_session_begin_link(&session, 0u, true));
    return true;
}

static bool test_protocol_flags_and_reserved_epoch(void)
{
    agent_air_control_payload_t air = {AGENT_AIR_ACTIVATE, AGENT_AIR_MODE_MOVE, 1u};
    agent_packet_header_t header = {AGENT_PROTOCOL_VERSION,
                                    AGENT_MSG_AIR_MOTION_CONTROL,
                                    AGENT_PROTOCOL_FLAG_RELIABLE |
                                        AGENT_PROTOCOL_FLAG_ACK_REQUEST,
                                    1u, 1u, 0u, 8u};
    uint8_t payload[12] = {0};
    uint8_t packet[32];
    size_t packet_size;

    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_air_control(&air, payload));
    header.sequence = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &packet_size));
    header.sequence = 1u;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &packet_size));
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                   AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.ack = 1u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &packet_size));
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                   AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    header.ack = 0u;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &packet_size));
    header.ack = 1u;
    /* V1.1：响应位只允许出现在统一响应命令上，实时请求回显 ACK_RESPONSE 必须被拒绝。 */
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &packet_size));

    header.message_type = AGENT_MSG_MOUSE_MOVE;
    header.payload_length = 12u;
    header.ack = 0u;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                   AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    CHECK_EQ(AGENT_PROTOCOL_ERR_FLAGS,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &packet_size));
    header.flags = 0u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &packet_size));

    air.motion_epoch = AGENT_MOTION_EPOCH_RESERVED;
    CHECK_EQ(AGENT_PROTOCOL_ERR_VALUE,
             agent_protocol_encode_air_control(&air, payload));
    return true;
}

static bool test_rx_reliable_window_eviction(void)
{
    rx_session_t session;
    rx_session_event_t event;
    rx_session_decision_t result;
    uint32_t sequence;
    CHECK(ready_session(&session, 1u, true));

    event = session_event(1u, RX_SESSION_EVENT_MOUSE_CLICK, 1u);
    CHECK_EQ(RX_SESSION_ACCEPT, rx_session_handle(&session, &event).code);
    for (sequence = 2u; sequence <= 64u; ++sequence) {
        event = session_event(1u, RX_SESSION_EVENT_CONFIRM, sequence);
        CHECK_EQ(RX_SESSION_ACCEPT, rx_session_handle(&session, &event).code);
    }
    event = session_event(1u, RX_SESSION_EVENT_MOUSE_CLICK, 1u);
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    CHECK_EQ(0u, (result.actions & RX_SESSION_ACTION_HID_CLICK));

    event = session_event(1u, RX_SESSION_EVENT_CONFIRM, 65u);
    CHECK_EQ(RX_SESSION_ACCEPT, rx_session_handle(&session, &event).code);
    event = session_event(1u, RX_SESSION_EVENT_MOUSE_CLICK, 1u);
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_STALE_SEQUENCE, result.code);
    CHECK_EQ(0u, (result.actions & RX_SESSION_ACTION_HID_CLICK));
    return true;
}

/*
 * 可靠序号比较必须用带符号差值 (int32_t)(a - b) > 0，否则 uint32 顶点环绕时
 * 新序号会被误判为“更旧”而整条链路卡死。
 */
static bool test_rx_reliable_sequence_wraparound(void)
{
    rx_session_t session;
    rx_session_event_t event;
    rx_session_decision_t result;
    const uint32_t base = 0xFFFFFFF0u;
    uint32_t sequence;

    CHECK(ready_session(&session, 1u, true));

    /*
     * 0xFFFFFFF0 .. 0xFFFFFFFF 与 1, 2, 3 都是新序号。
     * 序号 0 对可靠消息非法（4.1 约束），因此环绕后从 1 继续。
     */
    for (sequence = base; sequence != 0u; ++sequence) {
        event = session_event(1u, RX_SESSION_EVENT_CONFIRM, sequence);
        result = rx_session_handle(&session, &event);
        CHECK_EQ(RX_SESSION_ACCEPT, result.code);
    }
    for (sequence = 1u; sequence <= 3u; ++sequence) {
        event = session_event(1u, RX_SESSION_EVENT_CONFIRM, sequence);
        result = rx_session_handle(&session, &event);
        CHECK_EQ(RX_SESSION_ACCEPT, result.code);
    }
    CHECK_EQ(3u, session.highest_reliable_sequence);

    /* 环绕后重放顶点附近的序号仍命中 64 项去重窗口 */
    event = session_event(1u, RX_SESSION_EVENT_CONFIRM, 0xFFFFFFFFu);
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    event = session_event(1u, RX_SESSION_EVENT_CONFIRM, base);
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);

    /* 继续推进 64 以上，环绕前的序号滑出窗口，必须判为过期而非重复 */
    for (sequence = 4u; sequence <= 0x30u; ++sequence) {
        event = session_event(1u, RX_SESSION_EVENT_CONFIRM, sequence);
        CHECK_EQ(RX_SESSION_ACCEPT, rx_session_handle(&session, &event).code);
    }
    event = session_event(1u, RX_SESSION_EVENT_MOUSE_CLICK, base);
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_STALE_SEQUENCE, result.code);
    CHECK_EQ(0u, (result.actions & RX_SESSION_ACTION_HID_CLICK));
    return true;
}

static bool test_rx_old_ptt_cannot_revive(void)
{
    rx_session_t session;
    rx_session_event_t event;
    rx_session_decision_t result;
    uint32_t sequence;
    CHECK(ready_session(&session, 1u, true));

    event = session_event(1u, RX_SESSION_EVENT_PTT_START, 1u);
    event.stream_id = 9u;
    CHECK_EQ(RX_SESSION_ACCEPT, rx_session_handle(&session, &event).code);
    event = session_event(1u, RX_SESSION_EVENT_PTT_STOP, 2u);
    event.stream_id = 9u;
    CHECK_EQ(RX_SESSION_ACCEPT, rx_session_handle(&session, &event).code);
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_DUPLICATE, result.code);
    CHECK((result.actions & RX_SESSION_ACTION_FORCE_STOP) != 0u);

    for (sequence = 3u; sequence <= 70u; ++sequence) {
        event = session_event(1u, RX_SESSION_EVENT_CONFIRM, sequence);
        CHECK_EQ(RX_SESSION_ACCEPT, rx_session_handle(&session, &event).code);
    }
    event = session_event(1u, RX_SESSION_EVENT_PTT_START, 1u);
    event.stream_id = 9u;
    result = rx_session_handle(&session, &event);
    CHECK_EQ(RX_SESSION_STALE_SEQUENCE, result.code);
    CHECK_EQ(false, session.ptt_active);
    CHECK_EQ(0u, (result.actions & RX_SESSION_ACTION_PTT_START));
    return true;
}

static bool test_rx_state_setters_force_stop(void)
{
    rx_session_t session;
    rx_session_decision_t result;
    CHECK(ready_session(&session, 1u, true));
    CHECK_EQ(RX_SESSION_ACCEPT,
             air_control(&session, 1u, AGENT_AIR_ACTIVATE,
                         AGENT_AIR_MODE_MOVE, 1u).code);

    result = rx_session_set_ready(&session, true, false);
    CHECK((result.actions & RX_SESSION_ACTION_FORCE_STOP) != 0u);
    CHECK_EQ(0u, session.active_epoch);
    (void)rx_session_set_ready(&session, true, true);
    CHECK_EQ(RX_SESSION_ACCEPT,
             air_control(&session, 2u, AGENT_AIR_ACTIVATE,
                         AGENT_AIR_MODE_MOVE, 2u).code);

    result = rx_session_set_ota_active(&session, true);
    CHECK((result.actions & RX_SESSION_ACTION_FORCE_STOP) != 0u);
    CHECK_EQ(0u, session.active_epoch);
    CHECK_EQ(true, session.ota_active);
    (void)rx_session_set_ota_active(&session, false);
    return true;
}

static bool test_usb_uac1_hid_descriptors(void)
{
    const uint8_t *config = rx_usb_configuration_descriptor;
    size_t total = (size_t)config[2] | ((size_t)config[3] << 8);
    size_t offset = 0;
    unsigned interface_descriptors = 0;
    bool found_uac2_iad = false;
    bool found_uac2_header = false;
    bool found_audio_ep = false;
    bool found_hid_ep = false;
    bool found_hid = false;
    bool found_48khz_pcm16 = false;
    bool found_cdc_control = false;
    bool found_cdc_data = false;
    bool found_cdc_data_ep = false;

    CHECK_EQ(RX_USB_CONFIG_DESCRIPTOR_LENGTH, total);
    CHECK_EQ(18u, rx_usb_device_descriptor[0]);
    CHECK_EQ(0x01u, rx_usb_device_descriptor[1]);
    CHECK_EQ(0xEFu, rx_usb_device_descriptor[4]);
    CHECK_EQ(RX_USB_INTERFACE_COUNT, config[4]);
    CHECK_EQ(RX_USB_UAC2_FUNCTION_LENGTH, 132u);

    while (offset < total) {
        uint8_t length = config[offset];
        uint8_t type = config[offset + 1];
        CHECK(length >= 2u);
        if (offset + length > total) {
            printf("descriptor overrun: offset=%u length=%u type=%u total=%u\n",
                   (unsigned)offset, length, type, (unsigned)total);
            return false;
        }
        if (type == 0x04u) {
            interface_descriptors++;
            if (config[offset + 5] == 0x02u) {
                found_cdc_control = true;
            } else if (config[offset + 5] == 0x0Au) {
                found_cdc_data = true;
            }
        } else if (type == 0x0Bu && config[offset + 4] == 0x01u) {
            /* UAC2 IAD：AudioControl(0) + AudioStreaming(1)，协议码 0x20。 */
            CHECK_EQ(8u, length);
            CHECK_EQ(2u, config[offset + 3]);
            CHECK_EQ(0x00u, config[offset + 5]);
            CHECK_EQ(0x20u, config[offset + 6]);
            found_uac2_iad = true;
        } else if (type == 0x24u && config[offset + 2] == 0x01u && length == 9u) {
            /* UAC2 CS_AC Header：bcdADC=0x0200，category=MICROPHONE(0x03)。 */
            CHECK_EQ(0x00u, config[offset + 3]);
            CHECK_EQ(0x02u, config[offset + 4]);
            CHECK_EQ(0x03u, config[offset + 5]);
            found_uac2_header = true;
        } else if (type == 0x24u && config[offset + 2] == 0x02u && length == 6u) {
            /* UAC2 Type I Format：PCM、16-bit in 16-bit slot（单声道）。 */
            CHECK_EQ(0x01u, config[offset + 3]);
            CHECK_EQ(2u, config[offset + 4]);
            CHECK_EQ(16u, config[offset + 5]);
            found_48khz_pcm16 = true;
        } else if (type == 0x05u) {
            uint8_t endpoint = config[offset + 2];
            if (endpoint == 0x81u) {
                CHECK_EQ(1u, config[offset + 3] & 0x03u);
                CHECK_EQ(RX_USB_AUDIO_EP_PACKET_BYTES, config[offset + 4]);
                CHECK_EQ(0u, config[offset + 5]);
                CHECK_EQ(1u, config[offset + 6]);
                found_audio_ep = true;
            } else if (endpoint == 0x82u) {
                CHECK_EQ(3u, config[offset + 3] & 0x03u);
                CHECK_EQ(16u, config[offset + 4]);
                found_hid_ep = true;
            } else if (endpoint == 0x84u || endpoint == 0x04u) {
                CHECK_EQ(2u, config[offset + 3] & 0x03u);
                CHECK_EQ(64u, config[offset + 4]);
                found_cdc_data_ep = true;
            }
        } else if (type == 0x21u) {
            CHECK_EQ(RX_USB_HID_REPORT_DESCRIPTOR_LENGTH, config[offset + 7]);
            CHECK_EQ(0u, config[offset + 8]);
            found_hid = true;
        }
        offset += length;
    }

    CHECK_EQ(total, offset);
    CHECK_EQ(6u, interface_descriptors);
    CHECK(found_uac2_iad);
    CHECK(found_uac2_header);
    CHECK(found_48khz_pcm16);
    CHECK(found_audio_ep);
    CHECK(found_hid_ep);
    CHECK(found_hid);
    CHECK(found_cdc_control);
    CHECK(found_cdc_data);
    CHECK(found_cdc_data_ep);
    CHECK_EQ(RX_USB_HID_REPORT_DESCRIPTOR_LENGTH,
             rx_usb_hid_report_descriptor[0] == 0x05u
                 ? RX_USB_HID_REPORT_DESCRIPTOR_LENGTH
                 : 0u);
    return true;
}

static bool expect_hid_report(rx_hid_t *hid, rx_hid_report_type_t type,
                              uint8_t modifier, uint8_t keycode,
                              uint8_t buttons)
{
    rx_hid_report_t report;
    CHECK(rx_hid_peek_report(hid, &report));
    CHECK_EQ(type, report.type);
    CHECK_EQ(modifier, report.modifier);
    CHECK_EQ(keycode, report.keycode);
    CHECK_EQ(buttons, report.buttons);
    rx_hid_commit_report(hid);
    return true;
}

static bool test_hid_keyboard_policy_and_force_stop(void)
{
    rx_hid_t hid;
    rx_session_event_t event = session_event(1u, RX_SESSION_EVENT_CONFIRM, 1u);
    rx_hid_report_t report;

    rx_hid_init(&hid);
    CHECK(rx_hid_set_policy(&hid, RX_HID_TARGET_WORKBUDDY,
                            RX_HID_PLATFORM_WINDOWS));
    rx_hid_handle_session(&hid, &event);
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_KEYBOARD, 0, RX_HID_KEY_ENTER, 0));
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_KEYBOARD, 0, 0, 0));
    CHECK(!rx_hid_peek_report(&hid, &report));

    event.type = RX_SESSION_EVENT_PTT_START;
    event.stream_id = 10u;
    rx_hid_handle_session(&hid, &event);
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_KEYBOARD,
                            RX_HID_MODIFIER_LEFT_ALT, 0, 0));
    CHECK(!rx_hid_set_policy(&hid, RX_HID_TARGET_TRAE, RX_HID_PLATFORM_MACOS));

    /* peek 后安全停止，也必须撤销尚未发送的旧报告并首先释放修饰键。 */
    event.type = RX_SESSION_EVENT_CONFIRM;
    rx_hid_handle_session(&hid, &event);
    CHECK(rx_hid_peek_report(&hid, &report));
    event.type = RX_SESSION_EVENT_FORCE_STOP;
    rx_hid_handle_session(&hid, &event);
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_KEYBOARD, 0, 0, 0));
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_MOUSE, 0, 0, 0));
    CHECK(!rx_hid_peek_report(&hid, &report));
    CHECK(rx_hid_set_policy(&hid, RX_HID_TARGET_MIC_ONLY,
                            RX_HID_PLATFORM_LINUX));
    return true;
}

static bool test_hid_trae_shortcut_platforms(void)
{
    rx_hid_t hid;
    rx_session_event_t event = session_event(1u, RX_SESSION_EVENT_PTT_START, 1u);

    rx_hid_init(&hid);
    CHECK(rx_hid_set_policy(&hid, RX_HID_TARGET_TRAE, RX_HID_PLATFORM_WINDOWS));
    event.stream_id = 20u;
    rx_hid_handle_session(&hid, &event);
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_KEYBOARD,
                            RX_HID_MODIFIER_LEFT_ALT, RX_HID_KEY_V, 0));
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_KEYBOARD, 0, 0, 0));
    event.type = RX_SESSION_EVENT_PTT_STOP;
    rx_hid_handle_session(&hid, &event);
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_KEYBOARD,
                            RX_HID_MODIFIER_LEFT_ALT, RX_HID_KEY_V, 0));
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_KEYBOARD, 0, 0, 0));

    CHECK(rx_hid_set_policy(&hid, RX_HID_TARGET_TRAE, RX_HID_PLATFORM_MACOS));
    event.type = RX_SESSION_EVENT_PTT_START;
    event.stream_id = 21u;
    rx_hid_handle_session(&hid, &event);
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_KEYBOARD,
                            RX_HID_MODIFIER_LEFT_CTRL, RX_HID_KEY_V, 0));
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_KEYBOARD, 0, 0, 0));
    return true;
}

static bool test_hid_mouse_split_click_and_scroll(void)
{
    rx_hid_t hid;
    rx_session_event_t event = session_event(1u, RX_SESSION_EVENT_MOUSE_MOVE, 1u);
    rx_hid_report_t report;
    int sum_x = 0;
    int sum_y = 0;
    int sum_wheel = 0;
    unsigned packets = 0;

    rx_hid_init(&hid);
    event.dx = 300;
    event.dy = -300;
    rx_hid_handle_session(&hid, &event);
    event.type = RX_SESSION_EVENT_MOUSE_SCROLL;
    event.steps = 300;
    rx_hid_handle_session(&hid, &event);

    while (rx_hid_peek_report(&hid, &report)) {
        CHECK_EQ(RX_HID_REPORT_MOUSE, report.type);
        sum_x += report.x;
        sum_y += report.y;
        sum_wheel += report.wheel;
        packets++;
        CHECK(packets <= 3u);
        rx_hid_commit_report(&hid);
    }
    CHECK_EQ(3u, packets);
    CHECK_EQ(300, sum_x);
    CHECK_EQ(-300, sum_y);
    CHECK_EQ(300, sum_wheel);

    event.type = RX_SESSION_EVENT_MOUSE_CLICK;
    event.button = 2u;
    rx_hid_handle_session(&hid, &event);
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_MOUSE, 0, 0, 0x02u));
    CHECK(expect_hid_report(&hid, RX_HID_REPORT_MOUSE, 0, 0, 0));
    return true;
}

/* =====================================================================
 * TX 侧纯 C 模块测试（详设 §15.6/§15.33/§16.5，功能 §5.7，协议 §6.9.3）
 * ===================================================================== */

/* 触摸分区：ρ/θ 判据，含隔离带与环带边界。 */
static bool test_tx_touch_zone_partition(void)
{
    /* 中央移动区 ρ ≤ 0.40。 */
    CHECK_EQ(TX_TOUCH_ZONE_MOVE, tx_touch_zone_from_point(180, 180));
    CHECK_EQ(TX_TOUCH_ZONE_MOVE, tx_touch_zone_from_point(240, 180)); /* ρ=0.33 */
    CHECK_EQ(TX_TOUCH_ZONE_MOVE, tx_touch_zone_from_point(250, 180)); /* ρ=0.39 */
    /* 隔离带 ρ ∈ (0.40, 0.60)。 */
    CHECK_EQ(TX_TOUCH_ZONE_NONE, tx_touch_zone_from_point(255, 180)); /* 0.42 */
    CHECK_EQ(TX_TOUCH_ZONE_NONE, tx_touch_zone_from_point(285, 180)); /* 0.58 */
    /* 右侧滚轮区 |θ| ≤ 30° 且 0.60 ≤ ρ ≤ 1.00。 */
    CHECK_EQ(TX_TOUCH_ZONE_SCROLL, tx_touch_zone_from_point(290, 180));
    CHECK_EQ(TX_TOUCH_ZONE_SCROLL, tx_touch_zone_from_point(350, 180));
    CHECK_EQ(TX_TOUCH_ZONE_SCROLL, tx_touch_zone_from_point(359, 180));
    /* ρ > 1.00 超出环带。 */
    CHECK_EQ(TX_TOUCH_ZONE_NONE, tx_touch_zone_from_point(0, 0));
    /* 右下右键区 θ ∈ [+40°, +95°]：含 θ=+45° 与 θ=+90°。 */
    CHECK_EQ(TX_TOUCH_ZONE_RIGHT, tx_touch_zone_from_point(300, 300));
    CHECK_EQ(TX_TOUCH_ZONE_RIGHT, tx_touch_zone_from_point(180, 350));
    /* 左下左键区 θ ∈ [+105°, +165°]。 */
    CHECK_EQ(TX_TOUCH_ZONE_LEFT, tx_touch_zone_from_point(60, 300)); /* θ=+135 */
    /* 非功能区：上半平面与正下方 +95°～+105° 之外的角度空洞。 */
    CHECK_EQ(TX_TOUCH_ZONE_NONE, tx_touch_zone_from_point(180, 60));  /* θ=-90 */
    CHECK_EQ(TX_TOUCH_ZONE_NONE, tx_touch_zone_from_point(100, 100)); /* θ=-135 */
    return true;
}

/* 整数 atan2：对已知角度坐标的误差必须 ≤ 1°。 */
static bool test_tx_touch_theta_accuracy(void)
{
    static const struct { int32_t dx, dy, expect; } cases[] = {
        {100, 0, 0}, {0, 100, 90}, {-100, 0, 180}, {0, -100, -90},
        {100, 100, 45}, {-100, 100, 135}, {100, -100, -45},
        {-100, -100, -135}, {173, 100, 30}, {173, -100, -30},
        {100, 173, 60}, {-100, 173, 120},
    };
    size_t i;
    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        int32_t got = tx_touch_theta_deg(cases[i].dx, cases[i].dy);
        int32_t err = got - cases[i].expect;
        CHECK(err >= -1 && err <= 1);
    }
    return true;
}

/* 位移 → counts：1 px → 1.6 counts，余量保留，单帧限幅 ±200。 */
static bool test_tx_touch_counts_residual(void)
{
    int32_t residual = 0;
    /* 第一次 1 px → 1 count，余 6（0.6 count）。 */
    CHECK_EQ(1, tx_touch_delta_to_counts(1, &residual));
    CHECK_EQ(6, residual);
    /* 第二次再 1 px：累计 3.2 counts，发 2、余 2 —— 余量确实不丢弃。 */
    CHECK_EQ(2, tx_touch_delta_to_counts(1, &residual));
    CHECK_EQ(2, residual);
    /* 单帧限幅 ±200 counts。 */
    residual = 0;
    CHECK_EQ(200, tx_touch_delta_to_counts(1000, &residual));
    residual = 0;
    CHECK_EQ(-200, tx_touch_delta_to_counts(-1000, &residual));
    /* 滚轮：24 px 一档，余量保留，单次 |steps| ≤ 8。 */
    int32_t scroll_residual = 0;
    CHECK_EQ(0, tx_touch_scroll_steps(23, &scroll_residual));
    CHECK_EQ(23, scroll_residual);
    CHECK_EQ(1, tx_touch_scroll_steps(2, &scroll_residual));
    CHECK_EQ(1, scroll_residual);
    scroll_residual = 0;
    CHECK_EQ(8, tx_touch_scroll_steps(1000, &scroll_residual));
    return true;
}

/* 双通道混合：32-bit 累加、向下取整对称、槽位可换、164 B 负载。 */
static bool test_tx_audio_mix_and_payload(void)
{
    int16_t in[TX_AUDIO_FRAME_SAMPLES * 2];
    int16_t out[TX_AUDIO_FRAME_SAMPLES];
    uint8_t payload[AGENT_PROTOCOL_AUDIO_FRAME_PAYLOAD_SIZE];
    int32_t peak = 0;
    int64_t total = 0;
    uint32_t i;

    /* 满幅同号：(32767+32767)/2 = 32767，不溢出。 */
    for (i = 0; i < TX_AUDIO_FRAME_SAMPLES; ++i) {
        in[i * 2] = 32767;
        in[i * 2 + 1] = 32767;
    }
    CHECK_EQ(0, tx_audio_mix_mono(out, in, TX_AUDIO_FRAME_SAMPLES, true, &peak, &total));
    CHECK_EQ(32767, out[0]);
    CHECK_EQ(32767, peak);
    /* 负满幅：(−32768−32768)/2 = −32768，|mono| 用 int32 存。 */
    for (i = 0; i < TX_AUDIO_FRAME_SAMPLES; ++i) {
        in[i * 2] = -32768;
        in[i * 2 + 1] = -32768;
    }
    CHECK_EQ(0, tx_audio_mix_mono(out, in, TX_AUDIO_FRAME_SAMPLES, true, &peak, &total));
    CHECK_EQ(-32768, out[0]);
    CHECK_EQ(32768, peak);
    /* 异号奇数和：32767 + (−32768) = −1，算术右移向下取整得 −1。 */
    for (i = 0; i < TX_AUDIO_FRAME_SAMPLES; ++i) {
        in[i * 2] = 32767;
        in[i * 2 + 1] = -32768;
    }
    (void)tx_audio_mix_mono(out, in, TX_AUDIO_FRAME_SAMPLES, true, &peak, &total);
    CHECK_EQ(-1, out[0]);
    /* 槽位相反：mic_a 在奇数下标，(3000+1000)/2 = 2000。 */
    for (i = 0; i < TX_AUDIO_FRAME_SAMPLES; ++i) {
        in[i * 2] = 1000;
        in[i * 2 + 1] = 3000;
    }
    (void)tx_audio_mix_mono(out, in, TX_AUDIO_FRAME_SAMPLES, false, &peak, &total);
    CHECK_EQ(2000, out[0]);
    /* 样本数不是 80 必须安全返回 0。 */
    CHECK_EQ(0, tx_audio_mix_mono(out, in, 79u, true, &peak, &total));
    /* 空中负载严格 164 B，stream_id 小端在前。 */
    CHECK_EQ(164, tx_audio_build_payload(payload, sizeof(payload), 0x11223344u,
                                         0u, 0u, out, TX_AUDIO_FRAME_SAMPLES));
    CHECK_EQ(0x44, payload[0]);
    CHECK_EQ(0x33, payload[1]);
    CHECK_EQ(0x22, payload[2]);
    CHECK_EQ(0x11, payload[3]);
    /* 容量不足返回 0。 */
    CHECK_EQ(0, tx_audio_build_payload(payload, 100u, 1u, 0u, 0u, out, 80u));
    return true;
}

/* 回滚参数：N_min(S)、M_k、覆盖判据、t_k。 */
static bool test_tx_rollback_parameters(void)
{
    /* N_min(600) = floor(7100/1500)+3 = 4+3 = 7。 */
    CHECK_EQ(7u, tx_rollback_retry_count(600u));
    CHECK_EQ(7u, tx_rollback_retry_count(0u));
    /* S ≥ 5500 ms：时间轴不成立，返回 0，禁止直接调大常量。 */
    CHECK_EQ(0u, tx_rollback_retry_count(5500u));
    /* M_k = 1500k − 6500 − S。 */
    CHECK_EQ(1500 * 6 - 6500 - 600, tx_rollback_margin_ms(6u, 600u));
    CHECK_EQ(1500 * 7 - 6500 - 600, tx_rollback_margin_ms(7u, 600u));
    /* N=7 时 M_5=400、M_6=1900 均 > 0，覆盖成立。 */
    CHECK(tx_rollback_coverage_ok(7u, 600u));
    /* S=2500 时 N=8 不成立：M_6 = 2500−2500 = 0，严格大于失败。 */
    CHECK(!tx_rollback_coverage_ok(8u, 2500u));
    /* t_k = 4600 + 1500k。 */
    CHECK_EQ(4600u, tx_rollback_retry_offset_ms(0u));
    CHECK_EQ(4600u + 1500u * 7u, tx_rollback_retry_offset_ms(7u));
    return true;
}

/* Bond 稳定态白名单与「不可信 ≠ 不存在」。 */
static bool test_tx_bond_stable_states(void)
{
    tx_bond_t bond;
    tx_bond_record_t *record;

    tx_bond_init(&bond, NULL);
    CHECK_EQ(TX_ST_0_EMPTY, tx_bond_stable_state(&bond));

    /* 仅一条 PENDING(KEEP) → ST-1。白名单全部以 erase_state == KEEP 为前提。 */
    record = &bond.slots[0];
    memset(record, 0, sizeof(*record));
    record->present = true;
    record->role = TX_BOND_ROLE_PENDING;
    record->erase_state = TX_ERASE_KEEP;
    record->generation = 3u;
    record->record_crc = tx_bond_record_crc(record);
    record->crc_valid = (tx_bond_record_crc(record) == record->record_crc);
    CHECK(record->crc_valid);
    CHECK_EQ(TX_ST_1_PENDING, tx_bond_stable_state(&bond));
    CHECK(tx_bond_find(&bond, 3u) != NULL);
    CHECK(tx_bond_find(&bond, 4u) == NULL);

    /* 字段被改而 CRC 未更新 → 不可信，且不得判为「单记录稳定态」。 */
    record->generation = 9u;
    record->crc_valid = (tx_bond_record_crc(record) == record->record_crc);
    CHECK(!record->crc_valid);
    CHECK_EQ(TX_ST_NONE, tx_bond_stable_state(&bond));
    record->generation = 3u;
    record->crc_valid = (tx_bond_record_crc(record) == record->record_crc);
    CHECK_EQ(TX_ST_1_PENDING, tx_bond_stable_state(&bond));

    /* CANDIDATE 不在协议白名单内 → 一律 TX_ST_NONE，交 CRC-R2 证据表判定。 */
    record->role = TX_BOND_ROLE_CANDIDATE;
    CHECK_EQ(TX_ST_NONE, tx_bond_stable_state(&bond));
    record->role = TX_BOND_ROLE_PENDING;

    /* ST-6 = 一条 ROLLBACK_BACKUP + DELETE_PENDING（擦除进行到一半）。
     * 注意不是 PENDING + DELETE_PENDING：后者不在白名单内。 */
    record->role = TX_BOND_ROLE_ROLLBACK_BACKUP;
    record->erase_state = TX_ERASE_DELETE_PENDING;
    CHECK_EQ(TX_ST_6_DEL_PENDING, tx_bond_stable_state(&bond));
    /* PENDING + DELETE_PENDING 不在白名单内 → NONE。 */
    record->role = TX_BOND_ROLE_PENDING;
    CHECK_EQ(TX_ST_NONE, tx_bond_stable_state(&bond));
    record->role = TX_BOND_ROLE_ROLLBACK_BACKUP;
    record->erase_state = TX_ERASE_KEEP;

    /* ACTIVE_UNVERIFIED 单独是合法稳定态，不得视为「事务未完成」。 */
    record->role = TX_BOND_ROLE_ACTIVE_UNVERIFIED;
    CHECK_EQ(TX_ST_2_ACTIVE_UNVER_ONLY, tx_bond_stable_state(&bond));
    bond.active_gen = 3u;
    CHECK(tx_bond_is_bonded(&bond));
    CHECK_EQ(3u, tx_bond_active_generation(&bond));
    return true;
}

/* T_TX_PURGE_DELAY 门控与世代分叉的永久封锁。 */
static bool test_tx_bond_purge_gating(void)
{
    tx_bond_t bond;
    tx_bond_record_t *active;
    tx_bond_record_t *backup;
    const char *reason = NULL;

    tx_bond_init(&bond, NULL);
    active = &bond.slots[0];
    memset(active, 0, sizeof(*active));
    active->present = true;
    active->role = TX_BOND_ROLE_ACTIVE_UNVERIFIED;
    active->erase_state = TX_ERASE_KEEP;
    active->generation = 3u;
    active->record_crc = tx_bond_record_crc(active);
    active->crc_valid = (tx_bond_record_crc(active) == active->record_crc);

    backup = &bond.slots[1];
    memset(backup, 0, sizeof(*backup));
    backup->present = true;
    backup->role = TX_BOND_ROLE_ROLLBACK_BACKUP;
    backup->erase_state = TX_ERASE_KEEP;
    backup->generation = 2u;
    backup->record_crc = tx_bond_record_crc(backup);
    backup->crc_valid = (tx_bond_record_crc(backup) == backup->record_crc);

    bond.active_gen = 3u;
    bond.backup_gen = 2u;
    /* ACTIVE_UNVERIFIED + ROLLBACK_BACKUP(均 KEEP) → 协议 ST-3（换绑未验证）。 */
    CHECK_EQ(TX_ST_3_UNVER_WITH_BACKUP, tx_bond_stable_state(&bond));

    /* 未 verified → 禁止 purge（必须先于 set_verified 断言）。 */
    CHECK(!tx_bond_purge_allowed(&bond, 100000u, TX_T_TX_PURGE_DELAY_MS, &reason));
    CHECK(reason != NULL);

    /* verified 后：ACTIVE_VERIFIED + BACKUP → 协议 ST-4（已验证、旧备份待删）。 */
    tx_bond_set_verified(&bond, 3u, 1000u);
    CHECK_EQ(TX_ST_4_VER_WITH_BACKUP, tx_bond_stable_state(&bond));
    CHECK(bond.bond_verified);
    CHECK(!tx_bond_purge_allowed(&bond, 5000u, TX_T_TX_PURGE_DELAY_MS, &reason));
    /* 到期（含恰好 9000 ms）→ 允许。 */
    CHECK(tx_bond_purge_allowed(&bond, 1000u + 9000u, TX_T_TX_PURGE_DELAY_MS,
                                &reason));
    /* 世代分叉证据出现后永久禁止，不得执行 J3。 */
    tx_bond_report_generation_divergence(&bond);
    CHECK(tx_bond_generation_diverged(&bond));
    CHECK(!tx_bond_purge_allowed(&bond, 999999u, TX_T_TX_PURGE_DELAY_MS, &reason));
    return true;
}

/* J2 前置条件：backup_gen == 0 时进入 J2 非法，必须改走 J4。 */
static bool test_tx_bond_rollback_dispatch(void)
{
    tx_bond_t bond;
    tx_op_plan_t plan;

    tx_bond_init(&bond, NULL);
    bond.active_gen = 3u;
    bond.backup_gen = 0u;

    /* 无旧代：J2 必须被拒绝。 */
    CHECK(!tx_bond_txn_begin(&bond, TX_TXN_ROLLBACK_SWAP, 2u, 3u, &plan));
    CHECK(!bond.txn_phase_in);
    /* 回滚分派应选 J4 DISCARD_ACTIVE。 */
    CHECK_EQ(TX_TXN_DISCARD_ACTIVE, tx_bond_rollback(&bond, &plan));
    CHECK(bond.txn_phase_in);
    CHECK_EQ(TX_TXN_S1_TARGET_WRITTEN, bond.journal.txn_step);
    /* 五类事务互斥：IN_TXN 期间不得再开新事务。 */
    CHECK(!tx_bond_txn_begin(&bond, TX_TXN_PURGE_BACKUP, 0u, 3u, &plan));

    /* 有旧代：J2 可用。 */
    tx_bond_txn_abort(&bond, &plan);
    bond.backup_gen = 2u;
    CHECK_EQ(TX_TXN_ROLLBACK_SWAP, tx_bond_rollback(&bond, &plan));
    CHECK_EQ(TX_TXN_ROLLBACK_SWAP, bond.journal.txn_kind);

    /* txn_step 单调性：不得回退。 */
    CHECK(!tx_bond_txn_advance(&bond, TX_TXN_S1_TARGET_WRITTEN, &plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S4_POINTERS_SWAPPED, &plan));
    /* 协议 I6 ② / I8 ②：J2 的 S4 是指针迁移 + 备份清零，不是互换。
     *   active_gen ← target_gen（旧代回滚提升）= 2
     *   backup_gen ← 0
     * source_gen(=3) 是待删除的未验证新代，active_gen 绝不得指向它；
     * 写成互换会使 backup_gen == active_gen，违反 I3。 */
    CHECK_EQ(2u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK(bond.active_gen != bond.journal.source_gen);
    return true;
}

/* 协议 A6 ③：J3 完成后 active_gen 不变、backup_gen == 0；
 * J4 完成后 active_gen == 0、backup_gen 逐字节不变。 */
static bool test_tx_bond_j3_j4_pointer_invariants(void)
{
    tx_bond_t bond;
    tx_op_plan_t plan;

    /* J3 PURGE_BACKUP：只清理备份，绝不清零 active_gen。 */
    tx_bond_init(&bond, NULL);
    bond.active_gen = 7u;
    bond.backup_gen = 5u;
    CHECK(tx_bond_txn_begin(&bond, TX_TXN_PURGE_BACKUP, 0u, 5u, &plan));
    /* I7：J3 的 S1 必须先写 journal step，再置 erase_state → DELETE_PENDING。 */
    CHECK(plan.count >= 2u);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_MARK_DELETE_PENDING, plan.entries[1].op);
    CHECK_EQ(5u, plan.entries[1].generation);
    /* S3：擦除源记录，backup_gen ← 0（I6 ③）。 */
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S3_SOURCE_ERASED, &plan));
    CHECK_EQ(0u, bond.backup_gen);
    CHECK_EQ(7u, bond.active_gen);
    /* S4：J3 不改写 active_gen（I8 明写）。 */
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S4_POINTERS_SWAPPED, &plan));
    CHECK_EQ(7u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);

    /* J4 DISCARD_ACTIVE：active_gen ← 0，backup_gen 全程保持原值。 */
    tx_bond_init(&bond, NULL);
    bond.active_gen = 7u;
    bond.backup_gen = 0u; /* J4 的触发前置条件即 backup_gen == 0 */
    CHECK_EQ(TX_TXN_DISCARD_ACTIVE, tx_bond_rollback(&bond, &plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S4_POINTERS_SWAPPED, &plan));
    CHECK_EQ(0u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);

    /* V1.8 变更点 #9（P1-7）：J3/J4 一律 target_gen = 0，废止
     * 「J4 = source_gen」的第二套写法（被丢弃世代由 source_gen 记录）。 */
    CHECK_EQ(0u, bond.journal.target_gen);
    CHECK_EQ(7u, bond.journal.source_gen);
    return true;
}

/* ---------------- TX 侧 J2/J3/J4 运行时接入测试 ---------------- */

static uint32_t s_txn_test_now;

static uint32_t txn_test_now_ms(void *user)
{
    (void)user;
    return s_txn_test_now;
}

static const tx_hooks_t s_txn_test_hooks = {txn_test_now_ms, NULL, NULL, NULL};

/* 构造一条 CRC 已封装的记录（先置 crc_valid 再算 record_crc）。 */
static void txn_test_record(tx_bond_record_t *r, tx_bond_role_t role,
                            tx_erase_state_t erase, uint32_t generation,
                            uint8_t lmk_seed)
{
    memset(r, 0, sizeof(*r));
    r->present = true;
    r->crc_valid = true;
    r->role = role;
    r->erase_state = erase;
    r->generation = generation;
    memset(r->lmk, lmk_seed, sizeof(r->lmk));
    memset(r->mac, 0x10, sizeof(r->mac));
    r->record_crc = tx_bond_record_crc(r);
}

static void txn_test_reseal(tx_bond_record_t *r)
{
    r->crc_valid = true;
    r->record_crc = tx_bond_record_crc(r);
}

/* 构造一份 CRC 可信的 journal（先置 crc_valid 再算 journal_crc）。 */
static void txn_test_journal(tx_bond_t *bond, tx_txn_kind_t kind,
                             tx_txn_step_t step, uint32_t source,
                             uint32_t target)
{
    memset(&bond->journal, 0, sizeof(bond->journal));
    bond->journal.crc_valid = true;
    bond->journal.txn_kind = kind;
    bond->journal.txn_step = step;
    bond->journal.source_gen = source;
    bond->journal.target_gen = target;
    bond->journal.journal_crc = tx_bond_journal_crc(&bond->journal);
}

/* J3 PURGE_BACKUP 全流程 S1→S4：journal 先行、S3 擦除并 backup_gen←0、
 * S4 终态清零 journal；active_gen 全程不变（I6 ③ / I8）。 */
static bool test_tx_bond_txn_j3_full_flow(void)
{
    tx_bond_t bond;
    tx_op_plan_t plan;
    tx_bond_record_t *backup;

    tx_bond_init(&bond, NULL);
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_VERIFIED,
                    TX_ERASE_KEEP, 7u, 0x77u);
    txn_test_record(&bond.slots[1], TX_BOND_ROLE_ROLLBACK_BACKUP,
                    TX_ERASE_KEEP, 5u, 0x55u);
    bond.active_gen = 7u;
    bond.backup_gen = 5u;
    backup = &bond.slots[1];

    /* S1：journal 首写 + 源置 DELETE_PENDING + commit；调用方入参不生效。 */
    CHECK(tx_bond_txn_begin(&bond, TX_TXN_PURGE_BACKUP, 99u, 99u, &plan));
    CHECK(bond.txn_phase_in);
    CHECK_EQ(TX_TXN_PURGE_BACKUP, bond.journal.txn_kind);
    CHECK_EQ(TX_TXN_S1_TARGET_WRITTEN, bond.journal.txn_step);
    CHECK_EQ(5u, bond.journal.source_gen);
    CHECK_EQ(0u, bond.journal.target_gen);
    CHECK_EQ(3u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_MARK_DELETE_PENDING, plan.entries[1].op);
    CHECK_EQ(5u, plan.entries[1].generation);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[2].op);
    CHECK_EQ(TX_ERASE_DELETE_PENDING, backup->erase_state);
    CHECK_EQ(5u, backup->generation);
    CHECK_EQ(7u, bond.active_gen);
    CHECK_EQ(5u, bond.backup_gen);
    CHECK_EQ(TX_TXN_S2_SOURCE_MARKED, tx_bond_txn_next_step(&bond));

    /* S2：删除标记幂等确认，只写 journal 步进。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S2_SOURCE_MARKED, &plan));
    CHECK_EQ(2u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[1].op);
    CHECK_EQ(5u, bond.backup_gen);
    CHECK_EQ(TX_TXN_S3_SOURCE_ERASED, tx_bond_txn_next_step(&bond));

    /* S3：擦除源记录并 backup_gen←0（I6 第三处），active_gen 不变。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S3_SOURCE_ERASED, &plan));
    CHECK_EQ(3u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_ERASE_BACKUP, plan.entries[1].op);
    CHECK_EQ(5u, plan.entries[1].generation);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[2].op);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK_EQ(1u, bond.purge_count);
    CHECK_EQ(7u, bond.active_gen);
    CHECK_EQ(TX_BOND_ROLE_NONE, backup->role);
    CHECK_EQ(TX_ERASE_ERASED, backup->erase_state);
    CHECK_EQ(0u, backup->lmk[0]);
    CHECK_EQ(TX_TXN_S4_POINTERS_SWAPPED, tx_bond_txn_next_step(&bond));

    /* S4：终态清零 journal，不改 active_gen。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S4_POINTERS_SWAPPED, &plan));
    CHECK_EQ(2u, plan.count);
    CHECK_EQ(TX_OP_NVS_CLEAR_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[1].op);
    CHECK(!bond.txn_phase_in);
    CHECK_EQ(TX_TXN_NONE, bond.journal.txn_kind);
    CHECK_EQ(TX_TXN_S0_IDLE, bond.journal.txn_step);
    CHECK_EQ(1u, bond.txn_complete_count);
    CHECK_EQ(TX_TXN_S0_IDLE, tx_bond_txn_next_step(&bond));
    CHECK_EQ(7u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    /* 终态后不得再推进。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(!tx_bond_txn_advance(&bond, TX_TXN_S5_DONE, &plan));
    return true;
}

/* J2 ROLLBACK_SWAP 全流程 S1→S5：S1 目标升 ACTIVE_UNVERIFIED、S3 源降级
 * ROLLBACK_BACKUP、S4 指针迁移（active←target, backup←0）、S5 擦除源并终态。 */
static bool test_tx_bond_txn_j2_full_flow(void)
{
    tx_bond_t bond;
    tx_op_plan_t plan;
    tx_bond_record_t *source;
    tx_bond_record_t *target;

    tx_bond_init(&bond, NULL);
    /* slot0 = 被回滚的新代（active_gen=9），slot1 = 旧备份（backup_gen=4）。 */
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                    TX_ERASE_KEEP, 9u, 0x99u);
    txn_test_record(&bond.slots[1], TX_BOND_ROLE_ROLLBACK_BACKUP,
                    TX_ERASE_KEEP, 4u, 0x44u);
    bond.active_gen = 9u;
    bond.backup_gen = 4u;
    source = &bond.slots[0];
    target = &bond.slots[1];

    /* S1：journal 首写 + 目标 role→ACTIVE_UNVERIFIED + commit。 */
    CHECK_EQ(TX_TXN_ROLLBACK_SWAP, tx_bond_rollback(&bond, &plan));
    CHECK_EQ(TX_TXN_ROLLBACK_SWAP, bond.journal.txn_kind);
    CHECK_EQ(TX_TXN_S1_TARGET_WRITTEN, bond.journal.txn_step);
    CHECK_EQ(9u, bond.journal.source_gen);
    CHECK_EQ(4u, bond.journal.target_gen);
    CHECK_EQ(3u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_PROMOTE_ACTIVE, plan.entries[1].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[2].op);
    CHECK_EQ(TX_BOND_ROLE_ACTIVE_UNVERIFIED, target->role);
    CHECK_EQ(TX_ERASE_KEEP, target->erase_state);
    /* S4 之前指针尚未迁移。 */
    CHECK_EQ(9u, bond.active_gen);
    CHECK_EQ(4u, bond.backup_gen);
    CHECK_EQ(TX_TXN_S2_SOURCE_MARKED, tx_bond_txn_next_step(&bond));

    /* S2：源 erase_state → DELETE_PENDING。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S2_SOURCE_MARKED, &plan));
    CHECK_EQ(3u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_MARK_DELETE_PENDING, plan.entries[1].op);
    CHECK_EQ(9u, plan.entries[1].generation);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[2].op);
    CHECK_EQ(TX_ERASE_DELETE_PENDING, source->erase_state);

    /* S3：源降级确认 role → ROLLBACK_BACKUP，指针仍不变。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S3_SOURCE_ERASED, &plan));
    CHECK_EQ(3u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_MARK_DELETE_PENDING, plan.entries[1].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[2].op);
    CHECK_EQ(TX_BOND_ROLE_ROLLBACK_BACKUP, source->role);
    CHECK_EQ(TX_ERASE_DELETE_PENDING, source->erase_state);
    CHECK_EQ(9u, bond.active_gen);
    CHECK_EQ(4u, bond.backup_gen);

    /* S4：指针迁移 + 备份清零（不是互换，I6 ② / I8 ②）。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S4_POINTERS_SWAPPED, &plan));
    CHECK_EQ(3u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_PROMOTE_ACTIVE, plan.entries[1].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[2].op);
    CHECK_EQ(4u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK_EQ(1u, bond.rollback_count);
    CHECK_EQ(4u, bond.journal.target_gen);
    CHECK(bond.txn_phase_in);
    CHECK_EQ(TX_TXN_S5_DONE, tx_bond_txn_next_step(&bond));

    /* S5：擦除源记录并终态清零 journal。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S5_DONE, &plan));
    CHECK_EQ(3u, plan.count);
    CHECK_EQ(TX_OP_NVS_ERASE_BACKUP, plan.entries[0].op);
    CHECK_EQ(9u, plan.entries[0].generation);
    CHECK_EQ(TX_OP_NVS_CLEAR_JOURNAL, plan.entries[1].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[2].op);
    CHECK_EQ(TX_BOND_ROLE_NONE, source->role);
    CHECK_EQ(TX_ERASE_ERASED, source->erase_state);
    CHECK_EQ(0u, source->lmk[0]);
    CHECK(!bond.txn_phase_in);
    CHECK_EQ(TX_TXN_NONE, bond.journal.txn_kind);
    CHECK_EQ(TX_TXN_S0_IDLE, bond.journal.txn_step);
    CHECK_EQ(4u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK_EQ(4u, tx_bond_active_generation(&bond));
    CHECK(tx_bond_active(&bond) == target);
    CHECK_EQ(0x44u, tx_bond_active(&bond)->lmk[0]);
    CHECK_EQ(TX_TXN_S0_IDLE, tx_bond_txn_next_step(&bond));
    return true;
}

/* J4 DISCARD_ACTIVE 全流程 S1→S5：active_gen ← 0（S4），backup_gen 全程不动，
 * S5 终态清零 journal。 */
static bool test_tx_bond_txn_j4_full_flow(void)
{
    tx_bond_t bond;
    tx_op_plan_t plan;
    tx_bond_record_t *source;

    tx_bond_init(&bond, NULL);
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                    TX_ERASE_KEEP, 11u, 0x11u);
    bond.active_gen = 11u;
    bond.backup_gen = 0u;
    source = &bond.slots[0];

    /* S1：journal 首写 + 源置 DELETE_PENDING。 */
    CHECK_EQ(TX_TXN_DISCARD_ACTIVE, tx_bond_rollback(&bond, &plan));
    CHECK_EQ(TX_TXN_DISCARD_ACTIVE, bond.journal.txn_kind);
    CHECK_EQ(11u, bond.journal.source_gen);
    CHECK_EQ(0u, bond.journal.target_gen);
    CHECK_EQ(3u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_MARK_DELETE_PENDING, plan.entries[1].op);
    CHECK_EQ(11u, plan.entries[1].generation);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[2].op);
    CHECK_EQ(TX_ERASE_DELETE_PENDING, source->erase_state);
    CHECK_EQ(11u, bond.active_gen);

    /* S2：已标记，幂等确认只写 journal。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S2_SOURCE_MARKED, &plan));
    CHECK_EQ(2u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[1].op);

    /* S3：擦除源记录，active_gen 仍待 S4 清零。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S3_SOURCE_ERASED, &plan));
    CHECK_EQ(3u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_ERASE_BACKUP, plan.entries[1].op);
    CHECK_EQ(11u, plan.entries[1].generation);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[2].op);
    CHECK_EQ(TX_BOND_ROLE_NONE, source->role);
    CHECK_EQ(TX_ERASE_ERASED, source->erase_state);
    CHECK_EQ(11u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);

    /* S4：active_gen ← 0（I8 第三处），backup_gen 保持 0。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S4_POINTERS_SWAPPED, &plan));
    CHECK_EQ(3u, plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_PROMOTE_ACTIVE, plan.entries[1].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[2].op);
    CHECK_EQ(0u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK(bond.txn_phase_in);

    /* S5：终态清零 journal。 */
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S5_DONE, &plan));
    CHECK_EQ(2u, plan.count);
    CHECK_EQ(TX_OP_NVS_CLEAR_JOURNAL, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[1].op);
    CHECK(!bond.txn_phase_in);
    CHECK_EQ(TX_TXN_NONE, bond.journal.txn_kind);
    CHECK_EQ(0u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK(!tx_bond_is_bonded(&bond));
    return true;
}

/* 掉电恢复：tx_bond_load() 对 J2/J3/J4 中断态必须回填正确指针，使前滚
 * 能从正确的 active_gen/backup_gen 出发并收敛到唯一终态。 */
static bool test_tx_bond_resume_pointer_normalization(void)
{
    tx_bond_t bond;
    tx_op_plan_t plan;
    int guard;

    /* J2 S1：target 与 source 同为 ACTIVE_UNVERIFIED，角色无法区分 →
     * 指针必须按 journal 取 active=source(9)、backup=target(4)。 */
    tx_bond_init(&bond, NULL);
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                    TX_ERASE_KEEP, 9u, 0x99u);
    txn_test_record(&bond.slots[1], TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                    TX_ERASE_KEEP, 4u, 0x44u);
    txn_test_journal(&bond, TX_TXN_ROLLBACK_SWAP, TX_TXN_S1_TARGET_WRITTEN,
                     9u, 4u);
    CHECK_EQ(TX_CRC_R_J2_RESUME, tx_bond_load(&bond));
    CHECK(bond.txn_phase_in);
    CHECK_EQ(9u, bond.active_gen);
    CHECK_EQ(4u, bond.backup_gen);
    for (guard = 0; guard < 8 && bond.txn_phase_in; ++guard) {
        tx_txn_step_t next = tx_bond_txn_next_step(&bond);
        CHECK(next != TX_TXN_S0_IDLE);
        memset(&plan, 0, sizeof(plan));
        CHECK(tx_bond_txn_advance(&bond, next, &plan));
    }
    CHECK(!bond.txn_phase_in);
    CHECK_EQ(4u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK_EQ(TX_TXN_NONE, bond.journal.txn_kind);

    /* J2 S4：指针迁移已落盘 → active=target(4)、backup=0，只需前滚 S5。 */
    tx_bond_init(&bond, NULL);
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_ROLLBACK_BACKUP,
                    TX_ERASE_DELETE_PENDING, 9u, 0x99u);
    txn_test_record(&bond.slots[1], TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                    TX_ERASE_KEEP, 4u, 0x44u);
    txn_test_journal(&bond, TX_TXN_ROLLBACK_SWAP,
                     TX_TXN_S4_POINTERS_SWAPPED, 9u, 4u);
    CHECK_EQ(TX_CRC_R_J2_RESUME, tx_bond_load(&bond));
    CHECK_EQ(4u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK_EQ(TX_TXN_S5_DONE, tx_bond_txn_next_step(&bond));
    memset(&plan, 0, sizeof(plan));
    CHECK(tx_bond_txn_advance(&bond, TX_TXN_S5_DONE, &plan));
    CHECK(!bond.txn_phase_in);
    CHECK_EQ(4u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);

    /* J3 S2：active 由唯一 ACTIVE_* 记录回填，backup 以 journal.source_gen 为准。 */
    tx_bond_init(&bond, NULL);
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_VERIFIED,
                    TX_ERASE_KEEP, 7u, 0x77u);
    txn_test_record(&bond.slots[1], TX_BOND_ROLE_ROLLBACK_BACKUP,
                    TX_ERASE_DELETE_PENDING, 5u, 0x55u);
    txn_test_journal(&bond, TX_TXN_PURGE_BACKUP, TX_TXN_S2_SOURCE_MARKED,
                     5u, 0u);
    CHECK_EQ(TX_CRC_R_J3_RESUME, tx_bond_load(&bond));
    CHECK(bond.txn_phase_in);
    CHECK_EQ(7u, bond.active_gen);
    CHECK_EQ(5u, bond.backup_gen);
    for (guard = 0; guard < 8 && bond.txn_phase_in; ++guard) {
        tx_txn_step_t next = tx_bond_txn_next_step(&bond);
        CHECK(next != TX_TXN_S0_IDLE);
        memset(&plan, 0, sizeof(plan));
        CHECK(tx_bond_txn_advance(&bond, next, &plan));
    }
    CHECK(!bond.txn_phase_in);
    CHECK_EQ(7u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK_EQ(TX_TXN_NONE, bond.journal.txn_kind);

    /* J3 记录级硬证据入口（journal 已清，R2 序 1）：txn_phase_in=false，
     * 指针由记录回填（active 7 / backup 5），glue 可据此重建 J3 intent。 */
    tx_bond_init(&bond, NULL);
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_VERIFIED,
                    TX_ERASE_KEEP, 7u, 0x77u);
    txn_test_record(&bond.slots[1], TX_BOND_ROLE_ROLLBACK_BACKUP,
                    TX_ERASE_DELETE_PENDING, 5u, 0x55u);
    txn_test_journal(&bond, TX_TXN_NONE, TX_TXN_S0_IDLE, 0u, 0u);
    CHECK_EQ(TX_CRC_R_J3_RESUME, tx_bond_load(&bond));
    CHECK(!bond.txn_phase_in);
    CHECK_EQ(7u, bond.active_gen);
    CHECK_EQ(5u, bond.backup_gen);

    /* J4 S3：记录已擦除，active_gen 归 0 由 S4 前滚完成。 */
    tx_bond_init(&bond, NULL);
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_NONE, TX_ERASE_ERASED,
                    11u, 0x00u);
    txn_test_journal(&bond, TX_TXN_DISCARD_ACTIVE,
                     TX_TXN_S3_SOURCE_ERASED, 11u, 0u);
    CHECK_EQ(TX_CRC_R_J4_RESUME, tx_bond_load(&bond));
    CHECK(bond.txn_phase_in);
    CHECK_EQ(0u, bond.backup_gen);
    for (guard = 0; guard < 8 && bond.txn_phase_in; ++guard) {
        tx_txn_step_t next = tx_bond_txn_next_step(&bond);
        CHECK(next != TX_TXN_S0_IDLE);
        memset(&plan, 0, sizeof(plan));
        CHECK(tx_bond_txn_advance(&bond, next, &plan));
    }
    CHECK(!bond.txn_phase_in);
    CHECK_EQ(0u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK_EQ(TX_TXN_NONE, bond.journal.txn_kind);
    return true;
}

/* TX-PAIR 运行时驱动 J2：逐段推进至终态后 peer 一律切到 active_gen 指向的
 * 世代（旧代），进入 T_TX_ROLLBACK_RETRY。 */
static bool test_tx_pair_rollback_j2_runtime(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    tx_pair_t pair;
    tx_bond_t bond;
    tx_link_t link;
    tx_outbox_t outbox;
    tx_op_plan_t plan;
    tx_op_result_t ok;
    int guard;

    memset(&ok, 0, sizeof(ok));
    ok.all_ok = true;
    s_txn_test_now = 50000u;
    tx_bond_init(&bond, &s_txn_test_hooks);
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                    TX_ERASE_KEEP, 9u, 0x99u);
    memcpy(bond.slots[0].mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    txn_test_reseal(&bond.slots[0]);
    txn_test_record(&bond.slots[1], TX_BOND_ROLE_ROLLBACK_BACKUP,
                    TX_ERASE_KEEP, 4u, 0x44u);
    memcpy(bond.slots[1].mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    txn_test_reseal(&bond.slots[1]);
    bond.active_gen = 9u;
    bond.backup_gen = 4u;
    bond.bond_verified = true;

    tx_link_init(&link, &s_txn_test_hooks);
    link.config.channel_pc = 1u;
    tx_outbox_init(&outbox);
    tx_pair_init(&pair, &s_txn_test_hooks);
    pair.state = TX_PAIR_STATE_ROLLBACK;
    pair.rx_mac_valid = true;
    memcpy(pair.rx_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    pair.gen_candidate = 9u;
    pair.bond_verified = true;
    pair.rollback_s_ms = TX_S_NOMINAL_MS;
    pair.rollback_retry_count = tx_rollback_retry_count(TX_S_NOMINAL_MS);

    /* 回滚分派产出 J2 的 S1 计划；之后每段成功结算都由 apply_ops_result
     * 推进下一步，直到终态切换 peer 并进入 ROLLBACK_RETRY。 */
    memset(&plan, 0, sizeof(plan));
    CHECK_EQ(TX_TXN_ROLLBACK_SWAP, tx_bond_rollback(&bond, &plan));
    CHECK_EQ(3u, plan.count);
    for (guard = 0; guard < 10; ++guard) {
        memset(&plan, 0, sizeof(plan));
        tx_pair_apply_ops_result(&pair, &bond, &link, &outbox, &ok, &plan);
        if (pair.state == TX_PAIR_STATE_ROLLBACK_RETRY) {
            break;
        }
        CHECK(plan.count != 0u);
    }
    CHECK_EQ(TX_PAIR_STATE_ROLLBACK_RETRY, pair.state);
    CHECK_EQ(2u, plan.count);
    CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, plan.entries[0].op);
    CHECK_EQ(TX_OP_ESPNOW_ADD_PEER, plan.entries[1].op);
    CHECK_EQ(4u, plan.entries[1].generation);
    CHECK_EQ(0x44u, plan.entries[1].lmk[0]);
    CHECK_EQ(4u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK_EQ(1u, bond.rollback_count);
    CHECK_EQ(TX_TXN_NONE, bond.journal.txn_kind);
    CHECK(!bond.txn_phase_in);
    CHECK(!bond.bond_verified);
    CHECK(!pair.bond_verified);
    CHECK_EQ(4u, link.bond_generation);
    CHECK(link.config.peer_mac_valid);
    CHECK_EQ(0, memcmp(link.config.peer_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE));
    CHECK_EQ(TX_PAIR_PEER_ACTIVE, pair.peer_state);
    return true;
}

/* TX-PAIR 运行时驱动 J4：无旧代（backup_gen == 0）→ active_gen=0、删除 peer、
 * peer_state=PEER_NONE，同样进入 T_TX_ROLLBACK_RETRY。 */
static bool test_tx_pair_rollback_j4_runtime(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    tx_pair_t pair;
    tx_bond_t bond;
    tx_link_t link;
    tx_outbox_t outbox;
    tx_op_plan_t plan;
    tx_op_result_t ok;
    int guard;

    memset(&ok, 0, sizeof(ok));
    ok.all_ok = true;
    s_txn_test_now = 60000u;
    tx_bond_init(&bond, &s_txn_test_hooks);
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                    TX_ERASE_KEEP, 11u, 0x11u);
    memcpy(bond.slots[0].mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    txn_test_reseal(&bond.slots[0]);
    bond.active_gen = 11u;
    bond.backup_gen = 0u;
    bond.bond_verified = true;

    tx_link_init(&link, &s_txn_test_hooks);
    link.config.channel_pc = 1u;
    tx_link_set_peer(&link, rx_mac, 11u);
    tx_outbox_init(&outbox);
    tx_pair_init(&pair, &s_txn_test_hooks);
    pair.state = TX_PAIR_STATE_ROLLBACK;
    pair.rx_mac_valid = true;
    memcpy(pair.rx_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    pair.gen_candidate = 11u;
    pair.bond_verified = true;
    pair.rollback_s_ms = TX_S_NOMINAL_MS;
    pair.rollback_retry_count = tx_rollback_retry_count(TX_S_NOMINAL_MS);

    memset(&plan, 0, sizeof(plan));
    CHECK_EQ(TX_TXN_DISCARD_ACTIVE, tx_bond_rollback(&bond, &plan));
    for (guard = 0; guard < 10; ++guard) {
        memset(&plan, 0, sizeof(plan));
        tx_pair_apply_ops_result(&pair, &bond, &link, &outbox, &ok, &plan);
        if (pair.state == TX_PAIR_STATE_ROLLBACK_RETRY) {
            break;
        }
        CHECK(plan.count != 0u);
    }
    CHECK_EQ(TX_PAIR_STATE_ROLLBACK_RETRY, pair.state);
    CHECK_EQ(1u, plan.count);
    CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, plan.entries[0].op);
    CHECK_EQ(0, memcmp(plan.entries[0].mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE));
    CHECK_EQ(0u, bond.active_gen);
    CHECK_EQ(0u, bond.backup_gen);
    CHECK_EQ(TX_TXN_NONE, bond.journal.txn_kind);
    CHECK(!bond.txn_phase_in);
    CHECK(!tx_bond_is_bonded(&bond));
    CHECK(!link.config.peer_mac_valid);
    CHECK_EQ(0u, link.bond_generation);
    CHECK_EQ(TX_PAIR_PEER_NONE, pair.peer_state);
    CHECK(!pair.bond_verified);
    return true;
}

/* 已绑定重启后的常规重连（pair 状态 IDLE）：T8 的 TX 判据同样成立 ——
 * link_ack(ACCEPT, 同代) 必须置 bond_verified，使 T_TX_PURGE_DELAY 起算、
 * J3 得以回收旧备份；世代不符不得置位。 */
static bool test_tx_pair_idle_link_ack_verifies(void)
{
    tx_pair_t pair;
    tx_bond_t bond;
    tx_op_plan_t plan;
    agent_packet_header_t header;
    agent_link_ack_payload_t ack;
    const char *reason = NULL;

    s_txn_test_now = 70000u;
    tx_bond_init(&bond, &s_txn_test_hooks);
    txn_test_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_VERIFIED,
                    TX_ERASE_KEEP, 7u, 0x77u);
    txn_test_record(&bond.slots[1], TX_BOND_ROLE_ROLLBACK_BACKUP,
                    TX_ERASE_KEEP, 5u, 0x55u);
    bond.active_gen = 7u;
    bond.backup_gen = 5u;
    tx_pair_init(&pair, &s_txn_test_hooks);
    memset(&header, 0, sizeof(header));
    header.message_type = AGENT_MSG_LINK_ACK;
    memset(&ack, 0, sizeof(ack));
    ack.result = AGENT_RESULT_ACCEPT;
    ack.bond_generation = 8u; /* 世代不符 */
    tx_pair_handle_link_ack(&pair, &bond, NULL, &header, &ack, NULL, &plan);
    CHECK(!pair.bond_verified);
    CHECK(!bond.bond_verified);
    CHECK(!tx_bond_purge_allowed(&bond, s_txn_test_now + 20000u,
                                 TX_T_TX_PURGE_DELAY_MS, &reason));

    ack.bond_generation = 7u;
    tx_pair_handle_link_ack(&pair, &bond, NULL, &header, &ack, NULL, &plan);
    CHECK(pair.bond_verified);
    CHECK(bond.bond_verified);
    CHECK(bond.verified_at_valid);
    CHECK_EQ(s_txn_test_now, bond.verified_at_ms);
    CHECK_EQ(TX_PAIR_STATE_IDLE, pair.state);
    /* T_TX_PURGE_DELAY 门控从此刻起算：8999 ms 仍拒绝、9000 ms 允许。 */
    CHECK(!tx_bond_purge_allowed(&bond, s_txn_test_now + 8999u,
                                 TX_T_TX_PURGE_DELAY_MS, &reason));
    CHECK(tx_bond_purge_allowed(&bond, s_txn_test_now + 9000u,
                                TX_T_TX_PURGE_DELAY_MS, &reason));
    return true;
}

/* 低功耗：锁超时自动释放、定时不重置用户活动时间、唤醒后首事件仅唤醒。 */
static bool test_tx_power_locks_and_timers(void)
{
    tx_power_t power;
    uint32_t now = 1000u;

    tx_power_init(&power, NULL);
    CHECK_EQ(TX_POWER_STATE_ACTIVE, tx_power_state(&power));

    /* 默认锁超时：AUDIO = 600000 ms。 */
    CHECK(tx_power_lock_acquire(&power, TX_POWER_LOCK_AUDIO, now, 0u));
    CHECK(tx_power_lock_is_held(&power, TX_POWER_LOCK_AUDIO));
    CHECK_EQ(1u, tx_power_lock_held_count(&power));
    /* 到期前不释放。 */
    (void)tx_power_tick(&power, now + TX_POWER_LOCK_TIMEOUT_AUDIO_MS - 1u);
    CHECK(tx_power_lock_is_held(&power, TX_POWER_LOCK_AUDIO));
    /* 到期自动释放。 */
    (void)tx_power_tick(&power, now + TX_POWER_LOCK_TIMEOUT_AUDIO_MS + 1u);
    CHECK(!tx_power_lock_is_held(&power, TX_POWER_LOCK_AUDIO));
    CHECK_EQ(1u, power.lock_timeout_count[TX_POWER_LOCK_AUDIO]);

    /* ACTIVE → IDLE：无有效业务 30 s。 */
    now = 2000000u;
    tx_power_init(&power, NULL);
    power.last_business_ms = now;
    (void)tx_power_tick(&power, now + TX_IDLE_TIMEOUT_MS - 1u);
    CHECK_EQ(TX_POWER_STATE_ACTIVE, tx_power_state(&power));
    (void)tx_power_tick(&power, now + TX_IDLE_TIMEOUT_MS + 1u);
    CHECK_EQ(TX_POWER_STATE_IDLE_CONNECTED, tx_power_state(&power));

    /* 定时不重置用户活动时间：TIMER 只推进状态。 */
    uint32_t before = power.last_user_activity_ms;
    tx_power_notify_activity(&power, TX_ACTIVITY_TIMER, now + 4000000u);
    CHECK_EQ(before, power.last_user_activity_ms);
    /* 实板确认的有效触摸同时重置 5 分钟与 30 分钟计时，并回到 ACTIVE。 */
    tx_power_notify_activity(&power, TX_ACTIVITY_TOUCH, now + 4000000u);
    CHECK_EQ(now + 4000000u, power.last_user_activity_ms);
    CHECK_EQ(now + 4000000u, power.last_business_ms);
    CHECK_EQ(TX_POWER_STATE_ACTIVE, tx_power_state(&power));

    /* 唤醒后第一次事件仅唤醒。 */
    tx_power_notify_wake(&power, TX_WAKE_SOURCE_TOUCH, now + 5000000u);
    CHECK(power.first_event_after_wake);
    tx_power_notify_activity(&power, TX_ACTIVITY_TOUCH, now + 5000001u);
    CHECK(!power.first_event_after_wake);

    /* sleep_allowed 要求所有锁释放且无待处理动作。 */
    (void)tx_power_take_action(&power);
    while (tx_power_take_action(&power) != TX_POWER_ACTION_NONE) {
    }
    CHECK(tx_power_lock_held_count(&power) == 0u);
    CHECK(tx_power_sleep_allowed(&power));
    return true;
}

/* 休眠三项清除：session/序号/去重上下文全部作废。 */
static bool test_tx_link_sleep_clear(void)
{
    tx_link_t link;
    tx_link_init(&link, NULL);
    link.link_session_id = 0xAABBCCDDu;
    link.tx_nonce = 0x11223344u;
    link.reliable_sequence = 42u;
    link.realtime_sequence = 77u;
    link.sent_count = 3u;
    link.sent_sequences[0] = 40u;
    link.state = TX_LINK_READY;

    tx_link_clear_for_sleep(&link);
    /* ① 当前生效 link_session_id 置 0。 */
    CHECK_EQ(0u, link.link_session_id);
    /* ③ 旧去重/序号上下文全部作废。 */
    CHECK_EQ(0u, link.tx_nonce);
    CHECK_EQ(0u, link.reliable_sequence);
    CHECK_EQ(0u, link.realtime_sequence);
    CHECK_EQ(0u, link.sent_count);
    CHECK_EQ(0u, link.acked_sequence);
    CHECK_EQ(TX_LINK_STOPPED, link.state);
    CHECK(!tx_link_is_ready(&link));
    return true;
}

/* H16：PTT 会话必须先 ptt_start 被 ACCEPT 才发 audio 帧，且 audio 实时序号
 * 是独立序号空间、在 ptt_start 被接受时重置为 1（协议 §6.8 / §4.2）。 */
static bool test_tx_audio_ptt_start_gating(void)
{
    tx_link_t link;
    tx_audio_t audio;
    tx_outbox_t outbox;
    agent_ack_payload_t ack;
    agent_packet_header_t header;
    agent_ptt_payload_t ptt;
    agent_mouse_move_payload_t move;
    const tx_outbox_entry_t *entry;
    int16_t interleaved[TX_AUDIO_FRAME_SAMPLES * 2u];
    uint8_t move_payload[12];
    uint32_t ptt_sequence;
    size_t i;

    tx_link_init(&link, NULL);
    link.state = TX_LINK_READY;
    link.link_session_id = 0x20260101u;
    tx_outbox_init(&outbox);
    tx_audio_init(&audio, NULL);
    for (i = 0; i < sizeof(interleaved) / sizeof(interleaved[0]); ++i) {
        interleaved[i] = (int16_t)(i * 7u);
    }

    /* ① 按下 PTT：必须先发出 ptt_start 可靠请求，负载 8 B 线序。 */
    CHECK(tx_audio_start(&audio, TX_AUDIO_OWNER_PC, &link, 1000u, &outbox));
    CHECK_EQ(TX_AUDIO_STATE_STARTING, audio.state);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_MSG_PTT_START, entry->message_type);
    CHECK(entry->reliable);
    CHECK_EQ(TX_PRIORITY_CONTROL, entry->priority);
    CHECK_EQ(AGENT_PROTOCOL_HEADER_SIZE + 8u, entry->size);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ptt(entry->packet + AGENT_PROTOCOL_HEADER_SIZE,
                                       entry->size - AGENT_PROTOCOL_HEADER_SIZE,
                                       &ptt));
    CHECK_EQ(audio.stream_id, ptt.stream_id);
    CHECK_EQ(AGENT_TARGET_MIC_ONLY, ptt.target);
    CHECK_EQ(AGENT_PTT_REASON_USER_PRESS, ptt.reason);
    ptt_sequence = entry->sequence;
    tx_outbox_pop(&outbox);

    /* ② 硬件就绪并采到音频，但 ptt_start 还没被接受：一帧都不许上天。 */
    tx_audio_notify_hw_ready(&audio, 1000u);
    CHECK_EQ(TX_AUDIO_STATE_RUNNING, audio.state);
    CHECK_EQ(1u, tx_audio_feed_stereo(&audio, interleaved,
                                      TX_AUDIO_FRAME_SAMPLES, true, 1005u));
    tx_audio_tick(&audio, &link, 1005u, &outbox);
    CHECK(!audio.ptt_accepted);
    CHECK_EQ(0u, audio.frames_sent);
    CHECK(tx_outbox_peek(&outbox) == NULL);
    CHECK_EQ(0u, link.audio_sequence);

    /* ③ RX 回 ACCEPT：audio 序号空间重置，首帧序号必须恰为 1。 */
    memset(&header, 0, sizeof(header));
    memset(&ack, 0, sizeof(ack));
    ack.result = AGENT_RESULT_ACCEPT;
    ack.original_message_type = AGENT_MSG_PTT_START;
    ack.original_sequence = ptt_sequence;
    ack.generation = audio.stream_id;
    tx_link_handle_ack(&link, &header, &ack);
    tx_audio_tick(&audio, &link, 1010u, &outbox);
    CHECK(audio.ptt_accepted);
    CHECK_EQ(1u, audio.frames_sent);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_MSG_AUDIO, entry->message_type);
    CHECK_EQ(1u, entry->sequence);
    tx_outbox_pop(&outbox);

    /* ④ 其它实时消息共用 realtime_sequence，不得推进 audio 序号；
     *    反之 audio 也不得推进 realtime_sequence。 */
    memset(&move, 0, sizeof(move));
    move.dx = 3;
    move.dy = -4;
    move.source = AGENT_MOUSE_SOURCE_TOUCH;
    move.motion_epoch = 0u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_mouse_move(&move, move_payload));
    link.realtime_sequence = 77u;
    CHECK(tx_link_send_realtime(&link, AGENT_MSG_MOUSE_MOVE, move_payload,
                                sizeof(move_payload),
                                TX_PRIORITY_REALTIME_AUDIO, &outbox, false, 0u));
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(78u, entry->sequence);
    CHECK_EQ(1u, link.audio_sequence);
    tx_outbox_pop(&outbox);

    CHECK_EQ(1u, tx_audio_feed_stereo(&audio, interleaved,
                                      TX_AUDIO_FRAME_SAMPLES, true, 1015u));
    tx_audio_tick(&audio, &link, 1015u, &outbox);
    CHECK_EQ(2u, audio.frames_sent);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(2u, entry->sequence);
    CHECK_EQ(78u, link.realtime_sequence);
    tx_outbox_pop(&outbox);

    /* ⑤ 正常松手：ptt_stop 用 CRITICAL 优先级发出，会话标志复位。 */
    CHECK(tx_audio_stop(&audio, TX_AUDIO_STOP_USER_RELEASE, &link, 1020u,
                        &outbox));
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_MSG_PTT_STOP, entry->message_type);
    CHECK_EQ(TX_PRIORITY_CRITICAL, entry->priority);
    CHECK(!audio.ptt_accepted);
    tx_outbox_pop(&outbox);
    tx_audio_notify_hw_stopped(&audio, 1020u);
    CHECK_EQ(TX_AUDIO_STATE_IDLE, audio.state);

    /* ⑥ RX 拒绝 ptt_start（BAD_STATE）：本次会话不成立，
     *    不发 audio 帧、也不发 ptt_stop，直接停在 ERROR 路径。 */
    tx_link_init(&link, NULL);
    link.state = TX_LINK_READY;
    link.link_session_id = 0x20260102u;
    tx_outbox_init(&outbox);
    tx_audio_init(&audio, NULL);
    CHECK(tx_audio_start(&audio, TX_AUDIO_OWNER_PC, &link, 2000u, &outbox));
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    ptt_sequence = entry->sequence;
    tx_outbox_pop(&outbox);
    tx_audio_notify_hw_ready(&audio, 2000u);
    CHECK_EQ(1u, tx_audio_feed_stereo(&audio, interleaved,
                                      TX_AUDIO_FRAME_SAMPLES, true, 2005u));
    memset(&ack, 0, sizeof(ack));
    ack.result = AGENT_RESULT_BAD_STATE;
    ack.original_message_type = AGENT_MSG_PTT_START;
    ack.original_sequence = ptt_sequence;
    tx_link_handle_ack(&link, &header, &ack);
    tx_audio_tick(&audio, &link, 2005u, &outbox);
    CHECK(!audio.ptt_accepted);
    CHECK_EQ(0u, audio.frames_sent);
    CHECK_EQ(TX_AUDIO_STATE_STOPPING, audio.state);
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_VALUE, audio.last_error);
    CHECK(tx_outbox_peek(&outbox) == NULL);
    return true;
}

/* 回归：音频采集任务用比主循环顶部 now 更晚的时间戳刷新 last_frame_ms 时，
 * PTT 音频看门狗不得因无符号相减下溢而把刚启动的 PTT 立刻停掉（实板表现为
 * tx_ptt start 后 stream_id 被清零、audio 帧与 PTT_STOP 均不发出）。 */
static bool test_tx_audio_watchdog_ignores_future_frame_timestamp(void)
{
    tx_link_t link;
    tx_audio_t audio;
    tx_outbox_t outbox;
    agent_ack_payload_t ack;
    agent_packet_header_t header;
    const tx_outbox_entry_t *entry;
    int16_t interleaved[TX_AUDIO_FRAME_SAMPLES * 2u];
    uint32_t ptt_sequence;
    uint32_t i;

    tx_link_init(&link, NULL);
    link.state = TX_LINK_READY;
    link.link_session_id = 0x20260103u;
    tx_outbox_init(&outbox);
    tx_audio_init(&audio, NULL);
    for (i = 0; i < sizeof(interleaved) / sizeof(interleaved[0]); ++i) {
        interleaved[i] = (int16_t)(i * 3u);
    }

    CHECK(tx_audio_start(&audio, TX_AUDIO_OWNER_PC, &link, 1000u, &outbox));
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_MSG_PTT_START, entry->message_type);
    ptt_sequence = entry->sequence;
    tx_outbox_pop(&outbox);

    tx_audio_notify_hw_ready(&audio, 1000u);
    /* 采集任务在 1002 ms 采到一帧；主循环仍用循环顶部取样的 1000 ms 调 tick。 */
    CHECK_EQ(1u, tx_audio_feed_stereo(&audio, interleaved,
                                      TX_AUDIO_FRAME_SAMPLES, true, 1002u));
    tx_audio_tick(&audio, &link, 1000u, &outbox);
    CHECK_EQ(TX_AUDIO_STATE_RUNNING, audio.state);
    CHECK_EQ(0u, audio.watchdog_timeout_count);
    CHECK_EQ(0u, audio.stop_count);

    /* RX 回 ACCEPT 后仍在同一旧 now 下 tick：不得被看门狗停掉，且要发首帧。 */
    memset(&header, 0, sizeof(header));
    memset(&ack, 0, sizeof(ack));
    ack.result = AGENT_RESULT_ACCEPT;
    ack.original_message_type = AGENT_MSG_PTT_START;
    ack.original_sequence = ptt_sequence;
    tx_link_handle_ack(&link, &header, &ack);
    tx_audio_tick(&audio, &link, 1000u, &outbox);
    CHECK(audio.ptt_accepted);
    CHECK_EQ(TX_AUDIO_STATE_RUNNING, audio.state);
    CHECK_EQ(1u, audio.frames_sent);
    CHECK_EQ(0u, audio.watchdog_timeout_count);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_MSG_AUDIO, entry->message_type);
    tx_outbox_pop(&outbox);

    /* 真正的超时仍必须生效：帧时间戳停滞满 800 ms 即强制停止。 */
    tx_audio_tick(&audio, &link, 1802u, &outbox);
    CHECK_EQ(1u, audio.watchdog_timeout_count);
    CHECK_EQ(TX_AUDIO_STATE_STOPPING, audio.state);
    return true;
}

/* 回归：TX 主循环受 CONFIG_FREERTOS_HZ=100 约束实际为 10 ms/拍，
 * 而音频 DMA 每 5 ms 产出一帧。单拍必须补发 2 帧才能维持 200 包/s，
 * 否则 RX 侧 recv≈100/s、under≈500ms/s（实板表现为 5ms 有声/5ms 静音）。 */
static bool test_tx_audio_tick_catches_up_two_frames_per_10ms(void)
{
    tx_link_t link;
    tx_audio_t audio;
    tx_outbox_t outbox;
    agent_ack_payload_t ack;
    agent_packet_header_t header;
    const tx_outbox_entry_t *entry;
    int16_t interleaved[TX_AUDIO_FRAME_SAMPLES * 2u];
    uint32_t ptt_sequence;
    uint32_t i;

    tx_link_init(&link, NULL);
    link.state = TX_LINK_READY;
    link.link_session_id = 0x20260104u;
    tx_outbox_init(&outbox);
    tx_audio_init(&audio, NULL);
    for (i = 0; i < sizeof(interleaved) / sizeof(interleaved[0]); ++i) {
        interleaved[i] = (int16_t)(i * 5u);
    }

    CHECK(tx_audio_start(&audio, TX_AUDIO_OWNER_PC, &link, 1000u, &outbox));
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    ptt_sequence = entry->sequence;
    tx_outbox_pop(&outbox);
    tx_audio_notify_hw_ready(&audio, 1000u);

    /* 两帧 DMA 数据（1005、1010）在 10 ms 主循环节拍 1010 到达。 */
    CHECK_EQ(1u, tx_audio_feed_stereo(&audio, interleaved,
                                      TX_AUDIO_FRAME_SAMPLES, true, 1005u));
    CHECK_EQ(1u, tx_audio_feed_stereo(&audio, interleaved,
                                      TX_AUDIO_FRAME_SAMPLES, true, 1010u));
    memset(&header, 0, sizeof(header));
    memset(&ack, 0, sizeof(ack));
    ack.result = AGENT_RESULT_ACCEPT;
    ack.original_message_type = AGENT_MSG_PTT_START;
    ack.original_sequence = ptt_sequence;
    tx_link_handle_ack(&link, &header, &ack);

    tx_audio_tick(&audio, &link, 1010u, &outbox);
    CHECK(audio.ptt_accepted);
    CHECK_EQ(2u, audio.frames_sent);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_MSG_AUDIO, entry->message_type);
    CHECK_EQ(1u, entry->sequence);
    tx_outbox_pop(&outbox);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_MSG_AUDIO, entry->message_type);
    CHECK_EQ(2u, entry->sequence);
    tx_outbox_pop(&outbox);
    CHECK(tx_outbox_peek(&outbox) == NULL);

    /* 下一拍 1020 再补 2 帧，速率保持 200 包/s。 */
    CHECK_EQ(1u, tx_audio_feed_stereo(&audio, interleaved,
                                      TX_AUDIO_FRAME_SAMPLES, true, 1015u));
    CHECK_EQ(1u, tx_audio_feed_stereo(&audio, interleaved,
                                      TX_AUDIO_FRAME_SAMPLES, true, 1020u));
    tx_audio_tick(&audio, &link, 1020u, &outbox);
    CHECK_EQ(4u, audio.frames_sent);
    CHECK_EQ(4u, link.audio_sequence);
    tx_outbox_pop(&outbox);
    tx_outbox_pop(&outbox);
    CHECK(tx_outbox_peek(&outbox) == NULL);
    return true;
}

/* =====================================================================
 * RX 侧协议 V1.8 配对/Bond 测试（§6.9.1.9 S5B、§6.9.3.1 CRC-R3）
 * ===================================================================== */

/* 确定性时钟与随机源，保证测试可复现。 */
static uint32_t s_rx_test_now;
static uint32_t s_rx_test_rng;

static uint32_t rx_test_now_ms(void *user)
{
    (void)user;
    return s_rx_test_now;
}

static uint32_t rx_test_random32(void *user)
{
    (void)user;
    s_rx_test_rng = s_rx_test_rng * 1664525u + 1013904223u;
    return s_rx_test_rng;
}

static void rx_test_fill_lmk(void *user, uint8_t lmk[AGENT_PROTOCOL_LMK_SIZE])
{
    (void)user;
    for (uint32_t i = 0; i < AGENT_PROTOCOL_LMK_SIZE; ++i) {
        lmk[i] = (uint8_t)(0x10u + i); /* 非全 0，满足协议对 LMK 的要求 */
    }
}

static void rx_test_pair_setup(rx_pair_t *pair)
{
    static const uint8_t self_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0x00, 0x00,
                                                              0x00, 0x00, 0x01};
    rx_pair_hooks_t hooks;
    memset(&hooks, 0, sizeof(hooks));
    hooks.now_ms = rx_test_now_ms;
    hooks.random32 = rx_test_random32;
    hooks.fill_lmk = rx_test_fill_lmk;

    s_rx_test_now = 1000u;
    s_rx_test_rng = 0x13572468u;
    rx_pair_init(pair, &hooks);
    rx_pair_load_bond(pair, NULL, NULL);
    /* 设备身份字段由 glue 直接填写（rx_pair 无独立 configure 接口）。 */
    memcpy(pair->self_mac, self_mac, AGENT_PROTOCOL_MAC_SIZE);
    pair->channel = 1u;
    pair->firmware_version = 0x00010000u;
    pair->capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
}

/* 直接调用 rx_pair 的用例也必须走真实 R5/R7 计划，不能只把 encrypted=true
 * 当作候选 LMK Peer 已安装。调用前 R4 必须已经成功结算。 */
static bool rx_test_establish_candidate(rx_pair_t *pair, uint32_t done_ms)
{
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0u;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};

    if (!rx_pair_prepare_plain_peer(pair, ops, &op_count) || op_count != 2u ||
        ops[0] != RX_PAIR_OP_ESPNOW_DEL_PEER ||
        ops[1] != RX_PAIR_OP_ESPNOW_ADD_PLAIN_PEER) {
        return false;
    }
    rx_pair_apply_ops_result(pair, &ok);
    if (pair->peer_state != RX_PAIR_PEER_PLAIN) {
        return false;
    }
    op_count = 0u;
    if (!rx_pair_install_candidate(pair, done_ms, ops, &op_count) ||
        op_count != 2u || ops[0] != RX_PAIR_OP_ESPNOW_DEL_PEER ||
        ops[1] != RX_PAIR_OP_ESPNOW_ADD_PEER) {
        return false;
    }
    rx_pair_apply_ops_result(pair, &ok);
    return pair->peer_state == RX_PAIR_PEER_CANDIDATE &&
           pair->candidate_rel_armed &&
           pair->candidate_rel_deadline_ms == done_ms + RX_PAIR_CANDIDATE_MS;
}

/* V1.8 S5B：新 transaction 接受时必须产出 PENDING 落盘计划。 */
static bool test_rx_pair_pending_persisted_before_accept(void)
{
    rx_pair_t pair;
    agent_pair_request_payload_t request;
    agent_packet_header_t header;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};

    rx_test_pair_setup(&pair);

    memset(&request, 0, sizeof(request));
    request.tx_nonce = 0xABCD1234u;
    memcpy(request.device_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;

    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 1u;
    header.payload_length = 16u;

    CHECK(rx_pair_handle_pair_request(&pair, tx_mac, &header, &request, packet,
                                      sizeof(packet), &size, ops, &op_count));
    /* 必须在 ACCEPT 之前产出 WRITE_PENDING → COMMIT。 */
    CHECK_EQ(2u, op_count);
    CHECK_EQ(RX_PAIR_OP_NVS_WRITE_PENDING, ops[0]);
    CHECK_EQ(RX_PAIR_OP_NVS_COMMIT, ops[1]);
    CHECK(pair.pending.valid);
    CHECK(pair.txn_valid);
    CHECK_EQ(RX_PAIR_STATE_AWAIT_CONFIRM, pair.state);
    CHECK(size > 0u);

    /* 计划未结算前不得提升 active。 */
    CHECK(!rx_pair_is_bonded(&pair));
    CHECK(!pair.pending_persisted);

    /* glue 回报成功：只标记 PENDING 已落盘，仍不提升 active、不关窗。 */
    rx_pair_op_result_t result;
    memset(&result, 0, sizeof(result));
    result.all_ok = true;
    rx_pair_apply_ops_result(&pair, &result);
    CHECK(pair.pending_persisted);
    CHECK(!rx_pair_is_bonded(&pair));
    CHECK(pair.window_open);
    CHECK_EQ(RX_PAIR_STATE_AWAIT_CONFIRM, pair.state);

    /* 同 transaction 的重发（相同 tx_nonce、新 sequence）不得重新生成密钥，
     * 也不得重复产出落盘计划。 */
    header.sequence = 2u;
    op_count = 0;
    size = 0;
    uint8_t lmk_before[AGENT_PROTOCOL_LMK_SIZE];
    memcpy(lmk_before, pair.pending.lmk, AGENT_PROTOCOL_LMK_SIZE);
    CHECK(rx_pair_handle_pair_request(&pair, tx_mac, &header, &request, packet,
                                      sizeof(packet), &size, ops, &op_count));
    CHECK_EQ(0u, op_count);
    CHECK_EQ(0, memcmp(lmk_before, pair.pending.lmk, AGENT_PROTOCOL_LMK_SIZE));
    return true;
}

/* 落盘失败必须丢弃候选，而不是发出 RX 自己记不住的 ACCEPT。 */
static bool test_rx_pair_persist_failure_drops_candidate(void)
{
    rx_pair_t pair;
    agent_pair_request_payload_t request;
    agent_packet_header_t header;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};

    rx_test_pair_setup(&pair);
    memset(&request, 0, sizeof(request));
    request.tx_nonce = 0x11112222u;
    memcpy(request.device_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 1u;
    header.payload_length = 16u;

    CHECK(rx_pair_handle_pair_request(&pair, tx_mac, &header, &request, packet,
                                      sizeof(packet), &size, ops, &op_count));
    CHECK_EQ(2u, op_count);

    rx_pair_op_result_t result;
    memset(&result, 0, sizeof(result));
    result.all_ok = false;
    result.failed_op = RX_PAIR_OP_NVS_COMMIT;
    result.error_code = 1;
    rx_pair_apply_ops_result(&pair, &result);

    /* NVS 失败：候选被丢弃、绝不触碰 peer、上报 NVS_FAIL。 */
    CHECK(!pair.pending.valid);
    CHECK(!pair.txn_valid);
    CHECK(!pair.pending_persisted);
    CHECK_EQ(AGENT_AIR_ERR_NVS_FAIL, pair.last_error);
    return true;
}

/* V1.8 裁定：pair_confirm 接受 = R8/J1（止于 S5、无 resp_ctx、journal 随
 * 计划清零）。本用例改判 J1 事务生命周期：intent 首写（I7）→ 8-op 计划 →
 * apply 后 journal=NONE；记录级 resp_* 已废止，任何路径不得再写。 */
static bool test_rx_pair_resp_lifecycle(void)
{
    rx_pair_t pair;
    agent_pair_request_payload_t request;
    agent_pair_confirm_payload_t confirm;
    agent_packet_header_t header;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};

    rx_test_pair_setup(&pair);
    memset(&request, 0, sizeof(request));
    request.tx_nonce = 0x55556666u;
    memcpy(request.device_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 1u;
    header.payload_length = 16u;

    CHECK(rx_pair_handle_pair_request(&pair, tx_mac, &header, &request, packet,
                                      sizeof(packet), &size, ops, &op_count));
    rx_pair_op_result_t ok;
    memset(&ok, 0, sizeof(ok));
    ok.all_ok = true;
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(pair.pending_persisted);
    /* V1.8：pair_request 只落 PENDING，**不开** journal 事务
     * （候选提交从 R8/confirm 的 J1 才开始；PVL 的 J0 属 rx_link）。 */
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    /* R8 前必须已完成 R5 与首个响应成功完成事件对应的 R7。 */
    CHECK(rx_test_establish_candidate(&pair, s_rx_test_now));

    /* 合法的 pair_confirm：公共头 session 必须等于 pair_response 下发值。 */
    uint32_t session = pair.txn_link_session;
    memset(&confirm, 0, sizeof(confirm));
    confirm.link_session_id = session;
    confirm.tx_nonce = request.tx_nonce;
    header.message_type = AGENT_MSG_PAIR_CONFIRM;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.session = session;
    header.sequence = 1u;
    header.ack = 0u;
    header.payload_length = 8u;
    op_count = 0;
    size = 0;

    CHECK(rx_pair_handle_pair_confirm(&pair, tx_mac, &header, &confirm, packet,
                                      sizeof(packet), &size, ops, &op_count));
    /* I7 intent 首写：journal 必须已是 J1 / S1，且 resp_ctx 全零（J1 无响应）。 */
    CHECK_EQ((uint8_t)TX_TXN_COMMIT_CANDIDATE, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S1_TARGET_WRITTEN, pair.journal.txn_step);
    CHECK_EQ(0u, pair.journal.resp_ctx.link_session_id);
    /* R7 已安装候选 Peer，因此 J1 只剩六步持久化计划：写 pending → commit →
     * promote active → demote 旧 active → clear journal → commit。
     * PROMOTE、DEMOTE 与 CLEAR_JOURNAL 必须同属最后一次 commit，避免掉电后
     * 备份丢失或残留 J1 被重复前滚。 */
    CHECK_EQ(6u, op_count);
    CHECK_EQ(RX_PAIR_OP_NVS_WRITE_PENDING, ops[0]);
    CHECK_EQ(RX_PAIR_OP_NVS_COMMIT, ops[1]);
    CHECK_EQ(RX_PAIR_OP_NVS_PROMOTE_ACTIVE, ops[2]);
    CHECK_EQ(RX_PAIR_OP_NVS_DEMOTE_ACTIVE, ops[3]);
    CHECK_EQ(RX_PAIR_OP_NVS_CLEAR_JOURNAL, ops[4]);
    CHECK_EQ(RX_PAIR_OP_NVS_COMMIT, ops[5]);
    /* peer 操作的目标记录必须由 rx_pair 给出：此刻内存里 active 还是旧布局。 */
    CHECK(rx_pair_peer_target(&pair) != NULL);
    CHECK(memcmp(rx_pair_peer_target(&pair)->mac, tx_mac,
                 AGENT_PROTOCOL_MAC_SIZE) == 0);

    /* 换钥成功：J1 止于 S5，journal 清零；T_PV_TTL 从未武装（J1 无空口响应）。 */
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(rx_pair_is_bonded(&pair));
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S0_IDLE, pair.journal.txn_step);
    CHECK(!pair.pv_armed);
    /* bond_verified 必须等 link 往返，pair_confirm/ack 不足以置位。 */
    CHECK(!pair.active.bond_verified);
    /* §6.9.1.6：新代上位即以 t_uv 启动 T_VERIFY_UNCONFIRMED(8000 ms)。 */
    CHECK(pair.verify_timer_armed);
    CHECK(pair.verify_deadline_ms != 0u);

    /* 重启恢复：journal 已清 + 记录级 resp_* 已废止 → 没有可恢复的业务
     * session（pair_confirm 的 ack 属响应缓存，不属 Bond 持久化）。 */
    rx_pair_t restored;
    rx_test_pair_setup(&restored);
    rx_pair_bond_t active = pair.active;
    rx_pair_load_bond(&restored, &active, NULL);
    CHECK(!restored.pv_armed);
    CHECK_EQ(0u, restored.journal.resp_ctx.link_session_id);
    /* bond_verified 是运行时标志，重启一律 false。 */
    CHECK(!restored.active.bond_verified);
    return true;
}

/* 提交成功（R8/J1）后 transaction 身份必须释放：否则 txn_valid 残留会让
 * 下一次换绑窗口的明文 peer 降级（arm/ops 均要求 !txn_valid）永远被拒，
 * RX 开窗后 peer 仍是加密态，TX 明文 pair_request 全丢，1.6 s 后以
 * LINK_LOSS(13) 失败。 */
static bool test_rx_rebind_window_plain_after_commit(void)
{
    rx_pair_t pair;
    agent_pair_request_payload_t request;
    agent_pair_confirm_payload_t confirm;
    agent_rebind_request_payload_t rebind;
    agent_packet_header_t header;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0u;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0u;
    uint8_t result = 0u;
    rx_pair_op_result_t ok;
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};

    memset(&ok, 0, sizeof(ok));
    ok.all_ok = true;

    rx_test_pair_setup(&pair);
    memset(&request, 0, sizeof(request));
    request.tx_nonce = 0x77778888u;
    memcpy(request.device_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 1u;
    header.payload_length = 16u;

    CHECK(rx_pair_handle_pair_request(&pair, tx_mac, &header, &request, packet,
                                      sizeof(packet), &size, ops, &op_count));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(pair.pending_persisted);
    CHECK(rx_test_establish_candidate(&pair, s_rx_test_now));

    uint32_t session = pair.txn_link_session;
    memset(&confirm, 0, sizeof(confirm));
    confirm.link_session_id = session;
    confirm.tx_nonce = request.tx_nonce;
    header.message_type = AGENT_MSG_PAIR_CONFIRM;
    header.session = session;
    header.sequence = 1u;
    header.payload_length = 8u;
    op_count = 0u;
    size = 0u;
    CHECK(rx_pair_handle_pair_confirm(&pair, tx_mac, &header, &confirm, packet,
                                      sizeof(packet), &size, ops, &op_count));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(RX_PAIR_STATE_BONDED, pair.state);
    CHECK_EQ(RX_PAIR_PEER_ACTIVE, pair.peer_state);
    /* 事务已到终态：transaction 身份必须释放，不得残留 txn_valid/pending。 */
    CHECK(!pair.txn_valid);
    CHECK_EQ(0u, pair.txn_nonce);
    CHECK_EQ(0u, pair.txn_link_session);
    CHECK(!pair.pending.valid);

    /* R12 验证 → 已绑定稳态 IDLE。 */
    CHECK(rx_pair_notify_link_verified(&pair, pair.active.generation));
    CHECK_EQ(RX_PAIR_STATE_IDLE, pair.state);

    /* 同一 RX 运行周期内的第二次在线换绑：窗口必须能 arm 并降级明文 peer。 */
    memset(&rebind, 0, sizeof(rebind));
    rebind.reason = 0u;
    CHECK(rx_pair_handle_rebind_request(&pair, tx_mac, &rebind, &result));
    CHECK_EQ((uint8_t)AGENT_RESULT_ACCEPT, result);
    CHECK(pair.window_open);
    CHECK(pair.window_plain_armed);
    s_rx_test_now += RX_PAIR_WINDOW_PLAIN_ACK_DELAY_MS;
    op_count = 0u;
    CHECK(rx_pair_window_plain_peer_ops(&pair, s_rx_test_now, ops, &op_count));
    CHECK_EQ(2u, op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, ops[0]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PLAIN_PEER, ops[1]);
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    CHECK(!pair.window_plain_armed);
    return true;
}

/* SAFE_RECOVERY：只能由 CDC PAIR 显式授权清除，不得自动清除。 */
static bool test_rx_pair_safe_recovery_authorization(void)
{
    rx_pair_t pair;
    rx_test_pair_setup(&pair);

    pair.safe_recovery = true;
    pair.journal_recovery_needed = true;

    /* 加载 Bond 不得清除 safe_recovery。 */
    rx_pair_bond_t active;
    memset(&active, 0, sizeof(active));
    active.valid = true;
    active.generation = 5u;
    rx_pair_load_bond(&pair, &active, NULL);
    CHECK(pair.safe_recovery);
    CHECK(pair.journal_recovery_needed);

    /* 唯一退出路径：上位机经 CDC PAIR 显式授权（60 s 窗口）。 */
    rx_pair_authorize_repair(&pair);
    CHECK(!pair.safe_recovery);
    CHECK(!pair.journal_recovery_needed);
    CHECK(pair.window_open);
    CHECK(!pair.window_forever); /* 60 s 限时，不是常开 */
    return true;
}

/* =====================================================================
 * 协议 §6.9.3.1 §CRC-R 唯一恢复算法的反例测试（对应 12.2 A19 的 CRC 反例）
 * 协议强制：R0 → R1 → R2 → R3 是唯一恢复路径，有限、互斥、完备；
 * 「能上报 ≠ 恢复动作已正确」，判定与前滚必须逐条验证。
 * ===================================================================== */

/* 构造一条带合法 CRC 的记录。 */
static void bond_make_record(tx_bond_record_t *r, tx_bond_role_t role,
                             tx_erase_state_t erase, uint32_t generation)
{
    memset(r, 0, sizeof(*r));
    r->present = true;
    r->role = role;
    r->erase_state = erase;
    r->generation = generation;
    r->record_crc = tx_bond_record_crc(r);
    r->crc_valid = (tx_bond_record_crc(r) == r->record_crc);
}

/* R0（V1.8 §6.9.1.6 第 3 行四分支证据表）：journal CRC 损坏 → 不读取其
 * 任何字段、绝不重建、绝不前滚，一律按记录自身字段收敛。
 * 本用例覆盖 ③（仅 PENDING 残留）与 ②（存在 ACTIVE_UNVERIFIED）。 */
static bool test_tx_bond_crc_r0_journal_discard(void)
{
    tx_bond_t bond;
    tx_bond_init(&bond, NULL);

    /* journal 字段填满垃圾但 CRC 不可信；记录侧只有恰一条 PENDING。 */
    bond.journal.txn_kind = TX_TXN_ROLLBACK_SWAP;
    bond.journal.txn_step = TX_TXN_S4_POINTERS_SWAPPED;
    bond.journal.target_gen = 99u;
    bond.journal.source_gen = 88u;
    bond.journal.crc_valid = false;
    bond_make_record(&bond.slots[0], TX_BOND_ROLE_PENDING, TX_ERASE_KEEP, 3u);

    /* 分支③：无 active、仅 PENDING → 按第 12–13 行丢弃，不得按 journal 的
     * J2 字段前滚，也不得清零 journal（现场保留）。 */
    CHECK_EQ(TX_CRC_R_R0_PENDING_ONLY, tx_bond_recover(&bond));
    /* R0 确实执行过：journal CRC 失败计数 +1。 */
    CHECK_EQ(1u, bond.journal_crc_fail_count);
    /* ③ 不置 journal_recovery_needed（该标志只在 ①② 置位）。 */
    CHECK(!bond.journal_recovery_needed);
    CHECK(!bond.safe_recovery);
    /* 记录不得被擦除或改写；journal 字段不得被前滚改写。 */
    CHECK(bond.slots[0].present);
    CHECK_EQ(3u, bond.slots[0].generation);
    CHECK_EQ((int)TX_TXN_ROLLBACK_SWAP, (int)bond.journal.txn_kind);

    /* 分支②：指针完好且存在 ACTIVE_UNVERIFIED → 按第 14 行 P4 收敛，
     * 置 journal_recovery_needed，journal 归一为清零态。 */
    tx_bond_init(&bond, NULL);
    bond.journal.txn_kind = TX_TXN_PVL_COMMIT;
    bond.journal.txn_step = TX_TXN_S2_SOURCE_MARKED;
    bond.journal.crc_valid = false;
    bond_make_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                     TX_ERASE_KEEP, 5u);
    bond.active_gen = 5u;
    CHECK_EQ(TX_CRC_R_R0_STABLE_UNVER, tx_bond_recover(&bond));
    CHECK(bond.journal_recovery_needed);
    CHECK_EQ((int)TX_TXN_NONE, (int)bond.journal.txn_kind);
    CHECK(!bond.safe_recovery);
    /* 绝不前滚：ACTIVE_UNVERIFIED 记录原样保留。 */
    CHECK_EQ(5u, bond.slots[0].generation);
    return true;
}

/* R1：任一记录级 CRC 失败 → 直接 SAFE_RECOVERY，不得进入 R2。 */
static bool test_tx_bond_crc_r1_record_gate(void)
{
    tx_bond_t bond;
    tx_bond_init(&bond, NULL);

    /* journal 可信、空闲。 */
    bond.journal.crc_valid = true;
    bond.journal.txn_kind = TX_TXN_NONE;
    bond.journal.txn_step = TX_TXN_S0_IDLE;

    /* 一条看似合法的 ACTIVE_VERIFIED（ST-5），但记录 CRC 不可信。 */
    bond_make_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_VERIFIED, TX_ERASE_KEEP, 7u);
    bond.active_gen = 7u;
    bond.slots[0].generation = 8u; /* 改字段不重算 CRC → 不可信 */
    bond.slots[0].crc_valid = (tx_bond_record_crc(&bond.slots[0]) ==
                               bond.slots[0].record_crc);
    CHECK(!bond.slots[0].crc_valid);

    /* 若没有 R1 前置门，R2 序 7 会把它当成稳定态收敛；必须直接 SAFE_RECOVERY。 */
    CHECK_EQ(TX_CRC_R_SAFE_RECOVERY, tx_bond_recover(&bond));
    CHECK(bond.safe_recovery);
    /* 保留现场：不擦除、不改写、不复用。 */
    CHECK(bond.slots[0].present);
    CHECK_EQ(8u, bond.slots[0].generation);
    return true;
}

/* R0④→R2 序 1：journal 损坏但 ④ 重扫后，恰一条 ROLLBACK_BACKUP +
 * DELETE_PENDING 且 backup_gen != 0 → J3 前滚。 */
static bool test_tx_bond_crc_r2_j3_resume(void)
{
    tx_bond_t bond;
    tx_bond_init(&bond, NULL);
    bond.journal.crc_valid = false; /* 无 active、无 unver → R0④ 清零后重扫 */

    bond_make_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_VERIFIED, TX_ERASE_KEEP, 7u);
    bond_make_record(&bond.slots[1], TX_BOND_ROLE_ROLLBACK_BACKUP,
                     TX_ERASE_DELETE_PENDING, 5u);
    bond.active_gen = 7u;
    bond.backup_gen = 5u;

    CHECK_EQ(TX_CRC_R_J3_RESUME, tx_bond_recover(&bond));
    CHECK(!bond.safe_recovery);
    /* ④ 不置 journal_recovery_needed（只有 ①② 置位）。 */
    CHECK(!bond.journal_recovery_needed);
    return true;
}

/* V1.8 P1 直通道：journal 可信、显示 J2 停在 S2 → 按 txn_step 前滚至 S5。
 * （旧口径「journal CRC 损坏 → R0 委托 R2 序 2」已废止：存在
 * ACTIVE_UNVERIFIED 的损坏现场一律先命中 R0 ②（第 14 行收敛）。） */
static bool test_tx_bond_crc_r2_j2_resume(void)
{
    tx_bond_t bond;
    tx_bond_init(&bond, NULL);
    bond.journal.crc_valid = true;
    bond.journal.txn_kind = TX_TXN_ROLLBACK_SWAP;
    bond.journal.txn_step = TX_TXN_S2_SOURCE_MARKED;
    bond.journal.target_gen = 4u;
    bond.journal.source_gen = 9u;

    bond_make_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_UNVERIFIED, TX_ERASE_KEEP, 9u);
    bond_make_record(&bond.slots[1], TX_BOND_ROLE_ROLLBACK_BACKUP, TX_ERASE_KEEP, 4u);
    bond.active_gen = 9u;
    bond.backup_gen = 4u;

    CHECK_EQ(TX_CRC_R_J2_RESUME, tx_bond_recover(&bond));
    CHECK(!bond.safe_recovery);
    /* 前滚不动 journal_recovery_needed，也不清记录。 */
    CHECK(!bond.journal_recovery_needed);
    CHECK(bond.txn_phase_in);
    return true;
}

/* R2 序 4：≥ 2 条 DELETE_PENDING → 证据矛盾。 */
static bool test_tx_bond_crc_r2_conflict(void)
{
    tx_bond_t bond;
    tx_bond_init(&bond, NULL);
    bond.journal.crc_valid = false;

    bond_make_record(&bond.slots[0], TX_BOND_ROLE_ROLLBACK_BACKUP,
                     TX_ERASE_DELETE_PENDING, 3u);
    bond_make_record(&bond.slots[1], TX_BOND_ROLE_ROLLBACK_BACKUP,
                     TX_ERASE_DELETE_PENDING, 4u);
    bond.backup_gen = 4u;

    /* 序 1 要求恰一条 DELETE_PENDING，两条则不满足；序 4 判证据矛盾。 */
    CHECK_EQ(TX_CRC_R_CONFLICT, tx_bond_recover(&bond));
    return true;
}

/* V1.8：可信 journal（NONE/S0）但记录组合不在白名单内 → 交 R2 → 序 8
 * SAFE_RECOVERY。（旧序 6「IN_TXN + KEEP → AMBIGUOUS」在 V1.8 的 NONE/S0
 * 分支里已先复位 txn_phase_in，该现场统一收敛到 SAFE，不再单列 AMBIGUOUS。） */
static bool test_tx_bond_crc_r2_ambiguous(void)
{
    tx_bond_t bond;
    tx_bond_init(&bond, NULL);
    bond.journal.crc_valid = true;
    bond.journal.txn_kind = TX_TXN_NONE;
    bond.journal.txn_step = TX_TXN_S0_IDLE;
    bond.txn_phase_in = true;

    /* 两条 CANDIDATE：白名单里没有 CANDIDATE 稳定态 → ST_NONE → 序 8 SAFE。 */
    bond_make_record(&bond.slots[0], TX_BOND_ROLE_CANDIDATE, TX_ERASE_KEEP, 7u);
    bond_make_record(&bond.slots[1], TX_BOND_ROLE_CANDIDATE, TX_ERASE_KEEP, 8u);
    bond.active_gen = 0u;
    bond.backup_gen = 0u;

    CHECK_EQ(TX_CRC_R_SAFE_RECOVERY, tx_bond_recover(&bond));
    CHECK(bond.safe_recovery);
    return true;
}

/* R2 序 8：记录组合不在白名单内 → SAFE_RECOVERY。 */
static bool test_tx_bond_crc_r2_unknown_combination(void)
{
    tx_bond_t bond;
    tx_bond_init(&bond, NULL);
    bond.journal.crc_valid = false;

    /* 两条 PENDING：白名单只有「恰一条 PENDING」，两条不属于任何稳定态。 */
    bond_make_record(&bond.slots[0], TX_BOND_ROLE_PENDING, TX_ERASE_KEEP, 3u);
    bond_make_record(&bond.slots[1], TX_BOND_ROLE_PENDING, TX_ERASE_KEEP, 4u);

    CHECK_EQ(TX_CRC_R_SAFE_RECOVERY, tx_bond_recover(&bond));
    CHECK(bond.safe_recovery);
    return true;
}

/* R3：safe_recovery 不得自动清除，连续重启/超时/心跳恢复一律无效。 */
static bool test_tx_bond_safe_recovery_not_auto_cleared(void)
{
    tx_bond_t bond;
    tx_bond_init(&bond, NULL);
    bond.journal.crc_valid = false;
    bond_make_record(&bond.slots[0], TX_BOND_ROLE_PENDING, TX_ERASE_KEEP, 3u);
    bond_make_record(&bond.slots[1], TX_BOND_ROLE_PENDING, TX_ERASE_KEEP, 4u);
    CHECK_EQ(TX_CRC_R_SAFE_RECOVERY, tx_bond_recover(&bond));
    CHECK(bond.safe_recovery);

    /* 模拟多次重启恢复：safe_recovery 必须保持，直到 CDC PAIR 显式授权。 */
    for (int i = 0; i < 3; ++i) {
        bond.journal.crc_valid = true;
        bond.journal.txn_kind = TX_TXN_NONE;
        bond.journal.txn_step = TX_TXN_S0_IDLE;
        (void)tx_bond_recover(&bond);
        CHECK(bond.safe_recovery);
    }
    return true;
}

/* =====================================================================
 * 双端闭环配对测试：TX 状态机 ↔ RX 状态机，用内存管道传递真实编码的报文。
 * 目的：在无实板时验证双端协议确实匹配（命令值、flags、nonce 回显、
 * ack 精确匹配、S5B 落盘顺序、T1 四项校验）。
 * ===================================================================== */

static uint32_t s_loop_now;
static uint32_t s_loop_rng;

static uint32_t loop_now_ms(void *user)
{
    (void)user;
    return s_loop_now;
}

static uint32_t loop_random32(void *user)
{
    (void)user;
    s_loop_rng = s_loop_rng * 1664525u + 1013904223u;
    return s_loop_rng;
}

static void loop_fill_lmk(void *user, uint8_t lmk[AGENT_PROTOCOL_LMK_SIZE])
{
    (void)user;
    for (uint32_t i = 0; i < AGENT_PROTOCOL_LMK_SIZE; ++i) {
        lmk[i] = (uint8_t)(0xA0u + i);
    }
}

/* 完整配对握手：advertise → pair_request → pair_response → COMMITTING。 */
static bool test_loopback_pairing_handshake(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t rx;
    tx_pair_t txp;
    tx_bond_t txb;
    tx_link_t txl;
    tx_outbox_t outbox;
    tx_op_plan_t plan;
    tx_hooks_t th = {loop_now_ms, loop_random32, NULL, NULL};
    rx_pair_hooks_t rh = {loop_now_ms, loop_random32, loop_fill_lmk, NULL};

    s_loop_now = 1000u;
    s_loop_rng = 0x2468ACE0u;

    rx_pair_init(&rx, &rh);
    rx_pair_load_bond(&rx, NULL, NULL);
    memcpy(rx.self_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    rx.channel = 1u;
    rx.capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    rx.firmware_version = 0x00010000u;

    tx_bond_init(&txb, &th);
    (void)tx_bond_load(&txb);
    tx_link_init(&txl, &th);
    tx_pair_init(&txp, &th);
    tx_outbox_init(&outbox);
    memset(&txl.config, 0, sizeof(txl.config));
    memcpy(txl.config.self_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    txl.config.capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    txl.config.channel_pc = 1u;
    txl.config.firmware_version = 0x00010000u;
    txl.config.audio_format = AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS;
    txl.channel = 1u;

    /* TX 未配对 → 进入 SCAN。 */
    tx_pair_start(&txp, &txb, &txl, &outbox);
    CHECK_EQ(TX_PAIR_STATE_SCAN, txp.state);
    CHECK_EQ(0u, outbox.count);

    /* RX 广播 pair_advertise → TX 应立即发 pair_request。 */
    agent_pair_advertise_payload_t adv;
    memset(&adv, 0, sizeof(adv));
    memcpy(adv.device_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    adv.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    adv.capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    adv.firmware_version = 0x00010000u;
    agent_packet_header_t ah;
    memset(&ah, 0, sizeof(ah));
    ah.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    ah.message_type = AGENT_MSG_PAIR_ADVERTISE;
    ah.sequence = 1u;
    ah.payload_length = 16u;

    tx_pair_handle_advertise(&txp, &txb, &txl, &ah, &adv, &outbox);
    CHECK_EQ(TX_PAIR_STATE_AWAIT_CONFIRM, txp.state);
    CHECK_EQ(0u, outbox.count);
    CHECK(txp.rx_mac_valid);

    /* 发现不等于授权发送：用户确认后先安装明文 peer，计划成功才发请求。 */
    CHECK(tx_pair_confirm_target(&txp, &txb, &txl, &outbox, &plan));
    CHECK_EQ(TX_PAIR_STATE_PREPARING_PEER, txp.state);
    CHECK_EQ(0u, outbox.count);
    CHECK_EQ(2u, plan.count);
    CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, plan.entries[0].op);
    CHECK_EQ(TX_OP_ESPNOW_ADD_PEER, plan.entries[1].op);
    CHECK(plan.entries[1].lmk == NULL);
    CHECK_EQ(0, memcmp(plan.entries[1].mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE));
    tx_op_result_t tx_ok;
    memset(&tx_ok, 0, sizeof(tx_ok));
    tx_ok.all_ok = true;
    tx_pair_apply_ops_result(&txp, &txb, &txl, &outbox, &tx_ok, &plan);
    CHECK_EQ(TX_PAIR_STATE_REQUEST_SENT, txp.state);
    CHECK_EQ(1u, outbox.count);

    /* 解出 TX 真正编码的 pair_request，交给 RX。 */
    const tx_outbox_entry_t *entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    agent_packet_header_t req_header;
    agent_payload_view_t view;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size, &req_header, &view));
    CHECK_EQ(AGENT_MSG_PAIR_REQUEST, req_header.message_type);
    /* 协议 §4.3：pair_request 是可靠请求，flags = RELIABLE|ACK_REQUEST。 */
    CHECK_EQ(AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST,
             req_header.flags);
    CHECK_EQ(16u, view.length);
    agent_pair_request_payload_t request;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_pair_request(view.data, view.length, &request));
    CHECK_EQ(AGENT_PROTOCOL_VERSION, request.protocol_version);
    CHECK(request.tx_nonce != 0u);

    /* RX 接受并产出 PENDING 落盘计划（V1.8 S5B）。 */
    uint8_t response_packet[64];
    size_t response_size = 0;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    CHECK(rx_pair_handle_pair_request(&rx, tx_mac, &req_header, &request,
                                      response_packet, sizeof(response_packet),
                                      &response_size, ops, &op_count));
    CHECK_EQ(2u, op_count);
    CHECK_EQ(RX_PAIR_OP_NVS_WRITE_PENDING, ops[0]);
    CHECK_EQ(RX_PAIR_OP_NVS_COMMIT, ops[1]);
    /* 落盘计划未结算前不得 bonded。 */
    CHECK(!rx_pair_is_bonded(&rx));

    rx_pair_op_result_t ok;
    memset(&ok, 0, sizeof(ok));
    ok.all_ok = true;
    rx_pair_apply_ops_result(&rx, &ok);
    CHECK(rx.pending_persisted);
    CHECK(!rx_pair_is_bonded(&rx)); /* 提升必须等 pair_confirm */
    /* 模拟首个 PAIR_RESPONSE 的真实成功完成事件：先 R5，再在 R7 安装候选。 */
    CHECK(rx_test_establish_candidate(&rx, s_loop_now));

    /* 把 RX 的 pair_response 交给 TX，验证 T1 四项校验全部通过。 */
    agent_packet_header_t resp_header;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_decode(response_packet,
                                                      response_size, &resp_header,
                                                      &view));
    CHECK_EQ(AGENT_MSG_PAIR_RESPONSE, resp_header.message_type);
    /* 协议 §6.9.1.9 T1 ③：公共头 flags 必须 == 0x0005。 */
    CHECK_EQ(AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_RESPONSE,
             resp_header.flags);
    /* T1 ④：公共头 ack 必须精确匹配本次 pair_request 占用的 sequence。 */
    CHECK_EQ(txp.request_sequence, resp_header.ack);
    agent_pair_response_payload_t response;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_pair_response(view.data, view.length, &response));
    CHECK_EQ(AGENT_RESULT_ACCEPT, response.result);
    /* T1 ②：负载 tx_nonce 回显 == 本次值。 */
    CHECK_EQ(txp.tx_nonce, response.tx_nonce);
    CHECK(response.link_session_id != 0u);

    tx_pair_handle_response(&txp, &txb, &txl, &resp_header, &response, rx_mac,
                            &outbox, &plan);
    /* T1 全部通过 → 进入 T3+T4：NVS 先行 + 确定性换钥。 */
    CHECK_EQ(TX_PAIR_STATE_COMMITTING, txp.state);
    CHECK(plan.count >= 4u);
    CHECK_EQ(TX_OP_NVS_WRITE_PENDING, plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, plan.entries[1].op);
    CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, plan.entries[2].op);
    CHECK_EQ(TX_OP_ESPNOW_ADD_PEER, plan.entries[3].op);
    /* 换钥的 LMK 必须来自 pair_response 下发值。 */
    CHECK_EQ(0, memcmp(plan.entries[3].lmk, response.lmk, AGENT_PROTOCOL_LMK_SIZE));

    /* T3/T4 结算成功后才允许把候选世代交给 TX-LINK。随后真实走完
     * T5 pair_confirm → T6 ACCEPT → 首次 LINK_REQUEST，直接检查线上负载，
     * 防止内部 Bond 已为 gen=1 而出站请求仍错误携带 gen=0。 */
    memset(&tx_ok, 0, sizeof(tx_ok));
    tx_ok.all_ok = true;
    tx_pair_apply_ops_result(&txp, &txb, &txl, &outbox, &tx_ok, &plan);
    CHECK_EQ(TX_PAIR_STATE_CONFIRMING, txp.state);
    CHECK_EQ(response.bond_generation, txl.bond_generation);

    /* 方案 B：收到首个有效 pair_response 后强制等待 T_PAIR_CONFIRM_DELAY
     * 才允许发首个加密 pair_confirm。 */
    tx_outbox_clear(&outbox);
    s_loop_now += TX_T_PAIR_CONFIRM_DELAY_MS - 1u;
    tx_pair_tick(&txp, &txb, &txl, &outbox, &plan);
    CHECK_EQ(0u, outbox.count);
    s_loop_now += 1u;
    tx_pair_tick(&txp, &txb, &txl, &outbox, &plan);
    CHECK_EQ(1u, outbox.count);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    agent_packet_header_t confirm_header;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size, &confirm_header, &view));
    CHECK_EQ(AGENT_MSG_PAIR_CONFIRM, confirm_header.message_type);
    agent_pair_confirm_payload_t confirm;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_pair_confirm(view.data, view.length, &confirm));
    CHECK_EQ(response.link_session_id, confirm.link_session_id);
    CHECK_EQ(response.link_session_id, confirm_header.session);

    agent_ack_payload_t confirm_ack;
    memset(&confirm_ack, 0, sizeof(confirm_ack));
    confirm_ack.original_message_type = AGENT_MSG_PAIR_CONFIRM;
    confirm_ack.original_sequence = confirm_header.sequence;
    confirm_ack.result = AGENT_RESULT_ACCEPT;
    confirm_ack.generation = response.bond_generation;
    agent_packet_header_t ack_header;
    memset(&ack_header, 0, sizeof(ack_header));
    ack_header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    ack_header.message_type = AGENT_MSG_ACK;
    ack_header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                       AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    ack_header.sequence = 1u;
    ack_header.ack = confirm_header.sequence;

    tx_outbox_clear(&outbox);
    tx_pair_handle_ack(&txp, &txb, &txl, &ack_header, &confirm_ack,
                       &outbox, &plan);
    CHECK_EQ(TX_PAIR_STATE_VERIFYING, txp.state);
    CHECK_EQ(0u, txp.pair_success_count);
    CHECK(!txp.notify_success);
    CHECK(!txp.bond_verified);
    CHECK(!txb.bond_verified);
    CHECK_EQ(1u, outbox.count);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    agent_packet_header_t link_header;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size, &link_header, &view));
    CHECK_EQ(AGENT_MSG_LINK_REQUEST, link_header.message_type);
    agent_link_request_payload_t link_request;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_link_request(view.data, view.length, &link_request));
    CHECK_EQ(0u, link_request.link_session_id);
    CHECK_EQ(0u, link_header.session);
    CHECK_EQ(response.bond_generation, link_request.bond_generation);
    CHECK(link_request.tx_nonce != 0u);

    /* 首个 SGL ACCEPT 后必须停止常规重发。按目标 glue 的真实顺序先交
     * TX-PAIR 完成 T8，再交 TX-LINK 采用 session 并武装 T_LINK_READY。 */
    agent_packet_header_t link_ack_header;
    memset(&link_ack_header, 0, sizeof(link_ack_header));
    link_ack_header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    link_ack_header.message_type = AGENT_MSG_LINK_ACK;
    link_ack_header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                            AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    link_ack_header.sequence = 2u;
    link_ack_header.ack = link_header.sequence;
    agent_link_ack_payload_t link_ack;
    memset(&link_ack, 0, sizeof(link_ack));
    link_ack.result = AGENT_RESULT_ACCEPT;
    link_ack.channel = 1u;
    link_ack.link_session_id = 0x10203040u;
    link_ack.tx_nonce = link_request.tx_nonce;
    link_ack.bond_generation = response.bond_generation;

    tx_outbox_clear(&outbox);
    memset(&plan, 0, sizeof(plan));
    tx_pair_handle_link_ack(&txp, &txb, &txl, &link_ack_header, &link_ack,
                            &outbox, &plan);
    CHECK_EQ(TX_PAIR_STATE_VERIFIED, txp.state);
    CHECK(txp.bond_verified);
    CHECK(txb.bond_verified);
    CHECK_EQ(1u, txp.pair_success_count);
    CHECK(tx_pair_take_success_notify(&txp));
    CHECK(!tx_pair_take_success_notify(&txp));
    CHECK(tx_link_handle_link_ack(&txl, &link_ack_header, &link_ack,
                                  &outbox, &plan));
    CHECK(txl.link_ready_armed);
    CHECK_EQ(link_ack.link_session_id, txl.link_session_id);
    CHECK_EQ(0u, outbox.count);

    /* 旧缺陷会在这里产出第二个 LINK_REQUEST(session != 0)。 */
    uint32_t accepted_request_count = txl.link_request_count;
    s_loop_now += TX_LINK_REQ_INTERVAL_MS;
    (void)tx_link_tick(&txl, &outbox, &plan);
    CHECK_EQ(0u, outbox.count);
    CHECK_EQ(accepted_request_count, txl.link_request_count);
    CHECK(!tx_link_is_ready(&txl));

    /* ACCEPT 后 500 ms 就必须在 T_LINK_READY 等待期内产出新 session
     * heartbeat；该真实业务包要在 RX 的 1500 ms 看门狗之前完成 R12。 */
    s_loop_now += TX_HEARTBEAT_PERIOD_MS - TX_LINK_REQ_INTERVAL_MS;
    tx_link_tick_result_t link_tick = tx_link_tick(&txl, &outbox, &plan);
    CHECK(link_tick.heartbeat_sent);
    CHECK(!tx_link_is_ready(&txl));
    CHECK(txl.link_ready_armed);
    CHECK_EQ(accepted_request_count, txl.link_request_count);
    CHECK_EQ(1u, outbox.count);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size, &link_header, &view));
    CHECK_EQ(AGENT_MSG_HEARTBEAT, link_header.message_type);
    CHECK_EQ(link_ack.link_session_id, link_header.session);
    agent_heartbeat_payload_t heartbeat;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_heartbeat(view.data, view.length, &heartbeat));
    CHECK_EQ(link_ack.link_session_id, heartbeat.link_session_id);

    /* 1500 ms 原窗口不变；到期进入 READY 时仍按 500 ms 独立周期保活。 */
    tx_outbox_clear(&outbox);
    s_loop_now += TX_T_LINK_READY_MS - TX_HEARTBEAT_PERIOD_MS;
    link_tick = tx_link_tick(&txl, &outbox, &plan);
    CHECK(link_tick.link_ready_changed);
    CHECK(link_tick.heartbeat_sent);
    CHECK(tx_link_is_ready(&txl));
    CHECK_EQ(1u, outbox.count);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size, &link_header, &view));
    CHECK_EQ(AGENT_MSG_HEARTBEAT, link_header.message_type);
    CHECK_EQ(link_ack.link_session_id, link_header.session);
    return true;
}

static void loop_init_tx_link(tx_link_t *link, tx_outbox_t *outbox,
                              const tx_hooks_t *hooks,
                              const uint8_t self_mac[AGENT_PROTOCOL_MAC_SIZE],
                              const uint8_t peer_mac[AGENT_PROTOCOL_MAC_SIZE],
                              uint32_t bond_generation)
{
    tx_link_config_t config;
    memset(&config, 0, sizeof(config));
    memcpy(config.self_mac, self_mac, AGENT_PROTOCOL_MAC_SIZE);
    memcpy(config.peer_mac, peer_mac, AGENT_PROTOCOL_MAC_SIZE);
    config.peer_mac_valid = true;
    config.bond_generation = bond_generation;
    config.channel_pc = 1u;
    config.capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    config.firmware_version = 0x00010000u;
    config.audio_format = AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS;
    tx_link_init(link, hooks);
    tx_outbox_init(outbox);
    tx_link_configure(link, &config);
}

static bool loop_decode_link_request(const tx_outbox_t *outbox,
                                     agent_packet_header_t *header,
                                     agent_link_request_payload_t *payload)
{
    const tx_outbox_entry_t *entry = tx_outbox_peek(outbox);
    CHECK(entry != NULL);
    agent_payload_view_t view;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size, header, &view));
    CHECK_EQ(AGENT_MSG_LINK_REQUEST, header->message_type);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_link_request(view.data, view.length, payload));
    return true;
}

static void loop_make_link_accept(const agent_packet_header_t *request_header,
                                  const agent_link_request_payload_t *request,
                                  uint8_t channel, uint32_t link_session_id,
                                  agent_packet_header_t *ack_header,
                                  agent_link_ack_payload_t *ack)
{
    memset(ack_header, 0, sizeof(*ack_header));
    ack_header->version = (uint8_t)AGENT_PROTOCOL_VERSION;
    ack_header->message_type = AGENT_MSG_LINK_ACK;
    ack_header->flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                        AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    ack_header->sequence = request_header->sequence + 100u;
    ack_header->ack = request_header->sequence;
    memset(ack, 0, sizeof(*ack));
    ack->result = AGENT_RESULT_ACCEPT;
    ack->channel = channel;
    ack->link_session_id = link_session_id;
    ack->tx_nonce = request->tx_nonce;
    ack->bond_generation = request->bond_generation;
}

/* ---------------- 已绑定 TX 显式重绑与提升前恢复 ---------------- */

typedef struct {
    tx_pair_t pair;
    tx_bond_t bond;
    tx_link_t link;
    tx_outbox_t outbox;
    tx_op_plan_t plan;
    tx_hooks_t hooks;
} tx_rebind_fixture_t;

/* 构造一条记录级 CRC 真正可信的旧 ACTIVE_VERIFIED。crc_valid 本身纳入 CRC，
 * 必须先置 true 再封存，不能用「false 时算 CRC、随后置 true」的旧测试写法。 */
static void rebind_fixture_init(tx_rebind_fixture_t *fixture,
                                const uint8_t self_mac[AGENT_PROTOCOL_MAC_SIZE],
                                const uint8_t active_mac[AGENT_PROTOCOL_MAC_SIZE],
                                uint32_t active_generation)
{
    tx_bond_record_t *active;

    memset(fixture, 0, sizeof(*fixture));
    fixture->hooks.now_ms = loop_now_ms;
    fixture->hooks.random32 = loop_random32;
    tx_bond_init(&fixture->bond, &fixture->hooks);
    active = &fixture->bond.slots[0];
    active->present = true;
    active->crc_valid = true;
    active->role = TX_BOND_ROLE_ACTIVE_VERIFIED;
    active->erase_state = TX_ERASE_KEEP;
    active->generation = active_generation;
    active->link_session = 0x13572468u;
    memcpy(active->mac, active_mac, AGENT_PROTOCOL_MAC_SIZE);
    for (uint32_t i = 0u; i < AGENT_PROTOCOL_LMK_SIZE; ++i) {
        active->lmk[i] = (uint8_t)(0x40u + i);
    }
    active->record_crc = tx_bond_record_crc(active);
    fixture->bond.active_gen = active_generation;
    fixture->bond.channel_pc = TX_CHANNEL_PC_DEFAULT;

    loop_init_tx_link(&fixture->link, &fixture->outbox, &fixture->hooks,
                      self_mac, active_mac, active_generation);
    tx_pair_init(&fixture->pair, &fixture->hooks);
}

static void rebind_make_advertise(
    const uint8_t candidate_mac[AGENT_PROTOCOL_MAC_SIZE],
    agent_packet_header_t *header, agent_pair_advertise_payload_t *payload)
{
    memset(header, 0, sizeof(*header));
    header->version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header->message_type = AGENT_MSG_PAIR_ADVERTISE;
    header->sequence = 1u;
    header->payload_length = 16u;
    memset(payload, 0, sizeof(*payload));
    memcpy(payload->device_mac, candidate_mac, AGENT_PROTOCOL_MAC_SIZE);
    payload->protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    payload->capability_bitmap = AGENT_CAP_PAIR_LMK_V1 |
                                 AGENT_CAP_UNIFIED_ACK_V1;
    payload->firmware_version = 0x00010000u;
}

/* 唯一候选：重复广播不刷新观察窗，窗满后自动准备明文 peer并发送请求。 */
static bool test_tx_single_candidate_auto_pairs(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x84, 0xC7, 0xBB, 0x77, 0x9A, 0x54};
    static const uint8_t old_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 1};
    static const uint8_t new_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 2};
    tx_rebind_fixture_t fixture;
    agent_packet_header_t advertise_header;
    agent_pair_advertise_payload_t advertise;
    tx_op_result_t ok = {true, TX_OP_NONE, 0};

    s_loop_now = 30000u;
    rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
    tx_pair_set_auto_single_candidate(&fixture.pair, true);
    tx_pair_start(&fixture.pair, &fixture.bond, &fixture.link,
                  &fixture.outbox);
    CHECK_EQ(TX_PAIR_STATE_SCAN, fixture.pair.state);
    rebind_make_advertise(new_rx, &advertise_header, &advertise);
    tx_pair_handle_advertise(&fixture.pair, &fixture.bond, &fixture.link,
                             &advertise_header, &advertise, &fixture.outbox);
    CHECK_EQ(TX_PAIR_STATE_AWAIT_CONFIRM, fixture.pair.state);
    CHECK_EQ(1u, fixture.pair.discovered_candidate_count);
    CHECK_EQ(0u, fixture.outbox.count);

    s_loop_now += 1000u;
    advertise_header.sequence++;
    tx_pair_handle_advertise(&fixture.pair, &fixture.bond, &fixture.link,
                             &advertise_header, &advertise, &fixture.outbox);
    CHECK_EQ(1u, fixture.pair.discovered_candidate_count);
    CHECK_EQ(30000u, fixture.pair.candidate_first_seen_ms);
    s_loop_now = 30000u + TX_PAIR_UNIQUE_WINDOW_MS - 1u;
    tx_pair_tick(&fixture.pair, &fixture.bond, &fixture.link,
                 &fixture.outbox, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_AWAIT_CONFIRM, fixture.pair.state);
    CHECK_EQ(0u, fixture.pair.pair_auto_confirm_count);
    CHECK_EQ(0u, fixture.outbox.count);

    s_loop_now = 30000u + TX_PAIR_UNIQUE_WINDOW_MS;
    tx_pair_tick(&fixture.pair, &fixture.bond, &fixture.link,
                 &fixture.outbox, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_PREPARING_PEER, fixture.pair.state);
    CHECK_EQ(1u, fixture.pair.pair_auto_confirm_count);
    CHECK_EQ(3u, fixture.plan.count);
    CHECK_EQ(TX_OP_ESPNOW_ADD_PEER, fixture.plan.entries[2].op);
    CHECK(fixture.plan.entries[2].lmk == NULL);
    CHECK_EQ(0, memcmp(fixture.plan.entries[2].mac, new_rx,
                       AGENT_PROTOCOL_MAC_SIZE));
    CHECK_EQ(0u, fixture.outbox.count);

    tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                             &fixture.outbox, &ok, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_REQUEST_SENT, fixture.pair.state);
    CHECK_EQ(1u, fixture.outbox.count);
    CHECK_EQ(1u, fixture.pair.pair_auto_confirm_count);
    return true;
}

/* 多候选：即使超过唯一性观察窗，也必须等待人工确认，且不得悄悄改选 MAC。 */
static bool test_tx_multiple_candidates_require_confirmation(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x84, 0xC7, 0xBB, 0x77, 0x9A, 0x54};
    static const uint8_t old_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 1};
    static const uint8_t first_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 2};
    static const uint8_t second_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 3};
    tx_rebind_fixture_t fixture;
    agent_packet_header_t advertise_header;
    agent_pair_advertise_payload_t advertise;

    s_loop_now = 40000u;
    rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
    tx_pair_set_auto_single_candidate(&fixture.pair, true);
    tx_pair_start(&fixture.pair, &fixture.bond, &fixture.link,
                  &fixture.outbox);
    rebind_make_advertise(first_rx, &advertise_header, &advertise);
    tx_pair_handle_advertise(&fixture.pair, &fixture.bond, &fixture.link,
                             &advertise_header, &advertise, &fixture.outbox);
    s_loop_now += 500u;
    rebind_make_advertise(second_rx, &advertise_header, &advertise);
    tx_pair_handle_advertise(&fixture.pair, &fixture.bond, &fixture.link,
                             &advertise_header, &advertise, &fixture.outbox);
    CHECK_EQ(2u, fixture.pair.discovered_candidate_count);
    CHECK_EQ(0, memcmp(fixture.pair.rx_mac, first_rx,
                       AGENT_PROTOCOL_MAC_SIZE));

    s_loop_now = 40000u + TX_PAIR_UNIQUE_WINDOW_MS + 1000u;
    tx_pair_tick(&fixture.pair, &fixture.bond, &fixture.link,
                 &fixture.outbox, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_AWAIT_CONFIRM, fixture.pair.state);
    CHECK_EQ(0u, fixture.pair.pair_auto_confirm_count);
    CHECK_EQ(0u, fixture.outbox.count);

    CHECK(tx_pair_confirm_target(&fixture.pair, &fixture.bond, &fixture.link,
                                 &fixture.outbox, &fixture.plan));
    CHECK_EQ(TX_PAIR_STATE_PREPARING_PEER, fixture.pair.state);
    CHECK_EQ(0u, fixture.pair.pair_auto_confirm_count);
    CHECK_EQ(TX_OP_ESPNOW_ADD_PEER, fixture.plan.entries[2].op);
    CHECK_EQ(0, memcmp(fixture.plan.entries[2].mac, first_rx,
                       AGENT_PROTOCOL_MAC_SIZE));
    return true;
}

/* 走到首个 PAIR_REQUEST 已编码入队，但尚未收到任何响应。 */
static bool rebind_prepare_request(
    tx_rebind_fixture_t *fixture,
    const uint8_t candidate_mac[AGENT_PROTOCOL_MAC_SIZE],
    agent_packet_header_t *request_header)
{
    agent_packet_header_t advertise_header;
    agent_pair_advertise_payload_t advertise;
    agent_payload_view_t view;
    const tx_outbox_entry_t *entry;
    tx_op_result_t ok = {true, TX_OP_NONE, 0};

    tx_pair_start(&fixture->pair, &fixture->bond, &fixture->link,
                  &fixture->outbox);
    CHECK_EQ(TX_PAIR_STATE_SCAN, fixture->pair.state);
    rebind_make_advertise(candidate_mac, &advertise_header, &advertise);
    tx_pair_handle_advertise(&fixture->pair, &fixture->bond, &fixture->link,
                             &advertise_header, &advertise, &fixture->outbox);
    CHECK_EQ(TX_PAIR_STATE_AWAIT_CONFIRM, fixture->pair.state);
    CHECK_EQ(0u, fixture->outbox.count);
    CHECK(tx_pair_confirm_target(&fixture->pair, &fixture->bond, &fixture->link,
                                 &fixture->outbox, &fixture->plan));
    CHECK_EQ(TX_PAIR_STATE_PREPARING_PEER, fixture->pair.state);
    CHECK_EQ(0u, fixture->outbox.count);
    tx_pair_apply_ops_result(&fixture->pair, &fixture->bond, &fixture->link,
                             &fixture->outbox, &ok, &fixture->plan);
    CHECK_EQ(TX_PAIR_STATE_REQUEST_SENT, fixture->pair.state);
    CHECK_EQ(1u, fixture->outbox.count);
    entry = tx_outbox_peek(&fixture->outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size, request_header,
                                   &view));
    CHECK_EQ(AGENT_MSG_PAIR_REQUEST, request_header->message_type);
    return true;
}

static void rebind_deliver_response(
    tx_rebind_fixture_t *fixture,
    const uint8_t candidate_mac[AGENT_PROTOCOL_MAC_SIZE],
    const agent_packet_header_t *request_header, uint8_t result,
    uint32_t generation, uint8_t channel)
{
    agent_packet_header_t response_header;
    agent_pair_response_payload_t response;

    memset(&response_header, 0, sizeof(response_header));
    response_header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    response_header.message_type = AGENT_MSG_PAIR_RESPONSE;
    response_header.flags = AGENT_PROTOCOL_FLAG_RELIABLE |
                            AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    response_header.sequence = request_header->sequence + 100u;
    response_header.ack = request_header->sequence;
    memset(&response, 0, sizeof(response));
    response.result = result;
    response.tx_nonce = fixture->pair.tx_nonce;
    response.bond_generation = generation;
    memcpy(response.device_mac, candidate_mac, AGENT_PROTOCOL_MAC_SIZE);
    response.firmware_version = 0x00010000u;
    if (result == AGENT_RESULT_ACCEPT) {
        response.channel = channel;
        response.link_session_id = 0x24681357u;
        for (uint32_t i = 0u; i < AGENT_PROTOCOL_LMK_SIZE; ++i) {
            response.lmk[i] = (uint8_t)(0x80u + i);
        }
    }
    tx_outbox_clear(&fixture->outbox); /* 请求已完成真实发送后才可能有响应。 */
    tx_pair_handle_response(&fixture->pair, &fixture->bond, &fixture->link,
                            &response_header, &response, candidate_mac,
                            &fixture->outbox, &fixture->plan);
}

static bool rebind_begin_commit(
    tx_rebind_fixture_t *fixture,
    const uint8_t candidate_mac[AGENT_PROTOCOL_MAC_SIZE],
    uint32_t generation, uint8_t channel)
{
    agent_packet_header_t request_header;

    CHECK(rebind_prepare_request(fixture, candidate_mac, &request_header));
    rebind_deliver_response(fixture, candidate_mac, &request_header,
                            AGENT_RESULT_ACCEPT, generation, channel);
    CHECK_EQ(TX_PAIR_STATE_COMMITTING, fixture->pair.state);
    CHECK_EQ(4u, fixture->plan.count);
    CHECK_EQ(TX_OP_NVS_WRITE_PENDING, fixture->plan.entries[0].op);
    CHECK_EQ(TX_OP_NVS_COMMIT, fixture->plan.entries[1].op);
    CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, fixture->plan.entries[2].op);
    CHECK_EQ(TX_OP_ESPNOW_ADD_PEER, fixture->plan.entries[3].op);
    CHECK(tx_bond_find(&fixture->bond, generation) != NULL);
    return true;
}

/* 未授权广播不得改状态；确认后也必须先成功安装明文 peer，才能发请求。 */
static bool test_tx_rebind_authorization_and_plaintext_peer(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x84, 0xC7, 0xBB, 0x77, 0x9A, 0x54};
    static const uint8_t old_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 1};
    static const uint8_t new_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 2};
    tx_rebind_fixture_t fixture;
    tx_bond_record_t old_record;
    agent_packet_header_t advertise_header;
    agent_pair_advertise_payload_t advertise;
    tx_op_result_t ok = {true, TX_OP_NONE, 0};

    s_loop_now = 10000u;
    s_loop_rng = 0x10203040u;
    rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
    tx_link_start(&fixture.link, 0u, TX_LINK_REQ_ATTEMPTS_L1,
                  &fixture.outbox, &fixture.plan);
    CHECK_EQ(1u, fixture.outbox.count);
    old_record = fixture.bond.slots[0];
    rebind_make_advertise(new_rx, &advertise_header, &advertise);

    /* IDLE 的已绑定 TX 即使收到广播，也不得自动进入重绑。 */
    tx_pair_handle_advertise(&fixture.pair, &fixture.bond, &fixture.link,
                             &advertise_header, &advertise, &fixture.outbox);
    CHECK_EQ(TX_PAIR_STATE_IDLE, fixture.pair.state);
    CHECK_EQ(1u, fixture.outbox.count);
    CHECK(!fixture.pair.rx_mac_valid);
    CHECK_EQ(0, memcmp(&old_record, &fixture.bond.slots[0], sizeof(old_record)));

    /* 显式授权只暂停旧建链并扫描，不删除旧 Bond。 */
    tx_pair_start(&fixture.pair, &fixture.bond, &fixture.link,
                  &fixture.outbox);
    CHECK_EQ(TX_PAIR_STATE_SCAN, fixture.pair.state);
    CHECK_EQ(TX_LINK_STOPPED, fixture.link.state);
    CHECK_EQ(0u, fixture.outbox.count);
    CHECK(!fixture.link.config.peer_mac_valid);
    CHECK_EQ(5u, fixture.bond.active_gen);
    CHECK_EQ(0, memcmp(&old_record, &fixture.bond.slots[0], sizeof(old_record)));

    tx_pair_handle_advertise(&fixture.pair, &fixture.bond, &fixture.link,
                             &advertise_header, &advertise, &fixture.outbox);
    CHECK_EQ(TX_PAIR_STATE_AWAIT_CONFIRM, fixture.pair.state);
    CHECK_EQ(0u, fixture.outbox.count);
    CHECK(tx_pair_confirm_target(&fixture.pair, &fixture.bond, &fixture.link,
                                 &fixture.outbox, &fixture.plan));
    CHECK_EQ(3u, fixture.plan.count);
    CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, fixture.plan.entries[0].op);
    CHECK_EQ(0, memcmp(fixture.plan.entries[0].mac, old_rx,
                       AGENT_PROTOCOL_MAC_SIZE));
    CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, fixture.plan.entries[1].op);
    CHECK_EQ(0, memcmp(fixture.plan.entries[1].mac, new_rx,
                       AGENT_PROTOCOL_MAC_SIZE));
    CHECK_EQ(TX_OP_ESPNOW_ADD_PEER, fixture.plan.entries[2].op);
    CHECK(fixture.plan.entries[2].lmk == NULL);
    CHECK_EQ(0, memcmp(fixture.plan.entries[2].mac, new_rx,
                       AGENT_PROTOCOL_MAC_SIZE));
    CHECK_EQ(0u, fixture.outbox.count);
    CHECK_EQ(0, memcmp(&old_record, &fixture.bond.slots[0], sizeof(old_record)));

    /* 即使调用方在计划结算前取消，也按 peer 可能已部分修改保守恢复。 */
    tx_pair_cancel(&fixture.pair, &fixture.bond, &fixture.link,
                   &fixture.outbox, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_PRECOMMIT_RECOVERY, fixture.pair.state);
    CHECK_EQ(3u, fixture.plan.count);
    CHECK_EQ(TX_LINK_STOPPED, fixture.link.state);
    tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                             &fixture.outbox, &ok, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_IDLE, fixture.pair.state);
    CHECK_EQ(TX_LINK_LINK_REQUEST, fixture.link.state);
    CHECK_EQ(1u, fixture.outbox.count);
    CHECK_EQ(0u, fixture.pair.pair_fail_count);
    CHECK(!fixture.pair.notify_failure);
    CHECK_EQ(5u, fixture.link.bond_generation);
    CHECK_EQ(0, memcmp(fixture.link.config.peer_mac, old_rx,
                       AGENT_PROTOCOL_MAC_SIZE));
    CHECK_EQ(0, memcmp(&old_record, &fixture.bond.slots[0], sizeof(old_record)));
    return true;
}

/* 在线重绑只接受本次 rebind_request 的同代 ACCEPT，取消不破坏原 READY。 */
static bool test_tx_rebind_online_ack_matching(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x84, 0xC7, 0xBB, 0x77, 0x9A, 0x54};
    static const uint8_t old_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 1};
    static const uint8_t new_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 2};
    tx_rebind_fixture_t fixture;
    agent_packet_header_t packet_header;
    agent_packet_header_t ack_header;
    agent_payload_view_t view;
    agent_ack_payload_t ack;
    agent_pair_advertise_payload_t advertise;
    const tx_outbox_entry_t *entry;

    s_loop_now = 11000u;
    rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
    fixture.link.state = TX_LINK_READY;
    fixture.link.link_session_id = 0x11223344u;
    tx_pair_start(&fixture.pair, &fixture.bond, &fixture.link,
                  &fixture.outbox);
    CHECK_EQ(TX_PAIR_STATE_REBIND_REQUEST, fixture.pair.state);
    CHECK(tx_link_is_ready(&fixture.link));
    CHECK_EQ(1u, fixture.outbox.count);
    entry = tx_outbox_peek(&fixture.outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size, &packet_header,
                                   &view));
    CHECK_EQ(AGENT_MSG_REBIND_REQUEST, packet_header.message_type);
    CHECK_EQ(packet_header.sequence, fixture.pair.rebind_sequences[0]);

    memset(&ack_header, 0, sizeof(ack_header));
    ack_header.message_type = AGENT_MSG_ACK;
    memset(&ack, 0, sizeof(ack));
    ack.original_message_type = AGENT_MSG_REBIND_REQUEST;
    ack.original_sequence = packet_header.sequence;
    ack.result = AGENT_RESULT_ACCEPT;
    ack.generation = 5u;

    ack.original_message_type = AGENT_MSG_LINK_REQUEST;
    tx_pair_handle_ack(&fixture.pair, &fixture.bond, &fixture.link, &ack_header,
                       &ack, &fixture.outbox, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_REBIND_REQUEST, fixture.pair.state);
    ack.original_message_type = AGENT_MSG_REBIND_REQUEST;
    ack.original_sequence++;
    tx_pair_handle_ack(&fixture.pair, &fixture.bond, &fixture.link, &ack_header,
                       &ack, &fixture.outbox, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_REBIND_REQUEST, fixture.pair.state);
    ack.original_sequence = packet_header.sequence;
    ack.generation = 4u;
    tx_pair_handle_ack(&fixture.pair, &fixture.bond, &fixture.link, &ack_header,
                       &ack, &fixture.outbox, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_FAILED, fixture.pair.state);
    CHECK(tx_link_is_ready(&fixture.link));
    CHECK_EQ(0x11223344u, fixture.link.link_session_id);

    /* 新授权事务与前一 ACK 序号严格隔离；合法 ACK 才进入 SCAN。 */
    tx_pair_cancel(&fixture.pair, &fixture.bond, &fixture.link,
                   &fixture.outbox, &fixture.plan);
    tx_outbox_clear(&fixture.outbox);
    tx_pair_start(&fixture.pair, &fixture.bond, &fixture.link,
                  &fixture.outbox);
    entry = tx_outbox_peek(&fixture.outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size, &packet_header,
                                   &view));
    ack.original_sequence = packet_header.sequence;
    ack.generation = 5u;
    tx_pair_handle_ack(&fixture.pair, &fixture.bond, &fixture.link, &ack_header,
                       &ack, &fixture.outbox, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_SCAN, fixture.pair.state);
    CHECK(tx_link_is_ready(&fixture.link));

    rebind_make_advertise(new_rx, &ack_header, &advertise);
    tx_pair_handle_advertise(&fixture.pair, &fixture.bond, &fixture.link,
                             &ack_header, &advertise, &fixture.outbox);
    CHECK_EQ(TX_PAIR_STATE_AWAIT_CONFIRM, fixture.pair.state);
    tx_pair_cancel(&fixture.pair, &fixture.bond, &fixture.link,
                   &fixture.outbox, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_IDLE, fixture.pair.state);
    CHECK(tx_link_is_ready(&fixture.link));
    CHECK_EQ(0x11223344u, fixture.link.link_session_id);
    CHECK_EQ(5u, fixture.bond.active_gen);
    return true;
}

/* FAILED 失败页期间旧链路仍应接受同代 link_ack 完成重连并重新置位
 * bond_verified（否则 FAILED 挡掉 ack → 旧 Bond 永久离线，J3 也不触发）。 */
static bool test_tx_failed_state_old_link_ack_recovers_verified(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x84, 0xC7, 0xBB, 0x77, 0x9A, 0x54};
    static const uint8_t old_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 1};
    tx_rebind_fixture_t fixture;
    agent_packet_header_t header;
    agent_link_ack_payload_t ack;

    s_loop_now = 52000u;
    rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
    fixture.pair.state = TX_PAIR_STATE_FAILED;
    fixture.pair.last_error = AGENT_AIR_ERR_LINK_LOSS;
    fixture.pair.bond_verified = false;
    fixture.bond.bond_verified = false;

    memset(&header, 0, sizeof(header));
    memset(&ack, 0, sizeof(ack));
    ack.result = AGENT_RESULT_ACCEPT;
    ack.bond_generation = 5u;
    tx_pair_handle_link_ack(&fixture.pair, &fixture.bond, &fixture.link,
                            &header, &ack, &fixture.outbox, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_FAILED, fixture.pair.state);
    CHECK(fixture.pair.bond_verified);
    CHECK(fixture.bond.bond_verified);
    CHECK_EQ(52000u, fixture.bond.verified_at_ms);

    /* 不同代的 ack 不得把失败页洗成已验证。 */
    fixture.pair.bond_verified = false;
    fixture.bond.bond_verified = false;
    ack.bond_generation = 4u;
    tx_pair_handle_link_ack(&fixture.pair, &fixture.bond, &fixture.link,
                            &header, &ack, &fixture.outbox, &fixture.plan);
    CHECK(!fixture.pair.bond_verified);
    CHECK(!fixture.bond.bond_verified);
    return true;
}

/* T3 失败后：先恢复不同 MAC 的旧 active peer，再分两段废弃 PENDING；
 * 分别覆盖主机 ERASED 残留与目标 glue 已物理回收两种收敛表示。 */
static bool test_tx_precommit_pending_recovery_converges(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x84, 0xC7, 0xBB, 0x77, 0x9A, 0x54};
    static const uint8_t old_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 1};
    static const uint8_t new_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 2};

    for (uint32_t representation = 0u; representation < 2u; ++representation) {
        tx_rebind_fixture_t fixture;
        tx_bond_record_t old_record;
        tx_bond_journal_t old_journal;
        tx_bond_record_t *pending;
        tx_op_result_t ok = {true, TX_OP_NONE, 0};
        tx_op_result_t failed = {false, TX_OP_NVS_COMMIT, -1};

        s_loop_now = 12000u + representation * 1000u;
        rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
        CHECK(rebind_begin_commit(&fixture, new_rx, 6u, 6u));
        old_record = fixture.bond.slots[0];
        old_journal = fixture.bond.journal;
        CHECK_EQ(6u, fixture.bond.channel_pc); /* T3 已写入新候选信道。 */

        tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                                 &fixture.outbox, &failed, &fixture.plan);
        CHECK_EQ(TX_PAIR_STATE_PRECOMMIT_RECOVERY, fixture.pair.state);
        CHECK_EQ(3u, fixture.plan.count);
        CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, fixture.plan.entries[0].op);
        CHECK_EQ(0, memcmp(fixture.plan.entries[0].mac, new_rx,
                           AGENT_PROTOCOL_MAC_SIZE));
        CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, fixture.plan.entries[1].op);
        CHECK_EQ(0, memcmp(fixture.plan.entries[1].mac, old_rx,
                           AGENT_PROTOCOL_MAC_SIZE));
        CHECK_EQ(TX_OP_ESPNOW_ADD_PEER, fixture.plan.entries[2].op);
        CHECK_EQ(0, memcmp(fixture.plan.entries[2].mac, old_rx,
                           AGENT_PROTOCOL_MAC_SIZE));
        CHECK_EQ(5u, fixture.plan.entries[2].generation);
        CHECK_EQ(TX_CHANNEL_PC_DEFAULT, fixture.plan.entries[2].channel);
        CHECK(fixture.plan.entries[2].lmk == fixture.bond.slots[0].lmk);
        CHECK_EQ(TX_LINK_STOPPED, fixture.link.state);
        CHECK_EQ(0u, fixture.outbox.count);

        tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                                 &fixture.outbox, &ok, &fixture.plan);
        CHECK_EQ(TX_PAIR_STATE_PRECOMMIT_RECOVERY, fixture.pair.state);
        CHECK_EQ(2u, fixture.plan.count);
        CHECK_EQ(TX_OP_NVS_MARK_DELETE_PENDING, fixture.plan.entries[0].op);
        CHECK_EQ(6u, fixture.plan.entries[0].generation);
        CHECK_EQ(TX_OP_NVS_COMMIT, fixture.plan.entries[1].op);
        pending = tx_bond_find_mut(&fixture.bond, 6u);
        CHECK(pending != NULL);
        CHECK_EQ(TX_BOND_ROLE_PENDING, pending->role);
        CHECK_EQ(TX_ERASE_DELETE_PENDING, pending->erase_state);
        CHECK_EQ(TX_LINK_STOPPED, fixture.link.state);
        CHECK_EQ(0, memcmp(&old_journal, &fixture.bond.journal,
                           sizeof(old_journal)));

        tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                                 &fixture.outbox, &ok, &fixture.plan);
        CHECK_EQ(TX_PAIR_STATE_PRECOMMIT_RECOVERY, fixture.pair.state);
        CHECK_EQ(2u, fixture.plan.count);
        CHECK_EQ(TX_OP_NVS_ERASE_BACKUP, fixture.plan.entries[0].op);
        CHECK_EQ(6u, fixture.plan.entries[0].generation);
        CHECK_EQ(TX_OP_NVS_COMMIT, fixture.plan.entries[1].op);
        CHECK_EQ(TX_BOND_ROLE_NONE, pending->role);
        CHECK_EQ(TX_ERASE_ERASED, pending->erase_state);
        CHECK_EQ(0u, fixture.bond.gen_candidate);
        if (representation != 0u) {
            memset(pending, 0, sizeof(*pending)); /* 目标端已回收内存槽位。 */
        }

        tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                                 &fixture.outbox, &ok, &fixture.plan);
        CHECK_EQ(TX_PAIR_STATE_FAILED, fixture.pair.state);
        CHECK_EQ(TX_LINK_LINK_REQUEST, fixture.link.state);
        CHECK_EQ(1u, fixture.outbox.count);
        CHECK_EQ(0u, fixture.pair.gen_candidate);
        CHECK_EQ(5u, fixture.link.bond_generation);
        CHECK_EQ(0, memcmp(fixture.link.config.peer_mac, old_rx,
                           AGENT_PROTOCOL_MAC_SIZE));
        CHECK_EQ(5u, fixture.bond.active_gen);
        CHECK_EQ(0u, fixture.bond.backup_gen);
        CHECK_EQ(0, memcmp(&old_record, &fixture.bond.slots[0],
                           sizeof(old_record)));
        CHECK_EQ(0, memcmp(&old_journal, &fixture.bond.journal,
                           sizeof(old_journal)));
    }
    return true;
}

/* 两段候选清理各自的 COMMIT 失败都必须停在 SAFE_RECOVERY，不得恢复旧建链。 */
static bool test_tx_precommit_cleanup_failure_stays_safe(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x84, 0xC7, 0xBB, 0x77, 0x9A, 0x54};
    static const uint8_t old_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 1};
    static const uint8_t new_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 2};

    for (uint32_t failed_stage = 1u; failed_stage <= 2u; ++failed_stage) {
        tx_rebind_fixture_t fixture;
        tx_bond_record_t old_record;
        tx_bond_journal_t old_journal;
        tx_op_result_t ok = {true, TX_OP_NONE, 0};
        tx_op_result_t failed = {false, TX_OP_NVS_COMMIT, -1};

        s_loop_now = 14000u + failed_stage * 1000u;
        rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
        CHECK(rebind_begin_commit(&fixture, new_rx, 6u, 6u));
        old_record = fixture.bond.slots[0];
        old_journal = fixture.bond.journal;
        tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                                 &fixture.outbox, &failed, &fixture.plan);
        tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                                 &fixture.outbox, &ok, &fixture.plan);
        CHECK_EQ(TX_OP_NVS_MARK_DELETE_PENDING, fixture.plan.entries[0].op);
        if (failed_stage == 2u) {
            tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                                     &fixture.outbox, &ok, &fixture.plan);
            CHECK_EQ(TX_OP_NVS_ERASE_BACKUP, fixture.plan.entries[0].op);
        }
        tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                                 &fixture.outbox, &failed, &fixture.plan);
        CHECK_EQ(TX_PAIR_STATE_SAFE_RECOVERY, fixture.pair.state);
        CHECK_EQ(TX_LINK_STOPPED, fixture.link.state);
        CHECK_EQ(0u, fixture.outbox.count);
        CHECK_EQ(0u, fixture.plan.count);
        CHECK(fixture.pair.notify_failure);
        CHECK(!fixture.pair.notify_success);
        CHECK_EQ(5u, fixture.bond.active_gen);
        CHECK_EQ(0, memcmp(&old_record, &fixture.bond.slots[0],
                           sizeof(old_record)));
        CHECK_EQ(0, memcmp(&old_journal, &fixture.bond.journal,
                           sizeof(old_journal)));
    }
    return true;
}

/* 普通 peer 恢复失败时，RESTART_STACK 后仍须 DEL/ADD 旧 active，不能直接收尾。 */
static bool test_tx_precommit_peer_restart_rebuilds_active(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x84, 0xC7, 0xBB, 0x77, 0x9A, 0x54};
    static const uint8_t old_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 1};
    static const uint8_t new_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 2};
    tx_rebind_fixture_t fixture;
    tx_op_result_t ok = {true, TX_OP_NONE, 0};
    tx_op_result_t nvs_failed = {false, TX_OP_NVS_COMMIT, -1};
    tx_op_result_t peer_failed = {false, TX_OP_ESPNOW_DEL_PEER, -1};

    s_loop_now = 17000u;
    rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
    CHECK(rebind_begin_commit(&fixture, new_rx, 6u, 6u));
    tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                             &fixture.outbox, &nvs_failed, &fixture.plan);
    tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                             &fixture.outbox, &peer_failed, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_PRECOMMIT_RECOVERY, fixture.pair.state);
    CHECK_EQ(4u, fixture.plan.count);
    CHECK_EQ(TX_OP_ESPNOW_RESTART_STACK, fixture.plan.entries[0].op);
    CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, fixture.plan.entries[1].op);
    CHECK_EQ(0, memcmp(fixture.plan.entries[1].mac, new_rx,
                       AGENT_PROTOCOL_MAC_SIZE));
    CHECK_EQ(TX_OP_ESPNOW_DEL_PEER, fixture.plan.entries[2].op);
    CHECK_EQ(0, memcmp(fixture.plan.entries[2].mac, old_rx,
                       AGENT_PROTOCOL_MAC_SIZE));
    CHECK_EQ(TX_OP_ESPNOW_ADD_PEER, fixture.plan.entries[3].op);
    CHECK_EQ(0, memcmp(fixture.plan.entries[3].mac, old_rx,
                       AGENT_PROTOCOL_MAC_SIZE));
    CHECK_EQ(5u, fixture.plan.entries[3].generation);
    CHECK_EQ(TX_CHANNEL_PC_DEFAULT, fixture.plan.entries[3].channel);
    CHECK_EQ(1u, fixture.pair.stack_restart_count);
    CHECK_EQ(TX_LINK_STOPPED, fixture.link.state);

    /* 重启与 peer 重建成功后也只进入候选清理，尚未恢复旧建链。 */
    tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                             &fixture.outbox, &ok, &fixture.plan);
    CHECK_EQ(TX_PAIR_STATE_PRECOMMIT_RECOVERY, fixture.pair.state);
    CHECK_EQ(2u, fixture.plan.count);
    CHECK_EQ(TX_OP_NVS_MARK_DELETE_PENDING, fixture.plan.entries[0].op);
    CHECK_EQ(TX_LINK_STOPPED, fixture.link.state);
    CHECK_EQ(0u, fixture.outbox.count);
    CHECK_EQ(5u, fixture.bond.active_gen);
    return true;
}

/* 非 journal 候选废弃接口不得误删 ACTIVE/BACKUP 或 CRC 不可信记录。 */
static bool test_tx_bond_discard_pending_guards(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x84, 0xC7, 0xBB, 0x77, 0x9A, 0x54};
    static const uint8_t old_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 1};
    tx_rebind_fixture_t fixture;
    tx_bond_record_t snapshot;
    tx_bond_journal_t journal;

    rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
    snapshot = fixture.bond.slots[0];
    journal = fixture.bond.journal;
    CHECK(!tx_bond_discard_pending(&fixture.bond, 5u, &fixture.plan));
    CHECK_EQ(0u, fixture.plan.count);
    CHECK_EQ(0, memcmp(&snapshot, &fixture.bond.slots[0], sizeof(snapshot)));

    fixture.bond.slots[0].crc_valid = false;
    snapshot = fixture.bond.slots[0];
    CHECK(!tx_bond_discard_pending(&fixture.bond, 5u, &fixture.plan));
    CHECK_EQ(0, memcmp(&snapshot, &fixture.bond.slots[0], sizeof(snapshot)));

    rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
    fixture.bond.slots[1].present = true;
    fixture.bond.slots[1].crc_valid = true;
    fixture.bond.slots[1].role = TX_BOND_ROLE_ROLLBACK_BACKUP;
    fixture.bond.slots[1].erase_state = TX_ERASE_KEEP;
    fixture.bond.slots[1].generation = 4u;
    fixture.bond.slots[1].record_crc =
        tx_bond_record_crc(&fixture.bond.slots[1]);
    fixture.bond.backup_gen = 4u;
    snapshot = fixture.bond.slots[1];
    CHECK(!tx_bond_discard_pending(&fixture.bond, 4u, &fixture.plan));
    CHECK_EQ(0, memcmp(&snapshot, &fixture.bond.slots[1], sizeof(snapshot)));
    CHECK_EQ(5u, fixture.bond.active_gen);
    CHECK_EQ(4u, fixture.bond.backup_gen);
    CHECK_EQ(0, memcmp(&journal, &fixture.bond.journal, sizeof(journal)));

    /* 不存在的候选是幂等成功，不生成任何伪 NVS 操作。 */
    fixture.bond.gen_candidate = 99u;
    CHECK(tx_bond_discard_pending(&fixture.bond, 99u, &fixture.plan));
    CHECK_EQ(0u, fixture.plan.count);
    CHECK_EQ(0u, fixture.bond.gen_candidate);
    return true;
}

/* 合法拒绝与 PAIR_REQUEST 超时都必须恢复旧 active peer 和旧常规建链。 */
static bool test_tx_precommit_request_failures_restore_active(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x84, 0xC7, 0xBB, 0x77, 0x9A, 0x54};
    static const uint8_t old_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 1};
    static const uint8_t new_rx[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0, 0, 0, 0, 2};
    tx_op_result_t ok = {true, TX_OP_NONE, 0};

    for (uint32_t mode = 0u; mode < 2u; ++mode) {
        tx_rebind_fixture_t fixture;
        agent_packet_header_t request_header;

        s_loop_now = 19000u + mode * 3000u;
        rebind_fixture_init(&fixture, tx_mac, old_rx, 5u);
        CHECK(rebind_prepare_request(&fixture, new_rx, &request_header));
        if (mode == 0u) {
            rebind_deliver_response(&fixture, new_rx, &request_header,
                                    AGENT_RESULT_BUSY, 6u, 0u);
            CHECK_EQ(1u, fixture.pair.pair_reject_count);
        } else {
            /* 首次已发；按 0/100/200/300、600/... 的时刻表补足其余 11 次。 */
            for (uint32_t sent = 1u; sent < 12u; ++sent) {
                uint32_t offset = (sent / 4u) * 600u + (sent % 4u) * 100u;
                s_loop_now = fixture.pair.request_started_ms + offset;
                tx_outbox_clear(&fixture.outbox);
                tx_pair_tick(&fixture.pair, &fixture.bond, &fixture.link,
                             &fixture.outbox, &fixture.plan);
                CHECK_EQ(1u, fixture.outbox.count);
            }
            s_loop_now = fixture.pair.request_started_ms + 1600u;
            tx_outbox_clear(&fixture.outbox);
            tx_pair_tick(&fixture.pair, &fixture.bond, &fixture.link,
                         &fixture.outbox, &fixture.plan);
            CHECK_EQ(1u, fixture.pair.pair_request_timeout_count);
        }
        CHECK_EQ(TX_PAIR_STATE_PRECOMMIT_RECOVERY, fixture.pair.state);
        CHECK_EQ(3u, fixture.plan.count);
        CHECK_EQ(TX_OP_ESPNOW_ADD_PEER, fixture.plan.entries[2].op);
        CHECK_EQ(0, memcmp(fixture.plan.entries[2].mac, old_rx,
                           AGENT_PROTOCOL_MAC_SIZE));
        CHECK_EQ(TX_LINK_STOPPED, fixture.link.state);
        CHECK_EQ(0u, fixture.outbox.count);
        tx_pair_apply_ops_result(&fixture.pair, &fixture.bond, &fixture.link,
                                 &fixture.outbox, &ok, &fixture.plan);
        CHECK_EQ(TX_PAIR_STATE_FAILED, fixture.pair.state);
        CHECK_EQ(TX_LINK_LINK_REQUEST, fixture.link.state);
        CHECK_EQ(1u, fixture.outbox.count);
        CHECK_EQ(5u, fixture.bond.active_gen);
        CHECK_EQ(5u, fixture.link.bond_generation);
        CHECK_EQ(0, memcmp(fixture.link.config.peer_mac, old_rx,
                           AGENT_PROTOCOL_MAC_SIZE));
        CHECK(tx_bond_find(&fixture.bond, 6u) == NULL);
    }
    return true;
}

/* ACCEPT 等待门禁不得误伤正常 L1 重试与 S4 新 nonce 单次重发。 */
static bool test_tx_link_retry_and_channel_switch(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    tx_hooks_t hooks = {loop_now_ms, loop_random32, NULL, NULL};
    tx_link_t link;
    tx_outbox_t outbox;
    tx_op_plan_t plan;
    agent_packet_header_t first_header;
    agent_link_request_payload_t first_request;
    agent_packet_header_t retry_header;
    agent_link_request_payload_t retry_request;

    s_loop_now = 3000u;
    s_loop_rng = 0x13579BDFu;
    loop_init_tx_link(&link, &outbox, &hooks, tx_mac, rx_mac, 5u);
    memset(&plan, 0, sizeof(plan));
    tx_link_start(&link, 0u, TX_LINK_REQ_ATTEMPTS_L1, &outbox, &plan);
    CHECK_EQ(1u, outbox.count);
    CHECK(loop_decode_link_request(&outbox, &first_header, &first_request));
    CHECK_EQ(5u, first_request.bond_generation);

    /* 没有 ACK 时，100 ms 后仍必须执行常规 L1 重试。 */
    tx_outbox_clear(&outbox);
    s_loop_now += TX_LINK_REQ_INTERVAL_MS;
    (void)tx_link_tick(&link, &outbox, &plan);
    CHECK_EQ(1u, outbox.count);
    CHECK_EQ(2u, link.link_request_count);
    CHECK(loop_decode_link_request(&outbox, &retry_header, &retry_request));
    CHECK(retry_header.sequence != first_header.sequence);
    CHECK_EQ(first_request.tx_nonce, retry_request.tx_nonce);

    /* S4：信道不同的 ACCEPT 立即触发一次新 nonce 请求，不等待 100 ms。 */
    agent_packet_header_t ack_header;
    agent_link_ack_payload_t ack;
    loop_make_link_accept(&retry_header, &retry_request, 6u, 0x55667788u,
                          &ack_header, &ack);
    tx_outbox_clear(&outbox);
    memset(&plan, 0, sizeof(plan));
    CHECK(!tx_link_handle_link_ack(&link, &ack_header, &ack, &outbox, &plan));
    CHECK(!link.link_ready_armed);
    CHECK_EQ(1u, plan.count);
    CHECK_EQ(TX_OP_ESPNOW_SET_CHANNEL, plan.entries[0].op);
    CHECK_EQ(6u, plan.entries[0].channel);
    CHECK_EQ(1u, outbox.count);
    CHECK_EQ(3u, link.link_request_count);

    agent_packet_header_t switched_header;
    agent_link_request_payload_t switched_request;
    CHECK(loop_decode_link_request(&outbox, &switched_header, &switched_request));
    CHECK_EQ(6u, switched_request.channel);
    CHECK_EQ(0u, switched_request.link_session_id);
    CHECK_EQ(5u, switched_request.bond_generation);
    CHECK(switched_request.tx_nonce != retry_request.tx_nonce);

    /* 同信道第二个 ACCEPT 才进入 READY 等待，且等待期不再常规重发。 */
    loop_make_link_accept(&switched_header, &switched_request, 6u, 0x55667788u,
                          &ack_header, &ack);
    tx_outbox_clear(&outbox);
    CHECK(tx_link_handle_link_ack(&link, &ack_header, &ack, &outbox, &plan));
    CHECK(link.link_ready_armed);
    CHECK_EQ(0x55667788u, link.link_session_id);
    uint32_t accepted_request_count = link.link_request_count;
    s_loop_now += TX_LINK_REQ_INTERVAL_MS;
    (void)tx_link_tick(&link, &outbox, &plan);
    CHECK_EQ(0u, outbox.count);
    CHECK_EQ(accepted_request_count, link.link_request_count);
    return true;
}

/* 已绑定重启只恢复配置、不经过候选提交，也必须让线上请求携带 active 世代。 */
static bool test_tx_link_bonded_restart_generation(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    tx_hooks_t hooks = {loop_now_ms, loop_random32, NULL, NULL};
    tx_link_t link;
    tx_outbox_t outbox;
    tx_op_plan_t plan;
    agent_packet_header_t header;
    agent_link_request_payload_t request;

    s_loop_now = 7000u;
    s_loop_rng = 0x2468ACE0u;
    loop_init_tx_link(&link, &outbox, &hooks, tx_mac, rx_mac, 9u);
    CHECK_EQ(9u, link.bond_generation);
    memset(&plan, 0, sizeof(plan));
    tx_link_start(&link, 0u, TX_LINK_REQ_ATTEMPTS_L1, &outbox, &plan);
    CHECK_EQ(1u, outbox.count);
    CHECK(loop_decode_link_request(&outbox, &header, &request));
    CHECK_EQ(9u, request.bond_generation);
    CHECK_EQ(0u, request.link_session_id);
    CHECK_EQ(0u, header.session);
    return true;
}

/* set_target_app 必须带当前 link_session_id、走可靠请求，未 READY 不得发出。 */
static bool test_tx_link_set_target_app_wire(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    tx_hooks_t hooks = {loop_now_ms, loop_random32, NULL, NULL};
    tx_link_t link;
    tx_outbox_t outbox;
    agent_packet_header_t header;
    agent_payload_view_t view;
    agent_set_target_app_payload_t target;
    const tx_outbox_entry_t *entry;

    s_loop_now = 8000u;
    loop_init_tx_link(&link, &outbox, &hooks, tx_mac, rx_mac, 5u);
    CHECK(!tx_link_send_set_target_app(&link, AGENT_TARGET_WORKBUDDY,
                                       AGENT_PLATFORM_WINDOWS, true, &outbox));
    CHECK_EQ(0u, outbox.count);

    link.state = TX_LINK_READY;
    link.link_session_id = 0xCAFEBABEu;
    CHECK(tx_link_send_set_target_app(&link, AGENT_TARGET_WORKBUDDY,
                                      AGENT_PLATFORM_WINDOWS, true, &outbox));
    CHECK_EQ(1u, outbox.count);
    entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size, &header, &view));
    CHECK_EQ(AGENT_MSG_SET_TARGET_APP, header.message_type);
    CHECK_EQ(8u, header.payload_length);
    CHECK_EQ(AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST,
             header.flags);
    CHECK_EQ(0xCAFEBABEu, header.session);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_set_target_app(view.data, view.length,
                                                  &target));
    CHECK_EQ(AGENT_TARGET_WORKBUDDY, target.target);
    CHECK_EQ(AGENT_PLATFORM_WINDOWS, target.platform);
    CHECK_EQ(1u, target.persist);
    CHECK_EQ(0xCAFEBABEu, target.link_session_id);
    return true;
}

/* 只有当前 session 的合法 RX 实时 heartbeat/status 才能刷新 TX 存活定时器。 */
static bool test_tx_link_heartbeat_status_input_gates(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    tx_hooks_t hooks = {loop_now_ms, loop_random32, NULL, NULL};
    tx_link_t link;
    tx_outbox_t outbox;
    agent_packet_header_t header;
    agent_heartbeat_payload_t heartbeat;
    agent_status_payload_t status;
    const uint32_t session = 0x10203040u;
    const uint32_t initial_last_rx = 1234u;

    s_loop_now = 9000u;
    loop_init_tx_link(&link, &outbox, &hooks, tx_mac, rx_mac, 5u);
    link.state = TX_LINK_READY;
    link.link_session_id = session;
    link.last_rx_ms = initial_last_rx;

    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_HEARTBEAT;
    header.session = session;
    header.payload_length = 8u;
    memset(&heartbeat, 0, sizeof(heartbeat));
    heartbeat.sender_role = (uint8_t)AGENT_HEARTBEAT_SENDER_RX;
    heartbeat.link_quality = 87u;
    heartbeat.link_session_id = session;

    /* 所有 heartbeat 负向输入都必须保持 last_rx_ms 和计数不变。 */
    header.session = session + 1u;
    tx_link_handle_heartbeat(&link, &header, &heartbeat);
    CHECK_EQ(initial_last_rx, link.last_rx_ms);
    header.session = session;
    heartbeat.link_session_id = session + 1u;
    tx_link_handle_heartbeat(&link, &header, &heartbeat);
    CHECK_EQ(initial_last_rx, link.last_rx_ms);
    heartbeat.link_session_id = session;
    heartbeat.sender_role = (uint8_t)AGENT_HEARTBEAT_SENDER_TX;
    tx_link_handle_heartbeat(&link, &header, &heartbeat);
    CHECK_EQ(initial_last_rx, link.last_rx_ms);
    heartbeat.sender_role = (uint8_t)AGENT_HEARTBEAT_SENDER_RX;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE;
    tx_link_handle_heartbeat(&link, &header, &heartbeat);
    CHECK_EQ(initial_last_rx, link.last_rx_ms);
    header.flags = 0u;
    header.ack = 1u;
    tx_link_handle_heartbeat(&link, &header, &heartbeat);
    CHECK_EQ(initial_last_rx, link.last_rx_ms);
    header.ack = 0u;
    header.message_type = AGENT_MSG_STATUS;
    tx_link_handle_heartbeat(&link, &header, &heartbeat);
    CHECK_EQ(initial_last_rx, link.last_rx_ms);
    header.message_type = AGENT_MSG_HEARTBEAT;
    link.link_session_id = 0u;
    tx_link_handle_heartbeat(&link, &header, &heartbeat);
    CHECK_EQ(initial_last_rx, link.last_rx_ms);
    link.link_session_id = session;
    CHECK_EQ(0u, link.heartbeat_rx_count);

    tx_link_handle_heartbeat(&link, &header, &heartbeat);
    CHECK_EQ(s_loop_now, link.last_rx_ms);
    CHECK_EQ(87u, link.rx_link_quality);
    CHECK_EQ(1u, link.heartbeat_rx_count);
    CHECK_EQ(0u, link.status_rx_count);

    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_STATUS;
    header.session = session;
    header.payload_length = 24u;
    memset(&status, 0, sizeof(status));
    status.link_session_id = session;
    s_loop_now = 9100u;

    /* STATUS 同样逐字段拒绝，且不得借 heartbeat 的存活刷新蒙混通过。 */
    header.session = session + 1u;
    tx_link_handle_status(&link, &header, &status);
    CHECK_EQ(9000u, link.last_rx_ms);
    header.session = session;
    status.link_session_id = session + 1u;
    tx_link_handle_status(&link, &header, &status);
    CHECK_EQ(9000u, link.last_rx_ms);
    status.link_session_id = session;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE;
    tx_link_handle_status(&link, &header, &status);
    CHECK_EQ(9000u, link.last_rx_ms);
    header.flags = 0u;
    header.ack = 1u;
    tx_link_handle_status(&link, &header, &status);
    CHECK_EQ(9000u, link.last_rx_ms);
    header.ack = 0u;
    header.message_type = AGENT_MSG_HEARTBEAT;
    tx_link_handle_status(&link, &header, &status);
    CHECK_EQ(9000u, link.last_rx_ms);
    header.message_type = AGENT_MSG_STATUS;
    link.link_session_id = 0u;
    tx_link_handle_status(&link, &header, &status);
    CHECK_EQ(9000u, link.last_rx_ms);
    link.link_session_id = session;
    CHECK_EQ(0u, link.status_rx_count);

    tx_link_handle_status(&link, &header, &status);
    CHECK_EQ(s_loop_now, link.last_rx_ms);
    CHECK_EQ(1u, link.status_rx_count);
    CHECK_EQ(1u, link.heartbeat_rx_count);
    return true;
}

/* 收包回调时间戳略晚于 tick 取样时不得无符号回绕成 LINK_LOST；
 * 周期 STATUS 属于合法 RX 包，必须在长时运行中持续刷新看门狗。 */
static bool test_tx_link_rx_clock_race_and_status_keepalive(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    tx_hooks_t hooks = {loop_now_ms, loop_random32, NULL, NULL};
    tx_link_t link;
    tx_outbox_t outbox;
    tx_op_plan_t plan;
    agent_packet_header_t header;
    agent_status_payload_t status;
    const uint32_t session = 0x10203040u;

    s_loop_now = 10000u;
    loop_init_tx_link(&link, &outbox, &hooks, tx_mac, rx_mac, 5u);
    memset(&plan, 0, sizeof(plan));
    link.state = TX_LINK_READY;
    link.link_session_id = session;
    link.last_rx_ms = s_loop_now;
    link.last_tx_heartbeat_ms = s_loop_now;

    /* 模拟回调在 tick 的 now=10000 取样后，以 10001 刷新 last_rx_ms。 */
    link.last_rx_ms = s_loop_now + 1u;
    (void)tx_link_tick(&link, &outbox, &plan);
    CHECK_EQ(TX_LINK_READY, link.state);
    CHECK_EQ(1u, link.rx_time_inversion_count);
    CHECK_EQ(0u, link.link_lost_count);
    tx_outbox_clear(&outbox);

    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_STATUS;
    header.session = session;
    header.payload_length = 24u;
    memset(&status, 0, sizeof(status));
    status.link_session_id = session;

    /* 10 秒内每 1000 ms 接收合法 STATUS；TX 自身 heartbeat 每 500 ms
     * 正常出队，任何一点都不得误进 LINK_LOST。 */
    s_loop_now = 10001u;
    for (uint32_t step = 0u; step < 20u; ++step) {
        s_loop_now += 500u;
        if ((step & 1u) != 0u) {
            tx_link_handle_status(&link, &header, &status);
        }
        (void)tx_link_tick(&link, &outbox, &plan);
        CHECK_EQ(TX_LINK_READY, link.state);
        CHECK_EQ(0u, link.link_lost_count);
        tx_outbox_clear(&outbox);
    }
    CHECK_EQ(10u, link.status_rx_count);

    /* 停止 STATUS 后仍严格使用原 3000 ms 门限：2999 ms 不丢，3000 ms 丢失。 */
    uint32_t last_status = link.last_status_rx_ms;
    s_loop_now = last_status + TX_LINK_LOSS_TIMEOUT_MS - 1u;
    (void)tx_link_tick(&link, &outbox, &plan);
    CHECK_EQ(TX_LINK_READY, link.state);
    s_loop_now = last_status + TX_LINK_LOSS_TIMEOUT_MS;
    (void)tx_link_tick(&link, &outbox, &plan);
    CHECK_EQ(TX_LINK_LINK_LOST, link.state);
    CHECK_EQ(1u, link.link_lost_count);
    CHECK_EQ(s_loop_now, link.last_loss_now_ms);
    CHECK_EQ(last_status, link.last_loss_rx_ms);
    CHECK_EQ(TX_LINK_LOSS_TIMEOUT_MS, link.last_loss_rx_age_ms);
    CHECK_EQ(last_status, link.last_loss_status_rx_ms);
    return true;
}

/* LINK_LOST 后按 glue 的顺序清旧会话并回 S1；旧 STATUS 不能恢复 READY，
 * 新 ACCEPT 必须采用新 session，且等待窗内立即恢复合法保活。 */
static bool test_tx_link_reconnect_new_session(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    tx_hooks_t hooks = {loop_now_ms, loop_random32, NULL, NULL};
    tx_link_t link;
    tx_outbox_t outbox;
    tx_op_plan_t plan;
    agent_packet_header_t header;
    agent_payload_view_t view;
    agent_link_request_payload_t request;
    agent_link_ack_payload_t accept;
    agent_packet_header_t accept_header;
    agent_status_payload_t status;
    const uint32_t old_session = 0x11112222u;
    const uint32_t new_session = 0x33334444u;
    const uint32_t old_nonce = 0xA5A55A5Au;

    s_loop_now = 30000u;
    s_loop_rng = 0x13579BDFu;
    loop_init_tx_link(&link, &outbox, &hooks, tx_mac, rx_mac, 5u);
    memset(&plan, 0, sizeof(plan));
    link.state = TX_LINK_LINK_LOST;
    link.link_session_id = old_session;
    link.tx_nonce = old_nonce;
    link.reliable_sequence = 90u;
    link.realtime_sequence = 80u;
    link.audio_sequence = 70u;
    link.acked_sequence = 60u;
    link.sent_count = 1u;
    link.sent_sequences[0] = 60u;
    link.dedup[0].valid = true;
    link.last_rx_ms = s_loop_now - TX_LINK_LOSS_TIMEOUT_MS;
    link.last_tx_heartbeat_ms = s_loop_now - TX_HEARTBEAT_PERIOD_MS;
    (void)tx_link_tick(&link, &outbox, &plan); /* LINK_LOST 保持，等待 glue 结算。 */
    CHECK_EQ(0u, outbox.count);

    tx_link_reset_for_reconnect(&link, &outbox);
    CHECK_EQ(0u, link.link_session_id);
    CHECK_EQ(0u, outbox.count);
    CHECK_EQ(0u, link.reliable_sequence);
    CHECK_EQ(0u, link.realtime_sequence);
    CHECK_EQ(0u, link.audio_sequence);
    CHECK_EQ(0u, link.acked_sequence);
    CHECK_EQ(0u, link.sent_count);
    CHECK(!link.dedup[0].valid);
    CHECK_EQ(1u, link.reconnect_count);
    CHECK(link.config.peer_mac_valid);
    CHECK_EQ(5u, link.bond_generation);

    tx_link_start(&link, 0u, TX_LINK_REQ_ATTEMPTS_L1, &outbox, &plan);
    CHECK_EQ(TX_LINK_LINK_REQUEST, link.state);
    CHECK_EQ(1u, outbox.count);
    CHECK(loop_decode_link_request(&outbox, &header, &request));
    CHECK_EQ(0u, header.session);
    CHECK_EQ(1u, header.sequence);
    CHECK_EQ(0u, request.link_session_id);
    CHECK_EQ(5u, request.bond_generation);
    CHECK(request.tx_nonce != old_nonce);
    CHECK(tx_link_sent_contains(&link, header.sequence));

    /* 旧 session STATUS 在新请求和新 ACCEPT 前后都必须无效。 */
    memset(&accept_header, 0, sizeof(accept_header));
    accept_header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    accept_header.message_type = AGENT_MSG_STATUS;
    accept_header.session = old_session;
    accept_header.payload_length = 24u;
    memset(&status, 0, sizeof(status));
    status.link_session_id = old_session;
    uint32_t last_rx = link.last_rx_ms;
    tx_link_handle_status(&link, &accept_header, &status);
    CHECK_EQ(last_rx, link.last_rx_ms);
    CHECK_EQ(0u, link.status_rx_count);

    loop_make_link_accept(&header, &request, 1u, new_session,
                          &accept_header, &accept);
    tx_outbox_clear(&outbox);
    CHECK(tx_link_handle_link_ack(&link, &accept_header, &accept,
                                  &outbox, &plan));
    CHECK_EQ(new_session, link.link_session_id);
    CHECK(link.link_ready_armed);

    accept_header.message_type = AGENT_MSG_STATUS;
    accept_header.session = old_session;
    accept_header.flags = 0u;
    accept_header.ack = 0u;
    last_rx = link.last_rx_ms;
    tx_link_handle_status(&link, &accept_header, &status);
    CHECK_EQ(last_rx, link.last_rx_ms);
    CHECK_EQ(0u, link.status_rx_count);

    s_loop_now += TX_HEARTBEAT_PERIOD_MS;
    tx_link_tick_result_t tick = tx_link_tick(&link, &outbox, &plan);
    CHECK(tick.heartbeat_sent);
    CHECK(!tx_link_is_ready(&link));
    const tx_outbox_entry_t *entry = tx_outbox_peek(&outbox);
    CHECK(entry != NULL);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(entry->packet, entry->size,
                                   &accept_header, &view));
    CHECK_EQ(AGENT_MSG_HEARTBEAT, accept_header.message_type);
    CHECK_EQ(new_session, accept_header.session);

    tx_outbox_clear(&outbox);
    s_loop_now += TX_T_LINK_READY_MS - TX_HEARTBEAT_PERIOD_MS;
    tick = tx_link_tick(&link, &outbox, &plan);
    CHECK(tick.link_ready_changed);
    CHECK(tx_link_is_ready(&link));
    CHECK_EQ(new_session, tx_link_session(&link));
    return true;
}

/* 负向：pair_response 的 ack 不匹配本次请求序号时，TX 必须丢弃而非进 COMMITTING。 */
static bool test_loopback_response_ack_mismatch_rejected(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    tx_pair_t txp;
    tx_bond_t txb;
    tx_link_t txl;
    tx_outbox_t outbox;
    tx_op_plan_t plan;
    tx_hooks_t th = {loop_now_ms, loop_random32, NULL, NULL};

    s_loop_now = 2000u;
    s_loop_rng = 0x11112222u;
    tx_bond_init(&txb, &th);
    (void)tx_bond_load(&txb);
    tx_link_init(&txl, &th);
    tx_pair_init(&txp, &th);
    tx_outbox_init(&outbox);
    memset(&txl.config, 0, sizeof(txl.config));
    memcpy(txl.config.self_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    txl.config.channel_pc = 1u;
    txl.channel = 1u;
    /* 必须先进入配对流程：handle_advertise 只在 SCAN 态处理，
     * 未调 tx_pair_start() 时状态是 IDLE，广播会被直接忽略。 */
    tx_pair_start(&txp, &txb, &txl, &outbox);
    CHECK_EQ(TX_PAIR_STATE_SCAN, txp.state);

    agent_pair_advertise_payload_t adv;
    memset(&adv, 0, sizeof(adv));
    memcpy(adv.device_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    adv.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    adv.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;
    agent_packet_header_t ah;
    memset(&ah, 0, sizeof(ah));
    ah.version = 1u;
    ah.message_type = AGENT_MSG_PAIR_ADVERTISE;
    ah.sequence = 1u;
    ah.payload_length = 16u;
    tx_pair_handle_advertise(&txp, &txb, &txl, &ah, &adv, &outbox);
    CHECK_EQ(TX_PAIR_STATE_AWAIT_CONFIRM, txp.state);
    CHECK_EQ(0u, outbox.count);
    CHECK(tx_pair_confirm_target(&txp, &txb, &txl, &outbox, &plan));
    CHECK_EQ(TX_PAIR_STATE_PREPARING_PEER, txp.state);
    CHECK_EQ(0u, outbox.count);
    tx_op_result_t peer_ok;
    memset(&peer_ok, 0, sizeof(peer_ok));
    peer_ok.all_ok = true;
    tx_pair_apply_ops_result(&txp, &txb, &txl, &outbox, &peer_ok, &plan);
    CHECK_EQ(TX_PAIR_STATE_REQUEST_SENT, txp.state);
    CHECK_EQ(1u, outbox.count);

    /* 构造一个 nonce 正确、flags 正确、但 ack 指向别的序号的响应。 */
    agent_pair_response_payload_t response;
    memset(&response, 0, sizeof(response));
    response.result = AGENT_RESULT_ACCEPT;
    response.tx_nonce = txp.tx_nonce;
    response.channel = 1u;
    response.link_session_id = 0x12345678u;
    response.bond_generation = 1u;
    for (uint32_t i = 0; i < AGENT_PROTOCOL_LMK_SIZE; ++i) {
        response.lmk[i] = (uint8_t)(0xA0u + i);
    }
    agent_packet_header_t resp_header;
    memset(&resp_header, 0, sizeof(resp_header));
    resp_header.version = 1u;
    resp_header.message_type = AGENT_MSG_PAIR_RESPONSE;
    resp_header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    resp_header.ack = txp.request_sequence + 99u; /* 故意不匹配 */

    tx_pair_handle_response(&txp, &txb, &txl, &resp_header, &response, rx_mac,
                            &outbox, &plan);
    /* T1 ④ 不满足 → 丢弃，不得进入 COMMITTING。 */
    CHECK_EQ(TX_PAIR_STATE_REQUEST_SENT, txp.state);
    CHECK_EQ(1u, txp.pair_late_response_count);

    /* nonce 不匹配同样必须被拒绝。 */
    resp_header.ack = txp.request_sequence;
    response.tx_nonce = txp.tx_nonce ^ 0xFFu;
    tx_pair_handle_response(&txp, &txb, &txl, &resp_header, &response, rx_mac,
                            &outbox, &plan);
    CHECK_EQ(TX_PAIR_STATE_REQUEST_SENT, txp.state);
    CHECK_EQ(2u, txp.pair_late_response_count);

    /* flags 不是 0x0005 也必须被拒绝。 */
    response.tx_nonce = txp.tx_nonce;
    resp_header.flags = AGENT_PROTOCOL_FLAG_RELIABLE;
    tx_pair_handle_response(&txp, &txb, &txl, &resp_header, &response, rx_mac,
                            &outbox, &plan);
    CHECK_EQ(TX_PAIR_STATE_REQUEST_SENT, txp.state);
    CHECK_EQ(3u, txp.pair_late_response_count);

    /* 源 MAC 不匹配也必须被拒绝。 */
    static const uint8_t wrong_mac[AGENT_PROTOCOL_MAC_SIZE] = {0xDE, 0xAD, 0xBE,
                                                               0xEF, 0x00, 0x01};
    resp_header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_RESPONSE;
    tx_pair_handle_response(&txp, &txb, &txl, &resp_header, &response, wrong_mac,
                            &outbox, &plan);
    CHECK_EQ(TX_PAIR_STATE_REQUEST_SENT, txp.state);
    CHECK_EQ(4u, txp.pair_late_response_count);
    return true;
}

/* =====================================================================
 * RX 侧 bond_journal 掉电恢复测试（协议 §6.9.1.6 的 16 行分支表）
 * 固定优先级 P0(CRC) → P1(journal 中间态) → P2(待删) → P3(PENDING 残留)
 * → P4(稳定态) → P5(残留槽位)，先判先出、不得并列。
 * ===================================================================== */

static void rx_test_make_active(rx_pair_t *pair, uint32_t generation,
                                bool verified)
{
    static const uint8_t mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                         0x77, 0x9A, 0x54};
    memset(&pair->active, 0, sizeof(pair->active));
    pair->active.valid = true;
    pair->active.generation = generation;
    pair->active.bond_verified = verified;
    /* role / erase_state 是记录级 CRC 与 §6.9.1.6 P0 判定的必需字段：
     * role == NONE 或 generation == 0 会被 pair_record_damaged() 判为损坏，
     * 从而整条测试走进 P0 行 2 而不是它想验证的那一行。 */
    pair->active.role = (uint8_t)(verified ? TX_BOND_ROLE_ACTIVE_VERIFIED
                                           : TX_BOND_ROLE_ACTIVE_UNVERIFIED);
    pair->active.erase_state = (uint8_t)TX_ERASE_KEEP;
    pair->active.channel = 1u;
    memcpy(pair->active.mac, mac, AGENT_PROTOCOL_MAC_SIZE);
    for (uint32_t i = 0; i < AGENT_PROTOCOL_LMK_SIZE; ++i) {
        pair->active.lmk[i] = (uint8_t)(0xA0u + i);
    }
    /* 落盘前必须封装记录级 CRC（glue 的 rx_nvs_write_bond 也这么做），
     * 否则 rx_pair_recover() 会把这条记录判为 P0 损坏。 */
    rx_pair_bond_seal(&pair->active);
    /* seal 会顺手清 bond_verified（它是运行时标志、不入 CRC），
     * 测试需要显式指定该标志时必须在 seal 之后再置。 */
    pair->active.bond_verified = verified;
}

/* 第 4 行（V1.8）：J0 停在 {S1..S5} → I9 保证响应确定未发。
 * 前滚补齐至 S5_DONE、journal **保持**（不清零）、关窗、重启 T_VERIFY。 */
static bool test_rx_pair_recover_j0_response_not_sent(void)
{
    rx_pair_t pair;
    rx_test_pair_setup(&pair);
    rx_test_make_active(&pair, 3u, false);

    /* journal 显示 J0 停在 S1（S5B 之前，resp_ctx 全零）。 */
    rx_pair_journal_begin(&pair, TX_TXN_PVL_COMMIT, 3u, 0u);

    tx_crc_r_result_t r = rx_pair_recover(&pair);
    /* 行 4 命中：前滚至 S5_DONE，journal 保持于 S5_DONE 等 TX 重发（SGL 组合 2/4）。 */
    CHECK(r == TX_CRC_R_OK || r == TX_CRC_R_STABLE_CONVERGE);
    CHECK(!pair.safe_recovery);
    CHECK_EQ(4u, pair.recovery_row);
    CHECK_EQ((uint8_t)TX_TXN_PVL_COMMIT, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S5_DONE, pair.journal.txn_step);
    CHECK(pair.verify_timer_armed);
    CHECK_EQ(1000u + 8000u, pair.verify_deadline_ms);
    CHECK(!pair.window_open); /* V1.8：前滚含关窗（废止「不关窗」） */
    /* 行 4 的计划**不得**含 CLEAR_JOURNAL（journal 保持于 S5_DONE）。 */
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    if (rx_pair_recovery_ops(&pair, ops, &op_count)) {
        for (size_t i = 0; i < op_count; ++i) {
            CHECK(ops[i] != RX_PAIR_OP_NVS_CLEAR_JOURNAL);
        }
    }
    return true;
}

/* 第 5 行（V1.8 重写）：J0 停在 {S5B,S6,S7} + journal resp_ctx →
 * 按 resp_ctx 恢复同一 session，journal 保留至清除点，不重发（S7）。 */
static bool test_rx_pair_recover_resp_session_restored(void)
{
    rx_pair_t pair;
    rx_test_pair_setup(&pair);
    rx_test_make_active(&pair, 7u, true);

    /* 构造「J0 完成到 S7_REGISTERED + resp_ctx、R12 尚未置位、journal 保留」
     * 的掉电现场（V1.8 动作 E：journal 不再立即清零）。 */
    rx_pair_journal_begin(&pair, TX_TXN_PVL_COMMIT, 7u, 0u);
    rx_pair_journal_advance(&pair, TX_TXN_S5_DONE);
    tx_resp_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.link_session_id = 0xCAFEBABEu;
    ctx.sequence = 1u;
    ctx.gen = 7u;
    ctx.result = (uint8_t)AGENT_RESULT_ACCEPT;
    ctx.tx_nonce = 0x0BADF00Du;
    CHECK(rx_pair_journal_arm_resp(&pair, &ctx));
    CHECK_EQ((uint8_t)TX_TXN_S5B_RESP_ARMED, pair.journal.txn_step);
    CHECK(pair.pv_armed);
    rx_pair_journal_advance(&pair, TX_TXN_S6_RESP_SENT);
    rx_pair_journal_advance(&pair, TX_TXN_S7_REGISTERED);

    tx_crc_r_result_t r = rx_pair_recover(&pair);
    CHECK(r == TX_CRC_R_OK || r == TX_CRC_R_STABLE_CONVERGE);
    CHECK(!pair.safe_recovery);
    CHECK_EQ(5u, pair.recovery_row);
    /* 恢复数据唯一来源 = journal.resp_ctx：session 原值可得，不得新建、不得置 0。 */
    const tx_resp_ctx_t *rc = rx_pair_journal_resp_ctx(&pair);
    CHECK(rc != NULL);
    CHECK_EQ(0xCAFEBABEu, rc->link_session_id);
    CHECK(rc->result == (uint8_t)AGENT_RESULT_ACCEPT);
    /* 行 5：T_PV_TTL 自恢复完成时刻重新武装（清除点③）。 */
    CHECK(pair.pv_armed);
    CHECK_EQ(1000u, pair.pv_sent_at_ms);
    /* journal 必须保留（resp_ctx 是恢复依据，清零即丢证据）。 */
    CHECK_EQ((uint8_t)TX_TXN_PVL_COMMIT, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S7_REGISTERED, pair.journal.txn_step);
    /*
     * 协议 §6.9.1.6 行 5：bond_verified **一律重置** false（运行时标志），
     * 并以 t_uv' = 恢复完成时刻启动 T_VERIFY_UNCONFIRMED。
     */
    CHECK(pair.verify_timer_armed);
    CHECK_EQ(1000u + 8000u, pair.verify_deadline_ms);
    CHECK(!pair.window_open);
    /* 行 5 的计划只切 peer：不含任何 NVS 写入、更不含 CLEAR_JOURNAL。 */
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK_EQ(2u, op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, ops[0]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PEER, ops[1]);
    return true;
}

/* 行 5 的证据不自洽分支：resp_ctx.gen 与记录现场分叉 → SAFE_RECOVERY。 */
static bool test_rx_pair_recover_resp_crc_mismatch(void)
{
    rx_pair_t pair;
    rx_test_pair_setup(&pair);
    rx_test_make_active(&pair, 7u, true);
    rx_pair_journal_begin(&pair, TX_TXN_PVL_COMMIT, 7u, 0u);
    rx_pair_journal_advance(&pair, TX_TXN_S5_DONE);
    tx_resp_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.link_session_id = 0xCAFEBABEu;
    ctx.sequence = 1u;
    ctx.gen = 99u; /* 故意与 target 记录世代（7）分叉 */
    ctx.result = (uint8_t)AGENT_RESULT_ACCEPT;
    ctx.tx_nonce = 0x0BADF00Du;
    CHECK(rx_pair_journal_arm_resp(&pair, &ctx));
    /* 现场证据不自洽：不得猜测，一律 SAFE_RECOVERY。 */
    CHECK_EQ(TX_CRC_R_SAFE_RECOVERY, rx_pair_recover(&pair));
    CHECK_EQ(5u, pair.recovery_row);
    CHECK(pair.safe_recovery);
    CHECK(!pair.window_open);
    /* 保留现场：不得因为证据分叉就删掉 Bond 记录。 */
    CHECK(pair.active.valid);
    CHECK_EQ(7u, pair.active.generation);
    return true;
}

/* 第 3 行：journal CRC 损坏 → 转 §CRC-R，不得自行读取 journal 字段。 */
static bool test_rx_pair_recover_journal_crc_broken(void)
{
    rx_pair_t pair;
    rx_test_pair_setup(&pair);
    rx_test_make_active(&pair, 7u, true);

    /* journal 字段声称停在 J2 中间态，但 CRC 不可信。 */
    pair.journal.txn_kind = (uint8_t)TX_TXN_ROLLBACK_SWAP;
    pair.journal.txn_step = (uint8_t)TX_TXN_S4_POINTERS_SWAPPED;
    pair.journal.target_gen = 99u;
    pair.journal.source_gen = 88u;
    pair.journal.journal_crc = 0xDEADu;
    pair.journal.crc_valid =
        (tx_bond_journal_crc(&pair.journal) == pair.journal.journal_crc);
    CHECK(!pair.journal.crc_valid);

    tx_crc_r_result_t r = rx_pair_recover(&pair);
    /* V1.8 §6.9.1.6 行 3：不得按 journal 的 J2 字段前滚，也不得读取 journal
     * 任何字段。记录是 ACTIVE_VERIFIED 单独、指针完好、无 unver/pending →
     * 命中 ④「均不命中」：journal 归一清零后按 P2–P5 继续判定 →
     * 行 14 稳定态正常建链（返回 OK，不是回滚）。 */
    CHECK_EQ(TX_CRC_R_OK, r);
    CHECK(!pair.safe_recovery);
    CHECK_EQ(14u, pair.recovery_row);
    /* journal 已归一为可信清零态并挂 flush 计划（落盘清零走 flush）。 */
    CHECK_EQ((int)TX_TXN_NONE, (int)pair.journal.txn_kind);
    CHECK(pair.journal_clear_pending);
    /* ④ 不置 journal_recovery_needed（只有 ①② 置位）。 */
    CHECK(!pair.journal_recovery_needed);
    CHECK(pair.active.valid);
    CHECK_EQ(7u, pair.active.generation);
    return true;
}

/* journal 写入的单调性与完成后清零。 */
static bool test_rx_pair_journal_step_monotonic(void)
{
    rx_pair_t pair;
    rx_test_pair_setup(&pair);

    rx_pair_journal_begin(&pair, TX_TXN_PVL_COMMIT, 5u, 0u);
    /* 起始值必须是 S1_TARGET_WRITTEN，废止 S0_IDLE 作为起始值。 */
    CHECK_EQ(TX_TXN_S1_TARGET_WRITTEN, pair.journal.txn_step);
    CHECK_EQ(TX_TXN_PVL_COMMIT, pair.journal.txn_kind);
    CHECK_EQ(5u, pair.journal.target_gen);
    CHECK(pair.journal.crc_valid);

    /* 只许前进。 */
    rx_pair_journal_advance(&pair, TX_TXN_S5B_RESP_ARMED);
    CHECK_EQ(TX_TXN_S5B_RESP_ARMED, pair.journal.txn_step);
    rx_pair_journal_advance(&pair, TX_TXN_S1_TARGET_WRITTEN); /* 回退应被拒绝 */
    CHECK_EQ(TX_TXN_S5B_RESP_ARMED, pair.journal.txn_step);
    CHECK_EQ(AGENT_AIR_ERR_PROTOCOL_VALUE, pair.last_error);

    /* 每次修改后 CRC 都要重算，否则恢复时会误判为 journal 损坏。 */
    CHECK(pair.journal.crc_valid);
    CHECK_EQ(pair.journal.journal_crc, tx_bond_journal_crc(&pair.journal));

    /* V1.8：journal 清零**同时**清 resp_ctx（memset 覆盖）——记录级 resp_*
     * 已废止，journal 是响应恢复上下文的唯一载体。 */
    rx_pair_journal_clear(&pair);
    CHECK_EQ(TX_TXN_S0_IDLE, pair.journal.txn_step);
    CHECK_EQ(TX_TXN_NONE, pair.journal.txn_kind);
    CHECK_EQ(0u, pair.journal.target_gen);
    CHECK_EQ(0u, pair.journal.resp_ctx.link_session_id);
    CHECK(pair.journal.crc_valid);
    CHECK_EQ(pair.journal.journal_crc, tx_bond_journal_crc(&pair.journal));
    return true;
}

/* crc_valid 本身纳入 journal CRC：所有清零、新建与 CRC-R0 归一路径都必须
 * 先置 true 再封存，不能只看 crc_valid 标志而忽略真实 CRC 已失配。 */
static bool test_bond_journal_crc_sealing(void)
{
    rx_pair_t pair;
    tx_bond_t bond;
    tx_op_plan_t plan;

    rx_test_pair_setup(&pair);
    pair.journal.crc_valid = false;
    rx_pair_journal_begin(&pair, TX_TXN_PVL_COMMIT, 5u, 0u);
    CHECK(pair.journal.crc_valid);
    CHECK_EQ(pair.journal.journal_crc, tx_bond_journal_crc(&pair.journal));
    rx_pair_journal_clear(&pair);
    CHECK(pair.journal.crc_valid);
    CHECK_EQ(pair.journal.journal_crc, tx_bond_journal_crc(&pair.journal));

    tx_bond_init(&bond, NULL);
    bond.journal.crc_valid = false;
    CHECK(tx_bond_txn_begin(&bond, TX_TXN_COMMIT_CANDIDATE, 2u, 1u, &plan));
    CHECK(bond.journal.crc_valid);
    CHECK_EQ(bond.journal.journal_crc, tx_bond_journal_crc(&bond.journal));

    tx_bond_init(&bond, NULL);
    bond.journal.crc_valid = false;
    bond_make_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                     TX_ERASE_KEEP, 5u);
    bond.active_gen = 5u;
    CHECK_EQ(TX_CRC_R_R0_STABLE_UNVER, tx_bond_recover(&bond));
    CHECK(bond.journal.crc_valid);
    CHECK_EQ(bond.journal.journal_crc, tx_bond_journal_crc(&bond.journal));

    tx_bond_init(&bond, NULL);
    bond.journal.crc_valid = false;
    bond_make_record(&bond.slots[0], TX_BOND_ROLE_ACTIVE_VERIFIED,
                     TX_ERASE_KEEP, 7u);
    bond.slots[0].crc_valid = true;
    bond.slots[0].record_crc = tx_bond_record_crc(&bond.slots[0]);
    bond.active_gen = 7u;
    CHECK_EQ(TX_CRC_R_OK, tx_bond_recover(&bond));
    CHECK(bond.journal.crc_valid);
    CHECK_EQ(bond.journal.journal_crc, tx_bond_journal_crc(&bond.journal));
    return true;
}

/* ================================================================== */
/* 协议 §6.9.1.6 十六行掉电恢复表 + J3/J4 定时器的主机测试            */
/* ================================================================== */

/* 造一条可落盘的 Bond 记录（含记录级 CRC）。
 * mac 末字节与 LMK 都从 generation 派生，便于断言「世代确实换了」。 */
static void rx_test_fill_record(rx_pair_bond_t *rec, uint8_t role, uint8_t erase_state,
                                uint32_t generation, uint32_t prev_gen)
{
    memset(rec, 0, sizeof(*rec));
    rec->valid = true;
    rec->role = role;
    rec->erase_state = erase_state;
    rec->generation = generation;
    rec->prev_gen = prev_gen;
    rec->channel = 1u;
    rec->mac[0] = 0x84u;
    rec->mac[1] = 0xC7u;
    rec->mac[2] = 0xBBu;
    rec->mac[3] = 0x77u;
    rec->mac[4] = 0x9Au;
    rec->mac[5] = (uint8_t)generation;
    for (uint32_t i = 0; i < AGENT_PROTOCOL_LMK_SIZE; ++i) {
        rec->lmk[i] = (uint8_t)(0xA0u + generation + i);
    }
    rx_pair_bond_seal(rec);
}

/* 直接往 journal 里写 resp_ctx（模拟 S5B 已落盘的掉电现场，绕过
 * rx_pair_journal_arm_resp 的正常时序校验）。V1.8：记录级 resp_* 已废止，
 * resp_ctx 只存在于 bond_journal，完整性随 journal_crc 重算。 */
static void rx_test_set_journal_resp(rx_pair_t *pair, uint32_t session_id,
                                     uint32_t gen)
{
    tx_resp_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.link_session_id = session_id;
    ctx.sequence = 1u;
    ctx.gen = gen;
    ctx.result = (uint8_t)AGENT_RESULT_ACCEPT;
    ctx.tx_nonce = 0x5A5A5A5Au;
    pair->journal.resp_ctx = ctx;
    pair->journal.journal_crc = tx_bond_journal_crc(&pair->journal);
}

/* 模拟一次完整重启：从 NVS 读回两槽 + journal，然后走真实加载路径。 */
static void rx_test_reboot(rx_pair_t *pair,
                           const rx_pair_bond_t *slot0,
                           const rx_pair_bond_t *slot2,
                           uint8_t txn_kind, uint8_t txn_step,
                           uint32_t target_gen, uint32_t source_gen)
{
    rx_test_pair_setup(pair);
    rx_pair_load_bond(pair, slot0, slot2);
    if (txn_kind == (uint8_t)TX_TXN_NONE) {
        rx_pair_journal_clear(pair);
        return;
    }
    pair->journal.txn_kind = txn_kind;
    pair->journal.txn_step = txn_step;
    pair->journal.target_gen = target_gen;
    pair->journal.source_gen = source_gen;
    pair->journal.journal_crc = tx_bond_journal_crc(&pair->journal);
    pair->journal.crc_valid = true;
}

/* 断言 op 计划逐项相等：顺序是协议 §6.9.1 的强制口径，不得调换。 */
static bool rx_test_ops_equal(const char *tag,
                              const rx_pair_op_t *ops, size_t op_count,
                              const rx_pair_op_t *expected, size_t expected_count)
{
    if (op_count != expected_count) {
        printf("FAIL %s: op_count %zu != expected %zu\n", tag, op_count, expected_count);
        return false;
    }
    for (size_t i = 0; i < op_count; ++i) {
        if (ops[i] != expected[i]) {
            printf("FAIL %s: ops[%zu] = %d, expected %d\n",
                   tag, i, (int)ops[i], (int)expected[i]);
            return false;
        }
    }
    return true;
}

/* 行 1：slot2 记录级 CRC 失败 → 物理清除 slot2，active_gen 不受影响。 */
static bool test_rx_pair_recover_row1_slot2_damaged(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t expected[] = {RX_PAIR_OP_NVS_RECYCLE_SLOT2, RX_PAIR_OP_NVS_COMMIT};

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_PENDING,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    slot2.record_crc ^= 0xFFFFu; /* 记录级 CRC 失败：该记录字段值一律不可信 */
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);

    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(1u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK_EQ(1u, pair.record_crc_fail_count);
    /* 已绑定 → 关窗、正常建链；bond_verified 是运行时量，一律重置 false */
    CHECK(!pair.window_open);
    CHECK(!pair.active.bond_verified);
    CHECK(!pair.verify_timer_armed);
    /* peer 目标仍是 active：损坏的 slot2 不得参与任何解析 */
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 2u));
    rx_pair_apply_ops_result(&pair, &ok);
    /* 槽位只在落盘成功之后才改 */
    CHECK(!pair.pending.valid);
    CHECK(!pair.backup.valid);
    CHECK(pair.active.valid);
    CHECK_EQ(3u, pair.active.generation);

    /* 变体：现场只剩一条损坏记录 → 等价无 Bond，回未绑定态、常开广播 */
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_PENDING,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    slot2.record_crc ^= 0xFFFFu;
    rx_test_reboot(&pair, NULL, &slot2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(1u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK(pair.window_open);
    CHECK(pair.window_forever);
    return true;
}

/* 行 2：active 记录损坏。有备份 → 回滚到备份；无备份 → 回未绑定态。 */
static bool test_rx_pair_recover_row2_active_damaged(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t with_backup[] = {
        RX_PAIR_OP_NVS_MARK_ACTIVE_DELETE_PENDING, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_NVS_PROMOTE_BACKUP, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER, RX_PAIR_OP_ESPNOW_ADD_PEER,
    };
    const rx_pair_op_t no_backup[] = {
        RX_PAIR_OP_NVS_RECYCLE_ACTIVE, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER,
    };

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    slot0.record_crc ^= 0xFFFFu;
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);

    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(2u, pair.recovery_row);
    CHECK_EQ(1u, pair.recovery_slot);
    /* 旧代重新上位 → 重启 T_VERIFY_UNCONFIRMED；已绑定 → 关窗 */
    CHECK(pair.verify_timer_armed);
    CHECK_EQ(1000u + RX_PAIR_T_VERIFY_UNCONFIRMED_MS, pair.verify_deadline_ms);
    CHECK(!pair.window_open);
    CHECK(rx_pair_peer_target(&pair) == &pair.backup);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, with_backup, 6u));
    rx_pair_apply_ops_result(&pair, &ok);
    /* 旧代上位后角色必须落回 ACTIVE_UNVERIFIED：bond_verified 不持久化 */
    CHECK(pair.active.valid);
    CHECK_EQ(3u, pair.active.generation);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED, pair.active.role);
    CHECK_EQ((uint8_t)TX_ERASE_KEEP, pair.active.erase_state);
    CHECK(!pair.active.bond_verified);
    CHECK(!pair.backup.valid);
    /* state 只描述「本次启动内有无进行中的 transaction」：BONDED 仅在换钥事务
     * 于本次启动内前滚完成时置位（行 4–7）。行 2 与行 14 一样保持 IDLE。 */
    CHECK_EQ(RX_PAIR_STATE_IDLE, pair.state);

    /* 无备份：只剩 del_peer（目标是那条损坏记录本身），回未绑定态 */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    slot0.record_crc ^= 0xFFFFu;
    rx_test_reboot(&pair, &slot0, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(2u, pair.recovery_row);
    CHECK_EQ(1u, pair.recovery_slot);
    CHECK(!pair.verify_timer_armed);
    CHECK(pair.window_open);
    CHECK(pair.window_forever);
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, no_backup, 3u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.active.valid);
    CHECK(!pair.pv_armed);
    CHECK_EQ(RX_PAIR_STATE_IDLE, pair.state);
    return true;
}

/* 行 4 / 行 5（V1.8 重写）：J0 中断在 S1（确定未发 → 前滚至 S5_DONE、
 * journal 保持）与 S5B（resp_ctx 已落盘 → 按 journal 恢复、journal 保留）。 */
static bool test_rx_pair_recover_rows4_5_j0_roll_forward(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    /* 行 4（未交换）：补齐 S2..S5 并**保持** journal 于 S5_DONE —— 计划
     * 不含 CLEAR_JOURNAL（V1.8 废止旧行 4 的清零口径）。 */
    const rx_pair_op_t row4_expected[] = {
        RX_PAIR_OP_NVS_PROMOTE_ACTIVE, RX_PAIR_OP_NVS_DEMOTE_ACTIVE,
        RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER, RX_PAIR_OP_ESPNOW_ADD_PEER,
    };

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_PENDING,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_PVL_COMMIT,
                   (uint8_t)TX_TXN_S1_TARGET_WRITTEN, 5u, 3u);

    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(4u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    /* I9：{S1..S5} 的掉电点响应确定未发 → 不写 resp_ctx */
    CHECK_EQ(0u, pair.journal.resp_ctx.link_session_id);
    CHECK(pair.verify_timer_armed);
    CHECK_EQ(1000u + RX_PAIR_T_VERIFY_UNCONFIRMED_MS, pair.verify_deadline_ms);
    CHECK(!pair.window_open);
    CHECK(rx_pair_peer_target(&pair) == &pair.pending);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, row4_expected, 5u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(5u, pair.active.generation);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED, pair.active.role);
    /* 旧代降为回滚备份（世代号不得清零，J2 与 §6.9.3.1 都靠它判定） */
    CHECK(pair.backup.valid);
    CHECK_EQ(3u, pair.backup.generation);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP, pair.backup.role);
    CHECK(!pair.pending.valid);
    CHECK_EQ(RX_PAIR_STATE_BONDED, pair.state);
    /* V1.8 行 4：journal **保持**于 kind=J0 / step=S5_DONE，等 TX 重发命中
     * SGL 组合 2/4；TX 永不重发时由 R11 到期按 J2/J4 收敛。 */
    CHECK_EQ((uint8_t)TX_TXN_PVL_COMMIT, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S5_DONE, pair.journal.txn_step);
    CHECK(!pair.pv_armed);

    /* 行 5：S5B + resp_ctx 已落盘。S5B 蕴含 S4 已持久化，真实掉电现场是
     * slot0 = 新代 ACTIVE_UNVERIFIED(gen=5)、slot2 = 旧代 ROLLBACK_BACKUP(gen=3)。
     * 重启必须按 journal resp_ctx 恢复同一 session（幂等重发一次 link_ack
     * 由 rx_link 消费 resp_ctx 完成）。 */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_PVL_COMMIT,
                   (uint8_t)TX_TXN_S5B_RESP_ARMED, 5u, 3u);
    rx_test_set_journal_resp(&pair, 0xCAFEBABEu, 5u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(5u, pair.recovery_row);
    CHECK(pair.recovery_swapped);
    CHECK(pair.verify_timer_armed);
    /* T_PV_TTL（清除点③）自恢复完成时刻重新武装 */
    CHECK(pair.pv_armed);
    CHECK_EQ(1000u, pair.pv_sent_at_ms);
    const tx_resp_ctx_t *rc = rx_pair_journal_resp_ctx(&pair);
    CHECK(rc != NULL);
    CHECK_EQ(0xCAFEBABEu, rc->link_session_id);
    rx_pair_op_t ops5[RX_PAIR_MAX_OPS];
    size_t op_count5 = 0;
    /* 行 5 的计划只切 peer：journal 保留至清除点，不得出现 CLEAR_JOURNAL */
    const rx_pair_op_t row5_expected[] = {
        RX_PAIR_OP_ESPNOW_DEL_PEER, RX_PAIR_OP_ESPNOW_ADD_PEER,
    };
    CHECK(rx_pair_recovery_ops(&pair, ops5, &op_count5));
    CHECK(rx_test_ops_equal(__func__, ops5, op_count5, row5_expected, 2u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ((uint8_t)TX_TXN_PVL_COMMIT, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S5B_RESP_ARMED, pair.journal.txn_step);
    rc = rx_pair_journal_resp_ctx(&pair);
    CHECK(rc != NULL);
    CHECK_EQ(0xCAFEBABEu, rc->link_session_id);
    return true;
}

/* 行 6 / 行 7：J1 中断在 S2（旧代已标待删）与 S4（指针已换、备份未清）。 */
static bool test_rx_pair_recover_rows6_7_j1_roll_forward(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t expected[] = {
        RX_PAIR_OP_NVS_PROMOTE_ACTIVE, RX_PAIR_OP_NVS_DEMOTE_ACTIVE,
        RX_PAIR_OP_NVS_CLEAR_JOURNAL, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER, RX_PAIR_OP_ESPNOW_ADD_PEER,
    };
    /* S4_POINTERS_SWAPPED 之后：slot0 已是 target_gen，计划里不得再出现
     * PROMOTE_ACTIVE/DEMOTE_ACTIVE，只剩「清 journal + peer 指向 target」。 */
    const rx_pair_op_t swapped_expected[] = {
        RX_PAIR_OP_NVS_CLEAR_JOURNAL, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER, RX_PAIR_OP_ESPNOW_ADD_PEER,
    };

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_PENDING,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);

    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_COMMIT_CANDIDATE,
                   (uint8_t)TX_TXN_S2_SOURCE_MARKED, 5u, 3u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(6u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK(pair.verify_timer_armed);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 6u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(5u, pair.active.generation);
    CHECK_EQ(3u, pair.backup.generation);
    CHECK(!pair.pending.valid);

    /* 行 7 的真实现场：指针**已经**交换 —— slot0 = 新代(target_gen=5)、
     * slot2 = 旧代 ROLLBACK_BACKUP(gen=3)。此时前滚只剩清 journal，
     * 绝不能再交换一次（否则 active_gen 会在 5/3 之间每次重启翻一代）。 */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_COMMIT_CANDIDATE,
                   (uint8_t)TX_TXN_S4_POINTERS_SWAPPED, 5u, 3u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(7u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK(pair.recovery_swapped);
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, swapped_expected, 4u));
    rx_pair_apply_ops_result(&pair, &ok);
    /* 世代不得翻转：仍是 target 的 5，旧代 3 原样留在 backup 等 J3 门控 */
    CHECK_EQ(5u, pair.active.generation);
    CHECK(pair.backup.valid);
    CHECK_EQ(3u, pair.backup.generation);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP, pair.backup.role);
    CHECK(!pair.pending.valid);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    CHECK_EQ(RX_PAIR_STATE_BONDED, pair.state);
    return true;
}

/* 行 4/行 5 的两条自相矛盾证据（V1.8：I9 与「S5B 恒带 resp_ctx」）→
 * 保留现场、关窗、进 SAFE_RECOVERY。 */
static bool test_rx_pair_recover_row5_evidence_conflict(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);

    /* 矛盾 1：停在 S1（I9：esp_now_send 尚未被允许调用）却带非零 resp_ctx */
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_PENDING,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_PVL_COMMIT,
                   (uint8_t)TX_TXN_S1_TARGET_WRITTEN, 5u, 3u);
    rx_test_set_journal_resp(&pair, 0x1234u, 5u);
    CHECK_EQ(TX_CRC_R_SAFE_RECOVERY, rx_pair_recover(&pair));
    CHECK_EQ(5u, pair.recovery_row);
    CHECK(pair.safe_recovery);
    CHECK(!pair.window_open);
    CHECK(!pair.verify_timer_armed);
    /* SAFE_RECOVERY 下不得自动修复、不得产出任何计划（保留现场供取证） */
    CHECK(!rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK_EQ(0u, op_count);
    /* 槽位一律未动 */
    CHECK(pair.pending.valid);
    CHECK_EQ(3u, pair.active.generation);

    /* 矛盾 2：停在 S5B（发送已武装、与 resp_ctx 同一次写入）却 resp_ctx 全零 */
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_PENDING,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_PVL_COMMIT,
                   (uint8_t)TX_TXN_S5B_RESP_ARMED, 5u, 3u);
    CHECK_EQ(TX_CRC_R_SAFE_RECOVERY, rx_pair_recover(&pair));
    CHECK_EQ(5u, pair.recovery_row);
    CHECK(pair.safe_recovery);
    return true;
}

/* 行 8：J2 回滚事务中断 → 把旧代从 slot2 续作回 slot0。 */
static bool test_rx_pair_recover_row8_j2_roll_forward(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t expected[] = {
        RX_PAIR_OP_NVS_PROMOTE_BACKUP, RX_PAIR_OP_NVS_CLEAR_JOURNAL,
        RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER, RX_PAIR_OP_ESPNOW_ADD_PEER,
    };
    /* S4 已交换：slot0 已是旧代，slot2 是待清的「源」→ 用 RECYCLE_SLOT2 续作 S5，
     * 不得再 PROMOTE_BACKUP（那会把失败的新代重新扶回 active）。 */
    const rx_pair_op_t swapped_expected[] = {
        RX_PAIR_OP_NVS_RECYCLE_SLOT2, RX_PAIR_OP_NVS_CLEAR_JOURNAL,
        RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER, RX_PAIR_OP_ESPNOW_ADD_PEER,
    };

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_ROLLBACK_SWAP,
                   (uint8_t)TX_TXN_S2_SOURCE_MARKED, 3u, 5u);

    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(8u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    /* 回滚不是新世代上位：不启动验证定时器，也不开窗 */
    CHECK(!pair.verify_timer_armed);
    CHECK(!pair.window_open);
    CHECK(rx_pair_peer_target(&pair) == &pair.backup);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 5u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(3u, pair.active.generation);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED, pair.active.role);
    CHECK(!pair.backup.valid);
    /* 同行 2：J2 回滚续作完成后没有进行中的 transaction → 保持 IDLE */
    CHECK_EQ(RX_PAIR_STATE_IDLE, pair.state);

    /* 指针已交换的 J2 现场：slot0 = 旧代 3（回滚目标），slot2 = 失败的新代 5 */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_ROLLBACK_SWAP,
                   (uint8_t)TX_TXN_S4_POINTERS_SWAPPED, 3u, 5u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(8u, pair.recovery_row);
    CHECK(pair.recovery_swapped);
    /* peer 必须指向 slot0 的旧代，绝不能指向即将被清掉的源记录 */
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, swapped_expected, 5u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(3u, pair.active.generation);
    CHECK(!pair.backup.valid);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    return true;
}

/* 行 9：J3 中断 → 幂等续作清除旧备份；P1 优先于 P2（行 11）。 */
static bool test_rx_pair_recover_row9_j3_roll_forward(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const char *reason = NULL;
    const rx_pair_op_t expected[] = {RX_PAIR_OP_NVS_RECYCLE_SLOT2,
                                     RX_PAIR_OP_NVS_CLEAR_JOURNAL,
                                     RX_PAIR_OP_NVS_COMMIT};

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_DELETE_PENDING, 3u, 0u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_PURGE_BACKUP,
                   (uint8_t)TX_TXN_S2_SOURCE_MARKED, 0u, 3u);

    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    /* slot2 带着 DELETE_PENDING，但 journal 判定先出：必须走行 9 而不是行 11 */
    CHECK_EQ(9u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK(!pair.verified_at_valid);
    /* 行 9 统一按 role 判据：本例 active 为 ACTIVE_VERIFIED，**不得**被拖回
     * T_VERIFY_UNCONFIRMED 窗口（只有 ACTIVE_UNVERIFIED 才武装）；
     * 已绑定 → 窗口不动。 */
    CHECK(!pair.verify_timer_armed);
    CHECK(!pair.window_open);
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 3u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.backup.valid);
    CHECK(!pair.purge_in_progress);
    CHECK(pair.active.valid);
    CHECK_EQ(5u, pair.active.generation);
    /* J3 已续作完成 → 备份槽已回收，门控回到「无旧备份可删」 */
    CHECK(!rx_pair_purge_allowed(&pair, &reason));
    CHECK(reason != NULL && strcmp(reason, "no_backup") == 0);
    return true;
}

/* 行 10：J4 中断 → 续作丢弃未验证新代，回未绑定态。 */
static bool test_rx_pair_recover_row10_j4_roll_forward(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t expected[] = {
        RX_PAIR_OP_NVS_RECYCLE_ACTIVE, RX_PAIR_OP_NVS_CLEAR_JOURNAL,
        RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER,
    };

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_reboot(&pair, &slot0, NULL, (uint8_t)TX_TXN_DISCARD_ACTIVE,
                   (uint8_t)TX_TXN_S2_SOURCE_MARKED, 0u, 5u);

    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(10u, pair.recovery_row);
    CHECK_EQ(1u, pair.recovery_slot);
    /* 丢弃 active 后现场为空 → 未绑定常开广播；不启动验证定时器 */
    CHECK(pair.window_open);
    CHECK(pair.window_forever);
    CHECK(!pair.verify_timer_armed);
    /* del_peer 的目标是被丢弃的 active 本身 */
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 4u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.active.valid);
    CHECK(!pair.pv_armed);
    CHECK_EQ(RX_PAIR_STATE_IDLE, pair.state);
    return true;
}

/* 行 11：槽位带 DELETE_PENDING 标记但无 journal → 续作物理清除。 */
static bool test_rx_pair_recover_row11_delete_pending(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t slot2_expected[] = {RX_PAIR_OP_NVS_RECYCLE_SLOT2,
                                           RX_PAIR_OP_NVS_COMMIT};
    const rx_pair_op_t slot0_expected[] = {
        RX_PAIR_OP_NVS_RECYCLE_ACTIVE, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER,
    };

    /* slot2 被标记：active 保留不动，窗口不动。行 11 与行 9/13/14 统一按
     * role 判据：本例 active 为 ACTIVE_VERIFIED，不重启 T_VERIFY_UNCONFIRMED。 */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_DELETE_PENDING, 3u, 0u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(11u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK(!pair.verify_timer_armed);
    CHECK(!pair.verified_at_valid);
    CHECK(!pair.window_open);
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, slot2_expected, 2u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.backup.valid);
    CHECK(pair.active.valid);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, pair.active.role);

    /* slot0 被标记：现场清空 → 未绑定常开 */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_DELETE_PENDING, 5u, 3u);
    rx_test_reboot(&pair, &slot0, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(11u, pair.recovery_row);
    CHECK_EQ(1u, pair.recovery_slot);
    CHECK(pair.window_open);
    CHECK(pair.window_forever);
    CHECK(!pair.verify_timer_armed);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, slot0_expected, 3u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.active.valid);
    CHECK_EQ(RX_PAIR_STATE_IDLE, pair.state);
    return true;
}

/* 行 12 / 行 13：PENDING 残留（无 journal）。 */
static bool test_rx_pair_recover_rows12_13_pending_residual(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t row12[] = {
        RX_PAIR_OP_NVS_RECYCLE_SLOT2, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER,
    };
    const rx_pair_op_t row13[] = {
        RX_PAIR_OP_NVS_RECYCLE_SLOT2, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER, RX_PAIR_OP_ESPNOW_ADD_PEER,
    };

    /* 行 12：prev_gen == 0 且无 active → 从未有上位过的 PENDING 残留 */
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_PENDING,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_reboot(&pair, NULL, &slot2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(12u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK(pair.window_open);
    CHECK(pair.window_forever);
    CHECK(!pair.verify_timer_armed);
    CHECK(rx_pair_peer_target(&pair) == &pair.pending);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, row12, 3u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.pending.valid);
    CHECK_EQ(RX_PAIR_STATE_IDLE, pair.state);

    /* 行 13：prev_gen != 0 且有 active → 丢弃候选，用旧代密钥重建链路 */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_PENDING,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(13u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK(!pair.window_open);
    CHECK(pair.verify_timer_armed);
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, row13, 4u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.pending.valid);
    /* 候选未上位过 → 不得改变旧代记录的 role */
    CHECK(pair.active.valid);
    CHECK_EQ(3u, pair.active.generation);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED, pair.active.role);
    return true;
}

/* 行 14：稳定态 ST-1/ST-2/ST-3/ST-4/ST-5（无残留、无 journal）。 */
static bool test_rx_pair_recover_row14_stable_states(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t expected[] = {RX_PAIR_OP_ESPNOW_DEL_PEER,
                                     RX_PAIR_OP_ESPNOW_ADD_PEER};

    /* ST-3：ACTIVE_VERIFIED + ROLLBACK_BACKUP → 关窗、不启定时器、保留两者 */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(14u, pair.recovery_row);
    CHECK_EQ(1u, pair.recovery_slot);
    CHECK(!pair.window_open);
    CHECK(!pair.verify_timer_armed);
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 2u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(pair.active.valid);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, pair.active.role);
    CHECK(pair.backup.valid);
    CHECK_EQ(3u, pair.backup.generation);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP, pair.backup.role);

    /* ST-1：ACTIVE_UNVERIFIED 单记录 → 重启 T_VERIFY_UNCONFIRMED */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_reboot(&pair, &slot0, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(14u, pair.recovery_row);
    CHECK(pair.verify_timer_armed);
    CHECK_EQ(1000u + RX_PAIR_T_VERIFY_UNCONFIRMED_MS, pair.verify_deadline_ms);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 2u));

    /* ST-0：无任何记录 → 未绑定常开、不启定时器。
     * 十六行表里没有「空现场」这一行，recovery_row 保持哨兵 0（不是行 14）。 */
    rx_test_reboot(&pair, NULL, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(0u, pair.recovery_row);
    CHECK_EQ(0u, pair.recovery_slot);
    CHECK(pair.window_open);
    CHECK(pair.window_forever);
    CHECK(!pair.verify_timer_armed);
    return true;
}

/* 行 15：erase_state == ERASED 的残留记录 → 立即物理清除。 */
static bool test_rx_pair_recover_row15_erased_residual(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t slot0_expected[] = {RX_PAIR_OP_NVS_RECYCLE_ACTIVE,
                                           RX_PAIR_OP_NVS_COMMIT};
    const rx_pair_op_t slot2_expected[] = {RX_PAIR_OP_NVS_RECYCLE_SLOT2,
                                           RX_PAIR_OP_NVS_COMMIT};

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_ERASED, 5u, 3u);
    rx_test_reboot(&pair, &slot0, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(15u, pair.recovery_row);
    CHECK_EQ(1u, pair.recovery_slot);
    CHECK(pair.window_open);
    CHECK(pair.window_forever);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, slot0_expected, 2u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.active.valid);

    /* slot2 侧：角色必须是 ROLLBACK_BACKUP，否则会先被 P3（行 12/13）截获 */
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_ERASED, 3u, 0u);
    rx_test_reboot(&pair, NULL, &slot2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(15u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK(pair.window_open);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, slot2_expected, 2u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.backup.valid);
    return true;
}

/* rx_pair_peer_target()：每一行的 peer 目标，以及无目标时的退化分支。 */
static bool test_rx_pair_peer_target_per_row(void)
{
    rx_pair_t pair;
    const rx_pair_bond_t *expected;

    rx_test_pair_setup(&pair);
    rx_test_fill_record(&pair.active, (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_fill_record(&pair.pending, (uint8_t)TX_BOND_ROLE_PENDING,
                        (uint8_t)TX_ERASE_KEEP, 7u, 5u);
    rx_test_fill_record(&pair.backup, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);

    /* V1.8：恢复表收敛为 15 行（旧行 16 不可达，见 rx_pair_recover 的 P4 注释） */
    for (uint8_t row = 0; row <= 15u; ++row) {
        pair.recovery_row = row;
        expected = &pair.active;
        switch (row) {
        case 0u:   /* 非恢复路径：pending 优先，其余回 active */
        case 4u:
        case 5u:
        case 6u:
        case 7u:
        case 12u:
            expected = &pair.pending;
            break;
        case 2u:
        case 8u:
            expected = &pair.backup;
            break;
        default:
            break;
        }
        if (rx_pair_peer_target(&pair) != expected) {
            printf("FAIL %s: row %u peer target mismatch\n", __func__, (unsigned)row);
            return false;
        }
    }

    /* 退化分支 1：无 PENDING 候选 */
    memset(&pair.pending, 0, sizeof(pair.pending));
    pair.recovery_row = 4u;
    CHECK(rx_pair_peer_target(&pair) == NULL);
    pair.recovery_row = 12u;
    CHECK(rx_pair_peer_target(&pair) == NULL);
    pair.recovery_row = 0u;
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    /* 退化分支 2：无回滚备份 → 回 active */
    memset(&pair.backup, 0, sizeof(pair.backup));
    pair.recovery_row = 2u;
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    pair.recovery_row = 8u;
    CHECK(rx_pair_peer_target(&pair) == &pair.active);
    /* 退化分支 3：现场全空 → 无 peer 可注册 */
    memset(&pair.active, 0, sizeof(pair.active));
    pair.recovery_row = 14u;
    CHECK(rx_pair_peer_target(&pair) == NULL);
    return true;
}

/* J4：T_VERIFY_UNCONFIRMED 到期未验证 → 丢弃 active；已验证则不得触发。 */
static bool test_rx_pair_verify_timer_discards_active(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    rx_pair_tick_result_t tick_result;
    const rx_pair_op_t expected[] = {
        RX_PAIR_OP_NVS_MARK_ACTIVE_DELETE_PENDING, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_NVS_RECYCLE_ACTIVE, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER,
    };

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_reboot(&pair, &slot0, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(14u, pair.recovery_row);
    CHECK(pair.verify_timer_armed);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    rx_pair_apply_ops_result(&pair, &ok);

    /* 到期前一毫秒不触发；只回报一次（armed 立即撤销） */
    s_rx_test_now = pair.verify_deadline_ms - 1u;
    tick_result = rx_pair_tick(&pair);
    CHECK(!tick_result.verify_expired);
    CHECK(pair.verify_timer_armed);
    s_rx_test_now = pair.verify_deadline_ms;
    tick_result = rx_pair_tick(&pair);
    CHECK(tick_result.verify_expired);
    CHECK(!pair.verify_timer_armed);
    tick_result = rx_pair_tick(&pair);
    CHECK(!tick_result.verify_expired);

    /* glue 取 J4 计划：两阶段物理清除 active，然后 del_peer */
    CHECK(rx_pair_discard_active(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 5u));
    CHECK_EQ((uint8_t)TX_ERASE_DELETE_PENDING, pair.active.erase_state);
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.active.valid);
    CHECK_EQ(1u, pair.discard_count);
    /* J4 后现场为空 → 回未绑定态、常开广播 */
    CHECK(pair.window_open);
    CHECK(pair.window_forever);
    CHECK_EQ(RX_PAIR_STATE_IDLE, pair.state);

    /* I8：已验证的 active 不得被 J4 丢弃（覆盖「置位早于恢复判定」的时序） */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_reboot(&pair, &slot0, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK(rx_pair_notify_link_verified(&pair, 5u));
    CHECK(pair.active.bond_verified);
    CHECK(!pair.verify_timer_armed);
    pair.verify_timer_armed = true;
    pair.verify_deadline_ms = s_rx_test_now;
    s_rx_test_now += RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
    tick_result = rx_pair_tick(&pair);
    CHECK(!tick_result.verify_expired);
    CHECK(!pair.verify_timer_armed);
    CHECK(!rx_pair_discard_active(&pair, ops, &op_count));
    CHECK_EQ(0u, op_count);
    CHECK(pair.active.valid);
    return true;
}

/* R11（backup_gen != 0）：T_VERIFY_UNCONFIRMED 到期必须走 J2 ROLLBACK_SWAP
 * 回滚旧代，不得走 J4 丢弃；J2 计划必须先写 journal intent + 源标记，
 * 再提升旧备份并清 journal，最后把 peer 切到 active_gen（旧代）。 */
static bool test_rx_pair_verify_timer_rolls_back_to_backup(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    rx_pair_op_result_t fail = {false, RX_PAIR_OP_NVS_COMMIT, -1};
    rx_pair_tick_result_t tick_result;
    const rx_pair_op_t expected[] = {
        RX_PAIR_OP_NVS_MARK_ACTIVE_DELETE_PENDING, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_NVS_PROMOTE_BACKUP, RX_PAIR_OP_NVS_CLEAR_JOURNAL,
        RX_PAIR_OP_NVS_COMMIT, RX_PAIR_OP_ESPNOW_DEL_PEER,
        RX_PAIR_OP_ESPNOW_ADD_PEER,
    };

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 4u, 0u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(14u, pair.recovery_row);
    CHECK(pair.active.valid);
    CHECK_EQ(5u, pair.active.generation);
    CHECK(pair.backup.valid);
    CHECK_EQ(4u, pair.backup.generation);
    CHECK(pair.verify_timer_armed);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(rx_pair_is_bonded(&pair));
    CHECK_EQ(RX_PAIR_PEER_ACTIVE, pair.peer_state);

    /* 已验证 active 不得回滚；有备份时 J4 必须拒绝。 */
    pair.active.bond_verified = true;
    CHECK(!rx_pair_rollback_swap(&pair, ops, &op_count));
    CHECK_EQ(0u, op_count);
    pair.active.bond_verified = false;
    CHECK(!rx_pair_discard_active(&pair, ops, &op_count));
    CHECK_EQ(0u, op_count);

    s_rx_test_now = pair.verify_deadline_ms;
    tick_result = rx_pair_tick(&pair);
    CHECK(tick_result.verify_expired);
    CHECK(!pair.verify_timer_armed);

    CHECK(rx_pair_rollback_swap(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 7u));
    CHECK_EQ((uint8_t)TX_TXN_ROLLBACK_SWAP, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S1_TARGET_WRITTEN, pair.journal.txn_step);
    CHECK_EQ(4u, pair.journal.target_gen);
    CHECK_EQ(5u, pair.journal.source_gen);
    CHECK_EQ((uint8_t)TX_ERASE_DELETE_PENDING, pair.active.erase_state);
    /* 计划执行期间 peer 目标必须是旧代 backup，不能是新代 active。 */
    CHECK(rx_pair_peer_target_for_op(&pair, RX_PAIR_OP_ESPNOW_ADD_PEER) ==
          &pair.backup);
    CHECK(rx_pair_peer_target_for_op(&pair, RX_PAIR_OP_ESPNOW_DEL_PEER) ==
          &pair.backup);

    /* COMMIT 失败：内存槽位保持原样，定时器重新武装以便重试，不得误清备份。 */
    rx_pair_apply_ops_result(&pair, &fail);
    CHECK(pair.active.valid);
    CHECK_EQ(5u, pair.active.generation);
    CHECK(pair.backup.valid);
    CHECK_EQ(4u, pair.backup.generation);
    CHECK(pair.verify_timer_armed);
    CHECK_EQ(0u, pair.rollback_count);
    CHECK_EQ((uint16_t)AGENT_AIR_ERR_NVS_FAIL, rx_pair_last_error(&pair));

    s_rx_test_now = pair.verify_deadline_ms;
    tick_result = rx_pair_tick(&pair);
    CHECK(tick_result.verify_expired);
    CHECK(rx_pair_rollback_swap(&pair, ops, &op_count));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(pair.active.valid);
    CHECK_EQ(4u, pair.active.generation);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED, pair.active.role);
    CHECK_EQ((uint8_t)TX_ERASE_KEEP, pair.active.erase_state);
    CHECK(!pair.active.bond_verified);
    CHECK(!pair.backup.valid);
    CHECK_EQ(0u, pair.backup.generation);
    CHECK_EQ(1u, pair.rollback_count);
    CHECK_EQ(0u, pair.discard_count);
    CHECK(!pair.verify_timer_armed);
    CHECK(!pair.window_open);
    CHECK_EQ(RX_PAIR_STATE_BONDED, pair.state);
    CHECK_EQ(RX_PAIR_PEER_ACTIVE, pair.peer_state);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S0_IDLE, pair.journal.txn_step);
    return true;
}

/* R12 的角色写回必须是独立 NVS 计划：COMMIT 失败可重试，成功后重复 R12
 * 不得再次写 flash；写回前掉电仍按旧的 UNVERIFIED 记录保守恢复。 */
static bool test_rx_pair_active_role_flush_retry(void)
{
    rx_pair_t pair;
    rx_pair_t power_cut;
    rx_pair_bond_t stored;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0u;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    rx_pair_op_result_t fail = {false, RX_PAIR_OP_NVS_COMMIT, -1};
    rx_pair_tick_result_t tick;
    const rx_pair_op_t expected[] = {
        RX_PAIR_OP_NVS_WRITE_ACTIVE, RX_PAIR_OP_NVS_COMMIT,
    };

    rx_test_pair_setup(&pair);
    rx_test_make_active(&pair, 5u, false);
    pair.verify_timer_armed = true;
    pair.verify_deadline_ms = s_rx_test_now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
    stored = pair.active; /* 模拟 R12 前 NVS 中的 ACTIVE_UNVERIFIED blob。 */

    CHECK(rx_pair_notify_link_verified(&pair, 5u));
    CHECK(pair.active.bond_verified);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, pair.active.role);
    CHECK(pair.active_role_flush_pending);
    CHECK(!pair.verify_timer_armed);
    tick = rx_pair_tick(&pair);
    CHECK(tick.active_role_flush_due);
    CHECK(rx_pair_active_role_flush_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 2u));

    /* glue 在 COMMIT 失败时没有生成新的持久化事实，pending 必须保留。 */
    rx_pair_apply_ops_result(&pair, &fail);
    CHECK(pair.active_role_flush_pending);
    CHECK(pair.active.bond_verified);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, pair.active.role);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED, stored.role);
    CHECK_EQ(1u, pair.nvs_fail_count);
    CHECK_EQ((uint16_t)AGENT_AIR_ERR_NVS_FAIL, rx_pair_last_error(&pair));

    /* 失败点掉电：不得把 RAM 的 VERIFIED 当成持久化事实，仍重新武装 8 s。 */
    rx_test_reboot(&power_cut, &stored, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK(!power_cut.active.bond_verified);
    CHECK(!power_cut.active_role_flush_pending);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&power_cut));
    CHECK_EQ(14u, power_cut.recovery_row);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED, power_cut.active.role);
    CHECK(power_cut.verify_timer_armed);

    /* 下一轮重试，模拟 glue 对当前 active 的独立封存副本执行 WRITE_ACTIVE。 */
    tick = rx_pair_tick(&pair);
    CHECK(tick.active_role_flush_due);
    op_count = 0u;
    CHECK(rx_pair_active_role_flush_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 2u));
    stored = pair.active;
    rx_pair_bond_seal(&stored);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, stored.role);
    CHECK(!stored.bond_verified); /* 持久化副本绝不保存运行时验证标志。 */
    CHECK(pair.active.bond_verified); /* seal 只改副本，不清 RAM。 */
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.active_role_flush_pending);
    CHECK(pair.active.bond_verified);

    /* 已确认写回后，同代重复 R12 幂等，不再产生 WRITE_ACTIVE。 */
    CHECK(rx_pair_notify_link_verified(&pair, 5u));
    CHECK(!pair.active_role_flush_pending);
    tick = rx_pair_tick(&pair);
    CHECK(!tick.active_role_flush_due);
    op_count = 0u;
    CHECK(!rx_pair_active_role_flush_ops(&pair, ops, &op_count));
    CHECK_EQ(0u, op_count);
    return true;
}

/* 完整跨重启回归：R12 → active blob 封存/重载 → 无新业务包越过 8000 ms，
 * role 保持 VERIFIED、bond_verified 重启清零，且绝不能触发 J4。 */
static bool test_rx_pair_active_role_survives_reboot(void)
{
    rx_pair_t pair;
    rx_pair_t restored;
    rx_pair_bond_t stored;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0u;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    rx_pair_tick_result_t tick;

    rx_test_pair_setup(&pair);
    rx_test_make_active(&pair, 5u, false);
    pair.verify_timer_armed = true;
    pair.verify_deadline_ms = s_rx_test_now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
    CHECK(rx_pair_notify_link_verified(&pair, 5u));
    CHECK(rx_pair_active_role_flush_ops(&pair, ops, &op_count));
    CHECK_EQ(2u, op_count);
    CHECK_EQ(RX_PAIR_OP_NVS_WRITE_ACTIVE, ops[0]);
    CHECK_EQ(RX_PAIR_OP_NVS_COMMIT, ops[1]);
    stored = pair.active;
    rx_pair_bond_seal(&stored);
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.active_role_flush_pending);

    rx_test_reboot(&restored, &stored, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK(restored.active.valid);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, restored.active.role);
    CHECK(!restored.active.bond_verified);
    CHECK(!restored.active_role_flush_pending);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&restored));
    CHECK_EQ(14u, restored.recovery_row);
    CHECK(!restored.verify_timer_armed);
    /* 完成启动恢复计划，覆盖真实产品的 recover → ops → apply 顺序。 */
    op_count = 0u;
    CHECK(rx_pair_recovery_ops(&restored, ops, &op_count));
    CHECK_EQ(2u, op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, ops[0]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PEER, ops[1]);
    rx_pair_apply_ops_result(&restored, &ok);

    s_rx_test_now += RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
    tick = rx_pair_tick(&restored);
    CHECK(!tick.verify_expired);
    CHECK(!tick.active_role_flush_due);
    CHECK(restored.active.valid);
    CHECK_EQ(0u, restored.discard_count);
    op_count = 0u;
    CHECK(!rx_pair_discard_active(&restored, ops, &op_count));
    CHECK_EQ(0u, op_count);

    /* 重启后的首个合法业务包只恢复运行时标志，不重复写已持久化角色。 */
    CHECK(rx_pair_notify_link_verified(&restored, 5u));
    CHECK(restored.active.bond_verified);
    CHECK(!restored.active_role_flush_pending);
    return true;
}

/* J3：T_TX_PURGE_DELAY 门控的四个拒绝原因 + 两阶段计划 + 结算。 */
static bool test_rx_pair_purge_gating_and_plan(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    const char *reason = NULL;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    rx_pair_tick_result_t tick_result;
    const rx_pair_op_t expected[] = {
        RX_PAIR_OP_NVS_MARK_DELETE_PENDING, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_NVS_RECYCLE_SLOT2, RX_PAIR_OP_NVS_COMMIT,
    };

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(14u, pair.recovery_row);

    /* 门控 1：bond_verified 未置位（重启后一律重置） */
    CHECK(!rx_pair_purge_allowed(&pair, &reason));
    CHECK(reason != NULL && strcmp(reason, "not_verified") == 0);
    CHECK(!rx_pair_purge_backup(&pair, ops, &op_count));
    CHECK_EQ(0u, op_count);

    /* R12：同一世代完成一次 link 往返 → 置位 bond_verified 并起算 verified_at */
    CHECK(rx_pair_notify_link_verified(&pair, 5u));
    CHECK(pair.active.bond_verified);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, pair.active.role);
    CHECK(pair.verified_at_valid);
    CHECK(!pair.verify_timer_armed);

    /* 门控 2：T_TX_PURGE_DELAY 未到期（8999 ms） */
    s_rx_test_now = pair.verified_at_ms + RX_PAIR_T_TX_PURGE_DELAY_MS - 1u;
    CHECK(!rx_pair_purge_allowed(&pair, &reason));
    CHECK(reason != NULL && strcmp(reason, "purge_delay") == 0);
    tick_result = rx_pair_tick(&pair);
    CHECK(!tick_result.purge_backup_due);

    /* 到期（9000 ms）：tick 回报 purge_backup_due，glue 取两阶段计划 */
    s_rx_test_now = pair.verified_at_ms + RX_PAIR_T_TX_PURGE_DELAY_MS;
    tick_result = rx_pair_tick(&pair);
    CHECK(tick_result.purge_backup_due);
    CHECK(rx_pair_purge_allowed(&pair, &reason));
    CHECK(reason == NULL);
    CHECK(rx_pair_purge_backup(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, expected, 4u));
    /* ① 之后 ② 之前掉电，重启按行 11 幂等续删 */
    CHECK_EQ((uint8_t)TX_ERASE_DELETE_PENDING, pair.backup.erase_state);

    /* 门控 3：计划未结算期间不得重复触发 */
    CHECK(!rx_pair_purge_allowed(&pair, &reason));
    CHECK(reason != NULL && strcmp(reason, "in_progress") == 0);

    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.backup.valid);
    CHECK(!pair.purge_in_progress);
    CHECK(pair.active.valid);
    CHECK(pair.active.bond_verified);

    /* 门控 4：无旧备份可删（首次配对分支） */
    CHECK(!rx_pair_purge_allowed(&pair, &reason));
    CHECK(reason != NULL && strcmp(reason, "no_backup") == 0);
    return true;
}

/* V2.3 R1（V1.8 裁定后改判 J1）：确定性换钥计划必须把 journal 清零与最后一次
 * nvs_commit 同批落盘。缺这一步时 NVS 里的 journal 永远停在 S1，配对成功后的
 * 每一次重启都会命中 §6.9.1.6 行 6 前滚并重启 T_VERIFY_UNCONFIRMED，8 s 内没有
 * link 往返就被 J4 丢弃刚建好的健康 Bond（本轮 journal 残留缺陷的根因）。 */
static bool test_rx_pair_key_switch_journal_flushed_to_disk(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    agent_pair_request_payload_t request;
    agent_pair_confirm_payload_t confirm;
    agent_packet_header_t header;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    size_t i;
    size_t clear_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t peer_only[] = {RX_PAIR_OP_ESPNOW_DEL_PEER,
                                      RX_PAIR_OP_ESPNOW_ADD_PEER};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};

    rx_test_pair_setup(&pair);
    memset(&request, 0, sizeof(request));
    request.tx_nonce = 0x2468ACE0u;
    memcpy(request.device_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 1u;
    header.payload_length = 16u;

    CHECK(rx_pair_handle_pair_request(&pair, tx_mac, &header, &request, packet,
                                      sizeof(packet), &size, ops, &op_count));
    rx_pair_apply_ops_result(&pair, &ok);
    /* V1.8 裁定：pair_request 只落 PENDING，**不开** journal 事务。
     * 该现场的掉电由行 12/13（P3）丢弃候选收敛，无需前滚证据。 */
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    CHECK(rx_test_establish_candidate(&pair, s_rx_test_now));

    uint32_t session = pair.txn_link_session;
    memset(&confirm, 0, sizeof(confirm));
    confirm.link_session_id = session;
    confirm.tx_nonce = request.tx_nonce;
    header.message_type = AGENT_MSG_PAIR_CONFIRM;
    header.session = session;
    header.sequence = 1u;
    header.ack = 0u;
    header.payload_length = 8u;
    op_count = 0;
    size = 0;

    CHECK(rx_pair_handle_pair_confirm(&pair, tx_mac, &header, &confirm, packet,
                                      sizeof(packet), &size, ops, &op_count));
    /* I7：pair_confirm 接受 = J1 事务开始，intent 首写 S1；Peer 已在 R7 切换。 */
    CHECK_EQ((uint8_t)TX_TXN_COMMIT_CANDIDATE, pair.journal.txn_kind);
    CHECK_EQ(6u, op_count);
    CHECK_EQ(RX_PAIR_OP_NVS_CLEAR_JOURNAL, ops[4]);
    CHECK_EQ(RX_PAIR_OP_NVS_COMMIT, ops[5]);
    /* 原子性：清零必须紧邻最后一次 commit，其后不得再有任何槽位写入 */
    for (i = 0; i < op_count; ++i) {
        if (ops[i] == RX_PAIR_OP_NVS_CLEAR_JOURNAL) {
            clear_count++;
        }
    }
    CHECK_EQ(1u, clear_count);
    /* 计划尚未执行：journal 仍停在 S1（此刻掉电应按行 6 前滚） */
    CHECK_EQ((uint8_t)TX_TXN_S1_TARGET_WRITTEN, pair.journal.txn_step);

    /* glue 顺序执行：CLEAR_JOURNAL 只改内存，紧随的 COMMIT 才把它写进 NVS */
    for (i = 0; i < op_count; ++i) {
        if (ops[i] == RX_PAIR_OP_NVS_CLEAR_JOURNAL) {
            rx_pair_journal_clear(&pair);
        }
    }
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(rx_pair_is_bonded(&pair));
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S0_IDLE, pair.journal.txn_step);
    CHECK(pair.journal.crc_valid);
    CHECK(!pair.journal_clear_pending);

    /* 落盘后的现场重启：journal 已清 + 记录级 resp_* 已废止 → 命中行 14
     * 稳定态（V1.8：J1 完成即无响应恢复上下文可谈；J0 的 resp_ctx 若有效，
     * journal 必保留、由行 5 直接命中）。glue 的 rx_nvs_write_bond() 落盘前
     * 会重新封装记录级 CRC，这里同样 seal，否则内存里改过 role/prev_gen 的
     * 记录会被 §6.9.1.6 P0 判为损坏（行 2）。 */
    slot0 = pair.active;
    slot2 = pair.backup;
    CHECK(slot0.valid);
    rx_pair_bond_seal(&slot0);
    if (slot2.valid) {
        rx_pair_bond_seal(&slot2);
    }
    rx_test_reboot(&pair, &slot0, slot2.valid ? &slot2 : NULL,
                   (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(14u, pair.recovery_row);
    CHECK(!pair.safe_recovery);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    /* 无业务 session 可恢复：T_PV_TTL 未武装 */
    CHECK(!pair.pv_armed);
    /* 行 14 的计划只切 peer：不含任何 NVS 写入，更不会重跑指针交换 */
    op_count = 0;
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, peer_only, 2u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(slot0.generation, pair.active.generation);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    return true;
}

/* V2.3 R2 / V1.8 §6.9.3.2：被放弃的**已 arm journal** 的事务必须把清零落盘。
 * V1.8 下 request(ACCEPT) 只落 PENDING、不开事务，候选超时丢弃不产生 journal
 * 残留；真正需要清零落盘的是 confirm 已武装 J1 intent 后换钥 COMMIT 失败的
 * 放弃路径（以及 Stage C 的 J0/T_PV_TTL 路径）。
 * drop_candidate() 不产出任何 op，只置 journal_clear_pending；tick 回报
 * journal_flush_due，glue 取 rx_pair_journal_flush_ops() 的两步计划执行。
 * 只清内存等于没清：NVS 里的残留会让下次重启前滚一个已被主动取消的事务。 */
static bool test_rx_pair_abandoned_txn_journal_flush(void)
{
    rx_pair_t pair;
    agent_pair_request_payload_t request;
    agent_pair_confirm_payload_t confirm;
    agent_packet_header_t header;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    rx_pair_op_result_t fail = {false, RX_PAIR_OP_NVS_COMMIT, -1};
    rx_pair_tick_result_t tick_result;
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};

    rx_test_pair_setup(&pair);
    memset(&request, 0, sizeof(request));
    request.tx_nonce = 0x99AABB01u;
    memcpy(request.device_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 1u;
    header.payload_length = 16u;

    CHECK(rx_pair_handle_pair_request(&pair, tx_mac, &header, &request, packet,
                                      sizeof(packet), &size, ops, &op_count));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(pair.txn_valid);
    /* V1.8 §6.9.3.2：ACCEPT 只落 PENDING 记录，**不开** journal 事务；
     * 事务自 confirm 受理（J1 intent 首写）才开始，被放弃时才有残留要清。 */
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);

    /* 候选存活期间：标志未置、tick 不回报、也不产出空计划 */
    tick_result = rx_pair_tick(&pair);
    CHECK(!tick_result.journal_flush_due);
    CHECK(!rx_pair_journal_flush_ops(&pair, ops, &op_count));
    CHECK_EQ(0u, op_count);
    CHECK(rx_test_establish_candidate(&pair, s_rx_test_now));

    /* 合法 pair_confirm：R8 / J1 COMMIT_CANDIDATE 武装（journal = J1/S1） */
    memset(&confirm, 0, sizeof(confirm));
    confirm.link_session_id = pair.txn_link_session;
    confirm.tx_nonce = request.tx_nonce;
    header.message_type = AGENT_MSG_PAIR_CONFIRM;
    header.session = pair.txn_link_session;
    header.sequence = 1u;
    header.ack = 0u;
    header.payload_length = 8u;
    size = 0;
    op_count = 0;
    CHECK(rx_pair_handle_pair_confirm(&pair, tx_mac, &header, &confirm, packet,
                                      sizeof(packet), &size, ops, &op_count));
    CHECK_EQ((uint8_t)TX_TXN_COMMIT_CANDIDATE, pair.journal.txn_kind);
    CHECK(!pair.journal_clear_pending);

    /* J1 落盘失败进入统一候选清理：pending/txn 必须保留到计划成功，glue
     * 才能取得候选 MAC 与 prev_gen；journal 与 DELETE_PENDING 同批提交。 */
    rx_pair_apply_ops_result(&pair, &fail);
    CHECK(pair.txn_valid);
    CHECK(pair.pending.valid);
    CHECK(pair.candidate_cleanup_pending);
    CHECK(pair.journal.txn_kind != (uint8_t)TX_TXN_NONE);
    tick_result = rx_pair_tick(&pair);
    CHECK(tick_result.candidate_cleanup_due);

    const rx_pair_op_t cleanup_expected[] = {
        RX_PAIR_OP_NVS_MARK_PENDING_DELETE,
        RX_PAIR_OP_NVS_CLEAR_JOURNAL,
        RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_NVS_RECYCLE_SLOT2,
        RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER
    };
    CHECK(rx_pair_candidate_cleanup_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, cleanup_expected, 6u));

    /* 清理失败：保留全部恢复上下文，下一轮 tick 继续回报且计划可重取。 */
    rx_pair_apply_ops_result(&pair, &fail);
    CHECK(pair.candidate_cleanup_pending);
    CHECK(pair.pending.valid);
    CHECK(pair.txn_valid);
    CHECK(pair.journal.txn_kind != (uint8_t)TX_TXN_NONE);
    CHECK_EQ(AGENT_AIR_ERR_NVS_FAIL, pair.last_error);
    tick_result = rx_pair_tick(&pair);
    CHECK(tick_result.candidate_cleanup_due);

    /* 清理成功：候选、journal 与 Peer 状态一起收敛，不再回报独立 flush。 */
    CHECK(rx_pair_candidate_cleanup_ops(&pair, ops, &op_count));
    rx_pair_journal_clear(&pair); /* 模拟 glue 执行 CLEAR_JOURNAL。 */
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.pending.valid);
    CHECK(!pair.txn_valid);
    CHECK(!pair.candidate_cleanup_pending);
    CHECK_EQ(RX_PAIR_PEER_NONE, pair.peer_state);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S0_IDLE, pair.journal.txn_step);
    CHECK(pair.journal.crc_valid);
    tick_result = rx_pair_tick(&pair);
    CHECK(!tick_result.candidate_cleanup_due);
    CHECK(!tick_result.journal_flush_due);
    CHECK(!rx_pair_journal_flush_ops(&pair, ops, &op_count));
    CHECK_EQ(0u, op_count);

    /* §6.9.2 不变式 2：无 active Bond 时窗口必须回到常开 */
    CHECK(pair.window_open);
    CHECK(pair.window_forever);
    return true;
}

/* 恢复计划落盘失败 → SAFE_RECOVERY（槽位不改、保留现场、只能上位机授权退出）。 */
static bool test_rx_pair_recovery_apply_failure_safe_recovery(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t fail = {false, RX_PAIR_OP_NVS_COMMIT, -1};

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_PENDING,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_PVL_COMMIT,
                   (uint8_t)TX_TXN_S1_TARGET_WRITTEN, 5u, 3u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(4u, pair.recovery_row);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    /* V1.8 行 4：前滚至 S5_DONE 且 **journal 保持不清零**（等 TX 重发命中
     * SGL），计划里没有 CLEAR_JOURNAL：
     * PROMOTE + DEMOTE + COMMIT + DEL_PEER + ADD_PEER = 5 步。 */
    CHECK_EQ(5u, op_count);
    CHECK_EQ(RX_PAIR_OP_NVS_PROMOTE_ACTIVE, ops[0]);
    CHECK_EQ(RX_PAIR_OP_NVS_DEMOTE_ACTIVE, ops[1]);
    CHECK_EQ(RX_PAIR_OP_NVS_COMMIT, ops[2]);

    rx_pair_apply_ops_result(&pair, &fail);
    CHECK(pair.safe_recovery);
    CHECK(pair.commit_failed);
    CHECK_EQ(TX_CRC_R_SAFE_RECOVERY, pair.recovery_action);
    CHECK_EQ(AGENT_AIR_ERR_NVS_FAIL, pair.last_error);
    CHECK_EQ(1u, pair.nvs_fail_count);
    /* 落盘失败 → 槽位一律不改：内存与 NVS 现场保持一致，可再次取证 */
    CHECK(pair.active.valid);
    CHECK_EQ(3u, pair.active.generation);
    CHECK(pair.pending.valid);
    CHECK_EQ(5u, pair.pending.generation);
    CHECK(!pair.backup.valid);
    CHECK(!pair.window_open);
    /* SAFE_RECOVERY 下不再产出计划 */
    CHECK(!rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK_EQ(0u, op_count);

    /* 唯一退出路径：CDC PAIR 显式授权 → 清标志 + 开 60 s 重绑窗口 */
    rx_pair_authorize_repair(&pair);
    CHECK(!pair.safe_recovery);
    CHECK(pair.window_open);
    CHECK(!pair.window_forever);
    CHECK_EQ(1000u + RX_PAIR_WINDOW_REBIND_MS, pair.window_deadline_ms);
    return true;
}

/* P0 与 P1 并存时的两次重启收敛（协议 V2.1 变更记录第 ② 条）。 */
static bool test_rx_pair_recover_row1_then_p1_converges(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t recycle[] = {RX_PAIR_OP_NVS_RECYCLE_SLOT2, RX_PAIR_OP_NVS_COMMIT};
    /* 行 9（J3 中间态）比行 11（P2 续删）多一步 journal 清零 */
    const rx_pair_op_t recycle_j3[] = {RX_PAIR_OP_NVS_RECYCLE_SLOT2,
                                       RX_PAIR_OP_NVS_CLEAR_JOURNAL,
                                       RX_PAIR_OP_NVS_COMMIT};
    const rx_pair_op_t rebuild[] = {RX_PAIR_OP_ESPNOW_DEL_PEER, RX_PAIR_OP_ESPNOW_ADD_PEER};

    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    slot2.record_crc ^= 0xFFFFu;

    /* 第一次重启：P0 优先且排他 → 只回收损坏的 slot2，不碰 P1 事务。
     * glue 的 NVS_COMMIT 早于 recovery_apply_slots 执行，本次落盘的是旧 journal，
     * 因此 P1 的事务证据不会被行 1 顺手抹掉。 */
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_PURGE_BACKUP,
                   (uint8_t)TX_TXN_S2_SOURCE_MARKED, 0u, 3u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(1u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, recycle, 2u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.backup.valid);
    CHECK(pair.active.valid);
    CHECK_EQ(5u, pair.active.generation);

    /* 第二次重启：损坏记录已物理清除，P1 判定证据干净 → 行 9 幂等续作 */
    rx_test_reboot(&pair, &slot0, NULL, (uint8_t)TX_TXN_PURGE_BACKUP,
                   (uint8_t)TX_TXN_S2_SOURCE_MARKED, 0u, 3u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(9u, pair.recovery_row);
    CHECK_EQ(2u, pair.recovery_slot);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, recycle_j3, 3u));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(!pair.backup.valid);
    CHECK(!pair.purge_in_progress);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);

    /* 第三次重启：现场已收敛到稳定态 ST-3 的无备份形态 → 只重建 peer */
    rx_test_reboot(&pair, &slot0, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(14u, pair.recovery_row);
    CHECK(!pair.verify_timer_armed); /* ACTIVE_VERIFIED → ST-3，不启定时器 */
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, rebuild, 2u));
    return true;
}

/*
 * 多次重启收敛（G1/G2 回归）。
 *
 * 旧实现有两个缺陷，合起来会让设备永远停在恢复循环里：
 *   G1 journal 清零只发生在 recovery_apply_slots() 末尾（NVS_COMMIT 之后），
 *      NVS 里的 journal 永远停在旧步骤 → 每次重启都重跑一遍前滚；
 *   G2 行 4–8 不区分「指针是否已交换」，S4 之后仍执行 PROMOTE_ACTIVE +
 *      DEMOTE_ACTIVE → active_gen 在 target/source 两代之间来回翻转。
 * 本用例连跑三次重启：第一次前滚，第二、三次必须落到行 14 稳定态且世代纹丝不动。
 */
static bool test_rx_pair_recover_roll_forward_converges_across_reboots(void)
{
    rx_pair_t pair;
    rx_pair_bond_t slot0;
    rx_pair_bond_t slot2;
    rx_pair_bond_t next0;
    rx_pair_bond_t next2;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};
    const rx_pair_op_t swapped_expected[] = {
        RX_PAIR_OP_NVS_CLEAR_JOURNAL, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_ESPNOW_DEL_PEER, RX_PAIR_OP_ESPNOW_ADD_PEER,
    };

    /* boot1：J1 停在 S4_POINTERS_SWAPPED —— slot0 = 新代 5、slot2 = 旧代 3 */
    rx_test_fill_record(&slot0, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    rx_test_fill_record(&slot2, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_test_reboot(&pair, &slot0, &slot2, (uint8_t)TX_TXN_COMMIT_CANDIDATE,
                   (uint8_t)TX_TXN_S4_POINTERS_SWAPPED, 5u, 3u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(7u, pair.recovery_row);
    CHECK(pair.recovery_swapped);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK(rx_test_ops_equal(__func__, ops, op_count, swapped_expected, 4u));
    rx_pair_apply_ops_result(&pair, &ok);
    /* 前滚完成：世代保持 5，journal 必须已清零（且与槽位在同一次 commit 落盘） */
    CHECK_EQ(5u, pair.active.generation);
    CHECK(pair.backup.valid);
    CHECK_EQ(3u, pair.backup.generation);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);

    /* boot2：把 boot1 的落盘结果当作新的 NVS 现场 */
    next0 = pair.active;
    next2 = pair.backup;
    rx_test_reboot(&pair, &next0, &next2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    /* 必须落到行 14 稳定态（resp_valid == 0、双槽位保留），
     * 而不是再跑一次行 6/7 的指针交换 */
    CHECK_EQ(14u, pair.recovery_row);
    CHECK_EQ(5u, pair.active.generation);
    CHECK(pair.backup.valid);
    CHECK_EQ(3u, pair.backup.generation);

    /* boot3：再重启一次，世代必须纹丝不动 —— 这就是收敛判据 */
    next0 = pair.active;
    next2 = pair.backup;
    rx_test_reboot(&pair, &next0, &next2, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(14u, pair.recovery_row);
    CHECK_EQ(5u, pair.active.generation);
    CHECK_EQ(3u, pair.backup.generation);
    /* 行 14 只需重建 peer，不得触碰任何槽位 */
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK_EQ(2u, op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, ops[0]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PEER, ops[1]);
    return true;
}

/* ---------------- V1.8 §6.9.1.8 PVL / §6.9.1.9 SGL（rx_link 层） ---------------- */

/* rx_link 端口 hook：除最后包外，按消息类型分别缓存，避免 STATUS/HEARTBEAT
 * 覆盖 LINK_ACK；发送失败注入仍记录尝试次数，便于验证周期重试不会失控。 */
static uint8_t s_link_tx_packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
static size_t s_link_tx_size;
static int s_link_tx_count;
static int s_link_broadcast_count;
static bool s_link_broadcast_ok = true;
static bool s_link_unicast_ok = true;
static rx_pair_t *s_link_ops_pair;
static uint8_t s_link_tx_mac[AGENT_PROTOCOL_MAC_SIZE];
static bool s_link_tx_encrypted;
static uint8_t s_link_pair_response_packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
static size_t s_link_pair_response_size;
static int s_link_pair_response_count;
static rx_pair_op_t s_link_last_ops[RX_PAIR_MAX_OPS];
static size_t s_link_last_op_count;

typedef struct {
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size;
    int count;
} link_test_packet_capture_t;

static link_test_packet_capture_t s_link_link_ack;
static link_test_packet_capture_t s_link_ack;
static link_test_packet_capture_t s_link_status;
static link_test_packet_capture_t s_link_heartbeat;

static void link_test_capture(link_test_packet_capture_t *capture,
                              const uint8_t *packet, size_t size)
{
    if (size <= sizeof(capture->packet)) {
        memcpy(capture->packet, packet, size);
        capture->size = size;
    }
    capture->count++;
}

static void link_test_reset_captures(void)
{
    s_link_tx_count = 0;
    s_link_tx_size = 0u;
    s_link_unicast_ok = true;
    s_link_pair_response_count = 0;
    s_link_pair_response_size = 0u;
    memset(&s_link_link_ack, 0, sizeof(s_link_link_ack));
    memset(&s_link_ack, 0, sizeof(s_link_ack));
    memset(&s_link_status, 0, sizeof(s_link_status));
    memset(&s_link_heartbeat, 0, sizeof(s_link_heartbeat));
}

static bool link_test_send_unicast(void *user, const uint8_t dst_mac[6],
                                   const uint8_t *packet, size_t size, bool encrypted)
{
    (void)user;
    memcpy(s_link_tx_mac, dst_mac, AGENT_PROTOCOL_MAC_SIZE);
    s_link_tx_encrypted = encrypted;
    if (size <= sizeof(s_link_tx_packet)) {
        memcpy(s_link_tx_packet, packet, size);
        s_link_tx_size = size;
    }
    agent_packet_header_t header;
    agent_payload_view_t view;
    if (agent_protocol_decode(packet, size, &header, &view) == AGENT_PROTOCOL_OK) {
        switch (header.message_type) {
        case AGENT_MSG_LINK_ACK:
            link_test_capture(&s_link_link_ack, packet, size);
            break;
        case AGENT_MSG_ACK:
            link_test_capture(&s_link_ack, packet, size);
            break;
        case AGENT_MSG_STATUS:
            link_test_capture(&s_link_status, packet, size);
            break;
        case AGENT_MSG_HEARTBEAT:
            link_test_capture(&s_link_heartbeat, packet, size);
            break;
        default:
            break;
        }
        if (header.message_type == AGENT_MSG_PAIR_RESPONSE &&
            size <= sizeof(s_link_pair_response_packet)) {
            memcpy(s_link_pair_response_packet, packet, size);
            s_link_pair_response_size = size;
            s_link_pair_response_count++;
        }
    }
    s_link_tx_count++;
    return s_link_unicast_ok;
}

static bool link_test_pair_ops(void *user, const rx_pair_op_t *ops, size_t count)
{
    (void)user;
    s_link_last_op_count = count <= RX_PAIR_MAX_OPS ? count : 0u;
    for (size_t i = 0; i < s_link_last_op_count; ++i) {
        s_link_last_ops[i] = ops[i];
    }
    rx_pair_op_result_t ok;
    memset(&ok, 0, sizeof(ok));
    ok.all_ok = true;
    rx_pair_apply_ops_result(s_link_ops_pair, &ok);
    return true;
}

static bool link_test_send_broadcast(void *user, const uint8_t *packet, size_t size)
{
    (void)user;
    if (size <= sizeof(s_link_tx_packet)) {
        memcpy(s_link_tx_packet, packet, size);
        s_link_tx_size = size;
    }
    s_link_broadcast_count++;
    return s_link_broadcast_ok;
}

/* 广播只能由 rx_pair 统一调度：开窗立即发首帧，之后每 1000 ms 一帧。
 * 同时覆盖编码后的身份字段和 port 发送失败统计，避免 glue 静默丢帧。 */
static bool test_rx_link_pair_advertise_schedule(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {
        0x02, 0x11, 0x22, 0x33, 0x44, 0x55
    };
    const uint16_t capabilities = AGENT_CAP_PAIR_LMK_V1 |
                                  AGENT_CAP_UNIFIED_ACK_V1 |
                                  AGENT_CAP_STATUS_V1;
    rx_pair_t pair;
    rx_pair_hooks_t hooks = {loop_now_ms, loop_random32, loop_fill_lmk, NULL};
    rx_link_t link;
    rx_link_config_t cfg;
    rx_link_port_t port;
    rx_link_tick_result_t tick;
    agent_packet_header_t header;
    agent_payload_view_t view;
    agent_pair_advertise_payload_t advertise;

    s_loop_now = 0u;
    s_loop_rng = 0x12345678u;
    rx_pair_init(&pair, &hooks);
    rx_pair_load_bond(&pair, NULL, NULL);
    memset(&cfg, 0, sizeof(cfg));
    memset(&port, 0, sizeof(port));
    memcpy(cfg.self_mac, rx_mac, sizeof(rx_mac));
    cfg.channel = 1u;
    cfg.capability_bitmap = capabilities;
    cfg.firmware_version = 0x00010000u;
    port.send_broadcast = link_test_send_broadcast;
    rx_link_init(&link, &cfg, &port);
    rx_link_attach(&link, NULL, NULL, NULL, &pair);
    s_link_broadcast_count = 0;
    s_link_broadcast_ok = true;
    s_link_tx_size = 0u;

    /* now=0 时也必须发出开窗首帧；旧的双重 1000 ms 门控会在这里吞帧。 */
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.advertise_requested);
    CHECK(!tick.advertise_encode_failed);
    CHECK(!tick.advertise_send_failed);
    CHECK(tick.advertise_sent);
    CHECK_EQ(1, s_link_broadcast_count);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(s_link_tx_packet, s_link_tx_size, &header, &view));
    CHECK_EQ(AGENT_MSG_PAIR_ADVERTISE, header.message_type);
    CHECK_EQ(1u, header.sequence);
    CHECK_EQ(0u, header.flags);
    CHECK_EQ(0u, header.ack);
    CHECK_EQ(0u, header.session);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_pair_advertise(view.data, view.length, &advertise));
    CHECK_EQ(0, memcmp(rx_mac, advertise.device_mac, sizeof(rx_mac)));
    CHECK_EQ(AGENT_PROTOCOL_VERSION, advertise.protocol_version);
    CHECK_EQ(capabilities, advertise.capability_bitmap);
    CHECK_EQ(0x00010000u, advertise.firmware_version);

    s_loop_now = 999u;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(!tick.advertise_requested);
    CHECK_EQ(1, s_link_broadcast_count);
    s_loop_now = 1000u;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.advertise_sent);
    CHECK_EQ(2, s_link_broadcast_count);
    CHECK_EQ(2u, pair.advertise_sequence);

    /* 重新开窗的首帧不受上一帧时间影响，且序号重新从 1 开始。 */
    rx_pair_open_window(&pair, false);
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.advertise_sent);
    CHECK_EQ(3, s_link_broadcast_count);
    CHECK_EQ(1u, pair.advertise_sequence);

    s_link_broadcast_ok = false;
    rx_pair_open_window(&pair, false);
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.advertise_requested);
    CHECK(!tick.advertise_sent);
    CHECK(tick.advertise_send_failed);
    CHECK_EQ(4, s_link_broadcast_count);
    CHECK_EQ(1u, link.stats.send_fail);
    s_link_broadcast_ok = true;
    return true;
}

/* 构造一个 link_request 空口包（含 18 B 公共头）。 */
static size_t link_test_make_request(uint8_t *packet, size_t capacity,
                                     uint16_t sequence, uint32_t nonce,
                                     uint32_t session, uint32_t generation)
{
    agent_packet_header_t header;
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_LINK_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = sequence;
    header.session = session;
    header.payload_length = 24u;
    agent_link_request_payload_t request;
    memset(&request, 0, sizeof(request));
    request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    request.tx_nonce = nonce;
    request.link_session_id = session;
    request.audio_format = AGENT_AUDIO_FORMAT_PCM_16K_S16LE_MONO_5MS;
    request.channel = 1u;
    request.bond_generation = generation;
    uint8_t payload[28];
    size_t payload_size = 0u;
    if (agent_protocol_encode_link_request(&request, payload) != AGENT_PROTOCOL_OK) {
        return 0u;
    }
    payload_size = 24u;
    size_t size = 0u;
    if (agent_protocol_encode(&header, payload, packet, capacity, &size) !=
        AGENT_PROTOCOL_OK) {
        return 0u;
    }
    (void)payload_size;
    return size;
}

/* 构造通用窗口中的 rebind_request；session 与 sequence 均可独立复现旧缓存碰撞。 */
static size_t link_test_make_rebind(uint8_t *packet, size_t capacity,
                                    uint32_t sequence, uint32_t session)
{
    agent_packet_header_t header;
    agent_rebind_request_payload_t rebind;
    uint8_t payload[4];
    size_t size = 0u;

    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_REBIND_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = sequence;
    header.session = session;
    header.payload_length = 4u;
    memset(&rebind, 0, sizeof(rebind));
    rebind.reason = (uint8_t)AGENT_REBIND_REASON_USER_REQUEST;
    if (agent_protocol_encode_rebind_request(&rebind, payload) != AGENT_PROTOCOL_OK) {
        return 0u;
    }
    if (agent_protocol_encode(&header, payload, packet, capacity, &size) !=
        AGENT_PROTOCOL_OK) {
        return 0u;
    }
    return size;
}

/* 构造心跳空口包；独立指定公共头/负载 session 与角色，覆盖 R12 负向门禁。 */
static size_t link_test_make_heartbeat_fields(uint8_t *packet, size_t capacity,
                                              uint32_t header_session,
                                              uint32_t payload_session,
                                              uint8_t sender_role)
{
    agent_packet_header_t header;
    agent_heartbeat_payload_t beat;
    uint8_t payload[8];
    size_t size = 0u;

    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_HEARTBEAT;
    header.flags = 0u;
    header.sequence = 0u;
    header.ack = 0u;
    header.session = header_session;
    header.payload_length = 8u;
    memset(&beat, 0, sizeof(beat));
    beat.sender_role = sender_role;
    beat.link_quality = 80u;
    beat.link_session_id = payload_session;
    if (agent_protocol_encode_heartbeat(&beat, payload) != AGENT_PROTOCOL_OK) {
        return 0u;
    }
    if (agent_protocol_encode(&header, payload, packet, capacity, &size) !=
        AGENT_PROTOCOL_OK) {
        return 0u;
    }
    return size;
}

static size_t link_test_make_heartbeat(uint8_t *packet, size_t capacity,
                                       uint32_t session)
{
    return link_test_make_heartbeat_fields(packet, capacity, session, session,
                                           (uint8_t)AGENT_HEARTBEAT_SENDER_TX);
}

/* PVL（J0）：role=PENDING 候选 + session=0 + gen_candidate → 提交候选、
 * 生成业务 session、S5B+resp_ctx 落盘后才发包、推进到 S7、journal 保留至清除点。 */
static bool test_rx_link_pvl_j0_commit(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_pair_hooks_t rh = {loop_now_ms, loop_random32, loop_fill_lmk, NULL};
    agent_packet_header_t req_header;
    agent_pair_request_payload_t pair_request;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0u;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0u;

    s_loop_now = 1000u;
    s_loop_rng = 0x2468ACE0u;
    rx_pair_init(&pair, &rh);
    rx_pair_load_bond(&pair, NULL, NULL);
    memcpy(pair.self_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    pair.channel = 1u;
    pair.capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    pair.firmware_version = 0x00010000u;

    /* 先走 pair_request 造出 PENDING 候选（gen=1）。 */
    memset(&pair_request, 0, sizeof(pair_request));
    pair_request.tx_nonce = 0xAABBCC01u;
    memcpy(pair_request.device_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    pair_request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    pair_request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;
    memset(&req_header, 0, sizeof(req_header));
    req_header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    req_header.message_type = AGENT_MSG_PAIR_REQUEST;
    req_header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    req_header.sequence = 1u;
    req_header.payload_length = 16u;
    CHECK(rx_pair_handle_pair_request(&pair, tx_mac, &req_header, &pair_request,
                                      packet, sizeof(packet), &size, ops, &op_count));
    rx_pair_op_result_t ok;
    memset(&ok, 0, sizeof(ok));
    ok.all_ok = true;
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(pair.pending.valid);
    CHECK_EQ(1u, pair.pending.generation);
    CHECK(!rx_pair_is_bonded(&pair));
    /* PVL 也要求候选 LMK Peer 已按 R5/R7 安装，不能只传 encrypted=true。 */
    CHECK(rx_test_establish_candidate(&pair, s_loop_now));

    /* 构造 rx_link，attach pair，装 hook。 */
    rx_link_t link;
    rx_link_config_t cfg;
    rx_link_port_t port;
    memset(&cfg, 0, sizeof(cfg));
    memset(&port, 0, sizeof(port));
    cfg.channel = 1u;
    cfg.capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    cfg.firmware_version = 0x00010000u;
    port.send_unicast = link_test_send_unicast;
    port.on_pair_ops = link_test_pair_ops;
    rx_link_init(&link, &cfg, &port);
    rx_link_attach(&link, NULL, NULL, NULL, &pair);
    link.usb_configured = true;
    link.hid_ready = true;
    s_link_ops_pair = &pair;
    link_test_reset_captures();

    /* PVL link_request：session=0、gen=1（== gen_candidate）。 */
    size = link_test_make_request(packet, sizeof(packet), 1u, 0xDEADBEEFu, 0u, 1u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));

    /* J0 已提交且响应已入队，但真实完成事件前只能停在 S6。 */
    CHECK(rx_pair_is_bonded(&pair));
    CHECK_EQ(1u, pair.active.generation);
    CHECK_EQ((uint8_t)TX_TXN_PVL_COMMIT, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_TXN_S6_RESP_SENT, pair.journal.txn_step);
    CHECK(link.pvl_ack_inflight);
    CHECK(pair.journal.resp_ctx.link_session_id != 0u);
    CHECK_EQ(1u, pair.journal.resp_ctx.gen);
    CHECK_EQ((uint8_t)AGENT_RESULT_ACCEPT, pair.journal.resp_ctx.result);
    CHECK_EQ(0xDEADBEEFu, pair.journal.resp_ctx.tx_nonce);
    CHECK(pair.pv_armed); /* T_PV_TTL 已武装 */
    CHECK_EQ(2, s_link_tx_count); /* LINK_ACK + 实际编码成功的 STATUS */
    CHECK_EQ(1, s_link_link_ack.count);
    CHECK_EQ(1, s_link_status.count);
    CHECK(link.link_ready);
    CHECK(link.link_session_id != 0u);
    CHECK_EQ(link.link_session_id, pair.journal.resp_ctx.link_session_id);
    CHECK(link.reliable_sequence >= 1u && link.reliable_sequence < 10u);
    CHECK(!pair.active.bond_verified);

    rx_link_send_done_event_t done;
    memset(&done, 0, sizeof(done));
    memcpy(done.dst_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    done.message_type = AGENT_MSG_LINK_ACK;
    done.sequence = link.pvl_ack_sequence + 1u; /* 错误序号不得推进 J0。 */
    done.success = true;
    done.ts_ms = s_loop_now;
    rx_link_note_send_done(&link, &done);
    CHECK_EQ((uint8_t)TX_TXN_S6_RESP_SENT, pair.journal.txn_step);
    CHECK(link.pvl_ack_inflight);
    CHECK_EQ(1u, link.pvl_ack_done_mismatch);

    done.sequence = link.pvl_ack_sequence;
    rx_link_note_send_done(&link, &done);
    CHECK_EQ((uint8_t)TX_TXN_S7_REGISTERED, pair.journal.txn_step);
    CHECK(!link.pvl_ack_inflight);
    /* 重复完成事件幂等，不再产生 NVS 副作用或状态回退。 */
    rx_link_note_send_done(&link, &done);
    CHECK_EQ((uint8_t)TX_TXN_S7_REGISTERED, pair.journal.txn_step);
    CHECK(!pair.active.bond_verified);
    return true;
}

/* SGL 组合 3：新 tx_nonce + 本地 session 仍有效 → 生成全新 session、
 * 旧 session 作废，且无 Bond NVS 副作用、不重启 T_VERIFY。 */
static bool test_rx_link_sgl_new_nonce(void)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_pair_hooks_t rh = {loop_now_ms, loop_random32, loop_fill_lmk, NULL};
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0u;

    s_loop_now = 1000u;
    rx_pair_init(&pair, &rh);
    rx_pair_load_bond(&pair, NULL, NULL);
    memcpy(pair.self_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    pair.channel = 1u;
    pair.capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    pair.firmware_version = 0x00010000u;

    /* 直接造一个已提交的 ACTIVE_UNVERIFIED active（gen=5），无 PENDING。 */
    rx_test_fill_record(&pair.active, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    memcpy(pair.active.mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    rx_pair_bond_seal(&pair.active);
    pair.verify_timer_armed = true;
    pair.verify_deadline_ms = s_loop_now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;

    rx_link_t link;
    rx_link_config_t cfg;
    rx_link_port_t port;
    memset(&cfg, 0, sizeof(cfg));
    memset(&port, 0, sizeof(port));
    cfg.channel = 1u;
    cfg.capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    port.send_unicast = link_test_send_unicast;
    port.on_pair_ops = link_test_pair_ops;
    rx_link_init(&link, &cfg, &port);
    rx_link_attach(&link, NULL, NULL, NULL, &pair);
    link.usb_configured = true;
    link.hid_ready = true;
    s_link_ops_pair = &pair;
    link_test_reset_captures();
    /* 已有 session 7 仍有效。 */
    link.link_ready = true;
    link.link_session_id = 7u;
    link.txn.valid = true;
    memcpy(link.txn.mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    link.txn.tx_nonce = 0x11111111u;
    link.txn.link_session_id = 7u;
    link.txn.started_ms = s_loop_now;

    /* 新 nonce 的 session=0 请求（SGL-c / SGL-e）。 */
    size = link_test_make_request(packet, sizeof(packet), 2u, 0x22222222u, 0u, 5u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));

    /* 生成了新 session（!=7），旧 session 作废。 */
    CHECK(link.link_session_id != 7u);
    CHECK_EQ(link.link_session_id, link.txn.link_session_id);
    CHECK_EQ(0x22222222u, link.txn.tx_nonce);
    CHECK_EQ(2, s_link_tx_count); /* LINK_ACK + STATUS */
    CHECK_EQ(1, s_link_link_ack.count);
    CHECK_EQ(1, s_link_status.count);
    /* 无 Bond NVS 副作用：journal 未变成 J0、世代未变。 */
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    CHECK_EQ(5u, pair.active.generation);
    /* 不重启 T_VERIFY：deadline 保持原值。 */
    CHECK_EQ(s_loop_now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS, pair.verify_deadline_ms);
    /* SGL 不置 bond_verified。 */
    CHECK(!pair.active.bond_verified);
    return true;
}

/* SGL 组合测试的公共夹具：一条已提交的 ACTIVE_UNVERIFIED（gen=5）。 */
static bool link_test_init_active_pair(rx_pair_t *pair)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    s_loop_now = 1000u;
    rx_pair_hooks_t rh = {loop_now_ms, loop_random32, loop_fill_lmk, NULL};
    rx_pair_init(pair, &rh);
    rx_pair_load_bond(pair, NULL, NULL);
    memcpy(pair->self_mac,
           (const uint8_t[]){0x02, 0, 0, 0, 0, 1}, AGENT_PROTOCOL_MAC_SIZE);
    pair->channel = 1u;
    pair->capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    pair->firmware_version = 0x00010000u;
    rx_test_fill_record(&pair->active, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    memcpy(pair->active.mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    rx_pair_bond_seal(&pair->active);
    pair->verify_timer_armed = true;
    pair->verify_deadline_ms = s_loop_now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS;
    return true;
}

static void link_test_attach(rx_link_t *link, rx_pair_t *pair)
{
    rx_link_config_t cfg;
    rx_link_port_t port;
    memset(&cfg, 0, sizeof(cfg));
    memset(&port, 0, sizeof(port));
    cfg.channel = 1u;
    cfg.capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    cfg.firmware_version = 0x00010000u;
    port.send_unicast = link_test_send_unicast;
    port.on_pair_ops = link_test_pair_ops;
    rx_link_init(link, &cfg, &port);
    rx_link_attach(link, NULL, NULL, NULL, pair);
    link->usb_configured = true;
    link->hid_ready = true;
    s_link_ops_pair = pair;
    link_test_reset_captures();
    s_link_last_op_count = 0u;
    memset(s_link_tx_mac, 0, sizeof(s_link_tx_mac));
    s_link_tx_encrypted = false;
}

/* SGL 组合 1：同 nonce + session 仍有效 → 沿用旧 session，逐字节回放缓存 ACK，
 * 可靠序号不重置，T_VERIFY 不重启。 */
static bool test_rx_link_sgl_same_nonce_replay(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    uint8_t first_packet[sizeof(s_link_tx_packet)];
    size_t size = 0u;
    size_t first_size = 0u;
    uint32_t deadline_ms;

    CHECK(link_test_init_active_pair(&pair));
    link_test_attach(&link, &pair);
    size = link_test_make_request(packet, sizeof(packet), 2u, 0x11111111u, 0u, 5u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(2, s_link_tx_count); /* LINK_ACK + STATUS */
    CHECK_EQ(1, s_link_link_ack.count);
    CHECK_EQ(1, s_link_status.count);
    uint32_t session = link.link_session_id;
    CHECK(session != 0u);
    uint32_t reliable = link.reliable_sequence;
    deadline_ms = pair.verify_deadline_ms;

    /* 完全相同的 (MAC, nonce, sequence) 再发一次：命中去重键，逐字节回放。
     * 必须比较 LINK_ACK 专用缓存，不能误拿随后发送的 STATUS。 */
    memcpy(first_packet, s_link_link_ack.packet, s_link_link_ack.size);
    first_size = s_link_link_ack.size;
    size = link_test_make_request(packet, sizeof(packet), 2u, 0x11111111u, 0u, 5u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_REPLAYED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(3, s_link_tx_count); /* 首轮两包 + 本次仅回放 LINK_ACK */
    CHECK_EQ(2, s_link_link_ack.count);
    CHECK_EQ(1, s_link_status.count);
    CHECK_EQ(session, link.link_session_id);
    CHECK_EQ(reliable, link.reliable_sequence);
    CHECK_EQ(first_size, s_link_link_ack.size);
    CHECK_EQ(0, memcmp(first_packet, s_link_link_ack.packet, first_size));
    CHECK_EQ(deadline_ms, pair.verify_deadline_ms);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    CHECK(!pair.active.bond_verified);
    return true;
}

/* 回归：当前 transaction 的同序号请求不得命中另一 tx_nonce 的旧 LINK_ACK。 */
static bool test_rx_link_sgl_nonce_isolation(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    const uint32_t nonce_a = 0x11111111u;
    const uint32_t nonce_b = 0x22222222u;
    rx_pair_t pair;
    rx_link_t link;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    agent_packet_header_t ack_header;
    agent_payload_view_t ack_view;
    agent_link_ack_payload_t ack;
    size_t size;

    CHECK(link_test_init_active_pair(&pair));
    link_test_attach(&link, &pair);

    size = link_test_make_request(packet, sizeof(packet), 2u, nonce_a, 0u, 5u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    uint32_t session_a = link.link_session_id;
    CHECK(session_a != 0u);

    /* 新 nonce 建立新 session；随后同 nonce 的 sequence=2 与旧 transaction 碰撞。 */
    s_loop_now += 100u;
    size = link_test_make_request(packet, sizeof(packet), 3u, nonce_b, 0u, 5u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    uint32_t session_b = link.link_session_id;
    CHECK(session_b != 0u && session_b != session_a);

    s_loop_now += 100u;
    size = link_test_make_request(packet, sizeof(packet), 2u, nonce_b, 0u, 5u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(session_b, link.link_session_id);
    CHECK_EQ(0u, link.stats.dup_replay_count);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(s_link_link_ack.packet, s_link_link_ack.size,
                                   &ack_header, &ack_view));
    CHECK_EQ(2u, ack_header.ack);
    CHECK_EQ(session_b, ack_header.session);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_link_ack(ack_view.data, ack_view.length, &ack));
    CHECK_EQ(nonce_b, ack.tx_nonce);
    CHECK_EQ(session_b, ack.link_session_id);
    return true;
}

/* 响应缓存只在 5 s TTL 内回放；无符号差值必须覆盖毫秒计数自然回绕。 */
static bool test_rx_link_response_cache_ttl(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    static const struct {
        uint32_t start_ms;
        uint32_t age_ms;
        bool expect_replay;
    } cases[] = {
        {1000u, RX_LINK_DEDUP_TTL_MS, true},
        {1000u, RX_LINK_DEDUP_TTL_MS + 1u, false},
        {UINT32_MAX - 2000u, RX_LINK_DEDUP_TTL_MS, true},
        {UINT32_MAX - 2000u, RX_LINK_DEDUP_TTL_MS + 1u, false},
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        rx_pair_t pair;
        rx_link_t link;
        uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
        agent_packet_header_t ack_header;
        agent_payload_view_t ack_view;
        size_t size;

        CHECK(link_test_init_active_pair(&pair));
        link_test_attach(&link, &pair);
        s_loop_now = cases[i].start_ms;
        size = link_test_make_request(packet, sizeof(packet), 9u,
                                      0x33333333u, 0u, 5u);
        CHECK(size > 0u);
        CHECK_EQ(RX_LINK_RX_ACCEPTED,
                 rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
        uint32_t first_session = link.link_session_id;
        CHECK(first_session != 0u);

        s_loop_now = cases[i].start_ms + cases[i].age_ms;
        size = link_test_make_request(packet, sizeof(packet), 9u,
                                      0x33333333u, 0u, 5u);
        CHECK(size > 0u);
        rx_link_rx_result_t expected = cases[i].expect_replay
                                           ? RX_LINK_RX_REPLAYED
                                           : RX_LINK_RX_ACCEPTED;
        CHECK_EQ(expected,
                 rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
        CHECK_EQ(2, s_link_link_ack.count);
        CHECK_EQ(cases[i].expect_replay ? 1u : 0u, link.stats.dup_replay_count);
        if (cases[i].expect_replay) {
            CHECK_EQ(first_session, link.link_session_id);
        } else {
            CHECK(link.link_session_id != 0u && link.link_session_id != first_session);
        }
        CHECK_EQ(AGENT_PROTOCOL_OK,
                 agent_protocol_decode(s_link_link_ack.packet, s_link_link_ack.size,
                                       &ack_header, &ack_view));
        CHECK_EQ(9u, ack_header.ack);
        CHECK_EQ(link.link_session_id, ack_header.session);
    }
    return true;
}

/* 回归实板现场：session=0x11 的合法 rebind 不得回放 session=0x02 的 ACK，
 * 且只有真正执行当前请求才会重新打开 RX 配对窗口。 */
static bool test_rx_link_rebind_session_dedup(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    rx_session_t session;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    uint8_t first_ack[sizeof(s_link_tx_packet)];
    size_t first_ack_size;
    agent_packet_header_t ack_header;
    agent_payload_view_t ack_view;
    size_t size;

    CHECK(link_test_init_active_pair(&pair));
    rx_session_init(&session);
    link_test_attach(&link, &pair);
    rx_link_attach(&link, &session, NULL, NULL, &pair);
    rx_link_on_bond_loaded(&link);
    link.link_ready = true;
    link.link_session_id = 0x02u;
    (void)rx_session_begin_link(&session, link.link_session_id, false);

    size = link_test_make_rebind(packet, sizeof(packet), 2u, 0x02u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(1u, pair.rebind_count);
    CHECK(pair.window_open);
    memcpy(first_ack, s_link_ack.packet, s_link_ack.size);
    first_ack_size = s_link_ack.size;

    /* 同 session 的真实副本仍逐字节回放，不重复执行开窗副作用。 */
    s_loop_now += 1u;
    CHECK_EQ(RX_LINK_RX_REPLAYED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(1u, pair.rebind_count);
    CHECK_EQ(first_ack_size, s_link_ack.size);
    CHECK_EQ(0, memcmp(first_ack, s_link_ack.packet, first_ack_size));

    /* 模拟合法新 session 已建立，但旧通用缓存尚未被环形容量覆盖。 */
    link.link_session_id = 0x11u;
    (void)rx_session_begin_link(&session, link.link_session_id, false);
    pair.window_open = false;
    pair.advertise_due = false;
    s_loop_now += 1u;
    size = link_test_make_rebind(packet, sizeof(packet), 2u, 0x11u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(2u, pair.rebind_count);
    CHECK(pair.window_open);
    CHECK(pair.advertise_due);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(s_link_ack.packet, s_link_ack.size,
                                   &ack_header, &ack_view));
    CHECK_EQ(0x11u, ack_header.session);
    CHECK_EQ(2u, ack_header.ack);
    return true;
}

/* SGL 组合 2：同 nonce + session 失效（RX 重启/本地清除）→ 生成新 session。 */
static bool test_rx_link_sgl_same_nonce_new_session(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0u;

    CHECK(link_test_init_active_pair(&pair));
    link_test_attach(&link, &pair);
    link.txn.valid = true;
    memcpy(link.txn.mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    link.txn.tx_nonce = 0x22222222u;
    link.txn.link_session_id = 7u;
    link.txn.started_ms = s_loop_now;
    link.link_ready = false;
    link.link_session_id = 0u;

    size = link_test_make_request(packet, sizeof(packet), 3u, 0x22222222u, 0u, 5u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(link.link_session_id != 0u && link.link_session_id != 7u);
    CHECK(link.link_ready);
    CHECK_EQ(link.link_session_id, link.txn.link_session_id);
    CHECK_EQ(0x22222222u, link.txn.tx_nonce);
    CHECK_EQ(2, s_link_tx_count); /* LINK_ACK + STATUS */
    CHECK_EQ(1, s_link_link_ack.count);
    CHECK_EQ(1, s_link_status.count);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    CHECK_EQ(s_loop_now + RX_PAIR_T_VERIFY_UNCONFIRMED_MS, pair.verify_deadline_ms);
    return true;
}

/* SGL 组合 4：不同 nonce + session 失效 → 生成新 session。 */
static bool test_rx_link_sgl_new_nonce_no_session(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0u;

    CHECK(link_test_init_active_pair(&pair));
    link_test_attach(&link, &pair);
    link.txn.valid = true;
    memcpy(link.txn.mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    link.txn.tx_nonce = 0x33333333u;
    link.txn.link_session_id = 7u;
    link.txn.started_ms = s_loop_now;
    link.link_ready = false;
    link.link_session_id = 0u;

    size = link_test_make_request(packet, sizeof(packet), 4u, 0x44444444u, 0u, 5u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(link.link_session_id != 0u);
    CHECK_EQ(0x44444444u, link.txn.tx_nonce);
    CHECK_EQ(2, s_link_tx_count); /* LINK_ACK + STATUS */
    CHECK_EQ(1, s_link_link_ack.count);
    CHECK_EQ(1, s_link_status.count);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    return true;
}

/* J0 行 5 恢复：构造 S5B/S6/S7 + resp_ctx 的掉电现场，跑真实恢复判定与 op 计划。 */
static bool link_test_make_recovered_pair(rx_pair_t *pair, uint8_t step)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_hooks_t rh = {loop_now_ms, loop_random32, loop_fill_lmk, NULL};
    rx_pair_bond_t active;
    rx_pair_bond_t backup;
    tx_resp_ctx_t ctx;

    s_loop_now = 1000u;
    rx_pair_init(pair, &rh);
    rx_pair_load_bond(pair, NULL, NULL);
    memcpy(pair->self_mac,
           (const uint8_t[]){0x02, 0, 0, 0, 0, 1}, AGENT_PROTOCOL_MAC_SIZE);
    pair->channel = 1u;
    pair->capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    pair->firmware_version = 0x00010000u;

    rx_test_fill_record(&active, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 3u);
    memcpy(active.mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    rx_pair_bond_seal(&active);
    rx_test_fill_record(&backup, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    rx_pair_load_bond(pair, &active, &backup);

    memset(&ctx, 0, sizeof(ctx));
    ctx.link_session_id = 9u;
    ctx.sequence = 2u;
    ctx.gen = 5u;
    ctx.result = (uint8_t)AGENT_RESULT_ACCEPT;
    ctx.tx_nonce = 0x5A5A5A5Au;
    pair->journal.txn_kind = (uint8_t)TX_TXN_PVL_COMMIT;
    pair->journal.txn_step = step;
    pair->journal.target_gen = 5u;
    pair->journal.source_gen = 3u;
    pair->journal.resp_ctx = ctx;
    pair->journal.journal_crc = tx_bond_journal_crc(&pair->journal);
    pair->journal.crc_valid = true;
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(pair));
    CHECK_EQ(5u, pair->recovery_row);
    return true;
}

static bool test_rx_link_recover_j0_s5b_replay(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0u;
    agent_packet_header_t ack_header;
    agent_payload_view_t ack_view;
    agent_link_ack_payload_t ack;
    uint8_t first_packet[sizeof(s_link_tx_packet)];
    size_t first_size = 0u;
    uint32_t deadline_ms;

    CHECK(link_test_make_recovered_pair(&pair, (uint8_t)TX_TXN_S5B_RESP_ARMED));
    link_test_attach(&link, &pair);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK_EQ(2u, op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, ops[0]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PEER, ops[1]);
    CHECK(link_test_pair_ops(NULL, ops, op_count));
    deadline_ms = pair.verify_deadline_ms;

    rx_link_on_bond_loaded(&link);
    CHECK_EQ(1, s_link_tx_count);
    CHECK(link.link_ready);
    CHECK_EQ(9u, link.link_session_id);
    CHECK_EQ(9u, link.txn.link_session_id);
    CHECK_EQ(0x5A5A5A5Au, link.txn.tx_nonce);
    /* S5B 恢复重发入队只推进 S6，真实完成事件尚未到达。 */
    CHECK_EQ((uint8_t)TX_TXN_S6_RESP_SENT, pair.journal.txn_step);
    CHECK(link.pvl_ack_inflight);
    CHECK_EQ(9u, pair.journal.resp_ctx.link_session_id);
    CHECK(!pair.active.bond_verified);
    CHECK_EQ(deadline_ms, pair.verify_deadline_ms);

    CHECK_EQ(1, s_link_link_ack.count);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(s_link_link_ack.packet, s_link_link_ack.size,
                                   &ack_header, &ack_view));
    CHECK_EQ((uint8_t)AGENT_MSG_LINK_ACK, ack_header.message_type);
    CHECK_EQ(9u, ack_header.session);
    CHECK_EQ(2u, ack_header.ack);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_link_ack(ack_view.data, ack_view.length, &ack));
    CHECK_EQ((uint8_t)AGENT_RESULT_ACCEPT, ack.result);
    CHECK_EQ(9u, ack.link_session_id);
    CHECK_EQ(0x5A5A5A5Au, ack.tx_nonce);
    CHECK_EQ(5u, ack.bond_generation);

    rx_link_send_done_event_t done;
    memset(&done, 0, sizeof(done));
    memcpy(done.dst_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    done.message_type = AGENT_MSG_LINK_ACK;
    done.sequence = ack_header.sequence;
    done.success = true;
    done.ts_ms = s_loop_now;
    rx_link_note_send_done(&link, &done);
    CHECK_EQ((uint8_t)TX_TXN_S7_REGISTERED, pair.journal.txn_step);
    CHECK(!link.pvl_ack_inflight);

    /* 恢复重发的包已进入去重缓存：TX 用同一 sequence 重发时命中 SGL 组合 1。 */
    uint8_t request[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = link_test_make_request(request, sizeof(request), 2u,
                                         0x5A5A5A5Au, 0u, 5u);
    CHECK(size > 0u);
    memcpy(first_packet, s_link_link_ack.packet, s_link_link_ack.size);
    first_size = s_link_link_ack.size;
    CHECK_EQ(RX_LINK_RX_REPLAYED,
             rx_link_handle_packet(&link, tx_mac, true, request, size, s_loop_now));
    CHECK_EQ(2, s_link_tx_count);
    CHECK_EQ(2, s_link_link_ack.count);
    CHECK_EQ(first_size, s_link_link_ack.size);
    CHECK_EQ(0, memcmp(first_packet, s_link_link_ack.packet, first_size));
    return true;
}

static bool test_rx_link_recover_j0_s7_no_replay(void)
{
    rx_pair_t pair;
    rx_link_t link;
    rx_session_t session;
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 16u];
    size_t size = 0u;

    CHECK(link_test_make_recovered_pair(&pair, (uint8_t)TX_TXN_S7_REGISTERED));
    rx_session_init(&session);
    link_test_attach(&link, &pair);
    rx_link_attach(&link, &session, NULL, NULL, &pair);
    rx_link_on_bond_loaded(&link);
    CHECK_EQ(0, s_link_tx_count);
    CHECK(link.link_ready);
    CHECK_EQ(9u, link.link_session_id);
    CHECK_EQ(0x5A5A5A5Au, link.txn.tx_nonce);
    CHECK_EQ((uint8_t)TX_TXN_S7_REGISTERED, pair.journal.txn_step);
    CHECK(!pair.active.bond_verified);

    /* A19(c3)：TX 已持有恢复出的 session，首个合法业务包才触发 R12。 */
    size = link_test_make_heartbeat(packet, sizeof(packet), 9u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(pair.active.bond_verified);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, pair.active.role);
    CHECK(!pair.verify_timer_armed);
    CHECK(pair.journal_clear_pending);
    return true;
}

/* STATUS 与通用 ACK 必须真正通过公共编码器并发出，不能只更新内存统计。 */
static bool test_rx_link_status_and_ack_wire_format(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    rx_session_t session;
    agent_packet_header_t header;
    agent_payload_view_t view;
    agent_status_payload_t status;
    agent_ack_payload_t ack;
    agent_set_target_app_payload_t target;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    uint8_t payload[8];
    size_t size;

    CHECK(link_test_init_active_pair(&pair));
    rx_session_init(&session);
    link_test_attach(&link, &pair);
    rx_link_attach(&link, &session, NULL, NULL, &pair);

    size = link_test_make_request(packet, sizeof(packet), 2u, 0x11111111u, 0u, 5u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(2, s_link_tx_count);
    CHECK_EQ(1, s_link_link_ack.count);
    CHECK_EQ(1, s_link_status.count);

    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(s_link_status.packet, s_link_status.size,
                                   &header, &view));
    CHECK_EQ(AGENT_MSG_STATUS, header.message_type);
    CHECK_EQ(24u, header.payload_length);
    CHECK_EQ(0u, header.flags);
    CHECK_EQ(0u, header.ack);
    CHECK_EQ(link.link_session_id, header.session);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_status(view.data, view.length, &status));
    CHECK_EQ(link.link_session_id, status.link_session_id);
    CHECK_EQ(1u, link.stats.status_sent);

    /* SET_TARGET_APP 走通用可靠 ACK 路径，直接验证线上长度、关联与结果。 */
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_SET_TARGET_APP;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 77u;
    header.session = link.link_session_id;
    header.payload_length = 8u;
    memset(&target, 0, sizeof(target));
    target.target = AGENT_TARGET_MIC_ONLY;
    target.platform = AGENT_PLATFORM_WINDOWS;
    target.link_session_id = link.link_session_id;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_set_target_app(&target, payload));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet), &size));
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(1, s_link_ack.count);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(s_link_ack.packet, s_link_ack.size, &header, &view));
    CHECK_EQ(AGENT_MSG_ACK, header.message_type);
    CHECK_EQ(12u, header.payload_length);
    CHECK_EQ(AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_RESPONSE,
             header.flags);
    CHECK_EQ(77u, header.ack);
    CHECK(header.sequence != 0u);
    CHECK_EQ(link.link_session_id, header.session);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_ack(view.data, view.length, &ack));
    CHECK_EQ(AGENT_RESULT_ACCEPT, ack.result);
    CHECK_EQ(AGENT_MSG_SET_TARGET_APP, ack.original_message_type);
    CHECK_EQ(77u, ack.original_sequence);
    CHECK_EQ(5u, ack.generation);
    CHECK(pair.active.bond_verified); /* 完整接受的可靠业务包可以推进 R12。 */
    return true;
}

static int s_rx_target_cb_count;
static rx_hid_target_t s_rx_target_cb_target;
static rx_hid_platform_t s_rx_target_cb_platform;

static void link_test_on_target_app(void *user, rx_hid_target_t target,
                                    rx_hid_platform_t platform)
{
    (void)user;
    s_rx_target_cb_count++;
    s_rx_target_cb_target = target;
    s_rx_target_cb_platform = platform;
}

/* WorkBuddy 语音快捷键链路：SET_TARGET_APP 必须先被转发并更新 HID 实例，
 * 之后 ptt_start 才会按下左 Alt、ptt_stop 释放。 */
static bool test_rx_link_target_app_enables_workbuddy_ptt_shortcut(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    rx_session_t session;
    rx_hid_t hid;
    agent_packet_header_t header;
    agent_set_target_app_payload_t target;
    agent_ptt_payload_t ptt;
    rx_hid_report_t report;
    uint8_t payload[8];
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size;

    CHECK(link_test_init_active_pair(&pair));
    rx_session_init(&session);
    rx_hid_init(&hid);
    link_test_attach(&link, &pair);
    rx_link_attach(&link, &session, &hid, NULL, &pair);
    link.port.on_target_app = link_test_on_target_app;
    s_rx_target_cb_count = 0;

    size = link_test_make_request(packet, sizeof(packet), 2u, 0x11111111u, 0u, 5u);
    CHECK(size > 0u);
    /* 实板时序：RX 先完成 USB 枚举、PC 就绪，TX 之后才重连（link_request 新建会话）。
     * 新建 session 时 rx_session_begin_link() 会清零结构，必须把 rx_link 已记录的
     * 就绪状态补写回去；否则 PTT_START 被判 NOT_READY，而 USB 已就绪时
     * session_code_to_result() 会映射成 BAD_STATE(result=2)，BOOT 松开后无快捷键。 */
    rx_link_set_usb_state(&link, true, false, false, true);
    rx_link_set_pc_ready(&link, true);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(true, session.pc_ready);
    CHECK_EQ(true, session.usb_ready);
    CHECK_EQ(0, s_rx_target_cb_count);
    CHECK_EQ(RX_HID_TARGET_MIC_ONLY, hid.target);

    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_SET_TARGET_APP;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 78u;
    header.session = link.link_session_id;
    header.payload_length = 8u;
    memset(&target, 0, sizeof(target));
    target.target = AGENT_TARGET_WORKBUDDY;
    target.platform = AGENT_PLATFORM_WINDOWS;
    target.persist = 1u;
    target.link_session_id = link.link_session_id;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode_set_target_app(&target, payload));
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(1, s_rx_target_cb_count);
    CHECK_EQ(RX_HID_TARGET_WORKBUDDY, s_rx_target_cb_target);
    CHECK_EQ(RX_HID_PLATFORM_WINDOWS, s_rx_target_cb_platform);
    CHECK_EQ(RX_HID_TARGET_WORKBUDDY, hid.target);

    /* TX 的 ptt_start.target 固定 MIC_ONLY；快捷键由 RX 的 HID 策略决定。 */
    memset(&ptt, 0, sizeof(ptt));
    ptt.stream_id = 0x01020304u;
    ptt.target = AGENT_TARGET_MIC_ONLY;
    ptt.reason = AGENT_PTT_REASON_USER_PRESS;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ptt(&ptt, payload));
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PTT_START;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 79u;
    header.session = link.link_session_id;
    header.payload_length = 8u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(rx_hid_peek_report(&hid, &report));
    CHECK_EQ(RX_HID_REPORT_KEYBOARD, report.type);
    CHECK_EQ(RX_HID_MODIFIER_LEFT_ALT, report.modifier);
    CHECK_EQ(0u, report.keycode);
    rx_hid_commit_report(&hid);

    ptt.reason = AGENT_PTT_REASON_USER_RELEASE;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ptt(&ptt, payload));
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PTT_STOP;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 80u;
    header.session = link.link_session_id;
    header.payload_length = 8u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet),
                                   &size));
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(rx_hid_peek_report(&hid, &report));
    CHECK_EQ(RX_HID_REPORT_KEYBOARD, report.type);
    CHECK_EQ(0u, report.modifier);
    CHECK_EQ(0u, report.keycode);
    rx_hid_commit_report(&hid);
    return true;
}

/* PTT 按住期间 USB/HID 就绪瞬时跌落时，必须同步发全键释放报告：
 * rx_session_set_ready() 只清 ptt_active 而不释放 HID；若上层不接
 * FORCE_STOP 决策，已按下的左 Alt 会一直留在主机端导致鼠标键盘失灵。 */
static bool test_rx_link_usb_ready_dip_releases_ptt_alt(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    rx_session_t session;
    rx_hid_t hid;
    agent_packet_header_t header;
    agent_set_target_app_payload_t target;
    agent_ptt_payload_t ptt;
    rx_hid_report_t report;
    uint8_t payload[8];
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size;

    CHECK(link_test_init_active_pair(&pair));
    rx_session_init(&session);
    rx_hid_init(&hid);
    link_test_attach(&link, &pair);
    rx_link_attach(&link, &session, &hid, NULL, &pair);
    link.port.on_target_app = link_test_on_target_app;
    s_rx_target_cb_count = 0;

    size = link_test_make_request(packet, sizeof(packet), 2u, 0x11111111u, 0u, 5u);
    CHECK(size > 0u);
    rx_link_set_usb_state(&link, true, false, false, true);
    rx_link_set_pc_ready(&link, true);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));

    memset(&target, 0, sizeof(target));
    target.target = AGENT_TARGET_WORKBUDDY;
    target.platform = AGENT_PLATFORM_WINDOWS;
    target.persist = 1u;
    target.link_session_id = link.link_session_id;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_set_target_app(&target, payload));
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_SET_TARGET_APP;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 78u;
    header.session = link.link_session_id;
    header.payload_length = 8u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet), &size));
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK_EQ(RX_HID_TARGET_WORKBUDDY, hid.target);

    memset(&ptt, 0, sizeof(ptt));
    ptt.stream_id = 0x01020304u;
    ptt.target = AGENT_TARGET_MIC_ONLY;
    ptt.reason = AGENT_PTT_REASON_USER_PRESS;
    CHECK_EQ(AGENT_PROTOCOL_OK, agent_protocol_encode_ptt(&ptt, payload));
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PTT_START;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 79u;
    header.session = link.link_session_id;
    header.payload_length = 8u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet), &size));
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(session.ptt_active);
    CHECK(rx_hid_peek_report(&hid, &report));
    CHECK_EQ(RX_HID_MODIFIER_LEFT_ALT, report.modifier);
    rx_hid_commit_report(&hid);

    /* 就绪跌落（例如 tud_hid_ready() 瞬态为 0 被误当作未就绪）。 */
    rx_link_set_usb_state(&link, true, false, false, false);
    CHECK(!session.ptt_active);
    CHECK(rx_hid_peek_report(&hid, &report));
    CHECK_EQ(RX_HID_REPORT_KEYBOARD, report.type);
    CHECK_EQ(0u, report.modifier);
    CHECK_EQ(0u, report.keycode);
    rx_hid_commit_report(&hid);
    /* force_stop 还会补一帧空鼠标报告，消费后才能看到后续 PTT 报告。 */
    CHECK(rx_hid_peek_report(&hid, &report));
    CHECK_EQ(RX_HID_REPORT_MOUSE, report.type);
    CHECK_EQ(0u, report.buttons);
    rx_hid_commit_report(&hid);

    /* 恢复就绪后，下一次 PTT 仍可正常按住与松开。 */
    rx_link_set_usb_state(&link, true, false, false, true);
    header.sequence = 81u;
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_encode(&header, payload, packet, sizeof(packet), &size));
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(session.ptt_active);
    CHECK(rx_hid_peek_report(&hid, &report));
    CHECK_EQ(RX_HID_MODIFIER_LEFT_ALT, report.modifier);
    rx_hid_commit_report(&hid);
    return true;
}

/* 公共头正确但 heartbeat 负载错误、角色错误或公共头 session 错误均不得置 R12。 */
static bool test_rx_link_r12_requires_valid_heartbeat(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    rx_session_t session;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 16u];
    size_t size;

    CHECK(link_test_make_recovered_pair(&pair, (uint8_t)TX_TXN_S7_REGISTERED));
    rx_session_init(&session);
    link_test_attach(&link, &pair);
    rx_link_attach(&link, &session, NULL, NULL, &pair);
    rx_link_on_bond_loaded(&link);
    CHECK(!pair.active.bond_verified);

    size = link_test_make_heartbeat_fields(packet, sizeof(packet), 9u, 10u,
                                           (uint8_t)AGENT_HEARTBEAT_SENDER_TX);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_SESSION_MISMATCH,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(!pair.active.bond_verified);
    CHECK_EQ(0u, link.stats.heartbeat_received);

    size = link_test_make_heartbeat_fields(packet, sizeof(packet), 9u, 9u,
                                           (uint8_t)AGENT_HEARTBEAT_SENDER_RX);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_DECODE_ERROR,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(!pair.active.bond_verified);
    CHECK_EQ(0u, link.stats.heartbeat_received);

    size = link_test_make_heartbeat_fields(packet, sizeof(packet), 10u, 9u,
                                           (uint8_t)AGENT_HEARTBEAT_SENDER_TX);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_SESSION_MISMATCH,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(!pair.active.bond_verified);
    CHECK_EQ(0u, link.stats.heartbeat_received);

    size = link_test_make_heartbeat(packet, sizeof(packet), 9u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(pair.active.bond_verified);
    CHECK_EQ(1u, link.stats.heartbeat_received);
    return true;
}

/* 真实 R12 入口后的调度顺序：先写 ACTIVE_VERIFIED，再清 J0 journal。
 * 两轮使用不同的持久化计划，journal COMMIT 不得被当成 active 已写回的证明。 */
static bool test_rx_link_r12_role_flush_precedes_journal(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_pair_bond_t stored;
    rx_link_t link;
    rx_session_t session;
    rx_link_tick_result_t tick;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 16u];
    size_t size;

    CHECK(link_test_make_recovered_pair(&pair, (uint8_t)TX_TXN_S7_REGISTERED));
    rx_session_init(&session);
    link_test_attach(&link, &pair);
    rx_link_attach(&link, &session, NULL, NULL, &pair);
    rx_link_on_bond_loaded(&link);
    stored = pair.active; /* R12 前的持久化基线仍是 ACTIVE_UNVERIFIED。 */
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED, stored.role);

    size = link_test_make_heartbeat(packet, sizeof(packet), 9u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(pair.active.bond_verified);
    CHECK(pair.active_role_flush_pending);
    CHECK(pair.journal_clear_pending);
    CHECK_EQ((uint8_t)TX_TXN_PVL_COMMIT, pair.journal.txn_kind);

    /* 第一轮只能执行 WRITE_ACTIVE + COMMIT，不得先清 journal 或删备份。 */
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(!tick.link_session_reset);
    CHECK_EQ(2u, s_link_last_op_count);
    CHECK_EQ(RX_PAIR_OP_NVS_WRITE_ACTIVE, s_link_last_ops[0]);
    CHECK_EQ(RX_PAIR_OP_NVS_COMMIT, s_link_last_ops[1]);
    CHECK(!pair.active_role_flush_pending);
    CHECK(pair.journal_clear_pending);
    CHECK_EQ((uint8_t)TX_TXN_PVL_COMMIT, pair.journal.txn_kind);
    CHECK(pair.backup.valid);
    /* 按目标 glue 的同一封存规则模拟 active blob 写回。 */
    stored = pair.active;
    rx_pair_bond_seal(&stored);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, stored.role);
    CHECK(!stored.bond_verified);

    /* 第二轮才执行独立 journal 清零，且不得改变已保存的 active 角色。 */
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(!tick.link_session_reset);
    CHECK_EQ(2u, s_link_last_op_count);
    CHECK_EQ(RX_PAIR_OP_NVS_CLEAR_JOURNAL, s_link_last_ops[0]);
    CHECK_EQ(RX_PAIR_OP_NVS_COMMIT, s_link_last_ops[1]);
    CHECK(!pair.journal_clear_pending);
    CHECK_EQ((uint8_t)TX_TXN_NONE, pair.journal.txn_kind);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, stored.role);
    CHECK(pair.active.bond_verified);
    return true;
}

/* RX 自身 heartbeat：1000 ms 边界、线上字段、共享实时序号与失败节流。 */
static bool test_rx_link_heartbeat_schedule(void)
{
    rx_pair_t pair;
    rx_link_t link;
    rx_link_tick_result_t tick;
    agent_packet_header_t header;
    agent_packet_header_t heartbeat_header;
    agent_payload_view_t view;
    agent_heartbeat_payload_t heartbeat;
    uint32_t first_status_sequence;
    uint32_t send_fail_before;

    CHECK(link_test_init_active_pair(&pair));
    /* 该夹具先 load 后填 active，需关闭遗留开窗，隔离 heartbeat 发送失败统计。 */
    rx_pair_close_window(&pair);
    link_test_attach(&link, &pair);
    s_loop_now = 0u;
    tick = rx_link_tick(&link, 0u);
    CHECK(!tick.heartbeat_sent);
    CHECK_EQ(0, s_link_tx_count); /* 未建链不得发 heartbeat/status。 */

    memcpy(link.peer_mac, pair.active.mac, AGENT_PROTOCOL_MAC_SIZE);
    link.have_peer_mac = true;
    link.link_ready = true;
    link.link_session_id = 0x33u;
    link.last_tx_packet_ms = 0u;
    link.last_heartbeat_sent_ms = 0u;
    /* 手工建立会话时补齐真实建链路径的首次 STATUS；周期调度本身不保证 now=0 发送。 */
    CHECK(rx_link_request_status(&link));
    tick = rx_link_tick(&link, 0u);
    CHECK(!tick.heartbeat_sent);
    CHECK_EQ(1, s_link_status.count);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(s_link_status.packet, s_link_status.size,
                                   &header, &view));
    first_status_sequence = header.sequence;

    s_loop_now = RX_LINK_RX_HEARTBEAT_PERIOD_MS - 1u;
    link.last_tx_packet_ms = s_loop_now;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(!tick.heartbeat_sent);
    CHECK_EQ(0, s_link_heartbeat.count);

    s_loop_now = RX_LINK_RX_HEARTBEAT_PERIOD_MS;
    link.last_tx_packet_ms = s_loop_now;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.heartbeat_sent);
    CHECK_EQ(1, s_link_heartbeat.count);
    CHECK_EQ(2, s_link_status.count);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(s_link_heartbeat.packet, s_link_heartbeat.size,
                                   &heartbeat_header, &view));
    CHECK_EQ(AGENT_MSG_HEARTBEAT, heartbeat_header.message_type);
    CHECK_EQ(0u, heartbeat_header.flags);
    CHECK_EQ(0u, heartbeat_header.ack);
    CHECK_EQ(8u, heartbeat_header.payload_length);
    CHECK_EQ(0x33u, heartbeat_header.session);
    CHECK_EQ(first_status_sequence + 1u, heartbeat_header.sequence);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_heartbeat(view.data, view.length, &heartbeat));
    CHECK_EQ(AGENT_HEARTBEAT_SENDER_RX, heartbeat.sender_role);
    CHECK_EQ(0x33u, heartbeat.link_session_id);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(s_link_status.packet, s_link_status.size,
                                   &header, &view));
    CHECK_EQ(heartbeat_header.sequence + 1u, header.sequence);

    /* 入队失败也按 1000 ms 节流；下一 tick 不得高频重试 heartbeat。 */
    s_link_unicast_ok = false;
    s_loop_now = 2000u;
    link.last_tx_packet_ms = s_loop_now;
    send_fail_before = link.stats.send_fail;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(!tick.heartbeat_sent);
    CHECK_EQ(2, s_link_heartbeat.count); /* 失败尝试被捕获，但成功计数不增加。 */
    CHECK_EQ(1u, link.stats.heartbeat_sent);
    CHECK_EQ(send_fail_before + 2u, link.stats.send_fail); /* heartbeat + status */
    CHECK_EQ(2000u, link.last_heartbeat_sent_ms);

    s_loop_now = 2001u;
    link.last_tx_packet_ms = s_loop_now;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(2, s_link_heartbeat.count);
    s_link_unicast_ok = true;
    s_loop_now = 2999u;
    link.last_tx_packet_ms = s_loop_now;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(!tick.heartbeat_sent);
    s_loop_now = 3000u;
    link.last_tx_packet_ms = s_loop_now;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.heartbeat_sent);
    CHECK_EQ(3, s_link_heartbeat.count);
    CHECK_EQ(2u, link.stats.heartbeat_sent);
    return true;
}

/* J4 成功提交必须同时失效旧 active Bond 的易失业务上下文；后续 tick 不得再向
 * 已删除的 ESP-NOW peer 高频发送 STATUS/heartbeat。 */
static bool test_rx_link_j4_invalidates_bond_session(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    rx_session_t session;
    rx_link_tick_result_t tick;
    uint32_t j4_at_ms;

    CHECK(link_test_init_active_pair(&pair));
    rx_session_init(&session);
    link_test_attach(&link, &pair);
    rx_link_attach(&link, &session, NULL, NULL, &pair);
    CHECK(rx_session_begin_link(&session, 9u, true));

    memcpy(link.peer_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    link.have_peer_mac = true;
    link.link_ready = true;
    link.link_session_id = 9u;
    link.last_tx_packet_ms = s_loop_now;
    link.last_heartbeat_sent_ms = s_loop_now;
    link.now_ms = s_loop_now;
    link.txn.valid = true;
    link.dedup[0].valid = true;
    link.pvl_ack_inflight = true;
    CHECK(rx_link_request_status(&link));
    CHECK_EQ(1, s_link_status.count); /* J4 前当前 Bond peer 可以发送。 */

    link_test_reset_captures();
    j4_at_ms = pair.verify_deadline_ms;
    s_loop_now = j4_at_ms;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.link_session_reset);
    CHECK(!tick.link_lost);
    CHECK(!rx_pair_is_bonded(&pair));
    CHECK_EQ(0u, rx_pair_bond_generation(&pair));
    CHECK(!link.link_ready);
    CHECK_EQ(0u, link.link_session_id);
    CHECK(!link.have_peer_mac);
    CHECK(!link.link_loss_latched);
    CHECK(!link.txn.valid);
    CHECK(!link.dedup[0].valid);
    CHECK(!link.pvl_ack_inflight);
    CHECK(!session.link_valid);
    CHECK(!rx_link_is_ready(&link));
    CHECK(!rx_link_is_online(&link));
    CHECK(!link.status_timer_valid);
    CHECK(!link.status_pending);
    CHECK_EQ(0, s_link_tx_count);
    CHECK_EQ(0, s_link_status.count);
    CHECK_EQ(0, s_link_heartbeat.count);

    /* 模拟 10 ms 主循环：广播由 pair 独立调度，但旧 peer 单播必须保持为零。 */
    for (uint32_t offset = 10u; offset <= 200u; offset += 10u) {
        s_loop_now = j4_at_ms + offset;
        tick = rx_link_tick(&link, s_loop_now);
        CHECK(!tick.status_sent);
        CHECK(!tick.heartbeat_sent);
        CHECK(!tick.link_session_reset);
    }
    CHECK_EQ(0, s_link_tx_count);
    CHECK_EQ(0, s_link_status.count);
    CHECK_EQ(0, s_link_heartbeat.count);
    return true;
}

/* R11（backup_gen != 0）：rx_link_tick 在 T_VERIFY_UNCONFIRMED 到期时必须选择
 * J2 回滚旧代而不是 J4 丢弃；回滚后旧会话失效、旧代成为 active、备份清空，
 * 且不得重新武装验证定时器（否则 8 s 后会误走 J4 删除刚恢复的旧代）。 */
static bool test_rx_link_verify_timeout_rolls_back_to_backup(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    rx_session_t session;
    rx_link_tick_result_t tick;
    uint32_t rollback_at_ms;
    const rx_pair_op_t expected[] = {
        RX_PAIR_OP_NVS_MARK_ACTIVE_DELETE_PENDING, RX_PAIR_OP_NVS_COMMIT,
        RX_PAIR_OP_NVS_PROMOTE_BACKUP, RX_PAIR_OP_NVS_CLEAR_JOURNAL,
        RX_PAIR_OP_NVS_COMMIT, RX_PAIR_OP_ESPNOW_DEL_PEER,
        RX_PAIR_OP_ESPNOW_ADD_PEER,
    };

    CHECK(link_test_init_active_pair(&pair));
    rx_test_fill_record(&pair.backup, (uint8_t)TX_BOND_ROLE_ROLLBACK_BACKUP,
                        (uint8_t)TX_ERASE_KEEP, 4u, 0u);
    pair.peer_state = RX_PAIR_PEER_ACTIVE;
    pair.state = RX_PAIR_STATE_BONDED;
    rx_session_init(&session);
    link_test_attach(&link, &pair);
    rx_link_attach(&link, &session, NULL, NULL, &pair);
    CHECK(rx_session_begin_link(&session, 9u, true));

    memcpy(link.peer_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    link.have_peer_mac = true;
    link.link_ready = true;
    link.link_session_id = 9u;
    link.last_tx_packet_ms = s_loop_now;
    link.last_heartbeat_sent_ms = s_loop_now;
    link.now_ms = s_loop_now;

    rollback_at_ms = pair.verify_deadline_ms;
    s_loop_now = rollback_at_ms;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.link_session_reset);
    CHECK_EQ(1u, pair.rollback_count);
    CHECK_EQ(0u, pair.discard_count);
    CHECK(pair.active.valid);
    CHECK_EQ(4u, pair.active.generation);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED, pair.active.role);
    CHECK(!pair.active.bond_verified);
    CHECK(!pair.backup.valid);
    CHECK(!pair.verify_timer_armed);
    CHECK(!rx_pair_window_is_open(&pair));
    CHECK_EQ(RX_PAIR_PEER_ACTIVE, pair.peer_state);
    CHECK_EQ(RX_PAIR_STATE_BONDED, pair.state);
    CHECK_EQ(7u, s_link_last_op_count);
    CHECK(rx_test_ops_equal(__func__, s_link_last_ops, s_link_last_op_count,
                            expected, 7u));
    CHECK(!link.link_ready);
    CHECK_EQ(0u, link.link_session_id);
    CHECK(!link.have_peer_mac);
    CHECK(!session.link_valid);
    CHECK(!rx_link_is_ready(&link));
    CHECK(!rx_link_is_online(&link));

    /* 回滚后不重新武装验证定时器：继续空转不得误走 J4 删除旧代。 */
    for (uint32_t offset = 10u; offset <= 9000u; offset += 100u) {
        s_loop_now = rollback_at_ms + offset;
        tick = rx_link_tick(&link, s_loop_now);
        CHECK(!tick.link_session_reset);
        CHECK(pair.active.valid);
        CHECK_EQ(4u, pair.active.generation);
        CHECK_EQ(1u, pair.rollback_count);
        CHECK_EQ(0u, pair.discard_count);
    }
    return true;
}

/* STATUS 编码后的入队失败同样受 100 ms 节流；失败保留计数，恢复后发送最新快照。 */
static bool test_rx_link_status_failure_throttle(void)
{
    rx_pair_t pair;
    rx_link_t link;
    rx_link_tick_result_t tick;
    uint32_t send_fail_before;

    CHECK(link_test_init_active_pair(&pair));
    rx_pair_close_window(&pair);
    link_test_attach(&link, &pair);
    memcpy(link.peer_mac, pair.active.mac, AGENT_PROTOCOL_MAC_SIZE);
    link.have_peer_mac = true;
    link.link_session_id = 0x33u;
    link.now_ms = 0u;
    s_loop_now = 0u;
    CHECK(rx_link_request_status(&link));
    CHECK_EQ(1, s_link_status.count);
    CHECK_EQ(1u, link.stats.status_sent);

    /* now=0 也是一次真实尝试；不能因时间戳为 0 而在下一毫秒绕过节流。 */
    link.now_ms = 1u;
    CHECK(!rx_link_request_status(&link));
    CHECK_EQ(1, s_link_status.count);
    CHECK(link.status_pending);

    link.stats.dropped_packets = 7u;
    link.stats.plc_frames = 9u;
    send_fail_before = link.stats.send_fail;
    s_link_unicast_ok = false;
    s_loop_now = 1000u;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(!tick.status_sent);
    CHECK_EQ(2, s_link_status.count); /* 失败尝试被捕获，成功计数不增加。 */
    CHECK_EQ(1u, link.stats.status_sent);
    CHECK_EQ(send_fail_before + 1u, link.stats.send_fail);
    CHECK_EQ(1000u, link.last_status_ms);
    CHECK(link.status_timer_valid);
    CHECK(link.status_pending);
    CHECK_EQ(7u, link.stats.dropped_packets);
    CHECK_EQ(9u, link.stats.plc_frames);

    /* 状态变化在节流窗内合并，1099 ms 不得重试，1100 ms 才允许下一次尝试。 */
    link.uac_streaming = true;
    s_loop_now = 1001u;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(2, s_link_status.count);
    s_loop_now = 1099u;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(2, s_link_status.count);
    s_loop_now = 1100u;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(!tick.status_sent);
    CHECK_EQ(3, s_link_status.count);
    CHECK_EQ(send_fail_before + 2u, link.stats.send_fail);
    CHECK_EQ(1100u, link.last_status_ms);
    CHECK_EQ(7u, link.stats.dropped_packets);
    CHECK_EQ(9u, link.stats.plc_frames);

    s_loop_now = 1199u;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(3, s_link_status.count);
    s_link_unicast_ok = true;
    s_loop_now = 1200u;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.status_sent);
    CHECK_EQ(4, s_link_status.count);
    CHECK_EQ(2u, link.stats.status_sent);
    CHECK_EQ(1200u, link.last_status_ms);
    CHECK(!link.status_pending);
    CHECK_EQ(0u, link.stats.dropped_packets);
    CHECK_EQ(0u, link.stats.plc_frames);
    return true;
}

/* 链路失联只在边沿执行 force_stop；合法新包解除锁存后允许下一次边沿。 */
static bool test_rx_link_loss_latch_and_recovery(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    rx_session_t session;
    rx_link_tick_result_t tick;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 16u];
    size_t size;

    CHECK(link_test_init_active_pair(&pair));
    rx_session_init(&session);
    link_test_attach(&link, &pair);
    rx_link_attach(&link, &session, NULL, NULL, &pair);
    s_loop_now = 0u;
    memcpy(link.peer_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    link.have_peer_mac = true;
    link.link_ready = true;
    link.link_session_id = 9u;
    link.last_tx_packet_ms = 0u;
    link.last_heartbeat_sent_ms = 0u;
    CHECK(rx_link_is_online(&link));

    tick = rx_link_tick(&link, RX_LINK_LOSS_MS);
    CHECK(!tick.link_lost);
    CHECK_EQ(0u, link.stats.link_loss_fires);
    s_loop_now = RX_LINK_LOSS_MS + 1u;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.link_lost);
    CHECK(link.link_loss_latched);
    CHECK(!rx_link_is_online(&link));
    CHECK(rx_link_is_ready(&link)); /* ready/session 按协议保留。 */
    CHECK_EQ(1u, link.stats.link_loss_fires);
    CHECK_EQ(1u, link.stats.force_stop_count);

    tick = rx_link_tick(&link, s_loop_now + 100u);
    CHECK(!tick.link_lost);
    tick = rx_link_tick(&link, s_loop_now + 200u);
    CHECK(!tick.link_lost);
    CHECK_EQ(1u, link.stats.link_loss_fires);
    CHECK_EQ(1u, link.stats.force_stop_count);

    size = link_test_make_heartbeat(packet, sizeof(packet), 9u);
    CHECK(size > 0u);
    s_loop_now = RX_LINK_LOSS_MS + 300u;
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(!link.link_loss_latched);
    CHECK(rx_link_is_online(&link));
    CHECK(pair.active.bond_verified);

    s_loop_now += RX_LINK_LOSS_MS + 1u;
    tick = rx_link_tick(&link, s_loop_now);
    CHECK(tick.link_lost);
    CHECK_EQ(2u, link.stats.link_loss_fires);
    CHECK_EQ(2u, link.stats.force_stop_count);
    CHECK_EQ(9u, link.link_session_id);
    return true;
}

/* 目标侧 esp_now_send_cb 只投递事件；只有本次实际 LINK_ACK 的精确匹配事件
 * 才能在 app 单任务里推进 J0，无在途关联或无关事件一律无效。 */
static bool test_rx_link_note_send_done_serialized(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    rx_link_send_done_event_t done;

    CHECK(link_test_make_recovered_pair(&pair, (uint8_t)TX_TXN_S5B_RESP_ARMED));
    link_test_attach(&link, &pair);
    rx_link_on_bond_loaded(&link);
    CHECK_EQ(1, s_link_tx_count);
    CHECK_EQ((uint8_t)TX_TXN_S6_RESP_SENT, pair.journal.txn_step);
    CHECK(link.pvl_ack_inflight);

    memset(&done, 0, sizeof(done));
    memcpy(done.dst_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    done.message_type = AGENT_MSG_LINK_ACK;
    done.sequence = link.pvl_ack_sequence + 1u;
    done.success = true;
    done.ts_ms = s_loop_now;
    rx_link_note_send_done(&link, &done);
    CHECK_EQ((uint8_t)TX_TXN_S6_RESP_SENT, pair.journal.txn_step);
    CHECK(link.pvl_ack_inflight);

    done.sequence = link.pvl_ack_sequence;
    rx_link_note_send_done(&link, &done);
    CHECK_EQ((uint8_t)TX_TXN_S7_REGISTERED, pair.journal.txn_step);
    CHECK_EQ(9u, pair.journal.resp_ctx.link_session_id);
    CHECK(!link.pvl_ack_inflight);

    /* 重复投递 / 非 J0 场景一律幂等无副作用。 */
    rx_link_note_send_done(&link, &done);
    CHECK_EQ((uint8_t)TX_TXN_S7_REGISTERED, pair.journal.txn_step);
    rx_pair_journal_clear(&pair);
    rx_link_note_send_done(&link, &done);
    CHECK_EQ((uint8_t)TX_TXN_S0_IDLE, pair.journal.txn_step);
    return true;
}

/* ---------------- R4–R8 / R7 完成事件与候选清理专项回归 ---------------- */

static size_t link_test_make_pair_request(uint8_t *packet, size_t capacity,
                                          uint32_t sequence, uint32_t nonce)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    agent_packet_header_t header;
    agent_pair_request_payload_t request;
    uint8_t payload[16];
    size_t size = 0u;

    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = sequence;
    header.payload_length = 16u;
    memset(&request, 0, sizeof(request));
    request.tx_nonce = nonce;
    memcpy(request.device_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;
    if (agent_protocol_encode_pair_request(&request, payload) != AGENT_PROTOCOL_OK) {
        return 0u;
    }
    if (agent_protocol_encode(&header, payload, packet, capacity, &size) !=
        AGENT_PROTOCOL_OK) {
        return 0u;
    }
    return size;
}

static size_t link_test_make_pair_confirm(uint8_t *packet, size_t capacity,
                                          uint32_t sequence, uint32_t session,
                                          uint32_t nonce)
{
    agent_packet_header_t header;
    agent_pair_confirm_payload_t confirm;
    uint8_t payload[8];
    size_t size = 0u;

    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_CONFIRM;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = sequence;
    header.session = session;
    header.payload_length = 8u;
    memset(&confirm, 0, sizeof(confirm));
    confirm.link_session_id = session;
    confirm.tx_nonce = nonce;
    if (agent_protocol_encode_pair_confirm(&confirm, payload) != AGENT_PROTOCOL_OK) {
        return 0u;
    }
    if (agent_protocol_encode(&header, payload, packet, capacity, &size) !=
        AGENT_PROTOCOL_OK) {
        return 0u;
    }
    return size;
}

/* 通过 rx_link 的真实入口走完 R4/R5/R6；返回时首个 ACCEPT 已在途。 */
static bool link_test_start_pair_response(rx_pair_t *pair, rx_link_t *link,
                                          agent_packet_header_t *response_header)
{
    static const uint8_t rx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x02, 0, 0, 0, 0, 1};
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_hooks_t hooks = {loop_now_ms, loop_random32, loop_fill_lmk, NULL};
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    agent_payload_view_t view;
    agent_pair_response_payload_t response;
    size_t size;

    s_loop_now = 1000u;
    s_loop_rng = 0x31415926u;
    rx_pair_init(pair, &hooks);
    rx_pair_load_bond(pair, NULL, NULL);
    memcpy(pair->self_mac, rx_mac, AGENT_PROTOCOL_MAC_SIZE);
    pair->channel = 1u;
    pair->capability_bitmap = AGENT_CAP_PAIR_LMK_V1 | AGENT_CAP_UNIFIED_ACK_V1;
    pair->firmware_version = 0x00010000u;
    link_test_attach(link, pair);

    size = link_test_make_pair_request(packet, sizeof(packet), 1u, 0xA0B0C0D0u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(link, tx_mac, false, packet, size, s_loop_now));
    CHECK(pair->pending_persisted);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair->peer_state);
    CHECK(link->pair_response_tracking);
    CHECK(link->pair_response_inflight);
    CHECK_EQ(0u, link->pair_response_retries);
    CHECK_EQ(1, s_link_pair_response_count);
    CHECK(!s_link_tx_encrypted);
    CHECK_EQ(0, memcmp(s_link_tx_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE));
    /* 最后一组 pair op 必须是 R5，而不是发送 glue 隐式添加 Peer。 */
    CHECK_EQ(2u, s_link_last_op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, s_link_last_ops[0]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PLAIN_PEER, s_link_last_ops[1]);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode(s_link_pair_response_packet,
                                   s_link_pair_response_size, response_header, &view));
    CHECK_EQ(AGENT_MSG_PAIR_RESPONSE, response_header->message_type);
    CHECK_EQ(AGENT_PROTOCOL_OK,
             agent_protocol_decode_pair_response(view.data, view.length, &response));
    CHECK_EQ(AGENT_RESULT_ACCEPT, response.result);
    return true;
}

static bool test_rx_link_pair_response_done_association(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    agent_packet_header_t response_header;
    rx_link_send_done_event_t done;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size;

    CHECK(link_test_start_pair_response(&pair, &link, &response_header));
    size = link_test_make_pair_confirm(packet, sizeof(packet), 1u,
                                       pair.txn_link_session, 0xA0B0C0D0u);
    CHECK(size > 0u);
    /* R7 尚未发生时，即使调用方声称帧已解密，也不得提交 Bond。 */
    CHECK_EQ(RX_LINK_RX_REJECTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(!rx_pair_is_bonded(&pair));

    memset(&done, 0, sizeof(done));
    memcpy(done.dst_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    done.message_type = AGENT_MSG_PAIR_RESPONSE;
    done.sequence = response_header.sequence;
    done.success = true;
    done.ts_ms = s_loop_now;

    done.dst_mac[0] ^= 0x01u;
    rx_link_note_send_done(&link, &done);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    CHECK_EQ(1u, link.pair_response_done_mismatch);
    done.dst_mac[0] ^= 0x01u;
    done.sequence++;
    rx_link_note_send_done(&link, &done);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    CHECK_EQ(2u, link.pair_response_done_mismatch);
    done.sequence = response_header.sequence;
    done.message_type = AGENT_MSG_LINK_ACK;
    rx_link_note_send_done(&link, &done);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);

    /* 失败完成事件不能安装候选；同 sequence retry 后的成功事件才可以。 */
    done.message_type = AGENT_MSG_PAIR_RESPONSE;
    done.success = false;
    rx_link_note_send_done(&link, &done);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    CHECK(!link.pair_response_inflight);
    CHECK(link.pair_response_retry_pending);
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(1u, link.pair_response_retries);
    CHECK_EQ(2, s_link_pair_response_count);
    done.success = true;
    done.ts_ms = s_loop_now;
    rx_link_note_send_done(&link, &done);
    /* 方案 B：首个成功完成事件只开启明文响应窗口，peer 仍保持 PEER_PLAIN。 */
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    CHECK(!link.pair_response_tracking);
    CHECK(pair.plain_window_armed);
    CHECK(pair.candidate_install_pending);
    CHECK_EQ(done.ts_ms + RX_PAIR_CANDIDATE_MS,
             pair.candidate_rel_deadline_ms);
    CHECK_EQ(done.ts_ms + RX_PAIR_PLAIN_WINDOW_MS,
             pair.plain_window_deadline_ms);
    CHECK_EQ(2u, s_link_last_op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, s_link_last_ops[0]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PLAIN_PEER, s_link_last_ops[1]);
    /* 窗口内 pair_request 明文重发无需切 peer 即可回放，且不提前切候选。 */
    s_loop_now += 500u;
    size = link_test_make_pair_request(packet, sizeof(packet), 1u, 0xA0B0C0D0u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, false, packet, size, s_loop_now));
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    CHECK_EQ(3, s_link_pair_response_count);
    CHECK(!s_link_tx_encrypted);
    /* 回放成功回调只刷新相对候选窗口，不移动明文窗口终点。 */
    {
        rx_link_send_done_event_t replay_done = done;
        replay_done.sequence = link.pair_response_sequence;
        replay_done.ts_ms = s_loop_now;
        rx_link_note_send_done(&link, &replay_done);
        CHECK_EQ(done.ts_ms + RX_PAIR_CANDIDATE_MS + 500u,
                 pair.candidate_rel_deadline_ms);
        CHECK_EQ(done.ts_ms + RX_PAIR_PLAIN_WINDOW_MS,
                 pair.plain_window_deadline_ms);
    }
    /* 明文窗口未到期不得切候选。 */
    s_loop_now = done.ts_ms + RX_PAIR_PLAIN_WINDOW_MS - 1u;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    /* 窗口到期 → tick 回报 candidate_install_due，glue 切 PEER_CANDIDATE。 */
    s_loop_now++;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(RX_PAIR_PEER_CANDIDATE, pair.peer_state);
    CHECK(!pair.candidate_install_pending);
    CHECK_EQ(2u, s_link_last_op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, s_link_last_ops[0]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PEER, s_link_last_ops[1]);
    CHECK_EQ(done.ts_ms + RX_PAIR_CANDIDATE_MS + 500u,
             pair.candidate_rel_deadline_ms);
    rx_link_note_send_done(&link, &done); /* 重复事件不得再次执行 R7。 */
    CHECK_EQ(RX_PAIR_PEER_CANDIDATE, pair.peer_state);

    /* 候选态仍禁止 R9 明文回放；合法 confirm 才进入六步 J1 并提交。 */
    size = link_test_make_pair_request(packet, sizeof(packet), 1u, 0xA0B0C0D0u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_REJECTED,
             rx_link_handle_packet(&link, tx_mac, false, packet, size, s_loop_now));
    CHECK_EQ(3, s_link_pair_response_count);
    size = link_test_make_pair_confirm(packet, sizeof(packet), 1u,
                                       pair.txn_link_session, 0xA0B0C0D0u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, true, packet, size, s_loop_now));
    CHECK(rx_pair_is_bonded(&pair));
    CHECK(!pair.active.bond_verified);
    CHECK_EQ(RX_PAIR_PEER_ACTIVE, pair.peer_state);
    CHECK(!pair.candidate_abs_armed);
    CHECK(!pair.candidate_rel_armed);
    return true;
}

/* 已绑定换绑窗口：rebind_request 的加密 ACK 先发完，延迟后 RX peer 必须切到
 * PEER_PLAIN 才能接收同 MAC 明文 pair_request（POC-7 结论）；窗口关闭且无候选
 * 事务时必须恢复 active Bond 的加密 peer，旧 Bond 不得被清除。 */
static bool test_rx_link_rebind_window_plain_peer_and_restore(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    agent_rebind_request_payload_t rebind;
    uint8_t result = 0u;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0u;

    CHECK(link_test_init_active_pair(&pair));
    pair.peer_state = RX_PAIR_PEER_ACTIVE;
    link_test_attach(&link, &pair);
    memset(&rebind, 0, sizeof(rebind));
    rebind.reason = 0u;

    CHECK(rx_pair_handle_rebind_request(&pair, tx_mac, &rebind, &result));
    CHECK_EQ((uint8_t)AGENT_RESULT_ACCEPT, result);
    CHECK(rx_pair_window_is_open(&pair));
    CHECK(pair.window_plain_armed);
    CHECK_EQ(s_loop_now + RX_PAIR_WINDOW_PLAIN_ACK_DELAY_MS,
             pair.window_plain_deadline_ms);

    /* ACK 延迟期内不得提前切明文。 */
    s_loop_now += RX_PAIR_WINDOW_PLAIN_ACK_DELAY_MS - 1u;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(RX_PAIR_PEER_ACTIVE, pair.peer_state);
    CHECK_EQ(0u, s_link_last_op_count);
    /* 到期后切 PEER_PLAIN：DEL + ADD_PLAIN，active Bond 不变。 */
    s_loop_now++;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    CHECK(!pair.window_plain_armed);
    CHECK_EQ(2u, s_link_last_op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, s_link_last_ops[0]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PLAIN_PEER, s_link_last_ops[1]);
    CHECK(rx_pair_plain_peer_active(&pair));
    CHECK(rx_pair_is_bonded(&pair));
    CHECK_EQ(5u, rx_pair_bond_generation(&pair));
    CHECK(pair.active.valid);

    /* 窗口关闭且无候选事务：恢复 PEER_ACTIVE（DEL + ADD 加密 active LMK）。 */
    rx_pair_close_window(&pair);
    s_loop_now++;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(RX_PAIR_PEER_ACTIVE, pair.peer_state);
    CHECK(!rx_pair_plain_peer_active(&pair));
    CHECK_EQ(2u, s_link_last_op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, s_link_last_ops[0]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PEER, s_link_last_ops[1]);

    /* 再次开窗切明文后，首个明文 pair_request 必须可进入应用层并回明文响应。 */
    CHECK(rx_pair_handle_rebind_request(&pair, tx_mac, &rebind, &result));
    s_loop_now += RX_PAIR_WINDOW_PLAIN_ACK_DELAY_MS;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    size = link_test_make_pair_request(packet, sizeof(packet), 1u, 0x12345678u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, false, packet, size, s_loop_now));
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    CHECK(pair.pending_persisted);
    CHECK_EQ(1, s_link_pair_response_count);
    CHECK(!s_link_tx_encrypted);
    return true;
}

/* BONDED 是换钥完成后等待 bond_verified 的过渡态；R12 置位后必须回 IDLE，
 * 否则后续 REBIND 的 PEER_PLAIN 降级被 state!=IDLE 门禁挡住，TX 明文
 * pair_request 到不了应用层（POC-8 J2 回滚后重绑失败 ERR:13 的根因）。 */
static bool test_rx_bonded_verify_returns_idle_for_rebind(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    rx_link_t link;
    agent_rebind_request_payload_t rebind;
    uint8_t result = 0u;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0u;

    CHECK(link_test_init_active_pair(&pair));
    pair.state = RX_PAIR_STATE_BONDED;
    pair.peer_state = RX_PAIR_PEER_ACTIVE;
    link_test_attach(&link, &pair);

    CHECK(rx_pair_notify_link_verified(&pair, 5u));
    CHECK_EQ(RX_PAIR_STATE_IDLE, pair.state);
    CHECK(pair.active.bond_verified);
    CHECK_EQ((uint8_t)TX_BOND_ROLE_ACTIVE_VERIFIED, pair.active.role);

    memset(&rebind, 0, sizeof(rebind));
    rebind.reason = 0u;
    CHECK(rx_pair_handle_rebind_request(&pair, tx_mac, &rebind, &result));
    CHECK_EQ((uint8_t)AGENT_RESULT_ACCEPT, result);
    CHECK(pair.window_plain_armed);
    s_loop_now += RX_PAIR_WINDOW_PLAIN_ACK_DELAY_MS;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
    size = link_test_make_pair_request(packet, sizeof(packet), 1u, 0x87654321u);
    CHECK(size > 0u);
    CHECK_EQ(RX_LINK_RX_ACCEPTED,
             rx_link_handle_packet(&link, tx_mac, false, packet, size, s_loop_now));
    CHECK(pair.pending_persisted);
    CHECK_EQ(1, s_link_pair_response_count);
    CHECK_EQ(5u, rx_pair_bond_generation(&pair));
    return true;
}

static bool test_rx_link_pair_response_retry_exhaustion(void)
{
    rx_pair_t pair;
    rx_link_t link;
    agent_packet_header_t response_header;
    uint8_t first_packet[sizeof(s_link_pair_response_packet)];
    size_t first_size;

    CHECK(link_test_start_pair_response(&pair, &link, &response_header));
    memcpy(first_packet, s_link_pair_response_packet, s_link_pair_response_size);
    first_size = s_link_pair_response_size;

    /* 初次发送后连续三次 100 ms 超时：每次都必须逐字节重发同一响应。 */
    for (uint8_t retry = 1u; retry <= RX_PAIR_RESPONSE_MAX_RETRIES; ++retry) {
        s_loop_now = 1000u + (uint32_t)retry * RX_PAIR_RESPONSE_RETRY_MS;
        (void)rx_link_tick(&link, s_loop_now);
        CHECK_EQ(retry, link.pair_response_retries);
        CHECK_EQ((int)retry + 1, s_link_pair_response_count);
        CHECK_EQ(first_size, s_link_pair_response_size);
        CHECK_EQ(0, memcmp(first_packet, s_link_pair_response_packet, first_size));
        CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);
        CHECK(link.pair_response_tracking);
        CHECK(link.pair_response_inflight);
    }

    /* 第三次 retry 也没有成功回调：下一次到期才耗尽并执行统一清理。 */
    s_loop_now += RX_PAIR_RESPONSE_RETRY_MS;
    (void)rx_link_tick(&link, s_loop_now);
    CHECK(!link.pair_response_tracking);
    CHECK(!pair.pending.valid);
    CHECK(!pair.txn_valid);
    CHECK(!pair.candidate_cleanup_pending);
    CHECK_EQ(RX_PAIR_PEER_NONE, pair.peer_state);
    CHECK_EQ(6u, s_link_last_op_count);
    CHECK_EQ(RX_PAIR_OP_NVS_MARK_PENDING_DELETE, s_link_last_ops[0]);
    CHECK_EQ(RX_PAIR_OP_NVS_CLEAR_JOURNAL, s_link_last_ops[1]);
    CHECK_EQ(RX_PAIR_OP_NVS_RECYCLE_SLOT2, s_link_last_ops[3]);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_DEL_PEER, s_link_last_ops[5]);
    CHECK_EQ(4, s_link_pair_response_count);
    return true;
}

static bool test_rx_pair_candidate_relative_expiry_restores_active(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    agent_pair_request_payload_t request;
    agent_packet_header_t header;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0u;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0u;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};

    rx_test_pair_setup(&pair);
    rx_test_fill_record(&pair.active, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 3u, 0u);
    memcpy(pair.active.mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    rx_pair_bond_seal(&pair.active);
    pair.peer_state = RX_PAIR_PEER_ACTIVE;
    pair.state = RX_PAIR_STATE_BONDED;
    rx_pair_open_window(&pair, false);

    memset(&request, 0, sizeof(request));
    request.tx_nonce = 0xABCD1234u;
    memcpy(request.device_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 1u;
    header.payload_length = 16u;
    CHECK(rx_pair_handle_pair_request(&pair, tx_mac, &header, &request, packet,
                                      sizeof(packet), &size, ops, &op_count));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(3u, pair.pending.prev_gen);
    CHECK(rx_test_establish_candidate(&pair, s_rx_test_now));

    s_rx_test_now += RX_PAIR_CANDIDATE_MS - 1u;
    CHECK(!rx_pair_tick(&pair).candidate_cleanup_due);
    s_rx_test_now++;
    CHECK(rx_pair_tick(&pair).candidate_cleanup_due);
    CHECK(rx_pair_candidate_cleanup_ops(&pair, ops, &op_count));
    CHECK_EQ(7u, op_count);
    CHECK_EQ(RX_PAIR_OP_ESPNOW_ADD_PEER, ops[6]);
    CHECK(rx_pair_peer_target_for_op(&pair, RX_PAIR_OP_ESPNOW_DEL_PEER) ==
          &pair.pending);
    CHECK(rx_pair_peer_target_for_op(&pair, RX_PAIR_OP_ESPNOW_ADD_PEER) ==
          &pair.active);
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(pair.active.valid);
    CHECK_EQ(3u, pair.active.generation);
    CHECK(!pair.pending.valid);
    CHECK_EQ(RX_PAIR_PEER_ACTIVE, pair.peer_state);
    CHECK(!pair.candidate_abs_armed);
    CHECK(!pair.candidate_rel_armed);
    return true;
}

static bool test_rx_pair_candidate_absolute_expiry_blocks_reaccept(void)
{
    static const uint8_t tx_mac[AGENT_PROTOCOL_MAC_SIZE] = {0x84, 0xC7, 0xBB,
                                                            0x77, 0x9A, 0x54};
    rx_pair_t pair;
    agent_pair_request_payload_t request;
    agent_packet_header_t header;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0u;
    uint8_t packet[AGENT_PROTOCOL_HEADER_SIZE + 44u];
    size_t size = 0u;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};

    rx_test_pair_setup(&pair);
    memset(&request, 0, sizeof(request));
    request.tx_nonce = 0x1234ABCDu;
    memcpy(request.device_mac, tx_mac, AGENT_PROTOCOL_MAC_SIZE);
    request.protocol_version = (uint16_t)AGENT_PROTOCOL_VERSION;
    request.capability_bitmap = AGENT_CAP_PAIR_LMK_V1;
    memset(&header, 0, sizeof(header));
    header.version = (uint8_t)AGENT_PROTOCOL_VERSION;
    header.message_type = AGENT_MSG_PAIR_REQUEST;
    header.flags = AGENT_PROTOCOL_FLAG_RELIABLE | AGENT_PROTOCOL_FLAG_ACK_REQUEST;
    header.sequence = 1u;
    header.payload_length = 16u;
    CHECK(rx_pair_handle_pair_request(&pair, tx_mac, &header, &request, packet,
                                      sizeof(packet), &size, ops, &op_count));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK(pair.candidate_abs_armed);
    op_count = 0u;
    CHECK(rx_pair_prepare_plain_peer(&pair, ops, &op_count));
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(RX_PAIR_PEER_PLAIN, pair.peer_state);

    s_rx_test_now = pair.candidate_abs_deadline_ms - 1u;
    CHECK(!rx_pair_tick(&pair).candidate_cleanup_due);
    s_rx_test_now++;
    CHECK(rx_pair_tick(&pair).candidate_cleanup_due);
    /* 清理期仍保留 txn/resp_cache，但旧事务绝不能再次产出 ACCEPT。 */
    op_count = 99u;
    size = 99u;
    CHECK(!rx_pair_handle_pair_request(&pair, tx_mac, &header, &request, packet,
                                       sizeof(packet), &size, ops, &op_count));
    CHECK_EQ(0u, op_count);
    CHECK_EQ(0u, size);
    CHECK_EQ(AGENT_AIR_ERR_BOND_MISSING, pair.last_error);
    CHECK(rx_pair_candidate_cleanup_ops(&pair, ops, &op_count));
    CHECK_EQ(6u, op_count);
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(RX_PAIR_PEER_NONE, pair.peer_state);
    CHECK(!pair.pending.valid);
    return true;
}

static bool test_rx_pair_recovery_synchronizes_peer_state(void)
{
    rx_pair_t pair;
    rx_pair_bond_t active;
    rx_pair_op_t ops[RX_PAIR_MAX_OPS];
    size_t op_count = 0u;
    rx_pair_op_result_t ok = {true, RX_PAIR_OP_NONE, 0};

    rx_test_fill_record(&active, (uint8_t)TX_BOND_ROLE_ACTIVE_UNVERIFIED,
                        (uint8_t)TX_ERASE_KEEP, 5u, 0u);
    rx_test_reboot(&pair, &active, NULL, (uint8_t)TX_TXN_NONE, 0u, 0u, 0u);
    CHECK_EQ(TX_CRC_R_OK, rx_pair_recover(&pair));
    CHECK_EQ(14u, pair.recovery_row);
    CHECK_EQ(RX_PAIR_PEER_NONE, pair.peer_state);
    CHECK(rx_pair_recovery_ops(&pair, ops, &op_count));
    CHECK_EQ(2u, op_count);
    rx_pair_apply_ops_result(&pair, &ok);
    CHECK_EQ(RX_PAIR_PEER_ACTIVE, pair.peer_state);
    CHECK(!pair.candidate_abs_armed);
    CHECK(!pair.candidate_rel_armed);
    CHECK(!pair.candidate_cleanup_pending);
    return true;
}

/* 主屏下方状态区的可见区域与命中区一致；点击状态区只打开确认弹窗，START
 * 才产生一次 PAIR_OPEN，CANCEL 不得启动配对，配对页仍独占触摸并可取消。 */
static bool test_tx_ui_pair_button_geometry_and_action(void)
{
    static uint16_t framebuffer[TX_LCD_WIDTH * TX_LCD_HEIGHT];
    tx_touch_event_t event;

    memset(framebuffer, 0xA5, sizeof(framebuffer));
    memset(&event, 0, sizeof(event));
    CHECK_EQ(TX_UI_ACTION_NONE, tx_ui_take_action());
    CHECK_EQ(TX_UI_MODE_PC, tx_ui_get_mode());
    tx_ui_set_pair_status(TX_PAIR_STATE_IDLE, NULL, 0u);
    tx_ui_set_bond_status(false, 0u, false);
    tx_ui_request_redraw();
    CHECK(tx_ui_tick(framebuffer, NULL, 0u, false));

    /* 状态区范围 x=80..279、y=266..329：白色边框 + 面板底色（原 PAIR 按钮位置）。 */
    CHECK_EQ(0x1082, framebuffer[320 * TX_LCD_WIDTH + 90]);
    CHECK_EQ(0xFFFF, framebuffer[266 * TX_LCD_WIDTH + 80]);
    CHECK_EQ(0xFFFF, framebuffer[266 * TX_LCD_WIDTH + 279]);
    CHECK_EQ(0xFFFF, framebuffer[329 * TX_LCD_WIDTH + 180]);
    CHECK_EQ(0x0000, framebuffer[351 * TX_LCD_WIDTH + 349]);
    CHECK(tx_ui_touch_owns(80, 266));
    CHECK(tx_ui_touch_owns(279, 329));
    CHECK(!tx_ui_touch_owns(79, 298));
    CHECK(!tx_ui_touch_owns(280, 298));
    CHECK(!tx_ui_touch_owns(180, 265));
    CHECK(!tx_ui_touch_owns(180, 330));

    /* 旧小按钮右下角不再是配对入口。 */
    event.pressed = true;
    event.just_pressed = true;
    event.x = 300;
    event.y = 339;
    CHECK(!tx_ui_touch_owns(event.x, event.y));
    CHECK(!tx_ui_tick(framebuffer, &event, 1u, false));
    CHECK_EQ(TX_UI_ACTION_NONE, tx_ui_take_action());
    CHECK_EQ(TX_UI_MODE_PC, tx_ui_get_mode());

    /* 大按钮只打开弹窗，不得直接启动配对。 */
    event.x = 180;
    event.y = 298;
    CHECK(tx_ui_touch_owns(event.x, event.y));
    CHECK(tx_ui_tick(framebuffer, &event, 2u, false));
    CHECK_EQ(TX_UI_ACTION_NONE, tx_ui_take_action());
    CHECK(tx_ui_touch_owns(0, 0)); /* 弹窗独占触摸。 */
    CHECK_EQ(0x780F, framebuffer[195 * TX_LCD_WIDTH + 60]);
    CHECK_EQ(0x07E0, framebuffer[195 * TX_LCD_WIDTH + 200]);

    /* 弹窗空白不动作；CANCEL 回主页且不产生任何配对命令。 */
    event.x = 180;
    event.y = 170;
    CHECK(!tx_ui_tick(framebuffer, &event, 3u, false));
    CHECK_EQ(TX_UI_ACTION_NONE, tx_ui_take_action());
    event.x = 110;
    event.y = 225;
    CHECK(tx_ui_tick(framebuffer, &event, 4u, false));
    CHECK_EQ(TX_UI_ACTION_NONE, tx_ui_take_action());
    CHECK(!tx_ui_touch_owns(0, 0));

    /* 再次打开后按 START，才进入配对页且动作只取一次。 */
    event.x = 180;
    event.y = 298;
    CHECK(tx_ui_tick(framebuffer, &event, 5u, false));
    CHECK_EQ(TX_UI_ACTION_NONE, tx_ui_take_action());
    event.x = 250;
    event.y = 225;
    CHECK(tx_ui_tick(framebuffer, &event, 6u, false));
    CHECK_EQ(TX_UI_ACTION_PAIR_OPEN, tx_ui_take_action());
    CHECK_EQ(TX_UI_ACTION_NONE, tx_ui_take_action());
    CHECK(tx_ui_touch_owns(0, 0));

    tx_ui_set_pair_status(TX_PAIR_STATE_REBIND_REQUEST, NULL, 0u);
    CHECK(tx_ui_tick(framebuffer, NULL, 7u, false));
    event.x = TX_TOUCH_CANCEL_X;
    event.y = TX_TOUCH_CANCEL_Y;
    CHECK(tx_ui_tick(framebuffer, &event, 8u, false));
    CHECK_EQ(TX_UI_ACTION_PAIR_CANCEL, tx_ui_take_action());
    CHECK_EQ(TX_UI_ACTION_NONE, tx_ui_take_action());
    CHECK(!tx_ui_touch_owns(0, 0));

    /* 回滚分支：配对页在 ROLLBACK_RETRY 期间保持显示；状态机自动回到
     * IDLE（旧代恢复并重连）后必须自动退回主屏，不得停在无返回按钮的
     * PAIR/PAIR 页。 */
    event.x = 180;
    event.y = 298;
    CHECK(tx_ui_tick(framebuffer, &event, 70u, false));
    event.x = 250;
    event.y = 225;
    CHECK(tx_ui_tick(framebuffer, &event, 71u, false));
    CHECK_EQ(TX_UI_ACTION_PAIR_OPEN, tx_ui_take_action());
    tx_ui_set_pair_status(TX_PAIR_STATE_ROLLBACK_RETRY, NULL, 0u);
    CHECK(tx_ui_tick(framebuffer, NULL, 72u, false));
    CHECK(tx_ui_touch_owns(0, 0));
    tx_ui_set_bond_status(true, 2u, true);
    tx_ui_set_pair_status(TX_PAIR_STATE_IDLE, NULL, 0u);
    CHECK(tx_ui_tick(framebuffer, NULL, 73u, false));
    CHECK(!tx_ui_touch_owns(0, 0));
    CHECK_EQ(0x07E0, framebuffer[277 * TX_LCD_WIDTH + 127]);
    tx_ui_set_bond_status(false, 0u, false);

    /* 配对成功分支：VERIFIED 显示 OK 并停留片刻，随后自动退回主屏，
     * 主屏状态面板显示 PAIRED / ONLINE G3（不得停在配对结果页）。 */
    event.x = 180;
    event.y = 298;
    CHECK(tx_ui_tick(framebuffer, &event, 80u, false));
    event.x = 250;
    event.y = 225;
    CHECK(tx_ui_tick(framebuffer, &event, 81u, false));
    CHECK_EQ(TX_UI_ACTION_PAIR_OPEN, tx_ui_take_action());
    tx_ui_set_bond_status(true, 3u, true);
    tx_ui_set_pair_status(TX_PAIR_STATE_VERIFIED, NULL, 0u);
    CHECK(tx_ui_tick(framebuffer, NULL, 1000u, false));
    CHECK(tx_ui_touch_owns(0, 0)); /* 配对页仍显示 OK。 */
    /* 停留 1200 ms 内保持配对页。 */
    CHECK(!tx_ui_tick(framebuffer, NULL, 2199u, false));
    CHECK(tx_ui_touch_owns(0, 0));
    /* 到期自动回主屏并显示绿色 PAIRED / ONLINE G3。 */
    CHECK(tx_ui_tick(framebuffer, NULL, 2200u, false));
    CHECK(!tx_ui_touch_owns(0, 0));
    CHECK_EQ(0x07E0, framebuffer[277 * TX_LCD_WIDTH + 127]);
    tx_ui_set_bond_status(false, 0u, false);

    /* 状态区显示配对状态：已配对在线绿色 PAIRED + ONLINE G2。 */
    tx_ui_set_pair_status(TX_PAIR_STATE_IDLE, NULL, 0u);
    tx_ui_set_bond_status(true, 2u, true);
    CHECK(tx_ui_tick(framebuffer, NULL, 9u, false));
    /* 主行 PAIRED 居中：宽 6*18-3=105，x=127，y=276；P 第 1 行像素在 (127,277)。 */
    CHECK_EQ(0x07E0, framebuffer[277 * TX_LCD_WIDTH + 127]);
    /* 已配对离线改为黄色。 */
    tx_ui_set_bond_status(true, 2u, false);
    CHECK(tx_ui_tick(framebuffer, NULL, 10u, false));
    CHECK_EQ(0xFFE0, framebuffer[277 * TX_LCD_WIDTH + 127]);
    /* 配对失败显示红色 PAIR FAIL。 */
    tx_ui_set_pair_status(TX_PAIR_STATE_FAILED, NULL, 16u);
    CHECK(tx_ui_tick(framebuffer, NULL, 11u, false));
    CHECK_EQ(0xF800, framebuffer[277 * TX_LCD_WIDTH + 100]);
    tx_ui_set_pair_status(TX_PAIR_STATE_IDLE, NULL, 0u);
    tx_ui_set_bond_status(false, 0u, false);
    return true;
}

/* 配对请求在 J3 释放备份槽位前挂起：配对页必须保持打开并显示 WAIT，
 * 状态机仍为 IDLE 也不得自动关页；CANCEL 仍可用（状态为 IDLE 时同样
 * 必须允许用户放弃等待）。 */
static bool test_tx_ui_pair_deferred_pending_state(void)
{
    static uint16_t framebuffer[TX_LCD_WIDTH * TX_LCD_HEIGHT];
    tx_touch_event_t event;

    memset(framebuffer, 0xA5, sizeof(framebuffer));
    memset(&event, 0, sizeof(event));
    CHECK_EQ(TX_UI_ACTION_NONE, tx_ui_take_action());
    tx_ui_set_pair_status(TX_PAIR_STATE_IDLE, NULL, 0u);
    tx_ui_set_bond_status(true, 5u, true);
    tx_ui_show_pair_page();
    tx_ui_set_pair_pending(true);
    /* 状态仍为 IDLE：挂起期间不得自动回主屏。 */
    tx_ui_set_pair_status(TX_PAIR_STATE_IDLE, NULL, 0u);
    CHECK(tx_ui_tick(framebuffer, NULL, 100u, false));
    CHECK(tx_ui_touch_owns(0, 0));
    /* WAIT 文本居中显示在 y=142 附近，且 CANCEL 按钮可见（x=60..159,y=225..304）。 */
    CHECK_EQ(0x780F, framebuffer[240 * TX_LCD_WIDTH + 70]);

    /* 挂起期间点击 CANCEL：关闭配对页并产生 PAIR_CANCEL，弹窗不出现。 */
    event.pressed = true;
    event.just_pressed = true;
    event.x = TX_TOUCH_CANCEL_X;
    event.y = TX_TOUCH_CANCEL_Y;
    CHECK(tx_ui_tick(framebuffer, &event, 101u, false));
    CHECK_EQ(TX_UI_ACTION_PAIR_CANCEL, tx_ui_take_action());
    CHECK_EQ(TX_UI_ACTION_NONE, tx_ui_take_action());
    CHECK(!tx_ui_touch_owns(0, 0));
    tx_ui_set_pair_pending(false);

    /* 挂起清除后，普通 IDLE 自动关页行为保持不变。 */
    tx_ui_set_pair_status(TX_PAIR_STATE_IDLE, NULL, 0u);
    tx_ui_show_pair_page();
    tx_ui_set_pair_status(TX_PAIR_STATE_IDLE, NULL, 0u);
    CHECK(tx_ui_tick(framebuffer, NULL, 102u, false));
    CHECK(!tx_ui_touch_owns(0, 0));

    /* 9 s 保护窗内快速再次点击：pair 状态尚停在上一轮的 VERIFIED 时就挂起
     * 请求，配对页必须显示 WAIT 且不得被 OK 停留（1200 ms）计时自动关掉。 */
    tx_ui_set_pair_status(TX_PAIR_STATE_VERIFIED, NULL, 0u);
    tx_ui_show_pair_page();
    CHECK(tx_ui_tick(framebuffer, NULL, 1100u, false));
    tx_ui_set_pair_pending(true);
    CHECK(tx_ui_tick(framebuffer, NULL, 1101u, false));
    (void)tx_ui_tick(framebuffer, NULL, 4000u, false);
    CHECK(tx_ui_touch_owns(0, 0));
    tx_ui_set_pair_pending(false);
    tx_ui_set_pair_status(TX_PAIR_STATE_IDLE, NULL, 0u);
    CHECK(tx_ui_tick(framebuffer, NULL, 4001u, false));
    tx_ui_set_bond_status(false, 0u, false);
    return true;
}

typedef bool (*test_function_t)(void);

typedef struct {
    const char *name;
    test_function_t function;
} test_case_t;

int main(void)
{
    static const test_case_t tests[] = {
        {"protocol_roundtrip", test_protocol_roundtrip},
        {"protocol_mouse_and_ptt", test_protocol_mouse_and_ptt},
        {"protocol_rejects_malformed_packets", test_protocol_rejects_malformed_packets},
        {"protocol_random_and_oversize_inputs", test_protocol_random_and_oversize_inputs},
        {"protocol_flags_and_reserved_epoch", test_protocol_flags_and_reserved_epoch},
        {"protocol_length_table_all_commands", test_protocol_length_table_all_commands},
        {"protocol_ack_codec", test_protocol_ack_codec},
        {"protocol_ack_header_redundancy", test_protocol_ack_header_redundancy},
        {"protocol_ack_flag_rules", test_protocol_ack_flag_rules},
        {"protocol_link_codec", test_protocol_link_codec},
        {"protocol_pairing_codec", test_protocol_pairing_codec},
        {"protocol_rebind_and_set_target_app_codec", test_protocol_rebind_and_set_target_app_codec},
        {"protocol_heartbeat_codec", test_protocol_heartbeat_codec},
        {"protocol_status_codec", test_protocol_status_codec},
        {"protocol_audio_codec", test_protocol_audio_codec},
        {"protocol_ptt_and_mouse_click_codec", test_protocol_ptt_and_mouse_click_codec},
        {"protocol_capability_bitmap_reserved_bits", test_protocol_capability_bitmap_reserved_bits},
        {"protocol_ota_begin_codec", test_protocol_ota_begin_codec},
        {"protocol_ota_chunk_codec", test_protocol_ota_chunk_codec},
        {"protocol_ota_manifest_chunk_codec", test_protocol_ota_manifest_chunk_codec},
        {"protocol_ota_ack_end_abort_codec", test_protocol_ota_ack_end_abort_codec},
        {"protocol_ota_status_codec", test_protocol_ota_status_codec},
        {"protocol_ota_status_dual_form", test_protocol_ota_status_dual_form},
        {"protocol_ota_channel_codec", test_protocol_ota_channel_codec},
        {"protocol_fuzz_all_commands", test_protocol_fuzz_all_commands},
        {"air_error_code_mapping", test_air_error_code_mapping},
        {"result_duplicate_reserved_rejected", test_result_duplicate_reserved_rejected},
        {"boot_single_click_and_debounce", test_boot_single_click_and_debounce},
        {"boot_double_click_boundaries", test_boot_double_click_boundaries},
        {"boot_long_press_boundaries", test_boot_long_press_boundaries},
        {"boot_second_long_cancels_pending_click", test_boot_second_long_cancels_pending_click},
        {"rx_air_epoch_and_out_of_order_control", test_rx_air_epoch_and_out_of_order_control},
        {"rx_scroll_dedup_and_safety_resume", test_rx_scroll_dedup_and_safety_resume},
        {"rx_ptt_stream_and_dedup", test_rx_ptt_stream_and_dedup},
        {"rx_session_reset_and_simple_dedup", test_rx_session_reset_and_simple_dedup},
        {"rx_reliable_window_eviction", test_rx_reliable_window_eviction},
        {"rx_reliable_sequence_wraparound", test_rx_reliable_sequence_wraparound},
        {"rx_old_ptt_cannot_revive", test_rx_old_ptt_cannot_revive},
        {"rx_state_setters_force_stop", test_rx_state_setters_force_stop},
        {"usb_uac1_hid_descriptors", test_usb_uac1_hid_descriptors},
        {"hid_keyboard_policy_and_force_stop", test_hid_keyboard_policy_and_force_stop},
        {"hid_trae_shortcut_platforms", test_hid_trae_shortcut_platforms},
        {"hid_mouse_split_click_and_scroll", test_hid_mouse_split_click_and_scroll},
        {"tx_touch_zone_partition", test_tx_touch_zone_partition},
        {"tx_touch_theta_accuracy", test_tx_touch_theta_accuracy},
        {"tx_touch_counts_residual", test_tx_touch_counts_residual},
        {"tx_audio_mix_and_payload", test_tx_audio_mix_and_payload},
        {"tx_rollback_parameters", test_tx_rollback_parameters},
        {"tx_bond_stable_states", test_tx_bond_stable_states},
        {"tx_bond_purge_gating", test_tx_bond_purge_gating},
        {"tx_bond_rollback_dispatch", test_tx_bond_rollback_dispatch},
        {"tx_bond_j3_j4_pointer_invariants", test_tx_bond_j3_j4_pointer_invariants},
        {"tx_bond_txn_j3_full_flow", test_tx_bond_txn_j3_full_flow},
        {"tx_bond_txn_j2_full_flow", test_tx_bond_txn_j2_full_flow},
        {"tx_bond_txn_j4_full_flow", test_tx_bond_txn_j4_full_flow},
        {"tx_bond_resume_pointer_normalization",
         test_tx_bond_resume_pointer_normalization},
        {"tx_pair_rollback_j2_runtime", test_tx_pair_rollback_j2_runtime},
        {"tx_pair_rollback_j4_runtime", test_tx_pair_rollback_j4_runtime},
        {"tx_pair_idle_link_ack_verifies", test_tx_pair_idle_link_ack_verifies},
        {"tx_power_locks_and_timers", test_tx_power_locks_and_timers},
        {"tx_link_sleep_clear", test_tx_link_sleep_clear},
        {"rx_pair_pending_persisted_before_accept",
         test_rx_pair_pending_persisted_before_accept},
        {"rx_pair_persist_failure_drops_candidate",
         test_rx_pair_persist_failure_drops_candidate},
        {"rx_pair_resp_lifecycle", test_rx_pair_resp_lifecycle},
        {"rx_pair_safe_recovery_authorization",
         test_rx_pair_safe_recovery_authorization},
        {"tx_bond_crc_r0_journal_discard", test_tx_bond_crc_r0_journal_discard},
        {"tx_bond_crc_r1_record_gate", test_tx_bond_crc_r1_record_gate},
        {"tx_bond_crc_r2_j3_resume", test_tx_bond_crc_r2_j3_resume},
        {"tx_bond_crc_r2_j2_resume", test_tx_bond_crc_r2_j2_resume},
        {"tx_bond_crc_r2_conflict", test_tx_bond_crc_r2_conflict},
        {"tx_bond_crc_r2_ambiguous", test_tx_bond_crc_r2_ambiguous},
        {"tx_bond_crc_r2_unknown_combination", test_tx_bond_crc_r2_unknown_combination},
        {"tx_bond_safe_recovery_not_auto_cleared",
         test_tx_bond_safe_recovery_not_auto_cleared},
        {"loopback_pairing_handshake", test_loopback_pairing_handshake},
        {"tx_link_retry_and_channel_switch", test_tx_link_retry_and_channel_switch},
        {"tx_link_bonded_restart_generation", test_tx_link_bonded_restart_generation},
        {"tx_link_set_target_app_wire", test_tx_link_set_target_app_wire},
        {"tx_link_heartbeat_status_input_gates",
         test_tx_link_heartbeat_status_input_gates},
        {"tx_link_rx_clock_race_and_status_keepalive",
         test_tx_link_rx_clock_race_and_status_keepalive},
        {"tx_link_reconnect_new_session", test_tx_link_reconnect_new_session},
        {"tx_single_candidate_auto_pairs", test_tx_single_candidate_auto_pairs},
        {"tx_multiple_candidates_require_confirmation",
         test_tx_multiple_candidates_require_confirmation},
        {"tx_rebind_authorization_and_plaintext_peer",
         test_tx_rebind_authorization_and_plaintext_peer},
        {"tx_rebind_online_ack_matching", test_tx_rebind_online_ack_matching},
        {"tx_failed_state_old_link_ack_recovers_verified",
         test_tx_failed_state_old_link_ack_recovers_verified},
        {"tx_precommit_pending_recovery_converges",
         test_tx_precommit_pending_recovery_converges},
        {"tx_precommit_cleanup_failure_stays_safe",
         test_tx_precommit_cleanup_failure_stays_safe},
        {"tx_precommit_peer_restart_rebuilds_active",
         test_tx_precommit_peer_restart_rebuilds_active},
        {"tx_bond_discard_pending_guards", test_tx_bond_discard_pending_guards},
        {"tx_precommit_request_failures_restore_active",
         test_tx_precommit_request_failures_restore_active},
        {"loopback_response_ack_mismatch_rejected",
         test_loopback_response_ack_mismatch_rejected},
        {"rx_pair_recover_j0_response_not_sent",
         test_rx_pair_recover_j0_response_not_sent},
        {"rx_pair_recover_resp_session_restored",
         test_rx_pair_recover_resp_session_restored},
        {"rx_pair_recover_resp_crc_mismatch",
         test_rx_pair_recover_resp_crc_mismatch},
        {"rx_pair_recover_journal_crc_broken",
         test_rx_pair_recover_journal_crc_broken},
        {"rx_pair_journal_step_monotonic", test_rx_pair_journal_step_monotonic},
        {"bond_journal_crc_sealing", test_bond_journal_crc_sealing},
        {"rx_pair_recover_row1_slot2_damaged",
         test_rx_pair_recover_row1_slot2_damaged},
        {"rx_pair_recover_row2_active_damaged",
         test_rx_pair_recover_row2_active_damaged},
        {"rx_pair_recover_rows4_5_j0_roll_forward",
         test_rx_pair_recover_rows4_5_j0_roll_forward},
        {"rx_pair_recover_rows6_7_j1_roll_forward",
         test_rx_pair_recover_rows6_7_j1_roll_forward},
        {"rx_pair_recover_row5_evidence_conflict",
         test_rx_pair_recover_row5_evidence_conflict},
        {"rx_pair_recover_row8_j2_roll_forward",
         test_rx_pair_recover_row8_j2_roll_forward},
        {"rx_pair_recover_row9_j3_roll_forward",
         test_rx_pair_recover_row9_j3_roll_forward},
        {"rx_pair_recover_row10_j4_roll_forward",
         test_rx_pair_recover_row10_j4_roll_forward},
        {"rx_pair_recover_row11_delete_pending",
         test_rx_pair_recover_row11_delete_pending},
        {"rx_pair_recover_rows12_13_pending_residual",
         test_rx_pair_recover_rows12_13_pending_residual},
        {"rx_pair_recover_row14_stable_states",
         test_rx_pair_recover_row14_stable_states},
        {"rx_pair_recover_row15_erased_residual",
         test_rx_pair_recover_row15_erased_residual},
        {"rx_pair_peer_target_per_row", test_rx_pair_peer_target_per_row},
        {"rx_pair_verify_timer_discards_active",
         test_rx_pair_verify_timer_discards_active},
        {"rx_pair_verify_timer_rolls_back_to_backup",
         test_rx_pair_verify_timer_rolls_back_to_backup},
        {"rx_pair_active_role_flush_retry", test_rx_pair_active_role_flush_retry},
        {"rx_pair_active_role_survives_reboot",
         test_rx_pair_active_role_survives_reboot},
        {"rx_pair_purge_gating_and_plan", test_rx_pair_purge_gating_and_plan},
        {"rx_pair_key_switch_journal_flushed_to_disk",
         test_rx_pair_key_switch_journal_flushed_to_disk},
        {"rx_pair_abandoned_txn_journal_flush",
         test_rx_pair_abandoned_txn_journal_flush},
        {"rx_pair_recovery_apply_failure_safe_recovery",
         test_rx_pair_recovery_apply_failure_safe_recovery},
        {"rx_pair_recover_row1_then_p1_converges",
         test_rx_pair_recover_row1_then_p1_converges},
        {"rx_pair_recover_roll_forward_converges_across_reboots",
         test_rx_pair_recover_roll_forward_converges_across_reboots},
        {"tx_audio_ptt_start_gating", test_tx_audio_ptt_start_gating},
        {"tx_audio_watchdog_ignores_future_frame_timestamp",
         test_tx_audio_watchdog_ignores_future_frame_timestamp},
        {"tx_audio_tick_catches_up_two_frames_per_10ms",
         test_tx_audio_tick_catches_up_two_frames_per_10ms},
        {"rx_link_pair_advertise_schedule", test_rx_link_pair_advertise_schedule},
        {"rx_link_pvl_j0_commit", test_rx_link_pvl_j0_commit},
        {"rx_link_sgl_new_nonce", test_rx_link_sgl_new_nonce},
        {"rx_link_sgl_same_nonce_replay", test_rx_link_sgl_same_nonce_replay},
        {"rx_link_sgl_nonce_isolation", test_rx_link_sgl_nonce_isolation},
        {"rx_link_response_cache_ttl", test_rx_link_response_cache_ttl},
        {"rx_link_rebind_session_dedup", test_rx_link_rebind_session_dedup},
        {"rx_link_sgl_same_nonce_new_session", test_rx_link_sgl_same_nonce_new_session},
        {"rx_link_sgl_new_nonce_no_session", test_rx_link_sgl_new_nonce_no_session},
        {"rx_link_recover_j0_s5b_replay", test_rx_link_recover_j0_s5b_replay},
        {"rx_link_recover_j0_s7_no_replay", test_rx_link_recover_j0_s7_no_replay},
        {"rx_link_status_and_ack_wire_format", test_rx_link_status_and_ack_wire_format},
        {"rx_link_target_app_enables_workbuddy_ptt_shortcut",
         test_rx_link_target_app_enables_workbuddy_ptt_shortcut},
        {"rx_link_usb_ready_dip_releases_ptt_alt",
         test_rx_link_usb_ready_dip_releases_ptt_alt},
        {"rx_link_r12_requires_valid_heartbeat",
         test_rx_link_r12_requires_valid_heartbeat},
        {"rx_link_r12_role_flush_precedes_journal",
         test_rx_link_r12_role_flush_precedes_journal},
        {"rx_link_heartbeat_schedule", test_rx_link_heartbeat_schedule},
        {"rx_link_j4_invalidates_bond_session", test_rx_link_j4_invalidates_bond_session},
        {"rx_link_verify_timeout_rolls_back_to_backup",
         test_rx_link_verify_timeout_rolls_back_to_backup},
        {"rx_link_status_failure_throttle", test_rx_link_status_failure_throttle},
        {"rx_link_loss_latch_and_recovery", test_rx_link_loss_latch_and_recovery},
        {"rx_link_note_send_done_serialized", test_rx_link_note_send_done_serialized},
        {"rx_link_pair_response_done_association",
         test_rx_link_pair_response_done_association},
        {"rx_link_rebind_window_plain_peer_and_restore",
         test_rx_link_rebind_window_plain_peer_and_restore},
        {"rx_bonded_verify_returns_idle_for_rebind",
         test_rx_bonded_verify_returns_idle_for_rebind},
        {"rx_rebind_window_plain_after_commit",
         test_rx_rebind_window_plain_after_commit},
        {"rx_link_pair_response_retry_exhaustion",
         test_rx_link_pair_response_retry_exhaustion},
        {"rx_pair_candidate_relative_expiry_restores_active",
         test_rx_pair_candidate_relative_expiry_restores_active},
        {"rx_pair_candidate_absolute_expiry_blocks_reaccept",
         test_rx_pair_candidate_absolute_expiry_blocks_reaccept},
        {"rx_pair_recovery_synchronizes_peer_state",
         test_rx_pair_recovery_synchronizes_peer_state},
        {"tx_ui_pair_button_geometry_and_action",
         test_tx_ui_pair_button_geometry_and_action},
        {"tx_ui_pair_deferred_pending_state",
        test_tx_ui_pair_deferred_pending_state},
    };
    size_t i;
    int passed = 0;

    for (i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
        if (!tests[i].function()) {
            printf("TEST FAILED: %s\n", tests[i].name);
            return 1;
        }
        printf("PASS: %s\n", tests[i].name);
        ++passed;
    }
    printf("%d/%zu tests passed\n", passed, sizeof(tests) / sizeof(tests[0]));
    return 0;
}
