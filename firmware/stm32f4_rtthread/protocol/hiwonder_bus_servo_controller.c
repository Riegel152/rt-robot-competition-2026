#include "hiwonder_bus_servo_controller.h"

#include <stdio.h>
#include <string.h>

static int validate_id_list(const uint8_t *ids, size_t id_count)
{
    size_t i;

    if (ids == NULL || id_count == 0 || id_count > HIWONDER_BUS_SERVO_MAX_SAFE_READ_IDS) {
        return -1;
    }

    for (i = 0; i < id_count; i++) {
        if (ids[i] == 0 || ids[i] > 253) {
            return -1;
        }
    }

    return 0;
}

static int validate_move_list(const hiwonder_bus_servo_move_t *moves, size_t move_count)
{
    size_t i;

    if (moves == NULL || move_count == 0 || move_count > HIWONDER_BUS_SERVO_MAX_SAFE_MOVE_IDS) {
        return -1;
    }

    for (i = 0; i < move_count; i++) {
        if (moves[i].id == 0 || moves[i].id > 253 ||
            moves[i].position > HIWONDER_BUS_SERVO_POSITION_MAX) {
            return -1;
        }
    }

    return 0;
}

static int build_header(uint8_t *buf, size_t len, uint8_t length, uint8_t cmd)
{
    if (buf == NULL || len < 4) {
        return -1;
    }

    buf[0] = HIWONDER_BUS_SERVO_FRAME_HEADER;
    buf[1] = HIWONDER_BUS_SERVO_FRAME_HEADER;
    buf[2] = length;
    buf[3] = cmd;
    return 4;
}

int hiwonder_bus_servo_build_battery_voltage_read(uint8_t *buf, size_t len)
{
    return build_header(buf, len, 0x02u, HIWONDER_BUS_SERVO_CMD_GET_BATTERY_VOLTAGE);
}

int hiwonder_bus_servo_parse_battery_voltage(
    const uint8_t *frame,
    size_t len,
    uint16_t *millivolts)
{
    if (frame == NULL || millivolts == NULL || len < 6) {
        return -1;
    }
    if (frame[0] != HIWONDER_BUS_SERVO_FRAME_HEADER ||
        frame[1] != HIWONDER_BUS_SERVO_FRAME_HEADER ||
        frame[2] != 0x04u ||
        frame[3] != HIWONDER_BUS_SERVO_CMD_GET_BATTERY_VOLTAGE) {
        return -1;
    }

    *millivolts = (uint16_t)(frame[4] | ((uint16_t)frame[5] << 8));
    return 0;
}

int hiwonder_bus_servo_build_multi_unload(
    uint8_t *buf,
    size_t len,
    const uint8_t *ids,
    size_t id_count)
{
    size_t i;
    size_t frame_len;

    if (validate_id_list(ids, id_count) != 0) {
        return -1;
    }

    frame_len = 5 + id_count;
    if (buf == NULL || len < frame_len) {
        return -1;
    }

    build_header(
        buf,
        len,
        (uint8_t)(id_count + 3),
        HIWONDER_BUS_SERVO_CMD_MULT_SERVO_UNLOAD);
    buf[4] = (uint8_t)id_count;
    for (i = 0; i < id_count; i++) {
        buf[5 + i] = ids[i];
    }

    return (int)frame_len;
}

int hiwonder_bus_servo_build_multi_pos_read(
    uint8_t *buf,
    size_t len,
    const uint8_t *ids,
    size_t id_count)
{
    size_t i;
    size_t frame_len;

    if (validate_id_list(ids, id_count) != 0) {
        return -1;
    }

    frame_len = 5 + id_count;
    if (buf == NULL || len < frame_len) {
        return -1;
    }

    build_header(
        buf,
        len,
        (uint8_t)(id_count + 3),
        HIWONDER_BUS_SERVO_CMD_MULT_SERVO_POS_READ);
    buf[4] = (uint8_t)id_count;
    for (i = 0; i < id_count; i++) {
        buf[5 + i] = ids[i];
    }

    return (int)frame_len;
}

int hiwonder_bus_servo_build_multi_move(
    uint8_t *buf,
    size_t len,
    const hiwonder_bus_servo_move_t *moves,
    size_t move_count,
    uint16_t time_ms)
{
    size_t i;
    size_t frame_len;

    if (validate_move_list(moves, move_count) != 0) {
        return -1;
    }

    frame_len = 7 + (move_count * 3u);
    if (buf == NULL || len < frame_len) {
        return -1;
    }

    build_header(
        buf,
        len,
        (uint8_t)(move_count * 3u + 5u),
        HIWONDER_BUS_SERVO_CMD_MULT_SERVO_MOVE);
    buf[4] = (uint8_t)move_count;
    buf[5] = (uint8_t)(time_ms & 0xFFu);
    buf[6] = (uint8_t)((time_ms >> 8) & 0xFFu);

    for (i = 0; i < move_count; i++) {
        size_t base = 7 + (i * 3u);
        buf[base] = moves[i].id;
        buf[base + 1] = (uint8_t)(moves[i].position & 0xFFu);
        buf[base + 2] = (uint8_t)((moves[i].position >> 8) & 0xFFu);
    }

    return (int)frame_len;
}

int hiwonder_bus_servo_parse_multi_pos_read(
    const uint8_t *frame,
    size_t len,
    hiwonder_bus_servo_position_t *out,
    size_t out_capacity,
    size_t *out_count)
{
    uint8_t count;
    size_t expected_len;
    size_t i;

    if (frame == NULL || out == NULL || out_count == NULL || len < 5) {
        return -1;
    }
    if (frame[0] != HIWONDER_BUS_SERVO_FRAME_HEADER ||
        frame[1] != HIWONDER_BUS_SERVO_FRAME_HEADER ||
        frame[3] != HIWONDER_BUS_SERVO_CMD_MULT_SERVO_POS_READ) {
        return -1;
    }

    count = frame[4];
    if (count == 0 || count > HIWONDER_BUS_SERVO_MAX_SAFE_READ_IDS ||
        out_capacity < count) {
        return -1;
    }

    expected_len = (size_t)5 + ((size_t)count * 3u);
    if (frame[2] != (uint8_t)(count * 3u + 3u) || len < expected_len) {
        return -1;
    }

    for (i = 0; i < count; i++) {
        size_t base = 5 + (i * 3u);
        out[i].id = frame[base];
        out[i].position = (uint16_t)(frame[base + 1] | ((uint16_t)frame[base + 2] << 8));
    }

    *out_count = count;
    return 0;
}

#ifdef HIWONDER_BUS_SERVO_CONTROLLER_TEST
static int bytes_equal(const uint8_t *a, const uint8_t *b, size_t len)
{
    return memcmp(a, b, len) == 0;
}

int main(void)
{
    uint8_t buf[64];
    uint8_t ids[6] = {1, 2, 3, 4, 5, 6};
    uint8_t expected_voltage_query[] = {0x55, 0x55, 0x02, 0x0F};
    uint8_t expected_unload[] = {0x55, 0x55, 0x09, 0x14, 0x06, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
    uint8_t expected_read[] = {0x55, 0x55, 0x09, 0x15, 0x06, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
    uint8_t expected_move[] = {0x55, 0x55, 0x08, 0x03, 0x01, 0xBC, 0x02, 0x01, 0xF4, 0x01};
    uint8_t voltage_reply[] = {0x55, 0x55, 0x04, 0x0F, 0x4C, 0x1D};
    uint8_t pos_reply[] = {
        0x55, 0x55, 0x15, 0x15, 0x06,
        0x01, 0xF4, 0x01,
        0x02, 0xF4, 0x01,
        0x03, 0xF4, 0x01,
        0x04, 0xF4, 0x01,
        0x05, 0xF4, 0x01,
        0x06, 0xF4, 0x01};
    hiwonder_bus_servo_position_t positions[6];
    hiwonder_bus_servo_move_t move;
    size_t count = 0;
    uint16_t voltage = 0;
    int len;
    size_t i;

    len = hiwonder_bus_servo_build_battery_voltage_read(buf, sizeof(buf));
    if (len != 4 || !bytes_equal(buf, expected_voltage_query, sizeof(expected_voltage_query))) {
        puts("VOLTAGE_QUERY_FAIL");
        return 2;
    }

    if (hiwonder_bus_servo_parse_battery_voltage(voltage_reply, sizeof(voltage_reply), &voltage) != 0 ||
        voltage != 7500u) {
        puts("VOLTAGE_PARSE_FAIL");
        return 3;
    }

    len = hiwonder_bus_servo_build_multi_unload(buf, sizeof(buf), ids, 6);
    if (len != (int)sizeof(expected_unload) || !bytes_equal(buf, expected_unload, sizeof(expected_unload))) {
        puts("UNLOAD_BUILD_FAIL");
        return 4;
    }

    len = hiwonder_bus_servo_build_multi_pos_read(buf, sizeof(buf), ids, 6);
    if (len != (int)sizeof(expected_read) || !bytes_equal(buf, expected_read, sizeof(expected_read))) {
        puts("POS_READ_BUILD_FAIL");
        return 5;
    }

    if (hiwonder_bus_servo_parse_multi_pos_read(
            pos_reply,
            sizeof(pos_reply),
            positions,
            6,
            &count) != 0 ||
        count != 6) {
        puts("POS_READ_PARSE_FAIL");
        return 6;
    }

    for (i = 0; i < count; i++) {
        if (positions[i].id != (uint8_t)(i + 1) || positions[i].position != 500u) {
            puts("POS_READ_VALUE_FAIL");
            return 7;
        }
    }

    move.id = 1u;
    move.position = 500u;
    len = hiwonder_bus_servo_build_multi_move(buf, sizeof(buf), &move, 1, 700u);
    if (len != (int)sizeof(expected_move) || !bytes_equal(buf, expected_move, sizeof(expected_move))) {
        puts("MOVE_BUILD_FAIL");
        return 8;
    }

    move.position = HIWONDER_BUS_SERVO_POSITION_MAX + 1u;
    if (hiwonder_bus_servo_build_multi_move(buf, sizeof(buf), &move, 1, 700u) >= 0) {
        puts("MOVE_RANGE_FAIL");
        return 9;
    }

    puts("HIWONDER_BUS_SERVO_CONTROLLER_C_OK");
    return 0;
}
#endif
