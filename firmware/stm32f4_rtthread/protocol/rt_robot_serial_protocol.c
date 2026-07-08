#include "rt_robot_serial_protocol.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *find_key_value(const char *line, const char *key)
{
    const char *pos = strstr(line, key);
    if (pos == NULL) {
        return NULL;
    }

    pos = strchr(pos, ':');
    if (pos == NULL) {
        return NULL;
    }

    pos++;
    while (*pos != '\0' && isspace((unsigned char)*pos)) {
        pos++;
    }
    return pos;
}

static int json_has_type(const char *line, const char *expected_type)
{
    const char *pos = find_key_value(line, "\"type\"");
    size_t len = strlen(expected_type);

    if (pos == NULL || *pos != '"') {
        return 0;
    }
    pos++;

    return strncmp(pos, expected_type, len) == 0 && pos[len] == '"';
}

static int parse_float_key(const char *line, const char *key, float *out)
{
    char *end = NULL;
    const char *pos = find_key_value(line, key);
    double value;

    if (pos == NULL) {
        return -1;
    }

    value = strtod(pos, &end);
    if (end == pos) {
        return -1;
    }

    *out = (float)value;
    return 0;
}

static int parse_u32_key(const char *line, const char *key, uint32_t *out)
{
    char *end = NULL;
    const char *pos = find_key_value(line, key);
    unsigned long value;

    if (pos == NULL) {
        return -1;
    }

    value = strtoul(pos, &end, 10);
    if (end == pos) {
        return -1;
    }

    *out = (uint32_t)value;
    return 0;
}

static int parse_bool_key(const char *line, const char *key, bool *out)
{
    const char *pos = find_key_value(line, key);

    if (pos == NULL) {
        return -1;
    }

    if (strncmp(pos, "true", 4) == 0 || *pos == '1') {
        *out = true;
        return 0;
    }
    if (strncmp(pos, "false", 5) == 0 || *pos == '0') {
        *out = false;
        return 0;
    }

    return -1;
}

int rt_robot_parse_cmd_vel_json(const char *line, rt_robot_cmd_vel_t *out)
{
    rt_robot_cmd_vel_t parsed;

    if (line == NULL || out == NULL) {
        return -1;
    }
    if (!json_has_type(line, "cmd_vel")) {
        return -1;
    }

    memset(&parsed, 0, sizeof(parsed));

    if (parse_u32_key(line, "\"seq\"", &parsed.seq) != 0 ||
        parse_float_key(line, "\"vx\"", &parsed.vx) != 0 ||
        parse_float_key(line, "\"vy\"", &parsed.vy) != 0 ||
        parse_float_key(line, "\"wz\"", &parsed.wz) != 0 ||
        parse_bool_key(line, "\"enable\"", &parsed.enable) != 0) {
        return -1;
    }

    *out = parsed;
    return 0;
}

int rt_robot_parse_gait_test_json(const char *line, rt_robot_gait_test_t *out)
{
    rt_robot_gait_test_t parsed;
    uint32_t servo_id = 0;

    if (line == NULL || out == NULL) {
        return -1;
    }
    if (!json_has_type(line, "gait_test")) {
        return -1;
    }

    memset(&parsed, 0, sizeof(parsed));

    if (parse_u32_key(line, "\"servo_id\"", &servo_id) != 0 ||
        parse_bool_key(line, "\"enable\"", &parsed.enable) != 0) {
        return -1;
    }
    if (servo_id == 0 || servo_id > 253) {
        return -1;
    }

    if (parse_u32_key(line, "\"seq\"", &parsed.seq) != 0) {
        parsed.seq = 0;
    }
    parsed.servo_id = (uint8_t)servo_id;
    *out = parsed;
    return 0;
}

int rt_robot_format_base_state_json(char *buf, size_t len, const rt_robot_base_state_t *state)
{
    int written;

    if (buf == NULL || len == 0 || state == NULL) {
        return -1;
    }

    written = snprintf(
        buf,
        len,
        "{\"type\":\"base_state\",\"seq\":%lu,\"x\":%.4f,\"y\":%.4f,\"yaw\":%.4f,"
        "\"vx\":%.4f,\"vy\":%.4f,\"wz\":%.4f,\"battery\":%.2f,\"estop\":%s}\n",
        (unsigned long)state->seq,
        (double)state->x,
        (double)state->y,
        (double)state->yaw,
        (double)state->vx,
        (double)state->vy,
        (double)state->wz,
        (double)state->battery,
        state->estop ? "true" : "false");

    if (written < 0 || (size_t)written >= len) {
        return -1;
    }

    return written;
}

#ifdef RT_ROBOT_SERIAL_PROTOCOL_TEST
int main(void)
{
    const char *line = "{\"type\":\"cmd_vel\",\"seq\":5,\"vx\":0.11,\"vy\":-0.02,\"wz\":0.22,\"enable\":true}";
    const char *gait_line = "{\"type\":\"gait_test\",\"seq\":7,\"servo_id\":1,\"enable\":true}";
    rt_robot_cmd_vel_t cmd;
    rt_robot_gait_test_t gait_test;
    rt_robot_base_state_t state;
    char buf[256];

    if (rt_robot_parse_cmd_vel_json(line, &cmd) != 0) {
        puts("PARSE_FAIL");
        return 2;
    }

    if (cmd.seq != 5 || cmd.enable != true ||
        cmd.vx < 0.109f || cmd.vx > 0.111f ||
        cmd.vy < -0.021f || cmd.vy > -0.019f ||
        cmd.wz < 0.219f || cmd.wz > 0.221f) {
        puts("PARSE_VALUE_FAIL");
        return 3;
    }

    if (rt_robot_parse_gait_test_json(gait_line, &gait_test) != 0 ||
        gait_test.seq != 7 ||
        gait_test.servo_id != 1 ||
        gait_test.enable != true) {
        puts("GAIT_TEST_PARSE_FAIL");
        return 5;
    }

    memset(&state, 0, sizeof(state));
    state.seq = cmd.seq;
    state.x = 1.25f;
    state.y = -0.50f;
    state.yaw = 0.75f;
    state.vx = cmd.vx;
    state.vy = cmd.vy;
    state.wz = cmd.wz;
    state.battery = 12.30f;
    state.estop = false;

    if (rt_robot_format_base_state_json(buf, sizeof(buf), &state) <= 0) {
        puts("FORMAT_FAIL");
        return 6;
    }

    printf("CMD seq=%lu vx=%.2f vy=%.2f wz=%.2f enable=%d\n",
           (unsigned long)cmd.seq,
           (double)cmd.vx,
           (double)cmd.vy,
           (double)cmd.wz,
           cmd.enable ? 1 : 0);
    printf("%s", buf);
    return 0;
}
#endif
