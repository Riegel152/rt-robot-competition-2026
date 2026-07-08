#ifndef RT_ROBOT_SERIAL_PROTOCOL_H
#define RT_ROBOT_SERIAL_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint32_t seq;
    float vx;
    float vy;
    float wz;
    bool enable;
} rt_robot_cmd_vel_t;

typedef struct
{
    uint32_t seq;
    float x;
    float y;
    float yaw;
    float vx;
    float vy;
    float wz;
    float battery;
    bool estop;
} rt_robot_base_state_t;

typedef struct
{
    uint32_t seq;
    uint8_t servo_id;
    bool enable;
} rt_robot_gait_test_t;

int rt_robot_parse_cmd_vel_json(const char *line, rt_robot_cmd_vel_t *out);
int rt_robot_parse_gait_test_json(const char *line, rt_robot_gait_test_t *out);
int rt_robot_format_base_state_json(char *buf, size_t len, const rt_robot_base_state_t *state);

#ifdef __cplusplus
}
#endif

#endif
