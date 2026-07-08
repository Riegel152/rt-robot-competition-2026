#ifndef RT_ROBOT_GAIT_H
#define RT_ROBOT_GAIT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rt_robot_serial_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RT_ROBOT_GAIT_TARGET_COUNT 12u
#define RT_ROBOT_GAIT_SERVO_POSITION_MIN 0u
#define RT_ROBOT_GAIT_SERVO_POSITION_MAX 1000u
#define RT_ROBOT_GAIT_SERVO_POSITION_CENTER 500u

typedef enum
{
    RT_ROBOT_GAIT_MODE_STOP = 0,
    RT_ROBOT_GAIT_MODE_MARK_TIME,
    RT_ROBOT_GAIT_MODE_WALK,
    RT_ROBOT_GAIT_MODE_TROT,
    RT_ROBOT_GAIT_MODE_TURN_LEFT,
    RT_ROBOT_GAIT_MODE_TURN_RIGHT,
    RT_ROBOT_GAIT_MODE_SIDE_LEFT,
    RT_ROBOT_GAIT_MODE_SIDE_RIGHT,
    RT_ROBOT_GAIT_MODE_BACK,
} rt_robot_gait_mode_t;

typedef struct
{
    uint8_t id;
    const char *name;
    float angle_deg;
    int16_t position;
    int16_t legacy_position;
    bool motion_enabled;
} rt_robot_gait_target_t;

typedef struct
{
    rt_robot_gait_mode_t mode;
    rt_robot_gait_target_t targets[RT_ROBOT_GAIT_TARGET_COUNT];
    size_t target_count;
    float hip_amplitude_deg;
    float knee_amplitude_deg;
} rt_robot_gait_output_t;

void rt_robot_gait_init(void);
void rt_robot_gait_set_mode(rt_robot_gait_mode_t mode);
rt_robot_gait_mode_t rt_robot_gait_mode_from_cmd(const rt_robot_cmd_vel_t *cmd);
rt_robot_gait_mode_t rt_robot_gait_get_mode(void);
void rt_robot_gait_step(float dt_s, const rt_robot_cmd_vel_t *cmd, rt_robot_gait_output_t *output);
int rt_robot_gait_get_targets(rt_robot_gait_output_t *output);
const char *rt_robot_gait_mode_name(rt_robot_gait_mode_t mode);

#ifdef __cplusplus
}
#endif

#endif
