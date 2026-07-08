#include "rt_robot_gait.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define RT_ROBOT_GAIT_PI 3.1415926f
#define RT_ROBOT_GAIT_LEG_KNEE_LEN_M 0.115f
#define RT_ROBOT_GAIT_LEG_HIP_LEN_M 0.100f
#define RT_ROBOT_GAIT_THETA_AK (30.0f * (RT_ROBOT_GAIT_PI / 180.0f))
#define RT_ROBOT_GAIT_THETA_AH (60.0f * (RT_ROBOT_GAIT_PI / 180.0f))
#define RT_ROBOT_GAIT_UNITS_PER_DEG 2.0f

typedef struct
{
    float a;
    float b;
    float u;
    float wsw;
    float A;
    float v;
    float T;
    float h;
    float Ah;
    float Ak;
    float qlf;
    float qrf;
    float qrh;
    float qlh;
    float y1;
    float y2;
    float y3;
    float y4;
    float y5;
    float y6;
    float y7;
    float y8;
} rt_robot_hopf_type_t;

typedef struct
{
    rt_robot_gait_mode_t mode;
    rt_robot_hopf_type_t parameter;
    float phase;
    float transition_time_ms;
    bool initialized;
    rt_robot_gait_output_t last_output;
} rt_robot_gait_state_t;

typedef struct
{
    uint8_t id;
    const char *name;
    uint8_t source_index;
    int8_t direction;
    uint16_t legacy_neutral;
    uint8_t amplitude_type;
} rt_robot_joint_map_t;

enum
{
    RT_ROBOT_GAIT_AMP_HIP = 0,
    RT_ROBOT_GAIT_AMP_KNEE = 1,
};

static const rt_robot_hopf_type_t g_trot_parameter = {
    5000.0f, 0.48f, 1.0f, 230.0f * RT_ROBOT_GAIT_PI, 100.0f,
    0.2f, 0.3f, 0.020f, 0.0f, 0.0f,
    0.0f, 0.5f, 0.0f, 0.5f,
    0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f};

static const rt_robot_hopf_type_t g_walk_parameter = {
    5000.0f, 0.75f, 1.0f, 120.0f * RT_ROBOT_GAIT_PI, 100.0f,
    0.3f, 0.2f, 0.023f, 0.0f, 0.0f,
    0.0f, 0.5f, 0.25f, 0.75f,
    0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f};

static const rt_robot_hopf_type_t g_turn_parameter = {
    4000.0f, 0.63f, 1.0f, 260.0f * RT_ROBOT_GAIT_PI, 100.0f,
    0.3f, 0.01f, 0.014f, 0.0f, 0.0f,
    0.0f, 0.5f, 0.25f, 0.75f,
    0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f};

static const rt_robot_hopf_type_t g_mark_time_parameter = {
    10000.0f, 0.50f, 1.0f, 200.0f * RT_ROBOT_GAIT_PI, 100.0f,
    0.3f, 0.2f, 0.020f, 0.0f, 0.0f,
    0.0f, 0.5f, 0.0f, 0.5f,
    0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f};

static const rt_robot_hopf_type_t g_sides_way_parameter = {
    5000.0f, 0.53f, 1.0f, 110.0f * RT_ROBOT_GAIT_PI, 100.0f,
    0.25f, 0.25f, 0.008f, 0.0f, 0.0f,
    0.0f, 0.5f, 0.25f, 0.75f,
    0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f};

static const rt_robot_hopf_type_t g_back_parameter = {
    5000.0f, 0.53f, 1.0f, 200.0f * RT_ROBOT_GAIT_PI, 100.0f,
    0.2f, 0.25f, 0.020f, 0.0f, 0.0f,
    0.0f, 0.5f, 0.0f, 0.5f,
    0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f, 0.1f, 0.0f};

static const rt_robot_joint_map_t g_joint_map[RT_ROBOT_GAIT_TARGET_COUNT] = {
    {1u, "RH_HIP", 4u, 1, 600u, RT_ROBOT_GAIT_AMP_HIP},
    {3u, "LH_HIP", 6u, -1, 2350u, RT_ROBOT_GAIT_AMP_HIP},
    {5u, "LF_HIP", 0u, -1, 2200u, RT_ROBOT_GAIT_AMP_HIP},
    {7u, "RF_HIP", 2u, 1, 830u, RT_ROBOT_GAIT_AMP_HIP},
    {6u, "RH_KNEE", 5u, -1, 1310u, RT_ROBOT_GAIT_AMP_KNEE},
    {8u, "LH_KNEE", 7u, -1, 1395u, RT_ROBOT_GAIT_AMP_KNEE},
    {2u, "LF_KNEE", 1u, 1, 1700u, RT_ROBOT_GAIT_AMP_KNEE},
    {4u, "RF_KNEE", 3u, 1, 1870u, RT_ROBOT_GAIT_AMP_KNEE},
    {9u, "LF_ROLL", 8u, 1, 500u, RT_ROBOT_GAIT_AMP_KNEE},
    {10u, "RF_ROLL", 9u, -1, 500u, RT_ROBOT_GAIT_AMP_KNEE},
    {11u, "RH_ROLL", 10u, -1, 500u, RT_ROBOT_GAIT_AMP_KNEE},
    {12u, "LH_ROLL", 11u, 1, 500u, RT_ROBOT_GAIT_AMP_KNEE},
};

static rt_robot_gait_state_t g_gait;

static float clampf_local(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static int16_t clamp_position(float value)
{
    value = clampf_local(value, (float)RT_ROBOT_GAIT_SERVO_POSITION_MIN, (float)RT_ROBOT_GAIT_SERVO_POSITION_MAX);
    return (int16_t)(value + 0.5f);
}

static float sigmoid(float ui, float a, float interval, float now_t, float trans_t)
{
    float x;
    float y;

    if (interval <= 0.0f) {
        return 1.0f;
    }

    x = clampf_local((now_t - trans_t) / interval, 0.0f, 1.0f);
    y = 1.0f / (1.0f + expf((-12.0f * a) * (x - 0.5f)));
    return ui + ((1.0f - ui) * y);
}

static void calculate_joint(rt_robot_hopf_type_t *parameter)
{
    float ah_arg;
    float ak_arg;

    ah_arg = (parameter->b * parameter->v * parameter->T) /
             ((2.0f * RT_ROBOT_GAIT_LEG_KNEE_LEN_M * cosf(RT_ROBOT_GAIT_THETA_AH)) +
              (2.0f * RT_ROBOT_GAIT_LEG_HIP_LEN_M * cosf(RT_ROBOT_GAIT_THETA_AK)));
    ah_arg = clampf_local(ah_arg, -0.95f, 0.95f);
    parameter->Ah = asinf(ah_arg) * (180.0f / RT_ROBOT_GAIT_PI);

    ak_arg = ((RT_ROBOT_GAIT_LEG_HIP_LEN_M * cosf(RT_ROBOT_GAIT_THETA_AK)) - parameter->h) /
             RT_ROBOT_GAIT_LEG_HIP_LEN_M;
    ak_arg = clampf_local(ak_arg, -0.95f, 0.95f);
    parameter->Ak = (acosf(ak_arg) - RT_ROBOT_GAIT_THETA_AK) * (180.0f / RT_ROBOT_GAIT_PI);

    parameter->Ah = clampf_local(parameter->Ah, 0.0f, 25.0f);
    parameter->Ak = clampf_local(parameter->Ak, 0.0f, 25.0f);
}

static void select_parameter(rt_robot_gait_mode_t mode, rt_robot_hopf_type_t *out)
{
    switch (mode) {
    case RT_ROBOT_GAIT_MODE_MARK_TIME:
        *out = g_mark_time_parameter;
        break;
    case RT_ROBOT_GAIT_MODE_WALK:
        *out = g_walk_parameter;
        break;
    case RT_ROBOT_GAIT_MODE_TURN_LEFT:
    case RT_ROBOT_GAIT_MODE_TURN_RIGHT:
        *out = g_turn_parameter;
        break;
    case RT_ROBOT_GAIT_MODE_SIDE_LEFT:
        *out = g_sides_way_parameter;
        out->b = 0.43f;
        break;
    case RT_ROBOT_GAIT_MODE_SIDE_RIGHT:
        *out = g_sides_way_parameter;
        out->b = 0.53f;
        break;
    case RT_ROBOT_GAIT_MODE_BACK:
        *out = g_back_parameter;
        break;
    case RT_ROBOT_GAIT_MODE_TROT:
        *out = g_trot_parameter;
        break;
    case RT_ROBOT_GAIT_MODE_STOP:
    default:
        *out = g_mark_time_parameter;
        out->Ah = 0.0f;
        out->Ak = 0.0f;
        break;
    }
}

static void dydt(rt_robot_gait_state_t *state, float dt_s, float out_values[12])
{
    rt_robot_hopf_type_t *p = &state->parameter;
    float gain;
    float phase_lf;
    float phase_rf;
    float phase_rh;
    float phase_lh;
    float lf;
    float rf;
    float rh;
    float lh;

    if (dt_s <= 0.0f || dt_s > 0.1f) {
        dt_s = 0.02f;
    }

    state->phase += p->wsw * 0.01f * dt_s;
    while (state->phase > (2.0f * RT_ROBOT_GAIT_PI)) {
        state->phase -= 2.0f * RT_ROBOT_GAIT_PI;
    }

    gain = sigmoid(0.0f, 0.7f, 1000.0f, state->transition_time_ms, 0.0f);
    state->transition_time_ms += dt_s * 1000.0f;

    phase_lf = state->phase + (2.0f * RT_ROBOT_GAIT_PI * p->qlf);
    phase_rf = state->phase + (2.0f * RT_ROBOT_GAIT_PI * p->qrf);
    phase_rh = state->phase + (2.0f * RT_ROBOT_GAIT_PI * p->qrh);
    phase_lh = state->phase + (2.0f * RT_ROBOT_GAIT_PI * p->qlh);

    lf = sinf(phase_lf) * gain;
    rf = sinf(phase_rf) * gain;
    rh = sinf(phase_rh) * gain;
    lh = sinf(phase_lh) * gain;

    out_values[0] = lf;
    out_values[2] = rf;
    out_values[4] = rh;
    out_values[6] = lh;

    out_values[1] = lf < 0.0f ? -lf : 0.0f;
    out_values[3] = rf < 0.0f ? -rf : 0.0f;
    out_values[5] = rh < 0.0f ? -rh : 0.0f;
    out_values[7] = lh < 0.0f ? -lh : 0.0f;

    out_values[8] = 0.0f;
    out_values[9] = 0.0f;
    out_values[10] = 0.0f;
    out_values[11] = 0.0f;

    if (state->mode == RT_ROBOT_GAIT_MODE_SIDE_LEFT || state->mode == RT_ROBOT_GAIT_MODE_SIDE_RIGHT) {
        out_values[8] = -lf;
        out_values[9] = -rf;
        out_values[10] = -rh;
        out_values[11] = -lh;
    } else if (state->mode == RT_ROBOT_GAIT_MODE_TURN_LEFT || state->mode == RT_ROBOT_GAIT_MODE_TURN_RIGHT) {
        float sign = state->mode == RT_ROBOT_GAIT_MODE_TURN_LEFT ? 1.0f : -1.0f;
        out_values[8] = sign * lf;
        out_values[9] = -sign * rf;
        out_values[10] = sign * rh;
        out_values[11] = -sign * lh;
    }

    p->y1 = out_values[0];
    p->y2 = out_values[1];
    p->y3 = out_values[2];
    p->y4 = out_values[3];
    p->y5 = out_values[4];
    p->y6 = out_values[5];
    p->y7 = out_values[6];
    p->y8 = out_values[7];
}

static void fill_output(const rt_robot_hopf_type_t *p, const float out_values[12], rt_robot_gait_output_t *output)
{
    size_t i;

    memset(output, 0, sizeof(*output));
    output->mode = g_gait.mode;
    output->target_count = RT_ROBOT_GAIT_TARGET_COUNT;
    output->hip_amplitude_deg = p->Ah;
    output->knee_amplitude_deg = p->Ak;

    for (i = 0; i < RT_ROBOT_GAIT_TARGET_COUNT; i++) {
        const rt_robot_joint_map_t *map = &g_joint_map[i];
        float amplitude = map->amplitude_type == RT_ROBOT_GAIT_AMP_HIP ? p->Ah : p->Ak;
        float angle_deg = (float)map->direction * out_values[map->source_index] * amplitude;
        float position = (float)RT_ROBOT_GAIT_SERVO_POSITION_CENTER +
                         (angle_deg * RT_ROBOT_GAIT_UNITS_PER_DEG);
        float legacy_position = (float)map->legacy_neutral +
                                ((float)map->direction * out_values[map->source_index] * amplitude * (2000.0f / 180.0f));

        output->targets[i].id = map->id;
        output->targets[i].name = map->name;
        output->targets[i].angle_deg = angle_deg;
        output->targets[i].position = clamp_position(position);
        output->targets[i].legacy_position = (int16_t)legacy_position;
        output->targets[i].motion_enabled = false;
    }
}

void rt_robot_gait_init(void)
{
    memset(&g_gait, 0, sizeof(g_gait));
    g_gait.initialized = true;
    rt_robot_gait_set_mode(RT_ROBOT_GAIT_MODE_STOP);
}

void rt_robot_gait_set_mode(rt_robot_gait_mode_t mode)
{
    if (!g_gait.initialized) {
        memset(&g_gait, 0, sizeof(g_gait));
        g_gait.initialized = true;
    }

    if (mode != g_gait.mode) {
        g_gait.transition_time_ms = 0.0f;
    }

    g_gait.mode = mode;
    select_parameter(mode, &g_gait.parameter);
    calculate_joint(&g_gait.parameter);
    if (mode == RT_ROBOT_GAIT_MODE_STOP) {
        g_gait.parameter.Ah = 0.0f;
        g_gait.parameter.Ak = 0.0f;
    }
}

rt_robot_gait_mode_t rt_robot_gait_mode_from_cmd(const rt_robot_cmd_vel_t *cmd)
{
    if (cmd == NULL || !cmd->enable) {
        return RT_ROBOT_GAIT_MODE_STOP;
    }
    if (cmd->vx > 0.03f) {
        return cmd->vx < 0.10f ? RT_ROBOT_GAIT_MODE_WALK : RT_ROBOT_GAIT_MODE_TROT;
    }
    if (cmd->vx < -0.03f) {
        return RT_ROBOT_GAIT_MODE_BACK;
    }
    if (cmd->vy > 0.03f) {
        return RT_ROBOT_GAIT_MODE_SIDE_LEFT;
    }
    if (cmd->vy < -0.03f) {
        return RT_ROBOT_GAIT_MODE_SIDE_RIGHT;
    }
    if (cmd->wz > 0.08f) {
        return RT_ROBOT_GAIT_MODE_TURN_LEFT;
    }
    if (cmd->wz < -0.08f) {
        return RT_ROBOT_GAIT_MODE_TURN_RIGHT;
    }
    return RT_ROBOT_GAIT_MODE_MARK_TIME;
}

rt_robot_gait_mode_t rt_robot_gait_get_mode(void)
{
    return g_gait.mode;
}

void rt_robot_gait_step(float dt_s, const rt_robot_cmd_vel_t *cmd, rt_robot_gait_output_t *output)
{
    rt_robot_gait_mode_t requested_mode;
    float out_values[12];

    if (!g_gait.initialized) {
        rt_robot_gait_init();
    }

    requested_mode = rt_robot_gait_mode_from_cmd(cmd);
    if (requested_mode != g_gait.mode) {
        rt_robot_gait_set_mode(requested_mode);
    }

    memset(out_values, 0, sizeof(out_values));
    calculate_joint(&g_gait.parameter);
    if (g_gait.mode != RT_ROBOT_GAIT_MODE_STOP) {
        dydt(&g_gait, dt_s, out_values);
    } else {
        g_gait.parameter.Ah = 0.0f;
        g_gait.parameter.Ak = 0.0f;
    }

    fill_output(&g_gait.parameter, out_values, &g_gait.last_output);
    if (output != NULL) {
        *output = g_gait.last_output;
    }
}

int rt_robot_gait_get_targets(rt_robot_gait_output_t *output)
{
    if (output == NULL || !g_gait.initialized) {
        return -1;
    }
    *output = g_gait.last_output;
    return 0;
}

const char *rt_robot_gait_mode_name(rt_robot_gait_mode_t mode)
{
    switch (mode) {
    case RT_ROBOT_GAIT_MODE_STOP:
        return "stop";
    case RT_ROBOT_GAIT_MODE_MARK_TIME:
        return "mark_time";
    case RT_ROBOT_GAIT_MODE_WALK:
        return "walk";
    case RT_ROBOT_GAIT_MODE_TROT:
        return "trot";
    case RT_ROBOT_GAIT_MODE_TURN_LEFT:
        return "turn_left";
    case RT_ROBOT_GAIT_MODE_TURN_RIGHT:
        return "turn_right";
    case RT_ROBOT_GAIT_MODE_SIDE_LEFT:
        return "side_left";
    case RT_ROBOT_GAIT_MODE_SIDE_RIGHT:
        return "side_right";
    case RT_ROBOT_GAIT_MODE_BACK:
        return "back";
    default:
        return "unknown";
    }
}

#ifdef RT_ROBOT_GAIT_TEST
static int output_is_safe(const rt_robot_gait_output_t *output)
{
    size_t i;

    if (output == NULL || output->target_count != RT_ROBOT_GAIT_TARGET_COUNT) {
        return 0;
    }
    for (i = 0; i < output->target_count; i++) {
        if (output->targets[i].id == 0 ||
            output->targets[i].position < (int16_t)RT_ROBOT_GAIT_SERVO_POSITION_MIN ||
            output->targets[i].position > (int16_t)RT_ROBOT_GAIT_SERVO_POSITION_MAX ||
            output->targets[i].angle_deg != output->targets[i].angle_deg) {
            return 0;
        }
    }
    return 1;
}

int main(void)
{
    rt_robot_cmd_vel_t cmd;
    rt_robot_gait_output_t output;
    int modes_ok = 1;
    int i;

    rt_robot_gait_init();
    memset(&cmd, 0, sizeof(cmd));
    cmd.enable = true;

    for (i = 0; i < 5; i++) {
        memset(&cmd, 0, sizeof(cmd));
        cmd.enable = true;
        if (i == 0) {
            cmd.vx = 0.15f;
        } else if (i == 1) {
            cmd.vx = 0.05f;
        } else if (i == 2) {
            cmd.vx = -0.10f;
        } else if (i == 3) {
            cmd.wz = 0.20f;
        } else {
            cmd.vy = -0.10f;
        }

        rt_robot_gait_step(0.02f, &cmd, &output);
        modes_ok = modes_ok && output_is_safe(&output);
        printf("mode=%s hip=%.2f knee=%.2f id1=%d id6=%d\n",
               rt_robot_gait_mode_name(output.mode),
               (double)output.hip_amplitude_deg,
               (double)output.knee_amplitude_deg,
               output.targets[0].position,
               output.targets[4].position);
    }

    if (!modes_ok) {
        puts("RT_ROBOT_GAIT_C_FAIL");
        return 2;
    }

    puts("RT_ROBOT_GAIT_C_OK");
    return 0;
}
#endif
