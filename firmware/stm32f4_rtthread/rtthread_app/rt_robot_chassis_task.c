/*
 * Minimal RT-Thread chassis protocol task for early RK3588 integration.
 *
 * Purpose:
 * - Receive newline-delimited RK cmd_vel JSON on the configured UART.
 * - Keep motors disabled when enable=false or the command times out.
 * - Periodically publish base_state JSON so the RK bridge can publish
 *   /base/state, /odom, and odom -> base_link TF.
 *
 * Integration notes:
 * - Add protocol/rt_robot_serial_protocol.c and this file to the RT-Thread
 *   Studio project.
 * - Set RT_ROBOT_UART_NAME to the UART wired to the board USB_UART/CH341 chip.
 * - Replace rt_robot_apply_motor_command() and rt_robot_update_odometry() with
 *   the real chassis motor and encoder code.
 */

#include <rtthread.h>
#include <rtdevice.h>

#include "hiwonder_bus_servo_controller.h"
#include "rt_robot_gait.h"
#include "rt_robot_serial_protocol.h"

#ifndef RT_ROBOT_UART_NAME
#define RT_ROBOT_UART_NAME "uart1"
#endif

#ifndef RT_ROBOT_BAUD_RATE
#define RT_ROBOT_BAUD_RATE BAUD_RATE_115200
#endif

#ifndef RT_ROBOT_HIWONDER_UART_NAME
#define RT_ROBOT_HIWONDER_UART_NAME "uart2"
#endif

#ifndef RT_ROBOT_HIWONDER_BAUD_RATE
#define RT_ROBOT_HIWONDER_BAUD_RATE BAUD_RATE_9600
#endif

#define RT_ROBOT_LINE_BUF_SIZE 192
#define RT_ROBOT_TX_BUF_SIZE 192
#define RT_ROBOT_STATE_PERIOD_MS 50
#define RT_ROBOT_CMD_TIMEOUT_MS 500
#define RT_ROBOT_LOOP_PERIOD_MS 2
#define RT_ROBOT_HIWONDER_FRAME_BUF_SIZE 64
#define RT_ROBOT_HIWONDER_QUERY_PERIOD_MS 200
#define RT_ROBOT_GAIT_TEST_SERVO_ID 1u
#define RT_ROBOT_GAIT_TEST_DELTA 20u
#define RT_ROBOT_GAIT_TEST_MOVE_MS 700u
#define RT_ROBOT_GAIT_TEST_RETURN_DELAY_MS 300u
#define RT_ROBOT_SERVO_POSITION_INVALID 0xFFFFu

static rt_device_t g_uart;
static rt_device_t g_hiwonder_uart;
static rt_thread_t g_thread;
static rt_robot_cmd_vel_t g_last_cmd;
static rt_robot_base_state_t g_state;
static rt_robot_gait_output_t g_gait_output;
static rt_uint32_t g_last_cmd_ms;
static rt_uint32_t g_started_ms;
static rt_uint32_t g_rx_lines;
static rt_uint32_t g_rx_cmds;
static rt_uint32_t g_rx_gait_tests;
static rt_uint32_t g_parse_errors;
static rt_uint32_t g_hiwonder_rx_bytes;
static rt_uint32_t g_hiwonder_frame_count;
static rt_uint32_t g_hiwonder_pos_frame_count;
static rt_uint32_t g_hiwonder_bad_frame_count;
static rt_uint32_t g_hiwonder_move_count;
static rt_uint16_t g_test_servo_position = RT_ROBOT_SERVO_POSITION_INVALID;
static rt_uint16_t g_gait_test_start_position = RT_ROBOT_SERVO_POSITION_INVALID;
static rt_uint16_t g_gait_test_target_position = RT_ROBOT_SERVO_POSITION_INVALID;
static rt_uint32_t g_gait_test_due_ms;
static rt_uint8_t g_gait_test_state;
static volatile rt_bool_t g_gait_test_pending;
static volatile rt_bool_t g_stop_requested;
static volatile rt_bool_t g_running;

static rt_uint32_t now_ms(void)
{
    return (rt_uint32_t)rt_tick_get_millisecond();
}

static rt_bool_t servo_position_valid(rt_uint16_t position)
{
    return position != RT_ROBOT_SERVO_POSITION_INVALID &&
           position <= HIWONDER_BUS_SERVO_POSITION_MAX;
}

static rt_uint16_t clamp_servo_position_i32(rt_int32_t value)
{
    if (value < 0) {
        return 0;
    }
    if (value > (rt_int32_t)HIWONDER_BUS_SERVO_POSITION_MAX) {
        return HIWONDER_BUS_SERVO_POSITION_MAX;
    }
    return (rt_uint16_t)value;
}

static void rt_robot_hiwonder_open(void)
{
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;

    g_hiwonder_uart = rt_device_find(RT_ROBOT_HIWONDER_UART_NAME);
    if (g_hiwonder_uart == RT_NULL) {
        rt_kprintf("rt_robot: Hiwonder UART %s not found; gait_test motion disabled\n",
                   RT_ROBOT_HIWONDER_UART_NAME);
        return;
    }

    config.baud_rate = RT_ROBOT_HIWONDER_BAUD_RATE;
    config.data_bits = DATA_BITS_8;
    config.stop_bits = STOP_BITS_1;
    config.parity = PARITY_NONE;
    config.bufsz = RT_ROBOT_HIWONDER_FRAME_BUF_SIZE;
    if (rt_device_control(g_hiwonder_uart, RT_DEVICE_CTRL_CONFIG, &config) != RT_EOK) {
        rt_kprintf("rt_robot: Hiwonder UART %s config failed, continuing\n",
                   RT_ROBOT_HIWONDER_UART_NAME);
    }

    if (rt_device_open(g_hiwonder_uart, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX) != RT_EOK) {
        rt_kprintf("rt_robot: failed to open Hiwonder UART %s\n", RT_ROBOT_HIWONDER_UART_NAME);
        g_hiwonder_uart = RT_NULL;
    }
}

static void rt_robot_hiwonder_write_frame(const rt_uint8_t *frame, int len)
{
    if (g_hiwonder_uart == RT_NULL || frame == RT_NULL || len <= 0) {
        return;
    }
    rt_device_write(g_hiwonder_uart, 0, frame, (rt_size_t)len);
}

static void rt_robot_hiwonder_send_pos_query(void)
{
    rt_uint8_t frame[16];
    rt_uint8_t id = RT_ROBOT_GAIT_TEST_SERVO_ID;
    int len;

    len = hiwonder_bus_servo_build_multi_pos_read(frame, sizeof(frame), &id, 1u);
    rt_robot_hiwonder_write_frame(frame, len);
}

static void rt_robot_hiwonder_send_move(rt_uint8_t id, rt_uint16_t position, rt_uint16_t time_ms)
{
    rt_uint8_t frame[16];
    hiwonder_bus_servo_move_t move;
    int len;

    move.id = id;
    move.position = position;
    len = hiwonder_bus_servo_build_multi_move(frame, sizeof(frame), &move, 1u, time_ms);
    if (len > 0) {
        rt_robot_hiwonder_write_frame(frame, len);
        g_hiwonder_move_count++;
    }
}

static void rt_robot_hiwonder_process_frame(const rt_uint8_t *frame, rt_size_t len)
{
    hiwonder_bus_servo_position_t positions[HIWONDER_BUS_SERVO_MAX_SAFE_READ_IDS];
    size_t count = 0;
    size_t i;

    if (hiwonder_bus_servo_parse_multi_pos_read(
            frame,
            (size_t)len,
            positions,
            HIWONDER_BUS_SERVO_MAX_SAFE_READ_IDS,
            &count) == 0) {
        g_hiwonder_frame_count++;
        g_hiwonder_pos_frame_count++;
        for (i = 0; i < count; i++) {
            if (positions[i].id == RT_ROBOT_GAIT_TEST_SERVO_ID) {
                g_test_servo_position = positions[i].position;
            }
        }
        return;
    }

    g_hiwonder_bad_frame_count++;
}

static void rt_robot_hiwonder_process_byte(rt_uint8_t byte)
{
    static rt_uint8_t frame[RT_ROBOT_HIWONDER_FRAME_BUF_SIZE];
    static rt_size_t frame_len;
    rt_size_t expected_len;

    g_hiwonder_rx_bytes++;

    if (frame_len == 0u) {
        if (byte != HIWONDER_BUS_SERVO_FRAME_HEADER) {
            return;
        }
        frame[frame_len++] = byte;
        return;
    }

    if (frame_len == 1u) {
        if (byte != HIWONDER_BUS_SERVO_FRAME_HEADER) {
            frame_len = 0u;
            return;
        }
        frame[frame_len++] = byte;
        return;
    }

    if (frame_len >= sizeof(frame)) {
        frame_len = 0u;
        g_hiwonder_bad_frame_count++;
        return;
    }

    frame[frame_len++] = byte;
    if (frame_len >= 3u) {
        expected_len = (rt_size_t)frame[2] + 2u;
        if (expected_len > sizeof(frame) || expected_len < 4u) {
            frame_len = 0u;
            g_hiwonder_bad_frame_count++;
            return;
        }
        if (frame_len >= expected_len) {
            rt_robot_hiwonder_process_frame(frame, expected_len);
            frame_len = 0u;
        }
    }
}

static void rt_robot_hiwonder_poll_rx(void)
{
    rt_uint8_t byte;

    if (g_hiwonder_uart == RT_NULL) {
        return;
    }

    while (rt_device_read(g_hiwonder_uart, 0, &byte, 1) == 1) {
        rt_robot_hiwonder_process_byte(byte);
    }
}

static void rt_robot_apply_motor_command(const rt_robot_cmd_vel_t *cmd, rt_bool_t active)
{
    rt_robot_cmd_vel_t safe_cmd;

    /*
     * Bring-up default: compute gait targets only. Real multi-servo motion is
     * intentionally not connected to normal cmd_vel in this first pass.
     */
    rt_memset(&safe_cmd, 0, sizeof(safe_cmd));
    if (active && cmd != RT_NULL) {
        safe_cmd = *cmd;
    }
    rt_robot_gait_step((float)RT_ROBOT_LOOP_PERIOD_MS / 1000.0f, &safe_cmd, &g_gait_output);
}

static void rt_robot_update_odometry(void)
{
    /*
     * Bring-up default: zero pose.
     *
     * Replace with encoder/IMU odometry. The RK bridge expects x/y/yaw in
     * meters/radians and vx/vy/wz in m/s and rad/s.
     */
    g_state.x = 0.0f;
    g_state.y = 0.0f;
    g_state.yaw = 0.0f;
    g_state.vx = 0.0f;
    g_state.vy = 0.0f;
    g_state.wz = 0.0f;
    g_state.battery = 12.0f;
    g_state.estop = false;
}

static void rt_robot_handle_line(char *line)
{
    rt_robot_cmd_vel_t cmd;
    rt_robot_gait_test_t gait_test;

    g_rx_lines++;
    if (rt_robot_parse_cmd_vel_json(line, &cmd) == 0) {
        g_last_cmd = cmd;
        g_last_cmd_ms = now_ms();
        g_rx_cmds++;
        return;
    }

    if (rt_robot_parse_gait_test_json(line, &gait_test) == 0) {
        if (gait_test.enable && gait_test.servo_id == RT_ROBOT_GAIT_TEST_SERVO_ID) {
            g_gait_test_pending = RT_TRUE;
        } else if (!gait_test.enable) {
            g_gait_test_pending = RT_FALSE;
        }
        g_rx_gait_tests++;
        return;
    }

    g_parse_errors++;
}

static void rt_robot_gait_test_poll(rt_uint32_t now)
{
    rt_uint16_t current;
    rt_uint16_t target;
    rt_int32_t delta;

    if (g_hiwonder_uart == RT_NULL || g_state.estop) {
        g_gait_test_pending = RT_FALSE;
        return;
    }

    if (g_gait_test_state == 1u && now >= g_gait_test_due_ms) {
        if (servo_position_valid(g_gait_test_start_position)) {
            rt_robot_hiwonder_send_move(
                RT_ROBOT_GAIT_TEST_SERVO_ID,
                g_gait_test_start_position,
                RT_ROBOT_GAIT_TEST_MOVE_MS);
        }
        g_gait_test_state = 2u;
        g_gait_test_due_ms = now + RT_ROBOT_GAIT_TEST_MOVE_MS + RT_ROBOT_GAIT_TEST_RETURN_DELAY_MS;
        return;
    }

    if (g_gait_test_state == 2u && now >= g_gait_test_due_ms) {
        g_gait_test_state = 0u;
        return;
    }

    if (!g_gait_test_pending || g_gait_test_state != 0u) {
        return;
    }

    g_gait_test_pending = RT_FALSE;
    current = g_test_servo_position;
    if (!servo_position_valid(current)) {
        rt_kprintf("rt_robot: gait_test rejected; servo ID %u position is not valid yet\n",
                   RT_ROBOT_GAIT_TEST_SERVO_ID);
        return;
    }

    delta = 0;
    if (g_gait_output.target_count > 0u) {
        delta = (rt_int32_t)g_gait_output.targets[0].position -
                (rt_int32_t)RT_ROBOT_GAIT_SERVO_POSITION_CENTER;
    }
    if (delta == 0) {
        delta = RT_ROBOT_GAIT_TEST_DELTA;
    }
    if (delta > (rt_int32_t)RT_ROBOT_GAIT_TEST_DELTA) {
        delta = RT_ROBOT_GAIT_TEST_DELTA;
    }
    if (delta < -((rt_int32_t)RT_ROBOT_GAIT_TEST_DELTA)) {
        delta = -((rt_int32_t)RT_ROBOT_GAIT_TEST_DELTA);
    }

    target = clamp_servo_position_i32((rt_int32_t)current + delta);
    g_gait_test_start_position = current;
    g_gait_test_target_position = target;
    rt_robot_hiwonder_send_move(RT_ROBOT_GAIT_TEST_SERVO_ID, target, RT_ROBOT_GAIT_TEST_MOVE_MS);
    g_gait_test_state = 1u;
    g_gait_test_due_ms = now + RT_ROBOT_GAIT_TEST_MOVE_MS + RT_ROBOT_GAIT_TEST_RETURN_DELAY_MS;
    rt_kprintf("rt_robot: gait_test ID%u start=%u target=%u\n",
               RT_ROBOT_GAIT_TEST_SERVO_ID,
               (unsigned int)g_gait_test_start_position,
               (unsigned int)g_gait_test_target_position);
}

static void rt_robot_publish_state(void)
{
    char tx[RT_ROBOT_TX_BUF_SIZE];
    int len;

    g_state.seq++;
    rt_robot_update_odometry();
    len = rt_robot_format_base_state_json(tx, sizeof(tx), &g_state);
    if (len > 0 && g_uart != RT_NULL) {
        rt_device_write(g_uart, 0, tx, (rt_size_t)len);
    }
}

static void rt_robot_chassis_thread(void *parameter)
{
    char line[RT_ROBOT_LINE_BUF_SIZE];
    rt_size_t line_len = 0;
    rt_uint32_t last_state_ms = 0;
    rt_uint32_t last_hiwonder_query_ms = 0;

    (void)parameter;

    g_uart = rt_device_find(RT_ROBOT_UART_NAME);
    if (g_uart == RT_NULL) {
        rt_kprintf("rt_robot: UART %s not found\n", RT_ROBOT_UART_NAME);
        g_thread = RT_NULL;
        g_running = RT_FALSE;
        return;
    }

    {
        struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
        config.baud_rate = RT_ROBOT_BAUD_RATE;
        config.data_bits = DATA_BITS_8;
        config.stop_bits = STOP_BITS_1;
        config.parity = PARITY_NONE;
        config.bufsz = RT_ROBOT_LINE_BUF_SIZE;
        if (rt_device_control(g_uart, RT_DEVICE_CTRL_CONFIG, &config) != RT_EOK) {
            rt_kprintf("rt_robot: UART %s config failed, continuing\n", RT_ROBOT_UART_NAME);
        }
    }

    if (rt_device_open(g_uart, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX) != RT_EOK) {
        rt_kprintf("rt_robot: failed to open UART %s\n", RT_ROBOT_UART_NAME);
        g_uart = RT_NULL;
        g_thread = RT_NULL;
        g_running = RT_FALSE;
        return;
    }

    rt_memset(&g_last_cmd, 0, sizeof(g_last_cmd));
    rt_memset(&g_state, 0, sizeof(g_state));
    g_state.battery = 12.0f;
    g_last_cmd_ms = 0;
    g_started_ms = now_ms();
    g_rx_lines = 0;
    g_rx_cmds = 0;
    g_rx_gait_tests = 0;
    g_parse_errors = 0;
    g_hiwonder_rx_bytes = 0;
    g_hiwonder_frame_count = 0;
    g_hiwonder_pos_frame_count = 0;
    g_hiwonder_bad_frame_count = 0;
    g_hiwonder_move_count = 0;
    g_test_servo_position = RT_ROBOT_SERVO_POSITION_INVALID;
    g_gait_test_start_position = RT_ROBOT_SERVO_POSITION_INVALID;
    g_gait_test_target_position = RT_ROBOT_SERVO_POSITION_INVALID;
    g_gait_test_due_ms = 0;
    g_gait_test_state = 0;
    g_gait_test_pending = RT_FALSE;
    rt_robot_gait_init();
    rt_robot_hiwonder_open();
    g_running = RT_TRUE;

    rt_kprintf("rt_robot: chassis protocol task started on %s baud=%d\n",
               RT_ROBOT_UART_NAME,
               RT_ROBOT_BAUD_RATE);
    rt_robot_publish_state();
    last_state_ms = now_ms();

    while (!g_stop_requested) {
        char ch;
        rt_uint32_t now = now_ms();

        rt_robot_hiwonder_poll_rx();

        while (rt_device_read(g_uart, 0, &ch, 1) == 1) {
            if (ch == '\n' || ch == '\r') {
                if (line_len > 0) {
                    line[line_len] = '\0';
                    rt_robot_handle_line(line);
                    line_len = 0;
                }
            } else if (line_len + 1 < sizeof(line)) {
                line[line_len++] = ch;
            } else {
                line_len = 0;
            }
        }

        if (g_last_cmd_ms != 0 && (now - g_last_cmd_ms) <= RT_ROBOT_CMD_TIMEOUT_MS &&
            g_last_cmd.enable && !g_state.estop) {
            rt_robot_apply_motor_command(&g_last_cmd, RT_TRUE);
        } else {
            rt_robot_cmd_vel_t zero_cmd;
            rt_memset(&zero_cmd, 0, sizeof(zero_cmd));
            rt_robot_apply_motor_command(&zero_cmd, RT_FALSE);
        }

        if (g_hiwonder_uart != RT_NULL &&
            now - last_hiwonder_query_ms >= RT_ROBOT_HIWONDER_QUERY_PERIOD_MS) {
            last_hiwonder_query_ms = now;
            rt_robot_hiwonder_send_pos_query();
        }
        rt_robot_gait_test_poll(now);

        if (now - last_state_ms >= RT_ROBOT_STATE_PERIOD_MS) {
            rt_robot_publish_state();
            last_state_ms = now;
        }

        rt_thread_mdelay(RT_ROBOT_LOOP_PERIOD_MS);
    }

    rt_robot_apply_motor_command(RT_NULL, RT_FALSE);
    if (g_hiwonder_uart != RT_NULL) {
        rt_device_close(g_hiwonder_uart);
        g_hiwonder_uart = RT_NULL;
    }
    rt_device_close(g_uart);
    g_uart = RT_NULL;
    g_running = RT_FALSE;
    g_thread = RT_NULL;
    rt_kprintf("rt_robot: chassis protocol task stopped\n");
}

int rt_robot_chassis_task_start(void)
{
    if (g_thread != RT_NULL) {
        rt_kprintf("rt_robot: chassis protocol task already running\n");
        return 0;
    }

    g_stop_requested = RT_FALSE;
    g_thread = rt_thread_create(
        "rt_robot",
        rt_robot_chassis_thread,
        RT_NULL,
        2048,
        20,
        10);

    if (g_thread == RT_NULL) {
        rt_kprintf("rt_robot: failed to create chassis thread\n");
        return -1;
    }

    rt_thread_startup(g_thread);
    return 0;
}
MSH_CMD_EXPORT(rt_robot_chassis_task_start, start rt_robot chassis protocol task);

int rt_robot_chassis_task_stop(void)
{
    if (g_thread == RT_NULL) {
        rt_kprintf("rt_robot: chassis protocol task is not running\n");
        return 0;
    }
    g_stop_requested = RT_TRUE;
    return 0;
}
MSH_CMD_EXPORT(rt_robot_chassis_task_stop, stop rt_robot chassis protocol task);

int rt_robot_chassis_task_status(void)
{
    rt_uint32_t now = now_ms();
    rt_uint32_t uptime = (g_started_ms == 0 || !g_running) ? 0 : (now - g_started_ms);

    rt_kprintf("rt_robot: uart=%s baud=%d running=%d stop=%d uptime_ms=%lu\n",
               RT_ROBOT_UART_NAME,
               RT_ROBOT_BAUD_RATE,
               g_running ? 1 : 0,
               g_stop_requested ? 1 : 0,
               (unsigned long)uptime);
    rt_kprintf("rt_robot: rx_lines=%lu rx_cmds=%lu parse_errors=%lu last_cmd_ms=%lu state_seq=%lu\n",
               (unsigned long)g_rx_lines,
               (unsigned long)g_rx_cmds,
               (unsigned long)g_parse_errors,
               (unsigned long)g_last_cmd_ms,
               (unsigned long)g_state.seq);
    rt_kprintf("rt_robot: gait mode=%s tests=%lu id1_pos=%u test_state=%u start=%u target=%u\n",
               rt_robot_gait_mode_name(rt_robot_gait_get_mode()),
               (unsigned long)g_rx_gait_tests,
               (unsigned int)g_test_servo_position,
               (unsigned int)g_gait_test_state,
               (unsigned int)g_gait_test_start_position,
               (unsigned int)g_gait_test_target_position);
    rt_kprintf("rt_robot: hiwonder uart=%s open=%d rx=%lu frames=%lu pos_frames=%lu bad=%lu moves=%lu\n",
               RT_ROBOT_HIWONDER_UART_NAME,
               g_hiwonder_uart != RT_NULL ? 1 : 0,
               (unsigned long)g_hiwonder_rx_bytes,
               (unsigned long)g_hiwonder_frame_count,
               (unsigned long)g_hiwonder_pos_frame_count,
               (unsigned long)g_hiwonder_bad_frame_count,
               (unsigned long)g_hiwonder_move_count);
    return 0;
}
MSH_CMD_EXPORT(rt_robot_chassis_task_status, show rt_robot chassis protocol task status);
