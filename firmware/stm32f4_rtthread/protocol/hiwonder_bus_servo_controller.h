#ifndef HIWONDER_BUS_SERVO_CONTROLLER_H
#define HIWONDER_BUS_SERVO_CONTROLLER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HIWONDER_BUS_SERVO_BAUDRATE 9600
#define HIWONDER_BUS_SERVO_FRAME_HEADER 0x55u
#define HIWONDER_BUS_SERVO_CMD_MULT_SERVO_MOVE 0x03u
#define HIWONDER_BUS_SERVO_CMD_GET_BATTERY_VOLTAGE 0x0Fu
#define HIWONDER_BUS_SERVO_CMD_MULT_SERVO_UNLOAD 0x14u
#define HIWONDER_BUS_SERVO_CMD_MULT_SERVO_POS_READ 0x15u
#define HIWONDER_BUS_SERVO_MAX_SAFE_READ_IDS 16u
#define HIWONDER_BUS_SERVO_MAX_SAFE_MOVE_IDS 16u
#define HIWONDER_BUS_SERVO_POSITION_MAX 1000u

typedef struct
{
    uint8_t id;
    uint16_t position;
} hiwonder_bus_servo_position_t;

typedef struct
{
    uint8_t id;
    uint16_t position;
} hiwonder_bus_servo_move_t;

int hiwonder_bus_servo_build_battery_voltage_read(uint8_t *buf, size_t len);
int hiwonder_bus_servo_parse_battery_voltage(
    const uint8_t *frame,
    size_t len,
    uint16_t *millivolts);

int hiwonder_bus_servo_build_multi_unload(
    uint8_t *buf,
    size_t len,
    const uint8_t *ids,
    size_t id_count);

int hiwonder_bus_servo_build_multi_pos_read(
    uint8_t *buf,
    size_t len,
    const uint8_t *ids,
    size_t id_count);

int hiwonder_bus_servo_build_multi_move(
    uint8_t *buf,
    size_t len,
    const hiwonder_bus_servo_move_t *moves,
    size_t move_count,
    uint16_t time_ms);

int hiwonder_bus_servo_parse_multi_pos_read(
    const uint8_t *frame,
    size_t len,
    hiwonder_bus_servo_position_t *out,
    size_t out_capacity,
    size_t *out_count);

#ifdef __cplusplus
}
#endif

#endif
