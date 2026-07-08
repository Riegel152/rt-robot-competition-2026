#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
PORT="${PORT:-${STM32_PORT:-/dev/ttyCH341USB0}}"
BAUDS="${BAUDS:-115200 921600 460800 230400 57600 38400 9600 1500000}"
PASSIVE_SECONDS="${PASSIVE_SECONDS:-1.0}"
RESPONSE_SECONDS="${RESPONSE_SECONDS:-1.0}"
ALLOW_LIDAR_PORT_AS_STM32="${ALLOW_LIDAR_PORT_AS_STM32:-0}"
TRY_START_RTTHREAD_TASK="${TRY_START_RTTHREAD_TASK:-0}"

if [ -f "$PROJECT_ROOT/scripts/lib_serial_helpers.sh" ]; then
  source "$PROJECT_ROOT/scripts/lib_serial_helpers.sh"
  if [ "$ALLOW_LIDAR_PORT_AS_STM32" != "1" ] && rt_robot_is_lidar_serial "$PORT"; then
    echo "refusing to probe LiDAR port as STM32: $PORT" >&2
    echo "Set PORT to the STM32 USB-UART device, usually /dev/ttyCH341USB* or /dev/ttyUSB*." >&2
    exit 2
  fi
fi

python3 - "$PORT" "$BAUDS" "$PASSIVE_SECONDS" "$RESPONSE_SECONDS" "$TRY_START_RTTHREAD_TASK" <<'PY'
import json
import sys
import time

import serial


port = sys.argv[1]
bauds = [int(item) for item in sys.argv[2].split()]
passive_seconds = float(sys.argv[3])
response_seconds = float(sys.argv[4])
try_start_task = sys.argv[5] == "1"


def read_for(ser, seconds):
    deadline = time.time() + seconds
    chunks = []
    while time.time() < deadline:
        data = ser.read(256)
        if data:
            chunks.append(data)
    return b"".join(chunks)


def show_bytes(label, data):
    print("%s_bytes=%d" % (label, len(data)))
    if not data:
        return
    sample = data[:400]
    print("%s_text=%r" % (label, sample.decode("utf-8", errors="replace")))
    print("%s_hex=%s" % (label, sample.hex(" ")))


probe_lines = [
    b"\r\n",
    b"help\r\n",
    b"version\r\n",
    b"list_device\r\n",
    b"rt_robot_chassis_task_status\r\n",
    (
        json.dumps(
            {
                "type": "cmd_vel",
                "seq": 1,
                "vx": 0.0,
                "vy": 0.0,
                "wz": 0.0,
                "enable": False,
            },
            separators=(",", ":"),
        )
        + "\n"
    ).encode("ascii"),
]

if try_start_task:
    probe_lines.extend([
        b"rt_robot_chassis_task_start\r\n",
        b"rt_robot_chassis_task_status\r\n",
    ])

print("STM32_SERIAL_PROBE port=%s" % port)
print("bauds=%s" % ",".join(str(item) for item in bauds))
print("note=only CRLF, RT-Thread shell queries, and enable:false zero cmd_vel are sent")
if try_start_task:
    print("note=TRY_START_RTTHREAD_TASK=1 also sends rt_robot_chassis_task_start")

for baud in bauds:
    print("\n== baud %d ==" % baud)
    try:
        ser = serial.Serial(
            port=port,
            baudrate=baud,
            timeout=0.05,
            write_timeout=0.2,
            rtscts=False,
            dsrdtr=False,
            xonxoff=False,
        )
        try:
            ser.setDTR(False)
            ser.setRTS(False)
        except Exception:
            pass
        try:
            ser.reset_input_buffer()
            ser.reset_output_buffer()
        except Exception:
            pass
    except Exception as exc:
        print("open_error=%s" % exc)
        continue

    try:
        passive = read_for(ser, passive_seconds)
        show_bytes("passive", passive)
        response = bytearray()
        for line in probe_lines:
            try:
                ser.write(line)
                ser.flush()
            except Exception as exc:
                print("write_error=%s" % exc)
                break
            time.sleep(0.1)
            response.extend(read_for(ser, response_seconds))
        show_bytes("response", bytes(response))
    finally:
        ser.close()
PY
