#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
PORT="${PORT:-${STM32_PORT:-/dev/ttyCH341USB0}}"
BAUDRATE="${BAUDRATE:-115200}"
TIMEOUT_SECONDS="${TIMEOUT_SECONDS:-2}"
MESSAGE="${MESSAGE:-RT_ROBOT_LOOPBACK_TEST}"

cd "$PROJECT_ROOT"
source "$PROJECT_ROOT/scripts/lib_serial_helpers.sh"

if [ ! -e "$PORT" ]; then
  echo "LOOPBACK_FAIL missing port: $PORT"
  exit 2
fi

if rt_robot_is_lidar_serial "$PORT"; then
  echo "LOOPBACK_FAIL refusing to test LiDAR serial port as STM32: $PORT"
  exit 2
fi

cat <<EOF
STM32 USB-UART loopback test
PORT=$PORT
BAUDRATE=$BAUDRATE
TIMEOUT_SECONDS=$TIMEOUT_SECONDS

Hardware setup required:
  1. Disconnect this USB-UART adapter from the STM32 UART pins.
  2. Temporarily short the USB-UART TX and RX pins together.
  3. Keep GND untouched; do not short VCC to anything.

This test sends a short ASCII token and expects to read the same token back.
EOF

python3 - "$PORT" "$BAUDRATE" "$TIMEOUT_SECONDS" "$MESSAGE" <<'PY'
import sys
import time

import serial

port = sys.argv[1]
baudrate = int(sys.argv[2])
timeout_seconds = float(sys.argv[3])
message = (sys.argv[4] + "_%d" % int(time.time())).encode("ascii")
payload = message + b"\r\n"

try:
    ser = serial.Serial(
        port=port,
        baudrate=baudrate,
        timeout=0.05,
        write_timeout=0.5,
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
    print("LOOPBACK_FAIL open_error=%s" % exc)
    raise SystemExit(2)

received = bytearray()
try:
    ser.write(payload)
    ser.flush()
    deadline = time.time() + timeout_seconds
    while time.time() < deadline:
        chunk = ser.read(256)
        if chunk:
            received.extend(chunk)
            if message in received:
                break
finally:
    ser.close()

print("sent=%r" % payload)
print("received_bytes=%d" % len(received))
if received:
    print("received_text=%r" % bytes(received).decode("utf-8", errors="replace"))
    print("received_hex=%s" % bytes(received[:200]).hex(" "))

if message in received:
    print("LOOPBACK_OK")
    raise SystemExit(0)

print("LOOPBACK_FAIL token_not_echoed")
raise SystemExit(1)
PY
