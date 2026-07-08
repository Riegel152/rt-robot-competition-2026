#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
MAIX_IP="${MAIX_IP:-10.103.141.1}"
RK_USB_IP="${RK_USB_IP:-10.103.141.100}"
MAIX_INSTALLER_URL="${MAIX_INSTALLER_URL:-http://${RK_USB_IP}:18080/install_maixcampro_from_rk.sh}"
STM32_PORT="${STM32_PORT:-/dev/ttyCH341USB0}"
DURATION_SECONDS="${DURATION_SECONDS:-60}"
INTERVAL_SECONDS="${INTERVAL_SECONDS:-5}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-1}"
WRITE_RECORD=0
RECORD_FILE=""

usage() {
  cat <<'EOF'
Usage: ./scripts/watch_hardware_bringup.sh [--write-record] [--duration=SECONDS] [--interval=SECONDS]

Read-only hardware bring-up watcher for MaixCAM Pro, STM32 chassis feedback,
and SLAM odometry prerequisites. It does not start nodes and does not publish
motion commands.
EOF
}

for arg in "$@"; do
  case "$arg" in
    --write-record)
      WRITE_RECORD=1
      ;;
    --record-file=*)
      WRITE_RECORD=1
      RECORD_FILE="${arg#*=}"
      ;;
    --duration=*)
      DURATION_SECONDS="${arg#*=}"
      ;;
    --interval=*)
      INTERVAL_SECONDS="${arg#*=}"
      ;;
    --sample=*)
      SAMPLE_SECONDS="${arg#*=}"
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "unknown argument: $arg" >&2
      usage >&2
      exit 2
      ;;
  esac
done

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null 2>&1 || true
set -u
source "$PROJECT_ROOT/scripts/lib_serial_helpers.sh"

if [ "$WRITE_RECORD" = "1" ]; then
  if [ -z "$RECORD_FILE" ]; then
    mkdir -p "$PROJECT_ROOT/docs/03_test_records"
    RECORD_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_hardware_bringup_watch.md"
  fi
  exec > >(tee "$RECORD_FILE") 2>&1
fi

topic_exists() {
  rostopic list 2>/dev/null | grep -qx "$1"
}

topic_has_sample() {
  python3 - "$1" "$SAMPLE_SECONDS" <<'PY' >/dev/null 2>&1
import sys

import rospy

topic = sys.argv[1]
seconds = float(sys.argv[2])

rospy.init_node("rt_robot_watch_topic_probe", anonymous=True, disable_signals=True)
try:
    rospy.wait_for_message(topic, rospy.AnyMsg, timeout=seconds)
except Exception:
    sys.exit(1)
sys.exit(0)
PY
}

json_status_line() {
  local topic="$1"
  local label="$2"
  python3 - "$topic" "$SAMPLE_SECONDS" "$label" <<'PY' 2>/dev/null || true
import json
import sys
import time

import rospy
from std_msgs.msg import String

topic = sys.argv[1]
seconds = float(sys.argv[2])
label = sys.argv[3]
messages = []

def on_msg(msg):
    messages.append(msg.data)

rospy.init_node("rt_robot_watch_string_status", anonymous=True, disable_signals=True)
rospy.Subscriber(topic, String, on_msg, queue_size=5)
deadline = time.time() + seconds
while time.time() < deadline and not messages and not rospy.is_shutdown():
    time.sleep(0.05)

if not messages:
    print("%s=no_sample" % label)
    sys.exit(0)

try:
    obj = json.loads(messages[-1])
except Exception:
    print("%s=raw:%s" % (label, messages[-1][:160]))
    sys.exit(0)

keys = [
    "state", "connected", "message_count", "detection_count",
    "serial_ready", "tx_count", "rx_line_count", "base_state_count",
    "heartbeat_ok", "last_error",
]
parts = []
for key in keys:
    if key in obj:
        parts.append("%s=%r" % (key, obj[key]))
print("%s=%s" % (label, " ".join(parts) if parts else "json"))
PY
}

http_probe() {
  python3 - "$MAIX_INSTALLER_URL" <<'PY' 2>/dev/null || true
import sys
import urllib.request

url = sys.argv[1]
try:
    with urllib.request.urlopen(url, timeout=2) as response:
        print("installer_http=%s content_length=%s" % (
            response.status,
            response.headers.get("Content-Length", "unknown"),
        ))
except Exception as exc:
    print("installer_http=fail error=%s" % exc)
PY
}

tf_probe() {
  local target_frame="$1"
  local source_frame="$2"
  python3 - "$target_frame" "$source_frame" <<'PY' >/dev/null 2>&1
import sys
import time

import rospy
import tf2_ros

target = sys.argv[1]
source = sys.argv[2]

rospy.init_node("rt_robot_watch_tf_probe", anonymous=True, disable_signals=True)
buffer = tf2_ros.Buffer()
tf2_ros.TransformListener(buffer)
deadline = time.time() + 1.0
while time.time() < deadline and not rospy.is_shutdown():
    try:
        buffer.lookup_transform(target, source, rospy.Time(0), rospy.Duration(0.1))
        sys.exit(0)
    except Exception:
        time.sleep(0.05)
sys.exit(1)
PY
}

one_snapshot() {
  local stamp
  stamp="$(date -Is)"
  printf '\n## Snapshot %s\n' "$stamp"

  if rosnode list >/dev/null 2>&1; then
    echo "ros_master=ok"
  else
    echo "ros_master=missing"
  fi

  echo
  echo "### MaixCAM"
  if ip -br addr 2>/dev/null | grep -q "$RK_USB_IP"; then
    echo "rk_usb_ip=present $RK_USB_IP"
  else
    echo "rk_usb_ip=missing $RK_USB_IP"
  fi
  if ping -c 1 -W 1 "$MAIX_IP" >/dev/null 2>&1; then
    echo "maix_ping=ok $MAIX_IP"
  else
    echo "maix_ping=fail $MAIX_IP"
  fi
  http_probe
  if ss -tn 2>/dev/null | grep -q 'ESTAB.*:9100'; then
    echo "bridge_tcp=established"
    ss -tnp 2>/dev/null | grep ':9100' || true
  elif ss -ltn 2>/dev/null | grep -q ':9100'; then
    echo "bridge_tcp=listening_no_client"
  else
    echo "bridge_tcp=not_listening"
  fi
  if topic_exists /vision/bridge_status; then
    json_status_line /vision/bridge_status vision_bridge_status
  else
    echo "vision_bridge_status=topic_missing"
  fi
  if topic_has_sample /vision/detections; then
    echo "vision_detections=sample"
  else
    echo "vision_detections=no_sample"
  fi

  echo
  echo "### STM32"
  mapfile -t stm32_candidates < <(rt_robot_stm32_serial_candidates)
  if [ "${#stm32_candidates[@]}" -gt 0 ]; then
    echo "stm32_candidates=${stm32_candidates[*]}"
  else
    echo "stm32_candidates=none"
  fi
  if [ -e "$STM32_PORT" ]; then
    echo "stm32_port=present $STM32_PORT"
  else
    echo "stm32_port=missing $STM32_PORT"
  fi
  if topic_exists /stm32/bridge_status; then
    json_status_line /stm32/bridge_status stm32_bridge_status
  else
    echo "stm32_bridge_status=topic_missing"
  fi
  if topic_has_sample /base/state; then
    echo "base_state=sample"
  else
    echo "base_state=no_sample"
  fi
  if topic_has_sample /odom; then
    echo "odom=sample"
  else
    echo "odom=no_sample"
  fi

  echo
  echo "### SLAM"
  if topic_has_sample /scan; then
    echo "scan=sample"
  else
    echo "scan=no_sample"
  fi
  if tf_probe base_link laser_link; then
    echo "tf_base_to_laser=ok"
  else
    echo "tf_base_to_laser=missing"
  fi
  if tf_probe odom base_link; then
    echo "tf_odom_to_base=ok"
  else
    echo "tf_odom_to_base=missing"
  fi
}

echo "# RT Robot Hardware Bring-Up Watch"
echo
echo "- Generated: $(date -Is)"
echo "- Project: $PROJECT_ROOT"
echo "- Duration: ${DURATION_SECONDS}s"
echo "- Interval: ${INTERVAL_SECONDS}s"
echo "- Sample: ${SAMPLE_SECONDS}s"
echo "- Maix installer: $MAIX_INSTALLER_URL"
echo
echo "This watcher is read-only and publishes no motion commands."

deadline=$((SECONDS + DURATION_SECONDS))
while true; do
  one_snapshot
  if [ "$SECONDS" -ge "$deadline" ]; then
    break
  fi
  sleep "$INTERVAL_SECONDS"
done

echo
echo "## Next Actions"
echo "MaixCAM install/start command:"
echo "  wget -O - ${MAIX_INSTALLER_URL} | sh"
echo "STM32 loopback command after physically shorting USB-UART TX/RX:"
echo "  PORT=${STM32_PORT} ./scripts/test_stm32_usb_uart_loopback.sh"
echo "Post-action verifier:"
echo "  ./scripts/verify_after_hardware_actions.sh --quick --write-record"

if [ "$WRITE_RECORD" = "1" ]; then
  echo
  echo "record: $RECORD_FILE"
fi
