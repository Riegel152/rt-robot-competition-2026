#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
SCAN_TOPIC="${SCAN_TOPIC:-/scan}"
ODOM_TOPIC="${ODOM_TOPIC:-/odom}"
MAP_TOPIC="${MAP_TOPIC:-/map}"
STM32_STATUS_TOPIC="${STM32_STATUS_TOPIC:-/stm32/bridge_status}"
BASE_FRAME="${BASE_FRAME:-base_link}"
LASER_FRAME="${LASER_FRAME:-laser_link}"
ODOM_FRAME="${ODOM_FRAME:-odom}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-3}"
ROS_QUERY_TIMEOUT_SECONDS="${ROS_QUERY_TIMEOUT_SECONDS:-3}"
TOPIC_PROBE_TIMEOUT_SECONDS="${TOPIC_PROBE_TIMEOUT_SECONDS:-8}"
TF_PROBE_TIMEOUT_SECONDS="${TF_PROBE_TIMEOUT_SECONDS:-8}"
REQUIRE_REAL_STM32_ODOM="${REQUIRE_REAL_STM32_ODOM:-1}"
ALLOW_MOCK_ODOM="${ALLOW_MOCK_ODOM:-0}"
FAIL=0

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null 2>&1 || true
set -u
source "$PROJECT_ROOT/scripts/lib_laser_tf_args.sh"

section() {
  printf '\n== %s ==\n' "$1"
}

pass() {
  printf '[PASS] %s\n' "$1"
}

warn() {
  printf '[WARN] %s\n' "$1"
}

missing() {
  printf '[MISSING] %s\n' "$1"
  FAIL=1
}

topic_exists() {
  timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rostopic list 2>/dev/null | grep -qx "$1"
}

json_status_field() {
  local topic="$1"
  local key="$2"

  timeout -k 1s "${TOPIC_PROBE_TIMEOUT_SECONDS}s" python3 - "$topic" "$SAMPLE_SECONDS" "$key" <<'PY' 2>/dev/null || true
import json
import sys
import time

import rospy
from std_msgs.msg import String

topic = sys.argv[1]
seconds = float(sys.argv[2])
key = sys.argv[3]
messages = []

def on_msg(msg):
    messages.append(msg.data)

rospy.init_node("slam_readiness_status_field", anonymous=True, disable_signals=True)
sub = rospy.Subscriber(topic, String, on_msg, queue_size=5)
deadline = time.time() + seconds
while time.time() < deadline and not messages and not rospy.is_shutdown():
    time.sleep(0.05)

if not messages:
    sys.exit(1)

try:
    value = json.loads(messages[-1]).get(key, "")
except Exception:
    sys.exit(1)

if isinstance(value, bool):
    print("true" if value else "false")
elif value is None:
    print("")
else:
    print(value)
PY
}

positive_int() {
  case "${1:-}" in
    ''|*[!0-9]*)
      return 1
      ;;
    *)
      [ "$1" -gt 0 ]
      ;;
  esac
}

STM32_BRIDGE_MODE=""
STM32_BRIDGE_SERIAL_READY=""
STM32_BRIDGE_RX_LINE_COUNT=""
STM32_BRIDGE_BASE_STATE_COUNT=""

load_stm32_bridge_status() {
  STM32_BRIDGE_MODE=""
  STM32_BRIDGE_SERIAL_READY=""
  STM32_BRIDGE_RX_LINE_COUNT=""
  STM32_BRIDGE_BASE_STATE_COUNT=""
  if ! topic_exists "$STM32_STATUS_TOPIC"; then
    return
  fi
  STM32_BRIDGE_MODE="$(json_status_field "$STM32_STATUS_TOPIC" mode)"
  STM32_BRIDGE_SERIAL_READY="$(json_status_field "$STM32_STATUS_TOPIC" serial_ready)"
  STM32_BRIDGE_RX_LINE_COUNT="$(json_status_field "$STM32_STATUS_TOPIC" rx_line_count)"
  STM32_BRIDGE_BASE_STATE_COUNT="$(json_status_field "$STM32_STATUS_TOPIC" base_state_count)"
}

stm32_bridge_has_real_feedback() {
  [ "$STM32_BRIDGE_MODE" = "serial" ] &&
    [ "$STM32_BRIDGE_SERIAL_READY" = "true" ] &&
    positive_int "$STM32_BRIDGE_RX_LINE_COUNT" &&
    positive_int "$STM32_BRIDGE_BASE_STATE_COUNT"
}

stm32_bridge_is_mock_or_unproven() {
  case "$STM32_BRIDGE_MODE" in
    force_mock|mock_without_serial|serial_open_failed)
      return 0
      ;;
  esac
  [ "$STM32_BRIDGE_SERIAL_READY" = "false" ]
}

sample_scan() {
  timeout -k 1s "${TOPIC_PROBE_TIMEOUT_SECONDS}s" python3 - "$SCAN_TOPIC" "$SAMPLE_SECONDS" <<'PY'
import math
import sys
import time

import rospy
from sensor_msgs.msg import LaserScan

topic = sys.argv[1]
seconds = float(sys.argv[2])
samples = []


def on_scan(msg):
    samples.append(msg)


rospy.init_node("slam_readiness_scan_probe", anonymous=True, disable_signals=True)
sub = rospy.Subscriber(topic, LaserScan, on_scan, queue_size=5)
deadline = time.time() + seconds
while time.time() < deadline and len(samples) < 5 and not rospy.is_shutdown():
    time.sleep(0.05)

if not samples:
    print("SCAN_SAMPLE_MISSING")
    sys.exit(2)

msg = samples[-1]
finite = sum(1 for value in msg.ranges if math.isfinite(value))
print("SCAN_SAMPLE_OK count=%d frame=%s ranges=%d finite=%d angle_min=%.3f angle_max=%.3f range_min=%.3f range_max=%.3f" % (
    len(samples),
    msg.header.frame_id,
    len(msg.ranges),
    finite,
    msg.angle_min,
    msg.angle_max,
    msg.range_min,
    msg.range_max,
))
if len(msg.ranges) <= 0 or finite <= 0:
    sys.exit(3)
PY
}

sample_odom() {
  timeout -k 1s "${TOPIC_PROBE_TIMEOUT_SECONDS}s" python3 - "$ODOM_TOPIC" "$SAMPLE_SECONDS" <<'PY'
import sys
import time

import rospy
from nav_msgs.msg import Odometry

topic = sys.argv[1]
seconds = float(sys.argv[2])
samples = []


def on_odom(msg):
    samples.append(msg)


rospy.init_node("slam_readiness_odom_probe", anonymous=True, disable_signals=True)
sub = rospy.Subscriber(topic, Odometry, on_odom, queue_size=5)
deadline = time.time() + seconds
while time.time() < deadline and len(samples) < 3 and not rospy.is_shutdown():
    time.sleep(0.05)

if not samples:
    print("ODOM_SAMPLE_MISSING")
    sys.exit(2)

msg = samples[-1]
print("ODOM_SAMPLE_OK count=%d frame=%s child=%s x=%.3f y=%.3f" % (
    len(samples),
    msg.header.frame_id,
    msg.child_frame_id,
    msg.pose.pose.position.x,
    msg.pose.pose.position.y,
))
PY
}

check_tf() {
  local from_frame="$1"
  local to_frame="$2"
  local label="$3"

  if timeout -k 1s "${TF_PROBE_TIMEOUT_SECONDS}s" python3 - "$from_frame" "$to_frame" <<'PY' >/tmp/rt_robot_tf_check.txt 2>&1; then
import sys
import time

import rospy
import tf2_ros

target = sys.argv[1]
source = sys.argv[2]

rospy.init_node("slam_readiness_tf_probe", anonymous=True, disable_signals=True)
buffer = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(buffer)

deadline = time.time() + 3.0
last_error = ""
while time.time() < deadline and not rospy.is_shutdown():
    try:
        transform = buffer.lookup_transform(target, source, rospy.Time(0), rospy.Duration(0.1))
        t = transform.transform.translation
        r = transform.transform.rotation
        print("TF_OK target=%s source=%s xyz=%.4f,%.4f,%.4f quat=%.4f,%.4f,%.4f,%.4f" % (
            target, source, t.x, t.y, t.z, r.x, r.y, r.z, r.w
        ))
        sys.exit(0)
    except Exception as exc:
        last_error = str(exc)
        time.sleep(0.05)

print("TF_MISSING target=%s source=%s error=%s" % (target, source, last_error))
sys.exit(2)
PY
    pass "$label TF is available: $from_frame -> $to_frame"
    sed -n '1,8p' /tmp/rt_robot_tf_check.txt || true
  else
    missing "$label TF is missing: $from_frame -> $to_frame"
    sed -n '1,8p' /tmp/rt_robot_tf_check.txt || true
  fi
}

section "Static Files"
if [ -f "$PROJECT_ROOT/ros_ws/src/rt_robot_navigation/launch/slam_gmapping.launch" ]; then
  pass "slam_gmapping.launch exists"
else
  missing "slam_gmapping.launch is missing"
fi

if [ -f "$PROJECT_ROOT/ros_ws/src/rt_robot_lidar/launch/n10p.launch" ]; then
  pass "n10p.launch exists"
else
  missing "n10p.launch is missing"
fi

section "LiDAR Device"
if [ -e /dev/wheeltec_lidar ]; then
  pass "/dev/wheeltec_lidar exists"
  ls -l /dev/wheeltec_lidar || true
else
  missing "/dev/wheeltec_lidar is missing"
fi

shopt -s nullglob
TTY_DEVICES=(/dev/ttyUSB* /dev/ttyACM*)
if [ "${#TTY_DEVICES[@]}" -gt 0 ]; then
  pass "candidate serial devices: ${TTY_DEVICES[*]}"
else
  warn "no /dev/ttyUSB* or /dev/ttyACM* devices are present"
fi

section "ROS Runtime"
if timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rosnode list >/dev/null 2>&1; then
  pass "ROS master is reachable"
else
  missing "ROS master is not reachable"
fi
load_stm32_bridge_status

section "Scan"
if topic_exists "$SCAN_TOPIC"; then
  pass "$SCAN_TOPIC exists"
  if sample_scan; then
    pass "$SCAN_TOPIC publishes usable LaserScan samples"
  else
    missing "$SCAN_TOPIC did not produce usable LaserScan samples"
  fi
else
  missing "$SCAN_TOPIC is missing"
fi

section "Odometry"
if topic_exists "$ODOM_TOPIC"; then
  pass "$ODOM_TOPIC exists"
  if sample_odom; then
    if [ "$REQUIRE_REAL_STM32_ODOM" = "1" ] && [ "$ALLOW_MOCK_ODOM" != "1" ]; then
      if stm32_bridge_has_real_feedback; then
        pass "$ODOM_TOPIC publishes usable real STM32 Odometry samples"
      elif topic_exists "$STM32_STATUS_TOPIC"; then
        if stm32_bridge_is_mock_or_unproven; then
          missing "$ODOM_TOPIC publishes samples, but they are from mock/unproven STM32 bridge mode=${STM32_BRIDGE_MODE:-unknown} serial_ready=${STM32_BRIDGE_SERIAL_READY:-unknown}"
        else
          missing "$ODOM_TOPIC publishes samples, but real STM32 feedback is not proven: mode=${STM32_BRIDGE_MODE:-unknown} serial_ready=${STM32_BRIDGE_SERIAL_READY:-unknown} rx_line_count=${STM32_BRIDGE_RX_LINE_COUNT:-unknown} base_state_count=${STM32_BRIDGE_BASE_STATE_COUNT:-unknown}"
        fi
      else
        missing "$ODOM_TOPIC publishes samples, but $STM32_STATUS_TOPIC is missing so real STM32 feedback is not proven"
      fi
    else
      warn "$ODOM_TOPIC publishes usable Odometry samples; mock odom is allowed for this bench run"
    fi
  else
    missing "$ODOM_TOPIC did not produce usable Odometry samples"
  fi
else
  missing "$ODOM_TOPIC is missing"
fi

section "STM32 Odom Source"
echo "require_real_stm32_odom=$REQUIRE_REAL_STM32_ODOM"
echo "allow_mock_odom=$ALLOW_MOCK_ODOM"
if topic_exists "$STM32_STATUS_TOPIC"; then
  echo "bridge_mode=${STM32_BRIDGE_MODE:-unknown}"
  echo "serial_ready=${STM32_BRIDGE_SERIAL_READY:-unknown}"
  echo "rx_line_count=${STM32_BRIDGE_RX_LINE_COUNT:-unknown}"
  echo "base_state_count=${STM32_BRIDGE_BASE_STATE_COUNT:-unknown}"
else
  warn "STM32 bridge status topic is missing: $STM32_STATUS_TOPIC"
fi

section "TF"
section "LiDAR Mount Config"
rt_robot_print_laser_mount_status
if [ "${LIDAR_MOUNT_MEASURED:-0}" = "1" ]; then
  pass "LiDAR mount transform is marked measured"
else
  warn "LiDAR mount transform is still a bring-up default; measure configs/lidar/mount.env before final mapping/navigation"
fi

section "TF"
check_tf "$BASE_FRAME" "$LASER_FRAME" "base-to-laser"
check_tf "$ODOM_FRAME" "$BASE_FRAME" "odom-to-base"

section "Map"
if topic_exists "$MAP_TOPIC"; then
  pass "$MAP_TOPIC exists"
else
  warn "$MAP_TOPIC is not live yet; this is expected before gmapping starts"
fi

section "Next Commands"
cat <<EOF
If the LiDAR device is missing:
  ./scripts/preflight_real_hardware.sh
  ./scripts/install_n10p_udev.sh

For separate bring-up when the LiDAR is already publishing $SCAN_TOPIC:
  ./scripts/start_base_to_laser_tf.sh
  ./scripts/start_slam_mapping.sh start_lidar:=false start_static_laser_tf:=false

For one-shot mapping startup when no LiDAR or static TF process is running:
  ./scripts/start_slam_mapping.sh start_lidar:=true lidar_serial_port:=/dev/wheeltec_lidar start_static_laser_tf:=true

After mapping:
  ./scripts/save_slam_map.sh map_name:=indoor_01
EOF

if [ "$FAIL" -eq 0 ]; then
  printf '\nSLAM_READINESS_OK\n'
else
  printf '\nSLAM_READINESS_NOT_READY\n'
fi

exit "$FAIL"
