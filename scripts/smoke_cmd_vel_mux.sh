#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null

LOG_DIR="$PROJECT_ROOT/logs/smoke"
mkdir -p "$LOG_DIR"

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do
    kill "$pid" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT

roslaunch rt_robot_bringup cmd_vel_mux.launch \
  navigation_topic:=/test/nav_cmd_vel \
  vision_topic:=/test/vision_cmd_vel \
  output_topic:=/test/cmd_vel \
  status_topic:=/test/cmd_vel_mux_status \
  mode_topic:=/test/cmd_vel_mux_mode \
  > "$LOG_DIR/cmd_vel_mux.log" 2>&1 &
PIDS+=("$!")

sleep 2

python3 - <<'PY'
import sys
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

cmds = []
statuses = []


def on_cmd(msg):
    cmds.append((time.time(), msg))


def on_status(msg):
    statuses.append(msg.data)


def publish_for(pub, msg, seconds=0.8, hz=20):
    end = time.time() + seconds
    sleep_time = 1.0 / hz
    while time.time() < end:
        pub.publish(msg)
        time.sleep(sleep_time)


def latest_after(start_time):
    for stamp, cmd in reversed(cmds):
        if stamp >= start_time:
            return cmd
    return None


rospy.init_node('cmd_vel_mux_smoke_test', anonymous=True)
nav_pub = rospy.Publisher('/test/nav_cmd_vel', Twist, queue_size=10)
vision_pub = rospy.Publisher('/test/vision_cmd_vel', Twist, queue_size=10)
status_sub = rospy.Subscriber('/test/cmd_vel_mux_status', String, on_status, queue_size=10)
cmd_sub = rospy.Subscriber('/test/cmd_vel', Twist, on_cmd, queue_size=10)
time.sleep(0.5)

nav = Twist()
nav.linear.x = 0.12
nav.angular.z = 0.10
start = time.time()
publish_for(nav_pub, nav)
time.sleep(0.3)
nav_out = latest_after(start)
if nav_out is None:
    print('NO_NAV_OUTPUT')
    sys.exit(2)

vision = Twist()
vision.linear.x = 0.05
vision.angular.z = -0.30
start = time.time()
publish_for(nav_pub, nav, seconds=0.2)
publish_for(vision_pub, vision)
time.sleep(0.3)
vision_out = latest_after(start)
if vision_out is None:
    print('NO_VISION_OUTPUT')
    sys.exit(3)

print('NAV_OUT vx=%.3f wz=%.3f' % (nav_out.linear.x, nav_out.angular.z))
print('VISION_OUT vx=%.3f wz=%.3f' % (vision_out.linear.x, vision_out.angular.z))
if statuses:
    print('STATUS', statuses[-1])

if abs(nav_out.linear.x - 0.12) > 0.02 or abs(nav_out.angular.z - 0.10) > 0.02:
    sys.exit(4)
if abs(vision_out.linear.x - 0.05) > 0.02 or abs(vision_out.angular.z + 0.30) > 0.02:
    sys.exit(5)
PY

echo "logs: $LOG_DIR"
