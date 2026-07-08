#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null

if rosnode list 2>/dev/null | grep -qx '/stm32_serial_bridge'; then
  echo "Refusing to run navigation mock test while /stm32_serial_bridge already exists."
  exit 2
fi

LOG_DIR="$PROJECT_ROOT/logs/smoke"
MAP_DIR="$LOG_DIR/nav_map"
mkdir -p "$MAP_DIR"

python3 - <<'PY'
from pathlib import Path

root = Path('/home/zonesion/Desktop/rt_robot_competition_2026/logs/smoke/nav_map')
pgm = root / 'empty_room.pgm'
yaml = root / 'empty_room.yaml'
width = 120
height = 120
pgm.write_text('P2\n%d %d\n255\n%s\n' % (width, height, ' '.join(['254'] * width * height)))
yaml.write_text(
    'image: empty_room.pgm\n'
    'resolution: 0.05\n'
    'origin: [-3.0, -3.0, 0.0]\n'
    'negate: 0\n'
    'occupied_thresh: 0.65\n'
    'free_thresh: 0.196\n'
)
PY

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do
    kill "$pid" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT

roslaunch rt_robot_lidar n10p_sim.launch > "$LOG_DIR/nav_fake_scan.log" 2>&1 &
PIDS+=("$!")

roslaunch rt_robot_stm32_bridge stm32_bridge.launch mock_without_serial:=true force_mock:=true > "$LOG_DIR/nav_stm32_mock.log" 2>&1 &
PIDS+=("$!")

sleep 3

roslaunch rt_robot_navigation move_base.launch \
  map_file:="$MAP_DIR/empty_room.yaml" \
  cmd_vel_topic:=/nav/cmd_vel \
  > "$LOG_DIR/nav_move_base.log" 2>&1 &
PIDS+=("$!")

sleep 7

python3 - <<'PY'
import math
import sys
import time

import rospy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Quaternion, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan

cmds = []


def on_cmd(msg):
    if abs(msg.linear.x) > 0.005 or abs(msg.linear.y) > 0.005 or abs(msg.angular.z) > 0.005:
        cmds.append(msg)


def yaw_to_quaternion(yaw):
    half = yaw * 0.5
    return Quaternion(0.0, 0.0, math.sin(half), math.cos(half))


rospy.init_node('navigation_mock_smoke_test', anonymous=True)
cmd_sub = rospy.Subscriber('/nav/cmd_vel', Twist, on_cmd, queue_size=10)
initial_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)

scan = rospy.wait_for_message('/scan', LaserScan, timeout=5.0)
odom = rospy.wait_for_message('/odom', Odometry, timeout=5.0)
map_msg = rospy.wait_for_message('/map', OccupancyGrid, timeout=8.0)

time.sleep(1.0)
initial = PoseWithCovarianceStamped()
initial.header.frame_id = 'map'
initial.header.stamp = rospy.Time.now()
initial.pose.pose.position.x = 0.0
initial.pose.pose.position.y = 0.0
initial.pose.pose.orientation = yaw_to_quaternion(0.0)
initial.pose.covariance[0] = 0.05
initial.pose.covariance[7] = 0.05
initial.pose.covariance[35] = 0.05

for _ in range(8):
    initial.header.stamp = rospy.Time.now()
    initial_pub.publish(initial)
    time.sleep(0.1)

goal = PoseStamped()
goal.header.frame_id = 'map'
goal.pose.position.x = 0.6
goal.pose.position.y = 0.0
goal.pose.orientation = yaw_to_quaternion(0.0)

for _ in range(5):
    goal.header.stamp = rospy.Time.now()
    goal_pub.publish(goal)
    time.sleep(0.2)

deadline = time.time() + 12.0
while time.time() < deadline and not cmds:
    time.sleep(0.05)

if not cmds:
    print('NO_NAV_CMD_VEL')
    sys.exit(3)

cmd = cmds[-1]
print('NAVIGATION_MOCK_OK')
print('SCAN ranges=%d frame=%s' % (len(scan.ranges), scan.header.frame_id))
print('ODOM frame=%s child=%s' % (odom.header.frame_id, odom.child_frame_id))
print('MAP %dx%d resolution=%.3f' % (map_msg.info.width, map_msg.info.height, map_msg.info.resolution))
print('NAV_CMD vx=%.3f vy=%.3f wz=%.3f' % (cmd.linear.x, cmd.linear.y, cmd.angular.z))
PY

echo "logs: $LOG_DIR"
