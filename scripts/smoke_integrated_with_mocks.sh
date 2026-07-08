#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null

if rosnode list 2>/dev/null | grep -qx '/stm32_serial_bridge' && [ "${ALLOW_EXISTING_STM32:-0}" != "1" ]; then
  echo "Refusing to run mock integration while /stm32_serial_bridge already exists."
  echo "Stop the real bridge first, or set ALLOW_EXISTING_STM32=1 if you know it is a mock."
  exit 2
fi

LOG_DIR="$PROJECT_ROOT/logs/smoke"
mkdir -p "$LOG_DIR"

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do
    kill "$pid" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT

roslaunch rt_robot_bringup integration_mock.launch > "$LOG_DIR/integration_mock.log" 2>&1 &
PIDS+=("$!")

sleep 7

python3 - <<'PY'
import sys
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rt_robot_msgs.msg import BaseState, VisionDetection, VisionDetections
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

cmds = []


def on_cmd(msg):
    if abs(msg.linear.x) > 0.01 or abs(msg.linear.y) > 0.01 or abs(msg.angular.z) > 0.01:
        cmds.append(msg)


def publish_target(pub):
    msg = VisionDetections()
    msg.header.frame_id = 'maixcampro'
    msg.detections = [
        VisionDetection(label='target', score=0.95, x=220, y=80, width=40, height=40),
    ]
    end = time.time() + 2.0
    while time.time() < end:
        msg.header.stamp = rospy.Time.now()
        pub.publish(msg)
        time.sleep(0.1)


rospy.init_node('integrated_mock_smoke_test', anonymous=True)
cmd_sub = rospy.Subscriber('/cmd_vel', Twist, on_cmd, queue_size=10)
target_pub = rospy.Publisher('/vision/test_target', VisionDetections, queue_size=10)
time.sleep(0.5)

scan = rospy.wait_for_message('/scan', LaserScan, timeout=5.0)
odom = rospy.wait_for_message('/odom', Odometry, timeout=5.0)
state = rospy.wait_for_message('/base/state', BaseState, timeout=5.0)
tf_msg = rospy.wait_for_message('/tf', TFMessage, timeout=5.0)
map_msg = rospy.wait_for_message('/map', OccupancyGrid, timeout=10.0)

publish_target(target_pub)
deadline = time.time() + 3.0
while time.time() < deadline and not cmds:
    time.sleep(0.05)

if not cmds:
    print('NO_CMD_VEL_FROM_VISION_REACTION')
    sys.exit(3)

cmd = cmds[-1]
print('INTEGRATED_OK')
print('SCAN ranges=%d frame=%s' % (len(scan.ranges), scan.header.frame_id))
print('ODOM frame=%s child=%s' % (odom.header.frame_id, odom.child_frame_id))
print('BASE_STATE battery=%.2f estop=%s' % (state.battery, state.estop))
print('TF transforms=%d' % len(tf_msg.transforms))
print('MAP %dx%d resolution=%.3f' % (map_msg.info.width, map_msg.info.height, map_msg.info.resolution))
print('CMD_VEL vx=%.3f vy=%.3f wz=%.3f' % (cmd.linear.x, cmd.linear.y, cmd.angular.z))
PY

echo "logs: $LOG_DIR"
