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

roslaunch rt_robot_vision_bridge vision_reaction.launch \
  target_topic:=/vision/test_target \
  cmd_vel_topic:=/vision/test_reaction_cmd_vel \
  status_topic:=/vision/test_reaction_status \
  > "$LOG_DIR/vision_reaction.log" 2>&1 &
PIDS+=("$!")

sleep 2

python3 - <<'PY'
import sys
import time

import rospy
from geometry_msgs.msg import Twist
from rt_robot_msgs.msg import VisionDetection, VisionDetections
from std_msgs.msg import String

cmds = []
statuses = []


def on_cmd(msg):
    cmds.append(msg)


def on_status(msg):
    statuses.append(msg.data)


rospy.init_node('vision_reaction_smoke_test', anonymous=True)
cmd_sub = rospy.Subscriber('/vision/test_reaction_cmd_vel', Twist, on_cmd, queue_size=10)
status_sub = rospy.Subscriber('/vision/test_reaction_status', String, on_status, queue_size=10)
pub = rospy.Publisher('/vision/test_target', VisionDetections, queue_size=10)
time.sleep(0.5)

msg = VisionDetections()
msg.header.frame_id = 'maixcampro'
msg.detections = [
    VisionDetection(label='target', score=0.95, x=220, y=80, width=40, height=40),
]

for _ in range(12):
    msg.header.stamp = rospy.Time.now()
    pub.publish(msg)
    time.sleep(0.1)

deadline = time.time() + 3.0
while time.time() < deadline and not cmds:
    time.sleep(0.05)

if not cmds:
    print('NO_CMD')
    sys.exit(2)

cmd = cmds[-1]
print('CMD vx=%.3f wz=%.3f' % (cmd.linear.x, cmd.angular.z))
if statuses:
    print('STATUS', statuses[-1])

if cmd.linear.x <= 0.0 or cmd.angular.z >= 0.0:
    sys.exit(3)
PY

echo "logs: $LOG_DIR"
