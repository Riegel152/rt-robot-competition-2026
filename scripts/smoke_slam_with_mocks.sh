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

roslaunch rt_robot_lidar n10p_sim.launch > "$LOG_DIR/slam_fake_scan.log" 2>&1 &
PIDS+=("$!")

roslaunch rt_robot_stm32_bridge stm32_bridge.launch mock_without_serial:=true force_mock:=true > "$LOG_DIR/slam_stm32_mock.log" 2>&1 &
PIDS+=("$!")

sleep 3

roslaunch rt_robot_navigation slam_gmapping.launch start_lidar:=false > "$LOG_DIR/slam_gmapping.log" 2>&1 &
PIDS+=("$!")

sleep 6

echo "== Topics =="
rostopic list | grep -E '^/(scan|odom|tf|map)$' || true

python3 - <<'PY'
import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

rospy.init_node('slam_mock_smoke_summary', anonymous=True)
scan = rospy.wait_for_message('/scan', LaserScan, timeout=5.0)
odom = rospy.wait_for_message('/odom', Odometry, timeout=5.0)
tf_msg = rospy.wait_for_message('/tf', TFMessage, timeout=5.0)
map_msg = rospy.wait_for_message('/map', OccupancyGrid, timeout=8.0)

print('SLAM_MOCK_OK')
print('SCAN ranges=%d frame=%s' % (len(scan.ranges), scan.header.frame_id))
print('ODOM frame=%s child=%s' % (odom.header.frame_id, odom.child_frame_id))
print('TF transforms=%d' % len(tf_msg.transforms))
print('MAP %dx%d resolution=%.3f' % (map_msg.info.width, map_msg.info.height, map_msg.info.resolution))
PY

echo "logs: $LOG_DIR"
