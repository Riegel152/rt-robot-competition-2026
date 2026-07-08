#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null

if rosnode list 2>/dev/null | grep -qx '/stm32_serial_bridge'; then
  echo "Refusing to run PTY smoke test while /stm32_serial_bridge already exists."
  exit 2
fi

python3 - <<'PY'
import json
import os
import pty
import select
import subprocess
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rt_robot_msgs.msg import BaseState
from tf2_msgs.msg import TFMessage


PROJECT_ROOT = '/home/zonesion/Desktop/rt_robot_competition_2026'
LOG_PATH = PROJECT_ROOT + '/logs/smoke/stm32_serial_pty.log'
os.makedirs(os.path.dirname(LOG_PATH), exist_ok=True)

master_fd, slave_fd = pty.openpty()
slave_name = os.ttyname(slave_fd)
os.set_blocking(master_fd, False)

received_lines = []
stop = threading.Event()


def emulator():
    seq = 0
    buf = b''
    next_state = 0.0
    while not stop.is_set():
        now = time.time()
        if now >= next_state:
            payload = {
                'type': 'base_state',
                'x': 1.23,
                'y': -0.45,
                'yaw': 0.12,
                'battery': 12.4,
                'estop': False,
                'vx': 0.02,
                'vy': 0.0,
                'wz': 0.01,
                'seq': seq,
            }
            os.write(master_fd, (json.dumps(payload, separators=(',', ':')) + '\n').encode('utf-8'))
            seq += 1
            next_state = now + 0.05

        readable, _, _ = select.select([master_fd], [], [], 0.02)
        if master_fd in readable:
            try:
                chunk = os.read(master_fd, 4096)
            except BlockingIOError:
                chunk = b''
            if chunk:
                buf += chunk
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    text = line.decode('utf-8', 'replace').strip()
                    if text:
                        received_lines.append(text)


thread = threading.Thread(target=emulator, daemon=True)
thread.start()

launch = subprocess.Popen(
    [
        'roslaunch',
        'rt_robot_stm32_bridge',
        'stm32_bridge.launch',
        'port:=' + slave_name,
        'mock_without_serial:=false',
        'command_hz:=20.0',
        'heartbeat_timeout:=1.0',
    ],
    stdout=open(LOG_PATH, 'w'),
    stderr=subprocess.STDOUT,
)

try:
    rospy.init_node('stm32_serial_pty_smoke_test', anonymous=True)
    cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    state = rospy.wait_for_message('/base/state', BaseState, timeout=8.0)
    odom = rospy.wait_for_message('/odom', Odometry, timeout=8.0)
    tf_msg = rospy.wait_for_message('/tf', TFMessage, timeout=8.0)

    cmd = Twist()
    cmd.linear.x = 0.11
    cmd.linear.y = -0.02
    cmd.angular.z = 0.22
    end = time.time() + 1.2
    while time.time() < end:
        cmd_pub.publish(cmd)
        time.sleep(0.05)

    deadline = time.time() + 3.0
    parsed = None
    while time.time() < deadline and parsed is None:
        for line in list(received_lines):
            try:
                payload = json.loads(line)
            except Exception:
                continue
            if payload.get('type') == 'cmd_vel' and payload.get('enable') is True:
                parsed = payload
                break
        time.sleep(0.05)

    if parsed is None:
        print('NO_ENABLED_CMD_VEL_JSON')
        print('received_lines=%s' % received_lines[-5:])
        sys.exit(3)

    if abs(float(parsed.get('vx', 0.0)) - 0.11) > 0.03:
        print('BAD_VX', parsed)
        sys.exit(4)
    if abs(float(parsed.get('vy', 0.0)) + 0.02) > 0.03:
        print('BAD_VY', parsed)
        sys.exit(5)
    if abs(float(parsed.get('wz', 0.0)) - 0.22) > 0.04:
        print('BAD_WZ', parsed)
        sys.exit(6)

    print('STM32_PTY_OK')
    print('SLAVE %s' % slave_name)
    print('BASE_STATE x=%.2f y=%.2f yaw=%.2f battery=%.2f estop=%s' % (
        state.x, state.y, state.yaw, state.battery, state.estop))
    print('ODOM frame=%s child=%s' % (odom.header.frame_id, odom.child_frame_id))
    print('TF transforms=%d' % len(tf_msg.transforms))
    print('SERIAL_CMD %s' % json.dumps(parsed, sort_keys=True))
    print('log: %s' % LOG_PATH)
finally:
    stop.set()
    try:
        launch.terminate()
        launch.wait(timeout=5.0)
    except Exception:
        launch.kill()
    os.close(master_fd)
    os.close(slave_fd)
PY
