#!/usr/bin/env python3
import json
import math
import threading

import rospy
import tf2_ros
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rt_robot_msgs.msg import BaseState
from std_msgs.msg import String


def yaw_to_quaternion(yaw):
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


class Stm32SerialBridge:
    def __init__(self):
        self.port = rospy.get_param('~port', '/dev/ttyUSB1')
        self.baudrate = int(rospy.get_param('~baudrate', 115200))
        self.command_topic = rospy.get_param('~command_topic', '/cmd_vel')
        self.state_topic = rospy.get_param('~state_topic', '/base/state')
        self.odom_topic = rospy.get_param('~odom_topic', '/odom')
        self.status_topic = rospy.get_param('~status_topic', '/stm32/bridge_status')
        self.odom_frame = rospy.get_param('~odom_frame', 'odom')
        self.base_frame = rospy.get_param('~base_frame', 'base_link')
        self.command_hz = float(rospy.get_param('~command_hz', 20.0))
        self.loop_hz = float(rospy.get_param('~loop_hz', 50.0))
        self.status_interval = float(rospy.get_param('~status_interval', 1.0))
        self.command_timeout = float(rospy.get_param('~command_timeout', 0.5))
        self.heartbeat_timeout = float(rospy.get_param('~heartbeat_timeout', 0.5))
        self.require_heartbeat = bool(rospy.get_param('~require_heartbeat', True))
        self.publish_odom = bool(rospy.get_param('~publish_odom', True))
        self.publish_tf = bool(rospy.get_param('~publish_tf', True))
        self.mock_without_serial = bool(rospy.get_param('~mock_without_serial', False))
        self.force_mock = bool(rospy.get_param('~force_mock', False))

        self.lock = threading.Lock()
        self.last_cmd = Twist()
        self.last_cmd_time = None
        self.last_state_time = None
        self.last_estop = False
        self.seq = 0
        self.ser = None
        self.serial_ready = False
        self.mode = 'starting'
        self.tx_count = 0
        self.rx_line_count = 0
        self.invalid_line_count = 0
        self.ignored_line_count = 0
        self.base_state_count = 0
        self.last_command_enable = False
        self.last_raw_line = ''
        self.last_error = ''

        self.state_pub = rospy.Publisher(self.state_topic, BaseState, queue_size=10)
        self.odom_pub = rospy.Publisher(self.odom_topic, Odometry, queue_size=10)
        self.status_pub = rospy.Publisher(self.status_topic, String, queue_size=10, latch=True)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber(self.command_topic, Twist, self.on_cmd, queue_size=10)
        self.publish_status()

    def on_cmd(self, msg):
        with self.lock:
            self.last_cmd = msg
            self.last_cmd_time = rospy.Time.now()

    def open_serial(self):
        if self.force_mock:
            rospy.logwarn('STM32 force_mock enabled; not opening serial port %s', self.port)
            self.mode = 'force_mock'
            self.serial_ready = False
            self.last_error = 'force_mock enabled'
            self.publish_status()
            return False
        try:
            self.ser = serial.Serial(
                self.port,
                self.baudrate,
                timeout=0.02,
                write_timeout=0.1,
            )
            rospy.loginfo('opened STM32 serial port %s at %s baud', self.port, self.baudrate)
            self.mode = 'serial'
            self.serial_ready = True
            self.last_error = ''
            self.publish_status()
            return True
        except Exception as exc:
            self.mode = 'mock_without_serial' if self.mock_without_serial else 'serial_open_failed'
            self.serial_ready = False
            self.last_error = str(exc)
            self.publish_status()
            if self.mock_without_serial:
                rospy.logwarn('STM32 serial unavailable (%s); running mock state publisher', exc)
                return False
            raise

    def status_payload(self):
        now = rospy.Time.now()
        with self.lock:
            last_cmd_time = self.last_cmd_time
            last_state_time = self.last_state_time
            estop = self.last_estop

        last_cmd_age = None
        if last_cmd_time is not None:
            last_cmd_age = max(0.0, (now - last_cmd_time).to_sec())
        last_state_age = None
        if last_state_time is not None:
            last_state_age = max(0.0, (now - last_state_time).to_sec())

        heartbeat_ok = self.heartbeat_is_fresh(now)
        return {
            'stamp': now.to_sec(),
            'mode': self.mode,
            'serial_ready': self.serial_ready,
            'port': self.port,
            'baudrate': self.baudrate,
            'command_topic': self.command_topic,
            'state_topic': self.state_topic,
            'odom_topic': self.odom_topic,
            'status_topic': self.status_topic,
            'require_heartbeat': self.require_heartbeat,
            'heartbeat_ok': heartbeat_ok,
            'last_cmd_age': last_cmd_age,
            'last_state_age': last_state_age,
            'last_estop': estop,
            'tx_count': self.tx_count,
            'rx_line_count': self.rx_line_count,
            'invalid_line_count': self.invalid_line_count,
            'ignored_line_count': self.ignored_line_count,
            'base_state_count': self.base_state_count,
            'last_command_enable': self.last_command_enable,
            'last_raw_line': self.last_raw_line,
            'last_error': self.last_error,
        }

    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps(
            self.status_payload(), separators=(',', ':'), sort_keys=True)))

    def command_is_fresh(self, now):
        if self.last_cmd_time is None:
            return False
        return (now - self.last_cmd_time).to_sec() <= self.command_timeout

    def heartbeat_is_fresh(self, now):
        if not self.require_heartbeat:
            return True
        if self.last_state_time is None:
            return False
        return (now - self.last_state_time).to_sec() <= self.heartbeat_timeout

    def make_command(self):
        now = rospy.Time.now()
        with self.lock:
            cmd = self.last_cmd
            cmd_fresh = self.command_is_fresh(now)
            heartbeat_ok = self.heartbeat_is_fresh(now)
            estop = self.last_estop

        enable = bool(cmd_fresh and heartbeat_ok and not estop)
        vx = float(cmd.linear.x) if enable else 0.0
        vy = float(cmd.linear.y) if enable else 0.0
        wz = float(cmd.angular.z) if enable else 0.0
        self.seq += 1
        payload = {
            'type': 'cmd_vel',
            'seq': self.seq,
            'vx': vx,
            'vy': vy,
            'wz': wz,
            'enable': enable,
        }
        self.last_command_enable = enable
        return payload

    def send_command(self):
        if self.ser is None:
            return
        payload = self.make_command()
        line = (json.dumps(payload, separators=(',', ':')) + '\n').encode('utf-8')
        try:
            self.ser.write(line)
            self.tx_count += 1
        except Exception as exc:
            self.last_error = str(exc)
            self.publish_status()
            rospy.logerr_throttle(2.0, 'STM32 serial write failed: %s', exc)

    def handle_line(self, raw):
        try:
            text = raw.decode('utf-8', 'replace').strip()
        except AttributeError:
            text = str(raw).strip()
        if not text:
            return
        self.rx_line_count += 1
        self.last_raw_line = text[:160]
        try:
            payload = json.loads(text)
        except Exception as exc:
            self.invalid_line_count += 1
            self.last_error = str(exc)
            self.publish_status()
            rospy.logwarn_throttle(2.0, 'invalid STM32 line %r: %s', text, exc)
            return
        if payload.get('type') != 'base_state':
            self.ignored_line_count += 1
            rospy.logdebug('ignoring STM32 message type %r', payload.get('type'))
            return
        self.publish_state(payload)

    def publish_state(self, payload):
        stamp = rospy.Time.now()
        state = BaseState()
        state.header.stamp = stamp
        state.header.frame_id = self.base_frame
        state.x = float(payload.get('x', 0.0))
        state.y = float(payload.get('y', 0.0))
        state.yaw = float(payload.get('yaw', 0.0))
        state.battery = float(payload.get('battery', 0.0))
        state.estop = bool(payload.get('estop', False))
        self.state_pub.publish(state)
        self.base_state_count += 1
        self.last_error = ''

        with self.lock:
            self.last_state_time = stamp
            self.last_estop = state.estop

        if self.publish_odom:
            self.publish_odometry(stamp, state, payload)
        if self.publish_tf:
            self.publish_transform(stamp, state)

    def publish_odometry(self, stamp, state, payload):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = state.x
        odom.pose.pose.position.y = state.y
        qx, qy, qz, qw = yaw_to_quaternion(state.yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = float(payload.get('vx', 0.0))
        odom.twist.twist.linear.y = float(payload.get('vy', 0.0))
        odom.twist.twist.angular.z = float(payload.get('wz', 0.0))
        self.odom_pub.publish(odom)

    def publish_transform(self, stamp, state):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = state.x
        transform.transform.translation.y = state.y
        qx, qy, qz, qw = yaw_to_quaternion(state.yaw)
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(transform)

    def publish_mock_state(self):
        payload = {
            'type': 'base_state',
            'x': 0.0,
            'y': 0.0,
            'yaw': 0.0,
            'battery': 12.0,
            'estop': False,
        }
        self.publish_state(payload)

    def spin(self):
        serial_ready = self.open_serial()
        rate = rospy.Rate(self.loop_hz)
        next_command = rospy.Time.now()
        next_status = rospy.Time.now()
        command_period = rospy.Duration(1.0 / max(1.0, self.command_hz))
        status_period = rospy.Duration(max(0.1, self.status_interval))
        while not rospy.is_shutdown():
            if serial_ready and self.ser is not None:
                try:
                    line = self.ser.readline()
                    if line:
                        self.handle_line(line)
                except Exception as exc:
                    rospy.logerr_throttle(2.0, 'STM32 serial read failed: %s', exc)
                now = rospy.Time.now()
                if now >= next_command:
                    self.send_command()
                    next_command = now + command_period
            else:
                self.publish_mock_state()
            now = rospy.Time.now()
            if now >= next_status:
                self.publish_status()
                next_status = now + status_period
            rate.sleep()


if __name__ == '__main__':
    rospy.init_node('stm32_serial_bridge')
    bridge = Stm32SerialBridge()
    bridge.spin()
