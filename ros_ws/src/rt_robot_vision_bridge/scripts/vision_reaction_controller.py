#!/usr/bin/env python3
import json
import threading

import rospy
from geometry_msgs.msg import Twist
from rt_robot_msgs.msg import VisionDetections
from std_msgs.msg import String


def param(name, default):
    private_name = '~' + name
    if rospy.has_param(private_name):
        return rospy.get_param(private_name)
    return rospy.get_param('/vision/reaction/' + name, default)


def clamp(value, low, high):
    return max(low, min(high, value))


class VisionReactionController:
    def __init__(self):
        self.image_width = float(param('image_width', 320.0))
        self.image_height = float(param('image_height', 240.0))
        self.target_area = float(param('target_area', 0.12))
        self.area_deadband = float(param('area_deadband', 0.03))
        self.center_deadband = float(param('center_deadband', 0.08))
        self.k_yaw = float(param('k_yaw', 0.8))
        self.max_yaw = float(param('max_yaw', 0.45))
        self.k_forward = float(param('k_forward', 0.8))
        self.max_forward = float(param('max_forward', 0.15))
        self.min_forward = float(param('min_forward', 0.03))
        self.allow_reverse = bool(param('allow_reverse', False))
        self.max_reverse = float(param('max_reverse', 0.08))
        self.search_on_lost = bool(param('search_on_lost', False))
        self.search_yaw = float(param('search_yaw', 0.18))
        self.target_timeout = float(param('target_timeout', 0.8))
        self.control_hz = float(param('control_hz', 10.0))
        self.enabled = bool(param('enabled', True))

        target_topic = param('target_topic', rospy.get_param('/vision/target_topic', '/vision/target'))
        cmd_vel_topic = param('cmd_vel_topic', rospy.get_param('/vision/reaction_cmd_topic', '/vision/reaction_cmd_vel'))
        status_topic = param('status_topic', rospy.get_param('/vision/reaction_status_topic', '/vision/reaction_status'))

        self.lock = threading.Lock()
        self.latest_msg = None
        self.latest_rx_time = None

        self.cmd_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=10)
        self.status_pub = rospy.Publisher(status_topic, String, queue_size=10)
        self.sub = rospy.Subscriber(target_topic, VisionDetections, self._on_target, queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(1.0 / max(self.control_hz, 1.0)), self._on_timer)

        rospy.loginfo(
            'vision reaction controller: target=%s cmd_vel=%s status=%s enabled=%s',
            target_topic,
            cmd_vel_topic,
            status_topic,
            self.enabled,
        )

    def _on_target(self, msg):
        with self.lock:
            self.latest_msg = msg
            self.latest_rx_time = rospy.Time.now()

    def _get_latest(self):
        with self.lock:
            return self.latest_msg, self.latest_rx_time

    def _empty_output(self, mode):
        return Twist(), {
            'mode': mode,
            'enabled': self.enabled,
            'vx': 0.0,
            'wz': 0.0,
        }

    def _build_command(self, msg):
        if not msg.detections:
            if self.search_on_lost and self.enabled:
                twist = Twist()
                twist.angular.z = clamp(self.search_yaw, -self.max_yaw, self.max_yaw)
                return twist, {
                    'mode': 'search',
                    'enabled': self.enabled,
                    'vx': 0.0,
                    'wz': twist.angular.z,
                }
            return self._empty_output('lost')

        target = msg.detections[0]
        cx = target.x + target.width * 0.5
        error_x = (cx - self.image_width * 0.5) / max(self.image_width * 0.5, 1.0)
        area_ratio = (max(0, target.width) * max(0, target.height)) / max(self.image_width * self.image_height, 1.0)

        twist = Twist()
        if abs(error_x) > self.center_deadband:
            twist.angular.z = clamp(-self.k_yaw * error_x, -self.max_yaw, self.max_yaw)

        area_error = self.target_area - area_ratio
        if area_error > self.area_deadband:
            twist.linear.x = clamp(self.k_forward * area_error, self.min_forward, self.max_forward)
        elif area_error < -self.area_deadband and self.allow_reverse:
            twist.linear.x = -clamp(abs(self.k_forward * area_error), self.min_forward, self.max_reverse)

        status = {
            'mode': 'track',
            'enabled': self.enabled,
            'label': target.label,
            'score': round(float(target.score), 4),
            'error_x': round(error_x, 4),
            'area_ratio': round(area_ratio, 4),
            'vx': round(twist.linear.x, 4),
            'wz': round(twist.angular.z, 4),
        }
        if not self.enabled:
            twist = Twist()
            status['mode'] = 'disabled'
            status['vx'] = 0.0
            status['wz'] = 0.0
        return twist, status

    def _on_timer(self, _event):
        msg, rx_time = self._get_latest()
        if msg is None or rx_time is None:
            twist, status = self._empty_output('waiting')
        elif (rospy.Time.now() - rx_time).to_sec() > self.target_timeout:
            twist, status = self._empty_output('stale')
        else:
            twist, status = self._build_command(msg)

        self.cmd_pub.publish(twist)
        self.status_pub.publish(String(data=json.dumps(status, sort_keys=True)))


def main():
    rospy.init_node('vision_reaction_controller')
    VisionReactionController()
    rospy.spin()


if __name__ == '__main__':
    main()
