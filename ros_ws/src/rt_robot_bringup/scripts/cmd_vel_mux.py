#!/usr/bin/env python3
import json
import threading

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String


VALID_MODES = {'auto', 'navigation', 'vision', 'stop'}


def clamp(value, low, high):
    return max(low, min(high, value))


def is_active(cmd, epsilon):
    return (
        abs(cmd.linear.x) > epsilon
        or abs(cmd.linear.y) > epsilon
        or abs(cmd.angular.z) > epsilon
    )


class CmdVelMux:
    def __init__(self):
        self.nav_topic = rospy.get_param('~navigation_topic', '/nav/cmd_vel')
        self.vision_topic = rospy.get_param('~vision_topic', '/vision/reaction_cmd_vel')
        self.output_topic = rospy.get_param('~output_topic', '/cmd_vel')
        self.status_topic = rospy.get_param('~status_topic', '/cmd_vel_mux/status')
        self.mode_topic = rospy.get_param('~mode_topic', '/cmd_vel_mux/mode')
        self.mode = str(rospy.get_param('~default_mode', 'auto')).strip().lower()
        self.control_hz = float(rospy.get_param('~control_hz', 20.0))
        self.nav_timeout = float(rospy.get_param('~navigation_timeout', 0.6))
        self.vision_timeout = float(rospy.get_param('~vision_timeout', 0.6))
        self.active_epsilon = float(rospy.get_param('~active_epsilon', 0.01))
        self.max_vx = float(rospy.get_param('~max_vx', 0.20))
        self.max_vy = float(rospy.get_param('~max_vy', 0.12))
        self.max_wz = float(rospy.get_param('~max_wz', 0.50))

        if self.mode not in VALID_MODES:
            rospy.logwarn('invalid default cmd_vel mux mode %r, using auto', self.mode)
            self.mode = 'auto'

        self.lock = threading.Lock()
        self.nav_cmd = Twist()
        self.vision_cmd = Twist()
        self.nav_time = None
        self.vision_time = None

        self.cmd_pub = rospy.Publisher(self.output_topic, Twist, queue_size=10)
        self.status_pub = rospy.Publisher(self.status_topic, String, queue_size=10)
        rospy.Subscriber(self.nav_topic, Twist, self._on_nav, queue_size=10)
        rospy.Subscriber(self.vision_topic, Twist, self._on_vision, queue_size=10)
        rospy.Subscriber(self.mode_topic, String, self._on_mode, queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(1.0 / max(self.control_hz, 1.0)), self._on_timer)

        rospy.loginfo(
            'cmd_vel mux: nav=%s vision=%s output=%s mode=%s',
            self.nav_topic,
            self.vision_topic,
            self.output_topic,
            self.mode,
        )

    def _on_nav(self, msg):
        with self.lock:
            self.nav_cmd = msg
            self.nav_time = rospy.Time.now()

    def _on_vision(self, msg):
        with self.lock:
            self.vision_cmd = msg
            self.vision_time = rospy.Time.now()

    def _on_mode(self, msg):
        mode = msg.data.strip().lower()
        if mode not in VALID_MODES:
            rospy.logwarn('ignoring invalid cmd_vel mux mode %r', msg.data)
            return
        with self.lock:
            self.mode = mode
        rospy.loginfo('cmd_vel mux mode set to %s', mode)

    def _fresh(self, stamp, timeout):
        return stamp is not None and (rospy.Time.now() - stamp).to_sec() <= timeout

    def _snapshot(self):
        with self.lock:
            return self.mode, self.nav_cmd, self.nav_time, self.vision_cmd, self.vision_time

    def _select(self):
        mode, nav_cmd, nav_time, vision_cmd, vision_time = self._snapshot()
        nav_fresh = self._fresh(nav_time, self.nav_timeout)
        vision_fresh = self._fresh(vision_time, self.vision_timeout)
        nav_active = nav_fresh and is_active(nav_cmd, self.active_epsilon)
        vision_active = vision_fresh and is_active(vision_cmd, self.active_epsilon)

        if mode == 'stop':
            return Twist(), 'stop', nav_fresh, vision_fresh, nav_active, vision_active
        if mode == 'vision':
            return (vision_cmd if vision_fresh else Twist()), 'vision', nav_fresh, vision_fresh, nav_active, vision_active
        if mode == 'navigation':
            return (nav_cmd if nav_fresh else Twist()), 'navigation', nav_fresh, vision_fresh, nav_active, vision_active
        if vision_active:
            return vision_cmd, 'vision', nav_fresh, vision_fresh, nav_active, vision_active
        if nav_fresh:
            return nav_cmd, 'navigation', nav_fresh, vision_fresh, nav_active, vision_active
        return Twist(), 'idle', nav_fresh, vision_fresh, nav_active, vision_active

    def _limited(self, cmd):
        out = Twist()
        out.linear.x = clamp(cmd.linear.x, -self.max_vx, self.max_vx)
        out.linear.y = clamp(cmd.linear.y, -self.max_vy, self.max_vy)
        out.angular.z = clamp(cmd.angular.z, -self.max_wz, self.max_wz)
        return out

    def _on_timer(self, _event):
        selected, source, nav_fresh, vision_fresh, nav_active, vision_active = self._select()
        out = self._limited(selected)
        self.cmd_pub.publish(out)
        status = {
            'source': source,
            'mode': self.mode,
            'navigation_fresh': nav_fresh,
            'vision_fresh': vision_fresh,
            'navigation_active': nav_active,
            'vision_active': vision_active,
            'vx': round(out.linear.x, 4),
            'vy': round(out.linear.y, 4),
            'wz': round(out.angular.z, 4),
        }
        self.status_pub.publish(String(data=json.dumps(status, sort_keys=True)))


def main():
    rospy.init_node('cmd_vel_mux')
    CmdVelMux()
    rospy.spin()


if __name__ == '__main__':
    main()
