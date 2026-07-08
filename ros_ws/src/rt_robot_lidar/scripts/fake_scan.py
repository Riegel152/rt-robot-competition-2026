#!/usr/bin/env python3
import math
import rospy
from sensor_msgs.msg import LaserScan

if __name__ == '__main__':
    rospy.init_node('rt_robot_fake_scan')
    pub = rospy.Publisher('/scan', LaserScan, queue_size=10)
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        msg = LaserScan()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = rospy.get_param('~frame_id', 'laser_link')
        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = math.pi / 180.0
        msg.time_increment = 0.0
        msg.scan_time = 0.1
        msg.range_min = 0.05
        msg.range_max = 12.0
        count = int((msg.angle_max - msg.angle_min) / msg.angle_increment)
        msg.ranges = [3.0] * count
        pub.publish(msg)
        rate.sleep()
