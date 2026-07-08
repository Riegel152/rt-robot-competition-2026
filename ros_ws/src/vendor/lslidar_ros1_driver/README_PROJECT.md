# Project Vendor Notes

This folder contains the ROS1 SDK copied from the local N10P?? folder.

Important packages:

- `lslidar_driver`: N10P ROS1 driver node.
- `lslidar_msgs`: vendor message definitions.
- `lslidar`: vendor metapackage.

Project launch wrappers live in `rt_robot_lidar/launch` so the team can keep stable topic/frame conventions even if the vendor driver is replaced later.
