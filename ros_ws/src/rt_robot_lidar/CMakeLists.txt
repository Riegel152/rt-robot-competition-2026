cmake_minimum_required(VERSION 3.0.2)
project(rt_robot_lidar)

find_package(catkin REQUIRED COMPONENTS rospy)
catkin_package()

catkin_install_python(PROGRAMS
  ${PROJECT_SOURCE_DIR}/scripts/placeholder_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
