cmake_minimum_required(VERSION 3.0.2)
project(rt_robot_stm32_bridge)

find_package(catkin REQUIRED COMPONENTS rospy)
catkin_package()

catkin_install_python(PROGRAMS
  ${PROJECT_SOURCE_DIR}/scripts/placeholder_node.py
  ${PROJECT_SOURCE_DIR}/scripts/stm32_serial_bridge.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
