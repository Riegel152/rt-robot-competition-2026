cmake_minimum_required(VERSION 3.0.2)
project(rt_robot_bringup)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  rospy
  std_msgs
)
catkin_package(CATKIN_DEPENDS geometry_msgs rospy std_msgs)

catkin_install_python(PROGRAMS
  ${PROJECT_SOURCE_DIR}/scripts/cmd_vel_mux.py
  ${PROJECT_SOURCE_DIR}/scripts/placeholder_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  OPTIONAL
)
