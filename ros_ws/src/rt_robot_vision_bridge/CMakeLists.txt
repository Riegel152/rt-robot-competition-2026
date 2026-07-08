cmake_minimum_required(VERSION 3.0.2)
project(rt_robot_vision_bridge)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  rospy
  rt_robot_msgs
  std_msgs
)
catkin_package(CATKIN_DEPENDS geometry_msgs rospy rt_robot_msgs std_msgs)

catkin_install_python(PROGRAMS
  ${PROJECT_SOURCE_DIR}/scripts/maixcampro_bridge.py
  ${PROJECT_SOURCE_DIR}/scripts/mock_maixcampro_sender.py
  ${PROJECT_SOURCE_DIR}/scripts/placeholder_node.py
  ${PROJECT_SOURCE_DIR}/scripts/vision_reaction_controller.py
  ${PROJECT_SOURCE_DIR}/scripts/vision_target_selector.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
