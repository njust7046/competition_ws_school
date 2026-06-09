cmake_minimum_required(VERSION 3.0.2)
project(ring_gate_controller)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mavros_msgs
  nav_msgs
  ring_gate_perception
  rospy
  std_msgs
  tf
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/ring_gate_controller.py
  scripts/takeoff_warmup.py
  scripts/lidar_bridge.py
  scripts/mission_manager.py
  scripts/ring_only_test_manager.py
  scripts/capture_offset.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
