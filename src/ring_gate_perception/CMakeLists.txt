cmake_minimum_required(VERSION 3.0.2)
project(ring_gate_perception)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_filters
  message_generation
  rospy
  sensor_msgs
  std_msgs
)
# 注意: cv_bridge 仅在运行期被 Python 检测脚本 import (yolo_ring_detector.py),
# C++ 配置/编译期不需要它。这里特意不 find_package(cv_bridge),以避开 cwkj_ws 中
# 源码编译的 cv_bridge 把 OpenCV 头文件路径硬编码为已删除目录导致的配置失败。
# 运行期依赖仍由 package.xml 的 exec_depend 声明。

add_message_files(
  FILES
  RingGate.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS
    geometry_msgs
    message_runtime
    sensor_msgs
    std_msgs
)

catkin_install_python(PROGRAMS
  scripts/ring_gate_detector.py
  scripts/yolo_ring_detector.py
  scripts/ring_test_viz.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)
