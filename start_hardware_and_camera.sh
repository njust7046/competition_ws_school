#!/usr/bin/env bash
# ============================================================================
# start_hardware_and_camera.sh
#
# 在 start_hardware_bringup.sh 的基础上，额外启动 D435 相机。
# 原脚本只起 Mid360 + FAST-LIO + MAVROS/PX4 + lidar_to_mavros；
# 本脚本在同一个 roscore 下再加上 robot_bringup/camera_d435.launch，
# 这样硬件链路和相机一次性起来，不用再单开一个终端跑相机。
#
# 用法：
#   /home/cwkj/competition_ws_school/start_hardware_and_camera.sh
#
# 说明：
#   - 本脚本不修改原 start_hardware_bringup.sh，是独立的并行版本。
#   - 相机 launch (camera_d435.launch) 来自 robot_bringup (cwkj_ws)，
#     已在下面的 source 链里覆盖。
#   - 启动后请保持本终端运行，不要 Ctrl+C；后续任务核心
#     (competition_core.launch / competition_full.launch) 在新终端里跑。
#   - 如果用 competition_full.launch（它会自己 include D435），
#     就不要用本脚本起相机，避免重复占用相机。
# ============================================================================
set -e

source /opt/ros/noetic/setup.bash
source /home/cwkj/ws_livox/devel/setup.bash
source /home/cwkj/fast_lio2_ws/devel/setup.bash
source /home/cwkj/cwkj_ws/devel/setup.bash
source /home/cwkj/competition_ws_school/devel/setup.bash

export ROS_PACKAGE_PATH=/home/cwkj/ws_livox/src:/home/cwkj/fast_lio2_ws/src/FAST_LIO:/home/cwkj/cwkj_ws/src:${ROS_PACKAGE_PATH}
export CMAKE_PREFIX_PATH=/home/cwkj/ws_livox/devel:/home/cwkj/fast_lio2_ws/devel:/home/cwkj/cwkj_ws/devel:/home/cwkj/competition_ws_school/devel:/opt/ros/noetic:${CMAKE_PREFIX_PATH}

# 关键包检查：在 hardware_bringup 的基础上多检查 robot_bringup（相机 launch 所在包）。
for pkg in livox_ros_driver2 fast_lio robot_bringup lidar_to_mavros ring_gate_controller; do
  if ! rospack find "$pkg" >/dev/null; then
    echo "ERROR: ROS package not found: $pkg" >&2
    exit 1
  fi
done

# 同一条 roslaunch 命令拉起两个 launch：硬件链路 + D435 相机，共用一个 roscore。
# 注意 roslaunch 多文件语法只接受“文件路径列表”，不能写成 pkg1 file1 pkg2 file2，
# 所以这里先用 rospack find 解析成绝对路径，再一起传给 roslaunch。
# 任一额外参数（如 fast_lio_rviz:=true）通过 "$@" 透传。
HW_LAUNCH="$(rospack find ring_gate_controller)/launch/hardware_bringup.launch"
CAM_LAUNCH="$(rospack find robot_bringup)/launch/camera_d435.launch"

exec roslaunch "$HW_LAUNCH" "$CAM_LAUNCH" "$@"
