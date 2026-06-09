# competition_ws_school

这是一个独立的任务集成工作空间，用来避免污染原来的两个工作空间：

- 穿圈代码：来自 `competition_ws`，按 `RING_ONLY_FLIGHT_TEST.md` 的思路使用。
- 避障代码：来自 `competition_ws_pro` 的 `safe_landing`。

## 目录结构

```text
competition_ws_school/
├── best.pt
└── src/
    ├── ring_gate_controller
    ├── ring_gate_perception
    └── safe_landing
```

## 总体架构

现在采用“一个总控状态机 + 多个功能子模块”的结构。

`mission_manager.py` 是唯一的总控状态机，负责：

- 起飞；
- 切 OFFBOARD；
- 解锁；
- 启停避障模块；
- 启停穿圈模块；
- 飞到对齐点；
- 飞到降落点；
- 最终请求 `AUTO.LAND`。

任务流程：

```text
INIT
TAKEOFF                  mission_manager 发布位置 setpoint
OBSTACLE_AVOID           safe_landing_node 发布避障巡航 setpoint
GOTO_ALIGN               mission_manager 飞到圆环对齐点
RING_PASS                ring_gate_controller 发布视觉穿圈 setpoint
GOTO_LAND                mission_manager 飞到降落点上方
LAND                     mission_manager 保持 setpoint，并请求 AUTO.LAND
DONE / HOLD
```

核心原则：

```text
同一时刻只能有一个节点控制 /mavros/setpoint_raw/local
```

## 正确飞行现象

完整任务参数配置正确时，正常现象应该是：
```text
起飞 -> 避障巡航 -> 飞到圆环对齐点 -> 视觉穿圈 -> 飞到固定降落点 -> AUTO.LAND 降落
```

各阶段具体表现如下。

### 1. 起飞阶段

`mission_manager` 进入 `TAKEOFF` 后，会在起点正上方持续发布位置 setpoint。

正常现象：

- 无人机先在起点附近垂直起飞到 `target_altitude`。
- 起飞延时结束后，`mission_manager` 请求 `OFFBOARD` 和解锁。
- 起飞阶段不应该出现明显横向飞走；最多只有定点控制带来的轻微修正。

如果这一步就横向漂很远，优先检查起点 odom、飞控模式、定点控制是否稳定，而不是穿圈代码。

### 2. 避障阶段

起飞到目标高度后，如果 `use_safe_avoidance=true`，总控会启用 `safe_landing_node`：
```text
/safe_landing_node/enabled=true
```
正常现象：

- `mission_manager` 不再发布避障阶段的主 setpoint。
- `safe_landing_node` 接管 `/mavros/setpoint_raw/local`，按照 `safe_landing.yaml` 里的航点巡航。
- 遇到障碍时，`safe_landing_node` 会根据点云规划绕行。
- 避障巡航完成后，`safe_landing_node` 发布 `/safe_landing_node/done=true`，然后总控关闭它。

现在的代码不会因为刚进入避障阶段时暂时没有点云就立刻失败。它会先悬停等待点云，默认最多等待 `cloud_wait_timeout=8.0s`。等待期间现象应该是飞机原地保持，终端出现类似：

```text
planner: waiting for cloud before cruise (.../8.0s)
```

如果超过等待时间仍然没有点云，才会进入失败并由总控切到 `HOLD`。

另外，如果总控把 `/safe_landing_node/enabled` 设回 `false`，`safe_landing_node` 的规划、重规划、yaw 扫描循环都应该停止，不应该继续抢 setpoint。

### 3. 圆环对齐点阶段

避障完成后，如果：

```text
use_align_point=true
align_point_valid=true
```

总控进入 `GOTO_ALIGN`，飞到你配置的圆环对齐点。

正常现象：

- 无人机从避障终点飞向圆环正前方的固定对齐点。
- 到点后会稳定 `align_settle` 秒。
- 终端会周期性打印 `GOTO_ALIGN dpos=... dyaw=...`。
- 稳定满足位置和 yaw 容差后，进入视觉穿圈。

如果 `use_align_point=false` 或 `align_point_valid=false`，这一阶段会跳过，避障结束后直接开始视觉穿圈。

### 4. 视觉穿圈交接阶段

进入 `RING_PASS` 时，总控会启用穿圈控制器：

```text
/ring_gate_controller/enabled=true
```

正常现象：

- 总控会先短暂保持当前位置 setpoint，默认 `ring_handoff_grace=0.7s`。
- 这 0.7 秒是交接缓冲，避免穿圈控制器刚启动时还没来得及发布 setpoint，导致总控误判超时进入 `HOLD`。
- 缓冲结束后，`ring_gate_controller` 接管 setpoint。
- 终端会看到穿圈控制器的 `GATE_RX`、`ALIGN_CHK`、`ALIGN_CTRL`、`PASS` 等日志。

飞机现象应该是：先短暂悬停或很小幅度修正，然后根据视觉圆心进行左右/上下对准，再向前穿圈。

不正常现象：

- 刚进入 `RING_PASS` 就立刻 `HOLD`，说明穿圈 setpoint 没接上或 `setpoint_timeout` 太短。
- 圆环在画面右边但飞机一直往左修，说明左右符号可能反。
- 圆环在画面下方但飞机一直上冲，说明上下符号、相机安装俯仰或前飞低头效应需要复查。
- 已经关闭穿圈控制器后，它仍继续发速度，说明 enabled 逻辑有问题。

### 5. 穿圈后飞固定降落点

穿圈控制器完成后会发布 `/ring_gate_controller/done=true`。总控收到后会关闭穿圈控制器：

```text
/ring_gate_controller/enabled=false
```

如果：

```text
auto_land=true
land_point_valid=true
```

总控进入 `GOTO_LAND`。

正常现象：

- 无人机不再继续做视觉穿圈控制。
- 无人机飞向你配置的固定降落点上方。
- 终端会周期性打印 `GOTO_LAND dpos=... target=(...)`。
- 到达固定降落点并稳定 `land_settle` 秒后，进入 `LAND`。

这里的降落点是固定点，不是 `safe_landing` 的 LiDAR 安全降落搜索点。也就是说，穿圈之后不会再进入 `Evaluate / MoveToSafe / Descend / Precision` 那套安全降落流程。

### 6. 最终降落阶段

进入 `LAND` 后，`mission_manager` 会继续保持固定降落点 setpoint，并请求：

```text
AUTO.LAND
```

正常现象：

- 飞机会在固定降落点附近切入 `AUTO.LAND`。
- 下降过程中总控仍保持降落点 setpoint。
- 落地并上锁后，状态进入 `DONE`。

如果 `auto_land=false` 或 `land_point_valid=false`，穿圈完成后不会自动去固定降落点，而是进入 `HOLD` 等待人工接管。

## safe_landing 如何接入总控

这个工作空间里的 `safe_landing_node` 支持总控模式：

```text
external_control=true
cruise_only=true
enabled=false
```

在这种模式下，`safe_landing_node` 会：

- 等待 `/safe_landing_node/enabled=true`；
- 不自己起飞；
- 不自己降落；
- 不切 `AUTO.LAND`；
- 不调用 `ros::shutdown`；
- 只执行航点巡航和避障；
- 完成后发布 `/safe_landing_node/done`；
- 失败后发布 `/safe_landing_node/failed`。

也就是说，`safe_landing_node` 在这里不再是完整任务主程序，而是一个“避障子模块”。

避障航点配置文件：

```text
src/safe_landing/config/safe_landing.yaml
```

注意：在总控模式下，`safe_landing_node` 是在 `mission_manager` 起飞完成之后才被启用的，所以它的航点是相对于“启用 safe_landing 时的无人机位姿”解释的。配置里的 `z: 0` 表示保持当前巡航高度。

## 高度是如何定义的

所有高度最终都换算成世界坐标系（FAST-LIO/odom）里的绝对 z 值，**都是相对地面的绝对高度，不是层层叠加**。前提是起飞前飞机在地面、odom 的 z 约等于 0。

关键基准是 `init_z` = 起飞那一刻飞机的 z（地面高度，约 0）。各高度算法：

```text
巡航/起飞高度 target_z = init_z + target_altitude     # 离地 target_altitude
对齐点高度    align_z  = init_z + align_dz             # 离地 align_dz（不是 target_altitude + align_dz）
降落点悬停高  land_z   = init_z + land_dz              # 离地 land_dz
```

所以举例：`target_altitude=1.0`、`align_dz=1.3` 时，飞机先升到离地 1.0m
巡航，到对齐点再爬升到离地 **1.3m**（只比巡航高 0.3m），**不是叠加成 2.3m**。

- 对齐点的高度基准是 `init_z`（地面），不是巡航高度。
- 对齐点 `align_dz` 应对准圆环圆心高度；若比圆心略低，穿圈控制器会靠视觉做上下微调补上。
- 这套“离地高度”成立的前提是 FAST-LIO 的 z 原点在地面。起飞前用
  `rostopic echo /mavros/local_position/odom` 确认地面时 z 接近 0；
  若不是，所有离地高度会整体偏移。

避障巡航段的高度：`safe_landing_node` 在被使能那一刻（已在巡航高度）捕获
自己的 `init_z`，航点 `z: 0` 表示保持这个高度，所以避障全程保持在
`target_altitude` 巡航高度。

## 穿圈和降落点

默认参数是保守的：

```text
use_align_point=false
align_point_valid=false
auto_land=false
land_point_valid=false
```

只有在你已经测好点并填入参数后，才应该把对应的 `*_valid` 设为 `true`。

这样可以避免因为忘填点，导致无人机飞到默认的 `(0, 0, 0)` 或默认降落点。

相对点的思路和 `RING_ONLY_FLIGHT_TEST.md` 一致：

```text
前一天记录“相对起点”的圆环对齐点和降落点；
比赛当天把飞机放回同一个物理起点，并对准同一条机头朝向线；
程序根据当天起点位姿，把相对点还原成当天 odom 坐标系下的目标点。
```

## 编译

在无人机上复制整个 `competition_ws_school` 后：

```bash
cd /home/cwkj/competition_ws_school
catkin_make
source devel/setup.bash
```

如果你的 Python 环境和 ROS 冲突，可以显式指定系统 Python：

```bash
catkin_make --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3
```

### 关于 cv_bridge 编译报错

`ring_gate_perception` 是纯 Python 包，cv_bridge 只在运行期被检测脚本
(`yolo_ring_detector.py`) `import`，C++ 配置/编译期并不需要它。因此本包的
`CMakeLists.txt` 特意**不** `find_package(cv_bridge)`，运行期依赖仍由
`package.xml` 的 `exec_depend` 声明。

这样做是为了规避 `cwkj_ws` 中源码编译的 cv_bridge：它的
`cv_bridgeConfig.cmake` 把 OpenCV 头文件路径硬编码成了一个已被删除的目录
（`/home/cwkj/Documents/opencv-4.6.0/include`），任何 `find_package(cv_bridge)`
都会在配置阶段报错：

```text
Project 'cv_bridge' specifies '/home/cwkj/Documents/opencv-4.6.0/include'
as an include dir, which is not found.
```

如果以后换机或重装又遇到此类 cv_bridge 报错，优先确认是否有别的工作空间
源码编了 cv_bridge 且 OpenCV 头文件路径失效；纯 Python 包不要在
`find_package` 里带 cv_bridge。

## 比赛前重点测这几类参数，按优先级来。
  1. 起点位置和机头方向
      - 地面贴起飞点。
      - 画一条机头朝向线。
      - 第二天必须把飞机放回同一个点、同一个朝向。

  2. 圆环对齐点
      - 手飞到“圆环正前方、机头正对圈心、适合开始视觉穿圈”的位置。
      - 记录相对起点的：
          - align_dx
          - align_dy
          - align_dz
          - align_dyaw_deg

      - 这是最关键的点，决定穿圈开始时是否舒服。

  3. 固定降落点
      - 手飞到穿圈后准备降落的点上方。
      - 记录：
          - land_dx
          - land_dy
          - land_dz

      - 你现在的架构是穿圈后飞固定降落点，然后 AUTO.LAND。

  4. 避障航点
      - 配在 safe_landing.yaml 里的 waypoints。
      - 重点确认：
          - 能绕开两个障碍；
          - 终点是否接近圆环对齐点前的区域；
          - z: 0 是否保持当前巡航高度。

## 启动

机载电脑上建议使用下面这个顺序，最后 source `competition_ws_school`，让当前任务工作空间里的包和 launch 优先被找到：

```bash
source /opt/ros/noetic/setup.bash
source /home/cwkj/ws_livox/devel/setup.bash
source /home/cwkj/fast_lio2_ws/devel/setup.bash
source /home/cwkj/cwkj_ws/devel/setup.bash
source /home/cwkj/competition_ws_school/devel/setup.bash
```

其中：

```text
/home/cwkj/ws_livox             提供 livox_ros_driver2
/home/cwkj/fast_lio2_ws         提供 fast_lio
/home/cwkj/cwkj_ws              提供 robot_bringup、lidar_to_mavros 等硬件相关包
/home/cwkj/competition_ws_school  提供本任务的 safe_landing、ring_gate_controller、ring_gate_perception
```

如果你的无人机上路径不同，按实际路径改，但 source 顺序仍建议保持：

```text
ROS -> 传感器/定位/硬件依赖 -> 当前任务工作空间
```

### 终端 1：启动硬件与定位链路

先启动硬件、MAVROS、FAST-LIO、雷达点云和 FAST-LIO 到 MAVROS 的桥接。

有两种方式：

方式 A（推荐，硬件链路 + D435 相机一起起来）：

```bash
/home/cwkj/competition_ws_school/start_hardware_and_camera.sh
```

这个脚本在同一个 roscore 下同时启动硬件链路和 D435 相机：

```text
Livox/Mid360 -> FAST-LIO -> MAVROS/PX4 -> lidar_to_mavros  +  D435 相机
```

用了方式 A 起相机后，终端 2 就不用再单独启动相机；任务核心用
`competition_core.launch`（它不含相机）。注意：不要再叠加
`competition_full.launch`，否则相机会被启动两次、互相抢设备。

方式 B（只起硬件链路，相机在终端 2 单独起，等价于旧流程）：

```bash
/home/cwkj/competition_ws/start_hardware_bringup.sh
```

这个 launch 只负责：

```text
Livox/Mid360 -> FAST-LIO -> MAVROS/PX4 -> lidar_to_mavros
```

### 终端 2：启动 D435 相机

> 如果终端 1 已经用方式 A（`start_hardware_and_camera.sh`）起了相机，跳过本步。

如果终端 1 用的是方式 B，且任务核心使用 `competition_core.launch`，则需要单独启动 D435：

```bash
source /opt/ros/noetic/setup.bash
source /home/cwkj/ws_livox/devel/setup.bash
source /home/cwkj/fast_lio2_ws/devel/setup.bash
source /home/cwkj/cwkj_ws/devel/setup.bash

roslaunch robot_bringup camera_d435.launch
```

如果你改成使用 `competition_full.launch`，它会 include D435 相机启动文件，就不要再单独启动这个相机 launch，避免重复占用相机。

### 终端 3：启动任务核心

确认硬件和相机都正常后，再启动任务核心：

```bash
source /opt/ros/noetic/setup.bash
source /home/cwkj/ws_livox/devel/setup.bash
source /home/cwkj/fast_lio2_ws/devel/setup.bash
source /home/cwkj/cwkj_ws/devel/setup.bash
source /home/cwkj/competition_ws_school/devel/setup.bash

roslaunch ring_gate_controller competition_core.launch
```

如果你希望任务 launch 顺便启动 D435 相机，可以用：

```bash
source /opt/ros/noetic/setup.bash
source /home/cwkj/ws_livox/devel/setup.bash
source /home/cwkj/fast_lio2_ws/devel/setup.bash
source /home/cwkj/cwkj_ws/devel/setup.bash
source /home/cwkj/competition_ws_school/devel/setup.bash

roslaunch ring_gate_controller competition_full.launch ...
```

这种情况下不要再单独运行 `roslaunch robot_bringup camera_d435.launch`。

### 起飞前检查终端

检查话题时也要 source：

```bash
source /opt/ros/noetic/setup.bash
source /home/cwkj/ws_livox/devel/setup.bash
source /home/cwkj/fast_lio2_ws/devel/setup.bash
source /home/cwkj/cwkj_ws/devel/setup.bash
source /home/cwkj/competition_ws_school/devel/setup.bash

rostopic echo /mavros/state
rostopic hz /mavros/local_position/odom
rostopic hz /cloud_registered
rostopic hz /d435/color/image_raw
```

必须确认 MAVROS、odom、点云、D435 图像都有稳定输出，再进入自动任务。

## 示例：启用相对对齐点和相对降落点

```bash
source /opt/ros/noetic/setup.bash
source /home/cwkj/ws_livox/devel/setup.bash
source /home/cwkj/fast_lio2_ws/devel/setup.bash
source /home/cwkj/cwkj_ws/devel/setup.bash
source /home/cwkj/competition_ws_school/devel/setup.bash

roslaunch ring_gate_controller competition_core.launch
```

参数含义：

```text
align_dx        圆环对齐点相对起点前方多少米
align_dy        圆环对齐点相对起点左右多少米
align_dz        圆环对齐点相对起点升高多少米
align_dyaw_deg  圆环对齐点相对起点机头方向旋转多少度

land_dx         降落点相对起点前方多少米
land_dy         降落点相对起点左右多少米
land_dz         降落点上方悬停高度，相对起点高度
```

## 现场使用注意事项

1. 起点必须做物理标记，包括位置和机头朝向线。
2. 相对点跨天复用的前提是：第二天飞机放回同一个起点，机头对准同一方向。
3. 先确认 `/mavros/local_position/odom` 稳定，再启动任务。
4. 没测好对齐点时，不要把 `align_point_valid` 设为 `true`。
5. 没测好降落点时，不要把 `land_point_valid` 设为 `true`。
6. 避障航点在 `safe_landing.yaml` 里配置，穿圈/降落点在 launch 参数里配置。

## 当前验证结果

在本机已完成以下检查：

```bash
python3 -m py_compile ...
xmllint --noout ...
roslaunch ring_gate_controller competition_core.launch --nodes
catkin_make --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3
```

`competition_core.launch --nodes` 解析出的节点是：

```text
/safe_landing_node
/ring_gate_detector
/ring_gate_controller
/mission_manager
```
