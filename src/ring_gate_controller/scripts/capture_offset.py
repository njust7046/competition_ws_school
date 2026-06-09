#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
采点打印工具（只读 odom，不碰飞控，安全）

用途：
  relative 模式采点。配合 start_hardware_bringup.sh 使用，手动遥控飞行，
  实时打印“当前位姿相对起飞点的偏移”，供填入 ring_only_test.launch 的
  align_dx/dy/dz/align_dyaw_deg 和 land_dx/dy/dz。

前提：
  跑本节点时飞机应在起飞点标记上（与正式飞行同一起飞点、同朝向）。
  本节点把收到的第一帧 odom 记为起飞点 start。

用法：
  1. 飞机放在起飞点标记上，机头对准朝向线
  2. 运行 start_hardware_bringup.sh
  3. 另开终端 source 后：rosrun ring_gate_controller capture_offset.py
  4. 遥控飞到圈正前方悬停，读 dx/dy/dz/dyaw_deg -> 对齐点
  5. 遥控飞到降落点上方悬停，读 dx/dy/dz -> 降落点（降落不用 dyaw）

本节点只订阅 /mavros/local_position/odom 并打印，不发布任何 setpoint、
不请求模式或解锁，对飞行无任何影响。
"""

import math

import rospy
from nav_msgs.msg import Odometry


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


class CaptureOffset:
    def __init__(self):
        self.odom_topic = rospy.get_param(
            "~odom_topic", "/mavros/local_position/odom")
        self.print_period = float(rospy.get_param("~print_period", 1.0))

        self.start_valid = False
        self.sx = 0.0
        self.sy = 0.0
        self.sz = 0.0
        self.syaw = 0.0

        rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb, queue_size=10)
        rospy.loginfo("capture_offset: 订阅 %s", self.odom_topic)
        rospy.loginfo("capture_offset: 第一帧 odom 记为起飞点；遥控飞到目标点读偏移")

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        if not self.start_valid:
            self.sx, self.sy, self.sz, self.syaw = p.x, p.y, p.z, yaw
            self.start_valid = True
            rospy.logwarn(
                "capture_offset: 起飞点已记录 x=%.2f y=%.2f z=%.2f yaw=%.1fdeg",
                self.sx, self.sy, self.sz, math.degrees(self.syaw))
            return

        # 当前位姿相对起飞点的偏移：dxy = R(-syaw) * (cur_xy - start_xy)
        ddx = p.x - self.sx
        ddy = p.y - self.sy
        cos_y = math.cos(-self.syaw)
        sin_y = math.sin(-self.syaw)
        dx = cos_y * ddx - sin_y * ddy
        dy = sin_y * ddx + cos_y * ddy
        dz = p.z - self.sz
        dyaw_deg = math.degrees(wrap_pi(yaw - self.syaw))

        rospy.loginfo_throttle(
            self.print_period,
            "[采点] dx=%.2f dy=%.2f dz=%.2f dyaw_deg=%.1f",
            dx, dy, dz, dyaw_deg)


def main():
    rospy.init_node("capture_offset")
    CaptureOffset()
    rospy.spin()


if __name__ == "__main__":
    main()
