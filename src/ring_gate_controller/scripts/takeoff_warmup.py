#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
OFFBOARD 起飞预热节点

职责：
  1. 等待飞控连接
  2. 持续发布 setpoint 预热（PX4 OFFBOARD 前置要求）
  3. 请求 OFFBOARD 模式 + 解锁
  4. 爬升至目标高度
  5. 退出，将 setpoint 话题交由 ring_gate_controller 接管

使用方式（在 launch 中先启动本节点再启动 controller）：
  <node pkg="ring_gate_controller" type="takeoff_warmup.py" name="takeoff_warmup"
        required="true" />
  <node pkg="ring_gate_controller" type="ring_gate_controller.py"
        name="ring_gate_controller" />
  设置 required="true" 确保本节点退出后 controller 才会启动
"""

import rospy
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry


class TakeoffWarmup:
    def __init__(self):
        self.target_altitude = rospy.get_param("~target_altitude", 2.0)
        self.altitude_tol    = rospy.get_param("~altitude_tol", 0.3)
        self.takeoff_timeout = rospy.get_param("~takeoff_timeout", 15.0)
        self.loop_rate       = rospy.get_param("~loop_rate", 20)

        self.state = State()
        self.odom  = Odometry()

        rospy.Subscriber("mavros/state", State, self._state_cb, queue_size=10)
        rospy.Subscriber("mavros/local_position/odom", Odometry, self._odom_cb, queue_size=10)

        rospy.wait_for_service("mavros/set_mode")
        rospy.wait_for_service("mavros/cmd/arming")
        self.set_mode = rospy.ServiceProxy("mavros/set_mode", SetMode)
        self.arming   = rospy.ServiceProxy("mavros/cmd/arming", CommandBool)

        self.setpoint_pub = rospy.Publisher(
            "mavros/setpoint_raw/local", PositionTarget, queue_size=10)

    def _state_cb(self, msg):
        self.state = msg

    def _odom_cb(self, msg):
        self.odom = msg

    def _make_position_sp(self, x, y, z):
        sp = PositionTarget()
        sp.coordinate_frame = 1  # LOCAL_NED
        sp.type_mask = (PositionTarget.IGNORE_AFX + PositionTarget.IGNORE_AFY +
                        PositionTarget.IGNORE_AFZ + PositionTarget.FORCE +
                        PositionTarget.IGNORE_YAW + PositionTarget.IGNORE_YAW_RATE)
        sp.position.x = x
        sp.position.y = y
        sp.position.z = z
        return sp

    def run(self):
        rate = rospy.Rate(self.loop_rate)

        # ---- 等待飞控连接 ----
        while not rospy.is_shutdown() and not self.state.connected:
            rospy.loginfo_throttle(2, "takeoff_warmup: 等待飞控连接...")
            rate.sleep()
        rospy.loginfo("takeoff_warmup: 飞控已连接")

        # ---- 等待里程计 ----
        while not rospy.is_shutdown() and self.odom.pose.pose.position.z == 0.0:
            rospy.loginfo_throttle(2, "takeoff_warmup: 等待里程计数据...")
            rate.sleep()

        init_z = self.odom.pose.pose.position.z
        target_z = init_z + self.target_altitude
        rospy.loginfo("takeoff_warmup: 初始高度=%.2f → 目标=%.2f", init_z, target_z)

        # ---- 预热 setpoint ----
        rospy.loginfo("takeoff_warmup: 预热 setpoint...")
        for i in range(100):
            if rospy.is_shutdown():
                return
            sp = self._make_position_sp(
                self.odom.pose.pose.position.x,
                self.odom.pose.pose.position.y,
                target_z)
            self.setpoint_pub.publish(sp)
            rate.sleep()

        # ---- OFFBOARD + 解锁 + 爬升 ----
        last_request = rospy.Time.now()
        start_time   = rospy.Time.now()

        while not rospy.is_shutdown():
            now = rospy.Time.now()

            # 持续发 setpoint
            sp = self._make_position_sp(
                self.odom.pose.pose.position.x,
                self.odom.pose.pose.position.y,
                target_z)
            self.setpoint_pub.publish(sp)

            # 切 OFFBOARD
            if (self.state.mode != "OFFBOARD" and
                    (now - last_request) > rospy.Duration(5.0)):
                try:
                    resp = self.set_mode(custom_mode="OFFBOARD")
                    if resp.mode_sent:
                        rospy.loginfo("takeoff_warmup: OFFBOARD 已激活")
                except rospy.ServiceException:
                    pass
                last_request = now

            # 解锁
            elif (self.state.mode == "OFFBOARD" and not self.state.armed):
                if (now - last_request) > rospy.Duration(1.0):
                    try:
                        resp = self.arming(value=True)
                        if resp.success:
                            rospy.loginfo("takeoff_warmup: 飞控已解锁")
                    except rospy.ServiceException:
                        pass
                    last_request = now

            # 检查高度
            if self.state.armed:
                if abs(self.odom.pose.pose.position.z - target_z) < self.altitude_tol:
                    if (now - last_request) > rospy.Duration(2.0):
                        rospy.loginfo("takeoff_warmup: 到达目标高度, 起飞完成")
                        break

            # 超时
            if (now - start_time) > rospy.Duration(self.takeoff_timeout):
                rospy.logwarn("takeoff_warmup: 起飞超时, 强制完成")
                break

            rate.sleep()

        # ---- 最后稳定 ----
        rospy.loginfo("takeoff_warmup: 最后稳定...")
        for _ in range(20):
            if rospy.is_shutdown():
                return
            sp = self._make_position_sp(
                self.odom.pose.pose.position.x,
                self.odom.pose.pose.position.y,
                target_z)
            self.setpoint_pub.publish(sp)
            rate.sleep()

        rospy.loginfo("takeoff_warmup: 退出, 控制权移交")


def main():
    rospy.init_node("takeoff_warmup")
    TakeoffWarmup().run()


if __name__ == "__main__":
    main()
