#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
单独穿圈测试状态机

流程：
  INIT -> TAKEOFF -> RING_PASS -> HOLD

用途：
  无人机从地面自动起飞到圆环中心附近高度，启用 ring_gate_controller
  完成视觉对准和穿越；穿越完成后不降落，持续发布当前位置悬停 setpoint，
  等待遥控器切出 OFFBOARD 手动接管。
"""

import math

import rospy
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def yaw_from_zw(z, w):
    # 由四元数的 z, w 分量直接算 yaw（绕 z 轴）
    return math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


def relative_to_world(start_x, start_y, start_z, start_yaw,
                      dx, dy, dz, dyaw):
    """把相对起飞点的偏移(在起飞点机体系下)转换到当天世界系。
    target_xy = start_xy + R(start_yaw) * (dx, dy)
    target_yaw = start_yaw + dyaw
    """
    cos_y = math.cos(start_yaw)
    sin_y = math.sin(start_yaw)
    wx = start_x + cos_y * dx - sin_y * dy
    wy = start_y + sin_y * dx + cos_y * dy
    wz = start_z + dz
    wyaw = wrap_pi(start_yaw + dyaw)
    return wx, wy, wz, wyaw


class RingOnlyTestManager:
    INIT = "INIT"
    TAKEOFF = "TAKEOFF"
    GOTO_ALIGN = "GOTO_ALIGN"
    RING_PASS = "RING_PASS"
    GOTO_LAND = "GOTO_LAND"
    LAND = "LAND"
    HOLD = "HOLD"

    RING_ENABLED_PARAM = "/ring_gate_controller/enabled"

    def __init__(self):
        self.target_altitude = float(rospy.get_param("~target_altitude", 1.2))
        self.altitude_tol = float(rospy.get_param("~altitude_tol", 0.25))
        self.takeoff_delay = float(rospy.get_param("~takeoff_delay", 5.0))
        self.takeoff_timeout = float(rospy.get_param("~takeoff_timeout", 20.0))
        self.ring_timeout = float(rospy.get_param("~ring_timeout", 60.0))
        self.setpoint_timeout = float(rospy.get_param("~setpoint_timeout", 0.75))
        self.loop_rate = float(rospy.get_param("~loop_rate", 20.0))

        # 对齐点（飞到圈正前方再穿圈）相关参数
        # align_mode=absolute: 直接填世界系绝对坐标（手动 echo odom 抄 x/y/z + quat z/w）
        #   适合当次硬件运行内采点、当次用。
        # align_mode=relative: 填相对起飞点的偏移 dx/dy/dz/dyaw_deg
        #   适合提前一天测点、第二天关机重开后在同一起飞点（位置+朝向一致）直接复用。
        self.use_align_point = bool(rospy.get_param("~use_align_point", False))
        self.align_mode = str(rospy.get_param("~align_mode", "absolute")).strip().lower()
        self.align_pos_tol = float(rospy.get_param("~align_pos_tol", 0.2))
        self.align_yaw_tol = math.radians(
            float(rospy.get_param("~align_yaw_tol_deg", 5.0)))
        self.align_settle = float(rospy.get_param("~align_settle", 2.0))
        self.align_timeout = float(rospy.get_param("~align_timeout", 30.0))

        self.align_point = None  # (x, y, z, yaw_rad) 世界系绝对值；relative 模式起飞后解算
        self.align_reached_time = rospy.Time(0)
        if self.use_align_point and self.align_mode == "absolute":
            ax = float(rospy.get_param("~align_x", 0.0))
            ay = float(rospy.get_param("~align_y", 0.0))
            az = float(rospy.get_param("~align_z", 0.0))
            qz = float(rospy.get_param("~align_quat_z", 0.0))
            qw = float(rospy.get_param("~align_quat_w", 1.0))
            ayaw = yaw_from_zw(qz, qw)
            self.align_point = (ax, ay, az, ayaw)
            rospy.loginfo(
                "对齐点(absolute): x=%.2f y=%.2f z=%.2f yaw=%.1fdeg",
                ax, ay, az, math.degrees(ayaw))

        # 穿圈后飞到指定降落点再 AUTO.LAND 降落。默认关闭。
        # land_mode 同 align_mode：absolute 填世界系 x/y/z；relative 填相对起飞点 dx/dy/dz。
        self.auto_land = bool(rospy.get_param("~auto_land", False))
        self.land_mode = str(rospy.get_param("~land_mode", "absolute")).strip().lower()
        self.land_pos_tol = float(rospy.get_param("~land_pos_tol", 0.15))
        self.land_settle = float(rospy.get_param("~land_settle", 2.0))
        self.land_timeout = float(rospy.get_param("~land_timeout", 30.0))
        self.land_point = None  # (x, y, z) 世界系绝对值；relative 模式起飞后解算
        self.land_reached_time = rospy.Time(0)
        self.last_land_mode_request = rospy.Time(0)
        if self.auto_land and self.land_mode == "absolute":
            lx = float(rospy.get_param("~land_x", 0.0))
            ly = float(rospy.get_param("~land_y", 0.0))
            lz = float(rospy.get_param("~land_z", 1.5))
            self.land_point = (lx, ly, lz)
            rospy.loginfo(
                "降落点(absolute): x=%.2f y=%.2f z=%.2f", lx, ly, lz)

        self.state = self.INIT
        self.mavros_state = State()
        self.odom = None
        self.init_pos_valid = False
        self.init_x = 0.0
        self.init_y = 0.0
        self.init_z = 0.0
        self.init_yaw = 0.0
        self.target_z = 0.0
        self.hold_pose = None
        self.ring_done = False

        self.state_enter_time = rospy.Time(0)
        self.last_mode_request = rospy.Time(0)
        self.last_arm_request = rospy.Time(0)
        self.last_setpoint_time = rospy.Time(0)
        self.last_log_state = None

        rospy.set_param(self.RING_ENABLED_PARAM, False)

        self.setpoint_pub = rospy.Publisher(
            "/mavros/setpoint_raw/local", PositionTarget, queue_size=10)

        rospy.Subscriber("/mavros/state", State, self._state_cb, queue_size=10)
        rospy.Subscriber(
            "/mavros/local_position/odom", Odometry, self._odom_cb, queue_size=10)
        rospy.Subscriber(
            "/ring_gate_controller/done", Bool, self._ring_done_cb, queue_size=1)
        rospy.Subscriber(
            "/mavros/setpoint_raw/local", PositionTarget,
            self._setpoint_cb, queue_size=10)

        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")
        self.arming_client = rospy.ServiceProxy(
            "/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy(
            "/mavros/set_mode", SetMode)

        rospy.loginfo("ring_only_test_manager: initialized")

    def _state_cb(self, msg):
        self.mavros_state = msg

    def _odom_cb(self, msg):
        self.odom = msg
        if not self.init_pos_valid:
            p = msg.pose.pose.position
            self.init_x = p.x
            self.init_y = p.y
            self.init_z = p.z
            self.init_yaw = yaw_from_quat(msg.pose.pose.orientation)
            self.target_z = self.init_z + self.target_altitude
            self.init_pos_valid = True
            rospy.loginfo(
                "ring_only_test_manager: init x=%.2f y=%.2f z=%.2f yaw=%.1fdeg target_z=%.2f",
                self.init_x, self.init_y, self.init_z,
                math.degrees(self.init_yaw), self.target_z)
            self._resolve_relative_points()

    def _resolve_relative_points(self):
        """起飞点位姿确定后，把 relative 模式的偏移解算成世界系绝对目标点。"""
        if self.use_align_point and self.align_mode == "relative":
            dx = float(rospy.get_param("~align_dx", 0.0))
            dy = float(rospy.get_param("~align_dy", 0.0))
            dz = float(rospy.get_param("~align_dz", 0.0))
            dyaw = math.radians(float(rospy.get_param("~align_dyaw_deg", 0.0)))
            self.align_point = relative_to_world(
                self.init_x, self.init_y, self.init_z, self.init_yaw,
                dx, dy, dz, dyaw)
            rospy.loginfo(
                "对齐点(relative): d=(%.2f,%.2f,%.2f) dyaw=%.1fdeg "
                "-> world=(%.2f,%.2f,%.2f,%.1fdeg)",
                dx, dy, dz, math.degrees(dyaw),
                self.align_point[0], self.align_point[1],
                self.align_point[2], math.degrees(self.align_point[3]))

        if self.auto_land and self.land_mode == "relative":
            dx = float(rospy.get_param("~land_dx", 0.0))
            dy = float(rospy.get_param("~land_dy", 0.0))
            dz = float(rospy.get_param("~land_dz", 0.0))
            wx, wy, wz, _ = relative_to_world(
                self.init_x, self.init_y, self.init_z, self.init_yaw,
                dx, dy, dz, 0.0)
            self.land_point = (wx, wy, wz)
            rospy.loginfo(
                "降落点(relative): d=(%.2f,%.2f,%.2f) -> world=(%.2f,%.2f,%.2f)",
                dx, dy, dz, wx, wy, wz)

    def _ring_done_cb(self, msg):
        if msg.data:
            self.ring_done = True

    def _setpoint_cb(self, _msg):
        self.last_setpoint_time = rospy.Time.now()

    def state_age(self):
        return (rospy.Time.now() - self.state_enter_time).to_sec()

    def transition(self, new_state):
        rospy.loginfo("ring_only_test_manager: %s -> %s", self.state, new_state)
        self.state = new_state
        self.state_enter_time = rospy.Time.now()

    def make_position_sp(self, x, y, z, yaw):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        sp.type_mask = (
            PositionTarget.IGNORE_VX
            | PositionTarget.IGNORE_VY
            | PositionTarget.IGNORE_VZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.FORCE
            | PositionTarget.IGNORE_YAW_RATE
        )
        sp.position.x = x
        sp.position.y = y
        sp.position.z = z
        sp.yaw = yaw
        return sp

    def publish_position(self, x, y, z, yaw):
        self.setpoint_pub.publish(self.make_position_sp(x, y, z, yaw))

    def capture_hold_pose(self):
        if self.odom is None:
            return
        p = self.odom.pose.pose.position
        yaw = yaw_from_quat(self.odom.pose.pose.orientation)
        self.hold_pose = (p.x, p.y, p.z, yaw)

    def publish_hold(self):
        if self.hold_pose is None:
            self.capture_hold_pose()
        if self.hold_pose is None:
            return
        self.publish_position(*self.hold_pose)

    def request_offboard_and_arm(self):
        now = rospy.Time.now()
        if (self.mavros_state.mode != "OFFBOARD"
                and (now - self.last_mode_request) > rospy.Duration(2.0)):
            try:
                self.set_mode_client(custom_mode="OFFBOARD")
                rospy.loginfo("ring_only_test_manager: request OFFBOARD")
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(2.0, "set_mode failed: %s", exc)
            self.last_mode_request = now
            return

        if (self.mavros_state.mode == "OFFBOARD"
                and not self.mavros_state.armed
                and (now - self.last_arm_request) > rospy.Duration(1.0)):
            try:
                self.arming_client(value=True)
                rospy.loginfo("ring_only_test_manager: request arm")
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(2.0, "arming failed: %s", exc)
            self.last_arm_request = now

    def altitude_reached(self):
        if self.odom is None:
            return False
        z = self.odom.pose.pose.position.z
        return abs(z - self.target_z) <= self.altitude_tol

    def align_point_reached(self):
        if self.odom is None or self.align_point is None:
            return False
        ax, ay, az, ayaw = self.align_point
        p = self.odom.pose.pose.position
        yaw = yaw_from_quat(self.odom.pose.pose.orientation)
        d = math.sqrt((p.x - ax) ** 2 + (p.y - ay) ** 2 + (p.z - az) ** 2)
        dyaw = abs(math.atan2(math.sin(yaw - ayaw), math.cos(yaw - ayaw)))
        rospy.loginfo_throttle(
            0.5,
            "GOTO_ALIGN dpos=%.2fm dyaw=%.1fdeg target=(%.2f,%.2f,%.2f,%.1fdeg)",
            d, math.degrees(dyaw), ax, ay, az, math.degrees(ayaw))
        return d <= self.align_pos_tol and dyaw <= self.align_yaw_tol

    def enter_ring_pass(self):
        self.ring_done = False
        self.last_setpoint_time = rospy.Time.now()
        rospy.set_param(self.RING_ENABLED_PARAM, True)
        self.transition(self.RING_PASS)

    def land_point_reached(self):
        if self.odom is None or self.land_point is None:
            return False
        lx, ly, lz = self.land_point
        p = self.odom.pose.pose.position
        d = math.sqrt(
            (p.x - lx) ** 2
            + (p.y - ly) ** 2
            + (p.z - lz) ** 2)
        rospy.loginfo_throttle(
            0.5,
            "GOTO_LAND dpos=%.2fm target=(%.2f,%.2f,%.2f)",
            d, lx, ly, lz)
        return d <= self.land_pos_tol

    def ring_pass_finished(self):
        """穿圈结束后：开 auto_land 则飞降落点，否则 HOLD 等接管。"""
        rospy.set_param(self.RING_ENABLED_PARAM, False)
        if self.auto_land and self.land_point is not None:
            self.land_reached_time = rospy.Time(0)
            self.transition(self.GOTO_LAND)
        else:
            self.capture_hold_pose()
            self.transition(self.HOLD)

    def spin(self):
        rate = rospy.Rate(self.loop_rate)
        while not rospy.is_shutdown():
            self.step()
            rate.sleep()

    def step(self):
        if self.state != self.last_log_state:
            rospy.loginfo("ring_only_test_manager state: %s", self.state)
            self.last_log_state = self.state

        if self.state == self.INIT:
            rospy.set_param(self.RING_ENABLED_PARAM, False)
            if not self.mavros_state.connected:
                rospy.loginfo_throttle(2.0, "waiting for MAVROS connection...")
                return
            if not self.init_pos_valid:
                rospy.loginfo_throttle(2.0, "waiting for local odom...")
                return
            self.transition(self.TAKEOFF)
            rospy.logwarn(
                "ring_only_test_manager: %.1fs later request OFFBOARD takeoff; RC ready",
                self.takeoff_delay)
            return

        if self.state == self.TAKEOFF:
            self.publish_position(
                self.init_x, self.init_y, self.target_z, self.init_yaw)

            if self.state_age() < self.takeoff_delay:
                return

            self.request_offboard_and_arm()

            if (self.mavros_state.mode == "OFFBOARD"
                    and self.mavros_state.armed
                    and self.altitude_reached()):
                if self.use_align_point and self.align_point is not None:
                    self.align_reached_time = rospy.Time(0)
                    self.transition(self.GOTO_ALIGN)
                else:
                    if self.use_align_point and self.align_point is None:
                        rospy.logwarn(
                            "use_align_point=true 但无对齐点，跳过对齐直接穿圈")
                    self.enter_ring_pass()
                return

            if self.state_age() > self.takeoff_delay + self.takeoff_timeout:
                rospy.logerr(
                    "ring_only_test_manager: takeoff timeout; holding, ring controller not enabled")
                self.capture_hold_pose()
                self.transition(self.HOLD)
            return

        if self.state == self.GOTO_ALIGN:
            ax, ay, az, ayaw = self.align_point
            self.publish_position(ax, ay, az, ayaw)

            if self.align_point_reached():
                if self.align_reached_time == rospy.Time(0):
                    self.align_reached_time = rospy.Time.now()
                settle = (rospy.Time.now() - self.align_reached_time).to_sec()
                if settle >= self.align_settle:
                    rospy.loginfo(
                        "ring_only_test_manager: 到达对齐点并稳定，开始视觉穿圈")
                    self.enter_ring_pass()
                    return
            else:
                self.align_reached_time = rospy.Time(0)

            if self.state_age() > self.align_timeout:
                rospy.logwarn(
                    "ring_only_test_manager: 飞往对齐点超时；HOLD")
                self.capture_hold_pose()
                self.transition(self.HOLD)
            return

        if self.state == self.RING_PASS:
            # ring_gate_controller publishes setpoints in this state.
            if self.ring_done:
                if self.auto_land:
                    rospy.loginfo(
                        "ring_only_test_manager: ring pass done; 飞往降落点")
                else:
                    rospy.loginfo(
                        "ring_only_test_manager: ring pass done; holding for manual takeover")
                self.ring_pass_finished()
                return

            setpoint_age = (rospy.Time.now() - self.last_setpoint_time).to_sec()
            if setpoint_age > self.setpoint_timeout:
                rospy.logwarn(
                    "ring_only_test_manager: no ring controller setpoint for %.2fs; holding",
                    setpoint_age)
                rospy.set_param(self.RING_ENABLED_PARAM, False)
                self.capture_hold_pose()
                self.transition(self.HOLD)
                return

            if self.state_age() > self.ring_timeout:
                rospy.logwarn(
                    "ring_only_test_manager: ring pass timeout; disabling controller and holding")
                rospy.set_param(self.RING_ENABLED_PARAM, False)
                self.capture_hold_pose()
                self.transition(self.HOLD)
            return

        if self.state == self.GOTO_LAND:
            # 飞到降落点上方（保持当前朝向，不控 yaw 用当前 yaw）
            cur_yaw = self.init_yaw
            if self.odom is not None:
                cur_yaw = yaw_from_quat(self.odom.pose.pose.orientation)
            lx, ly, lz = self.land_point
            self.publish_position(lx, ly, lz, cur_yaw)

            if self.land_point_reached():
                if self.land_reached_time == rospy.Time(0):
                    self.land_reached_time = rospy.Time.now()
                settle = (rospy.Time.now() - self.land_reached_time).to_sec()
                if settle >= self.land_settle:
                    rospy.loginfo(
                        "ring_only_test_manager: 到达降落点并稳定，切 AUTO.LAND 降落")
                    self.transition(self.LAND)
                    return
            else:
                self.land_reached_time = rospy.Time(0)

            if self.state_age() > self.land_timeout:
                rospy.logwarn(
                    "ring_only_test_manager: 飞往降落点超时，仍切 AUTO.LAND 降落")
                self.transition(self.LAND)
            return

        if self.state == self.LAND:
            # 安全降落：在 AUTO.LAND 真正生效前，持续发降落点悬停 setpoint 维持
            # OFFBOARD（避免 setpoint 中断触发 failsafe），并周期性重试切 AUTO.LAND；
            # 一旦确认 mavros_state.mode == "AUTO.LAND" 才停止发 setpoint，交给 PX4 降落。
            if self.mavros_state.mode == "AUTO.LAND":
                rospy.loginfo_throttle(
                    5.0, "ring_only_test_manager: AUTO.LAND 已生效，PX4 自主降落中")
                return

            # 还没切成功：继续维持悬停 setpoint
            if self.land_point is not None:
                cur_yaw = self.init_yaw
                if self.odom is not None:
                    cur_yaw = yaw_from_quat(self.odom.pose.pose.orientation)
                lx, ly, lz = self.land_point
                self.publish_position(lx, ly, lz, cur_yaw)
            else:
                self.publish_hold()

            # 周期性重试切 AUTO.LAND（最小间隔 1s，避免刷爆服务）
            now = rospy.Time.now()
            if (now - self.last_land_mode_request) > rospy.Duration(1.0):
                try:
                    resp = self.set_mode_client(custom_mode="AUTO.LAND")
                    if getattr(resp, "mode_sent", False):
                        rospy.loginfo(
                            "ring_only_test_manager: AUTO.LAND 请求已接受，等待生效")
                    else:
                        rospy.logwarn_throttle(
                            2.0, "ring_only_test_manager: AUTO.LAND 请求未被接受，重试")
                except rospy.ServiceException as exc:
                    rospy.logwarn_throttle(2.0, "set AUTO.LAND failed: %s", exc)
                self.last_land_mode_request = now
            return

        if self.state == self.HOLD:
            self.publish_hold()
            rospy.loginfo_throttle(
                5.0, "ring_only_test_manager: HOLD, switch RC mode to take over")
            return


def main():
    rospy.init_node("ring_only_test_manager")
    RingOnlyTestManager().spin()


if __name__ == "__main__":
    main()
