#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
National-style mission manager.

One node owns the high-level mission state. Submodules are enabled only during
their own stage so only one controller publishes /mavros/setpoint_raw/local at a
time.

Flow:
  INIT -> TAKEOFF -> OBSTACLE_AVOID -> GOTO_ALIGN -> RING_PASS
       -> GOTO_LAND -> LAND -> DONE

Submodules:
  safe_landing_node      external_control + cruise_only, obstacle cruise only
  ring_gate_controller   visual ring alignment and pass only
"""

import math

import rospy
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


def param_bool(name, default=False):
    value = rospy.get_param(name, default)
    if isinstance(value, str):
        return value.strip().lower() in ("true", "1", "yes", "on")
    return bool(value)


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def yaw_from_zw(z, w):
    n = math.hypot(z, w)
    if n > 1e-6:
        z /= n
        w /= n
    return math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


def relative_to_world(start_x, start_y, start_z, start_yaw,
                      dx, dy, dz, dyaw):
    cos_y = math.cos(start_yaw)
    sin_y = math.sin(start_yaw)
    wx = start_x + cos_y * dx - sin_y * dy
    wy = start_y + sin_y * dx + cos_y * dy
    wz = start_z + dz
    wyaw = wrap_pi(start_yaw + dyaw)
    return wx, wy, wz, wyaw


class MissionManager:
    INIT = "INIT"
    TAKEOFF = "TAKEOFF"
    OBSTACLE_AVOID = "OBSTACLE_AVOID"
    GOTO_ALIGN = "GOTO_ALIGN"
    RING_PASS = "RING_PASS"
    GOTO_LAND = "GOTO_LAND"
    LAND = "LAND"
    HOLD = "HOLD"
    DONE = "DONE"

    def __init__(self):
        self.ring_enabled_param = rospy.get_param(
            "~ring_enabled_param", "/ring_gate_controller/enabled")
        self.safe_enabled_param = rospy.get_param(
            "~safe_enabled_param", "/safe_landing_node/enabled")

        self.use_safe_avoidance = param_bool("~use_safe_avoidance", True)
        self.safe_timeout = float(rospy.get_param("~safe_timeout", 60.0))

        self.target_altitude = float(rospy.get_param("~target_altitude", 1.5))
        self.altitude_tol = float(rospy.get_param("~altitude_tol", 0.25))
        self.takeoff_delay = float(rospy.get_param("~takeoff_delay", 5.0))
        self.takeoff_timeout = float(rospy.get_param("~takeoff_timeout", 20.0))
        self.ring_timeout = float(rospy.get_param("~ring_timeout", 60.0))
        self.setpoint_timeout = float(rospy.get_param("~setpoint_timeout", 0.3))
        self.ring_handoff_grace = float(rospy.get_param("~ring_handoff_grace", 0.7))
        self.loop_rate = float(rospy.get_param("~loop_rate", 20.0))

        self.use_align_point = param_bool("~use_align_point", False)
        self.align_point_valid = param_bool("~align_point_valid", False)
        self.align_mode = str(rospy.get_param("~align_mode", "relative")).strip().lower()
        self.align_pos_tol = float(rospy.get_param("~align_pos_tol", 0.2))
        self.align_yaw_tol = math.radians(
            float(rospy.get_param("~align_yaw_tol_deg", 5.0)))
        self.align_settle = float(rospy.get_param("~align_settle", 2.0))
        self.align_timeout = float(rospy.get_param("~align_timeout", 30.0))
        self.align_point = None
        self.align_reached_time = rospy.Time(0)

        if self.use_align_point and self.align_point_valid and self.align_mode == "absolute":
            ax = float(rospy.get_param("~align_x", 0.0))
            ay = float(rospy.get_param("~align_y", 0.0))
            az = float(rospy.get_param("~align_z", 0.0))
            qz = float(rospy.get_param("~align_quat_z", 0.0))
            qw = float(rospy.get_param("~align_quat_w", 1.0))
            ayaw = yaw_from_zw(qz, qw)
            self.align_point = (ax, ay, az, ayaw)
            rospy.loginfo(
                "mission align absolute: x=%.2f y=%.2f z=%.2f yaw=%.1fdeg",
                ax, ay, az, math.degrees(ayaw))

        self.auto_land = param_bool("~auto_land", False)
        self.land_point_valid = param_bool("~land_point_valid", False)
        self.land_mode = str(rospy.get_param("~land_mode", "relative")).strip().lower()
        self.land_pos_tol = float(rospy.get_param("~land_pos_tol", 0.15))
        self.land_settle = float(rospy.get_param("~land_settle", 2.0))
        self.land_timeout = float(rospy.get_param("~land_timeout", 30.0))
        self.land_on_timeout = param_bool("~land_on_timeout", False)
        self.land_point = None
        self.land_reached_time = rospy.Time(0)

        if self.auto_land and self.land_point_valid and self.land_mode == "absolute":
            lx = float(rospy.get_param("~land_x", 0.0))
            ly = float(rospy.get_param("~land_y", 0.0))
            lz = float(rospy.get_param("~land_z", 1.5))
            self.land_point = (lx, ly, lz)
            rospy.loginfo(
                "mission land absolute: x=%.2f y=%.2f z=%.2f", lx, ly, lz)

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

        self.safe_done = False
        self.safe_failed = False
        self.ring_done = False

        self.state_enter_time = rospy.Time(0)
        self.last_mode_request = rospy.Time(0)
        self.last_arm_request = rospy.Time(0)
        self.last_setpoint_time = rospy.Time(0)
        self.ring_handoff_until = rospy.Time(0)
        self.last_log_state = None

        rospy.set_param(self.ring_enabled_param, False)
        rospy.set_param(self.safe_enabled_param, False)

        self.setpoint_pub = rospy.Publisher(
            "/mavros/setpoint_raw/local", PositionTarget, queue_size=10)

        rospy.Subscriber("/mavros/state", State, self._state_cb, queue_size=10)
        rospy.Subscriber(
            "/mavros/local_position/odom", Odometry, self._odom_cb, queue_size=10)
        rospy.Subscriber(
            rospy.get_param("~safe_done_topic", "/safe_landing_node/done"),
            Bool, self._safe_done_cb, queue_size=1)
        rospy.Subscriber(
            rospy.get_param("~safe_failed_topic", "/safe_landing_node/failed"),
            Bool, self._safe_failed_cb, queue_size=1)
        rospy.Subscriber(
            rospy.get_param("~ring_done_topic", "/ring_gate_controller/done"),
            Bool, self._ring_done_cb, queue_size=1)
        rospy.Subscriber(
            "/mavros/setpoint_raw/local", PositionTarget,
            self._setpoint_cb, queue_size=20)

        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")
        self.arming_client = rospy.ServiceProxy(
            "/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy(
            "/mavros/set_mode", SetMode)

        rospy.loginfo("mission_manager: initialized")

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
                "mission init: x=%.2f y=%.2f z=%.2f yaw=%.1fdeg target_z=%.2f",
                self.init_x, self.init_y, self.init_z,
                math.degrees(self.init_yaw), self.target_z)
            self.resolve_relative_points()

    def resolve_relative_points(self):
        if self.use_align_point and self.align_point_valid and self.align_mode == "relative":
            dx = float(rospy.get_param("~align_dx", 0.0))
            dy = float(rospy.get_param("~align_dy", 0.0))
            dz = float(rospy.get_param("~align_dz", 0.0))
            dyaw = math.radians(float(rospy.get_param("~align_dyaw_deg", 0.0)))
            self.align_point = relative_to_world(
                self.init_x, self.init_y, self.init_z, self.init_yaw,
                dx, dy, dz, dyaw)
            rospy.loginfo(
                "mission align relative: d=(%.2f,%.2f,%.2f) dyaw=%.1fdeg -> "
                "world=(%.2f,%.2f,%.2f,%.1fdeg)",
                dx, dy, dz, math.degrees(dyaw),
                self.align_point[0], self.align_point[1],
                self.align_point[2], math.degrees(self.align_point[3]))
        elif self.use_align_point and not self.align_point_valid:
            rospy.logwarn("use_align_point=true but align_point_valid=false; skip GOTO_ALIGN")

        if self.auto_land and self.land_point_valid and self.land_mode == "relative":
            dx = float(rospy.get_param("~land_dx", 0.0))
            dy = float(rospy.get_param("~land_dy", 0.0))
            dz = float(rospy.get_param("~land_dz", self.target_altitude))
            wx, wy, wz, _ = relative_to_world(
                self.init_x, self.init_y, self.init_z, self.init_yaw,
                dx, dy, dz, 0.0)
            self.land_point = (wx, wy, wz)
            rospy.loginfo(
                "mission land relative: d=(%.2f,%.2f,%.2f) -> world=(%.2f,%.2f,%.2f)",
                dx, dy, dz, wx, wy, wz)
        elif self.auto_land and not self.land_point_valid:
            rospy.logwarn("auto_land=true but land_point_valid=false; final stage will HOLD")

    def _safe_done_cb(self, msg):
        if msg.data:
            self.safe_done = True

    def _safe_failed_cb(self, msg):
        if msg.data:
            self.safe_failed = True

    def _ring_done_cb(self, msg):
        if msg.data:
            self.ring_done = True

    def _setpoint_cb(self, _msg):
        self.last_setpoint_time = rospy.Time.now()

    def state_age(self):
        return (rospy.Time.now() - self.state_enter_time).to_sec()

    def transition(self, new_state):
        rospy.loginfo("mission_manager: %s -> %s", self.state, new_state)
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
        if self.hold_pose is not None:
            self.publish_position(*self.hold_pose)

    def request_offboard_and_arm(self):
        now = rospy.Time.now()
        if (self.mavros_state.mode != "OFFBOARD"
                and (now - self.last_mode_request) > rospy.Duration(2.0)):
            try:
                self.set_mode_client(custom_mode="OFFBOARD")
                rospy.loginfo("mission_manager: request OFFBOARD")
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(2.0, "set_mode failed: %s", exc)
            self.last_mode_request = now
            return

        if (self.mavros_state.mode == "OFFBOARD"
                and not self.mavros_state.armed
                and (now - self.last_arm_request) > rospy.Duration(1.0)):
            try:
                self.arming_client(value=True)
                rospy.loginfo("mission_manager: request arm")
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(2.0, "arming failed: %s", exc)
            self.last_arm_request = now

    def request_auto_land(self):
        now = rospy.Time.now()
        if (self.mavros_state.mode != "AUTO.LAND"
                and (now - self.last_mode_request) > rospy.Duration(2.0)):
            try:
                self.set_mode_client(custom_mode="AUTO.LAND")
                rospy.loginfo("mission_manager: request AUTO.LAND")
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(2.0, "set AUTO.LAND failed: %s", exc)
            self.last_mode_request = now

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
        dyaw = abs(wrap_pi(yaw - ayaw))
        rospy.loginfo_throttle(
            0.5,
            "GOTO_ALIGN dpos=%.2fm dyaw=%.1fdeg target=(%.2f,%.2f,%.2f,%.1fdeg)",
            d, math.degrees(dyaw), ax, ay, az, math.degrees(ayaw))
        return d <= self.align_pos_tol and dyaw <= self.align_yaw_tol

    def land_point_reached(self):
        if self.odom is None or self.land_point is None:
            return False
        lx, ly, lz = self.land_point
        p = self.odom.pose.pose.position
        d = math.sqrt((p.x - lx) ** 2 + (p.y - ly) ** 2 + (p.z - lz) ** 2)
        rospy.loginfo_throttle(
            0.5, "GOTO_LAND dpos=%.2fm target=(%.2f,%.2f,%.2f)",
            d, lx, ly, lz)
        return d <= self.land_pos_tol

    def start_obstacle_avoid(self):
        self.safe_done = False
        self.safe_failed = False
        rospy.set_param(self.safe_enabled_param, True)
        self.transition(self.OBSTACLE_AVOID)

    def start_ring_pass(self):
        self.ring_done = False
        self.capture_hold_pose()
        self.last_setpoint_time = rospy.Time.now()
        self.ring_handoff_until = rospy.Time.now() + rospy.Duration(self.ring_handoff_grace)
        rospy.set_param(self.ring_enabled_param, True)
        self.transition(self.RING_PASS)

    def after_obstacle(self):
        if self.align_point is not None:
            self.align_reached_time = rospy.Time(0)
            self.transition(self.GOTO_ALIGN)
        else:
            self.start_ring_pass()

    def after_ring(self):
        rospy.set_param(self.ring_enabled_param, False)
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
            rospy.loginfo("mission_manager state: %s", self.state)
            self.last_log_state = self.state

        if self.state == self.INIT:
            rospy.set_param(self.ring_enabled_param, False)
            rospy.set_param(self.safe_enabled_param, False)
            if not self.mavros_state.connected:
                rospy.loginfo_throttle(2.0, "waiting for MAVROS connection...")
                return
            if not self.init_pos_valid:
                rospy.loginfo_throttle(2.0, "waiting for local odom...")
                return
            self.transition(self.TAKEOFF)
            rospy.logwarn(
                "mission_manager: %.1fs later request OFFBOARD takeoff; RC ready",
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
                if self.use_safe_avoidance:
                    self.start_obstacle_avoid()
                else:
                    self.after_obstacle()
                return

            if self.state_age() > self.takeoff_delay + self.takeoff_timeout:
                rospy.logerr("mission_manager: takeoff timeout; HOLD")
                self.capture_hold_pose()
                self.transition(self.HOLD)
            return

        if self.state == self.OBSTACLE_AVOID:
            # safe_landing_node publishes setpoints in this state.
            if self.safe_done:
                rospy.set_param(self.safe_enabled_param, False)
                rospy.loginfo("mission_manager: obstacle stage done")
                self.after_obstacle()
                return
            if self.safe_failed:
                rospy.set_param(self.safe_enabled_param, False)
                rospy.logerr("mission_manager: obstacle stage failed; HOLD")
                self.capture_hold_pose()
                self.transition(self.HOLD)
                return
            if self.state_age() > self.safe_timeout:
                rospy.set_param(self.safe_enabled_param, False)
                rospy.logerr("mission_manager: obstacle stage timeout; HOLD")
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
                    rospy.loginfo("mission_manager: align reached; start ring pass")
                    self.start_ring_pass()
                    return
            else:
                self.align_reached_time = rospy.Time(0)

            if self.state_age() > self.align_timeout:
                rospy.logwarn("mission_manager: GOTO_ALIGN timeout; HOLD")
                self.capture_hold_pose()
                self.transition(self.HOLD)
            return

        if self.state == self.RING_PASS:
            # ring_gate_controller publishes setpoints in this state.
            if self.ring_done:
                rospy.loginfo("mission_manager: ring pass done")
                self.after_ring()
                return

            if rospy.Time.now() < self.ring_handoff_until:
                self.publish_hold()
                rospy.loginfo_throttle(
                    1.0,
                    "mission_manager: ring handoff grace %.1fs, keeping hold setpoint",
                    self.ring_handoff_grace)
                return

            setpoint_age = (rospy.Time.now() - self.last_setpoint_time).to_sec()
            if setpoint_age > self.setpoint_timeout:
                rospy.logwarn(
                    "mission_manager: no ring setpoint for %.2fs; HOLD",
                    setpoint_age)
                rospy.set_param(self.ring_enabled_param, False)
                self.capture_hold_pose()
                self.transition(self.HOLD)
                return

            if self.state_age() > self.ring_timeout:
                rospy.logwarn("mission_manager: ring pass timeout; HOLD")
                rospy.set_param(self.ring_enabled_param, False)
                self.capture_hold_pose()
                self.transition(self.HOLD)
            return

        if self.state == self.GOTO_LAND:
            lx, ly, lz = self.land_point
            yaw = self.init_yaw
            if self.odom is not None:
                yaw = yaw_from_quat(self.odom.pose.pose.orientation)
            self.publish_position(lx, ly, lz, yaw)

            if self.land_point_reached():
                if self.land_reached_time == rospy.Time(0):
                    self.land_reached_time = rospy.Time.now()
                settle = (rospy.Time.now() - self.land_reached_time).to_sec()
                if settle >= self.land_settle:
                    rospy.loginfo("mission_manager: land point reached; AUTO.LAND")
                    self.transition(self.LAND)
                    return
            else:
                self.land_reached_time = rospy.Time(0)

            if self.state_age() > self.land_timeout:
                if self.land_on_timeout:
                    rospy.logwarn("mission_manager: GOTO_LAND timeout; AUTO.LAND anyway")
                    self.transition(self.LAND)
                else:
                    rospy.logwarn("mission_manager: GOTO_LAND timeout; HOLD")
                    self.capture_hold_pose()
                    self.transition(self.HOLD)
            return

        if self.state == self.LAND:
            if self.land_point is not None:
                lx, ly, lz = self.land_point
                self.publish_position(lx, ly, lz, self.init_yaw)
            else:
                self.publish_hold()
            self.request_auto_land()
            rospy.loginfo_throttle(
                5.0, "mission_manager: LAND mode=%s armed=%s",
                self.mavros_state.mode, self.mavros_state.armed)
            if self.mavros_state.mode == "AUTO.LAND" and not self.mavros_state.armed:
                self.transition(self.DONE)
            return

        if self.state == self.HOLD:
            rospy.set_param(self.ring_enabled_param, False)
            rospy.set_param(self.safe_enabled_param, False)
            self.publish_hold()
            rospy.loginfo_throttle(
                5.0, "mission_manager: HOLD, switch RC mode to take over")
            return

        if self.state == self.DONE:
            rospy.loginfo_throttle(5.0, "mission_manager: DONE")
            return


def main():
    rospy.init_node("mission_manager")
    MissionManager().spin()


if __name__ == "__main__":
    main()
