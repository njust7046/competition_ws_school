#!/usr/bin/env python3

import math

import rospy
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf.transformations import euler_from_quaternion

from ring_gate_perception.msg import RingGate


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


class RingGateController:
    SEARCH = "SEARCH"
    ALIGN = "ALIGN"
    PASS = "PASS"
    DONE = "DONE"

    def __init__(self):
        rospy.set_param("~enabled", bool(rospy.get_param("~enabled", False)))
        self.enabled = bool(rospy.get_param("~enabled"))
        self.prev_enabled = self.enabled
        self.auto_offboard = bool(rospy.get_param("~auto_offboard", False))
        self.auto_arm = bool(rospy.get_param("~auto_arm", False))

        self.gate_topic = rospy.get_param("~gate_topic", "/ring_gate_detector/target")
        self.odom_topic = rospy.get_param("~odom_topic", "/mavros/local_position/odom")
        self.state_topic = rospy.get_param("~state_topic", "/mavros/state")
        self.setpoint_topic = rospy.get_param(
            "~setpoint_topic", "/mavros/setpoint_raw/local"
        )

        self.min_confidence = float(rospy.get_param("~min_confidence", 0.35))
        self.detection_timeout = float(rospy.get_param("~detection_timeout", 0.35))
        self.stable_frames = int(rospy.get_param("~stable_frames", 5))
        self.align_pixel_tolerance_u = float(
            rospy.get_param("~align_pixel_tolerance_u", 45.0)
        )
        self.align_pixel_tolerance_v = float(
            rospy.get_param("~align_pixel_tolerance_v", 45.0)
        )
        self.pass_trigger_distance = float(
            rospy.get_param("~pass_trigger_distance", 1.25)
        )
        self.min_valid_distance = float(rospy.get_param("~min_valid_distance", 0.2))
        self.pass_duration = float(rospy.get_param("~pass_duration", 4.0))
        self.pass_speed = float(rospy.get_param("~pass_speed", 0.35))
        self.max_approach_speed = float(rospy.get_param("~max_approach_speed", 0.30))
        self.min_approach_speed = float(rospy.get_param("~min_approach_speed", 0.08))
        self.kp_forward = float(rospy.get_param("~kp_forward", 0.35))
        self.kp_lateral = float(rospy.get_param("~kp_lateral", 0.75))
        self.kp_vertical = float(rospy.get_param("~kp_vertical", 0.65))
        self.max_lateral_speed = float(rospy.get_param("~max_lateral_speed", 0.25))
        self.max_vertical_speed = float(rospy.get_param("~max_vertical_speed", 0.20))
        self.lateral_sign = float(rospy.get_param("~lateral_sign", 1.0))
        self.vertical_sign = float(rospy.get_param("~vertical_sign", 1.0))
        self.forward_sign = float(rospy.get_param("~forward_sign", 1.0))

        self.state = self.SEARCH
        self.last_gate = None
        self.last_gate_time = rospy.Time(0)
        self.stable_count = 0
        self.pass_start = None
        self.hold_position = None
        self.odom = None
        self.current_yaw = 0.0
        self.mavros_state = State()
        self.last_mode_request = rospy.Time(0)
        self.last_log_state = None

        self.setpoint_pub = rospy.Publisher(
            self.setpoint_topic, PositionTarget, queue_size=20
        )
        self.done_pub = rospy.Publisher(
            "~done", Bool, queue_size=1, latch=True
        )
        self.mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.arm_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)

        rospy.Subscriber(self.gate_topic, RingGate, self.gate_cb, queue_size=5)
        rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=10)
        rospy.Subscriber(self.state_topic, State, self.state_cb, queue_size=10)

    def gate_cb(self, msg):
        self.last_gate = msg
        self.last_gate_time = rospy.Time.now()
        if msg.detected and msg.confidence >= self.min_confidence:
            self.stable_count = min(self.stable_count + 1, self.stable_frames * 3)
        else:
            self.stable_count = 0
        rospy.loginfo_throttle(
            1.0,
            "GATE_RX detected=%s conf=%.2f center=(%.0f,%.0f) img=(%dx%d) "
            "cam_xy=(%+.2f,%+.2f)[x_right,y_down] dist=%.2fm stable=%d/%d source=%s",
            msg.detected,
            msg.confidence,
            msg.center_u,
            msg.center_v,
            msg.image_width,
            msg.image_height,
            msg.position_camera.x,
            msg.position_camera.y,
            msg.distance,
            self.stable_count,
            self.stable_frames,
            msg.source,
        )

    def odom_cb(self, msg):
        self.odom = msg
        q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.current_yaw = yaw

    def state_cb(self, msg):
        self.mavros_state = msg

    def spin(self):
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            self.step()
            rate.sleep()

    def reset_for_new_run(self):
        self.state = self.SEARCH
        self.last_gate = None
        self.last_gate_time = rospy.Time(0)
        self.stable_count = 0
        self.pass_start = None
        self.hold_position = None
        self.last_log_state = None
        self.done_pub.publish(Bool(data=False))

    def step(self):
        if self.odom is None:
            rospy.loginfo_throttle(1.0, "waiting for odom")
            return

        self.maybe_request_offboard()

        new_enabled = bool(rospy.get_param("~enabled", False))
        if new_enabled and not self.prev_enabled:
            rospy.loginfo("ring controller enabled; resetting state")
            self.reset_for_new_run()
        self.enabled = new_enabled
        self.prev_enabled = new_enabled

        if not self.enabled:
            return

        if self.state != self.last_log_state:
            rospy.loginfo("ring controller state: %s", self.state)
            self.last_log_state = self.state

        if self.state == self.SEARCH:
            self.publish_hold()
            if self.has_stable_gate():
                self.state = self.ALIGN
            return

        if self.state == self.ALIGN:
            if not self.has_recent_gate():
                rospy.logwarn_throttle(1.0, "ring lost; holding")
                self.stable_count = 0
                self.state = self.SEARCH
                self.capture_hold_position()
                self.publish_hold()
                return

            if self.is_aligned_for_pass(self.last_gate):
                self.pass_start = rospy.Time.now()
                self.state = self.PASS
                gate = self.last_gate
                width = float(gate.image_width) if gate.image_width > 0 else 640.0
                height = float(gate.image_height) if gate.image_height > 0 else 480.0
                rospy.loginfo(
                    "ring aligned; starting pass: err_uv=(%+.0f,%+.0f) "
                    "tol=(%.0f,%.0f) dist=%.2fm trigger=%.2fm",
                    gate.center_u - width * 0.5,
                    gate.center_v - height * 0.5,
                    self.align_pixel_tolerance_u,
                    self.align_pixel_tolerance_v,
                    gate.distance,
                    self.pass_trigger_distance,
                )
                self.publish_pass_velocity()
                return

            self.publish_align_velocity(self.last_gate)
            return

        if self.state == self.PASS:
            elapsed = (rospy.Time.now() - self.pass_start).to_sec()
            if elapsed < self.pass_duration:
                self.publish_pass_velocity()
            else:
                self.capture_hold_position()
                self.state = self.DONE
                self.publish_hold()
                rospy.loginfo("ring pass complete; signalling done")
                self.done_pub.publish(Bool(data=True))
                rospy.set_param("~enabled", False)
            return

        if self.state == self.DONE:
            return

    def has_recent_gate(self):
        if self.last_gate is None:
            return False
        if not self.last_gate.detected:
            return False
        if self.last_gate.confidence < self.min_confidence:
            return False
        return (rospy.Time.now() - self.last_gate_time).to_sec() <= self.detection_timeout

    def has_stable_gate(self):
        return self.has_recent_gate() and self.stable_count >= self.stable_frames

    def is_aligned_for_pass(self, gate):
        return self.alignment_check(gate)["aligned"]

    def alignment_check(self, gate):
        width = float(gate.image_width) if gate.image_width > 0 else 640.0
        height = float(gate.image_height) if gate.image_height > 0 else 480.0
        err_u = gate.center_u - width * 0.5
        err_v = gate.center_v - height * 0.5
        centered = (
            abs(err_u) <= self.align_pixel_tolerance_u
            and abs(err_v) <= self.align_pixel_tolerance_v
        )
        close_enough = gate.distance <= self.pass_trigger_distance
        distance_valid = (
            math.isfinite(gate.distance)
            and gate.distance >= self.min_valid_distance
        )
        stable = self.has_stable_gate()
        aligned = centered and distance_valid and close_enough and stable
        return {
            "aligned": aligned,
            "centered": centered,
            "close_enough": close_enough,
            "distance_valid": distance_valid,
            "stable": stable,
            "err_u": err_u,
            "err_v": err_v,
        }

    def publish_align_velocity(self, gate):
        if math.isfinite(gate.distance):
            distance_error = max(0.0, gate.distance - self.pass_trigger_distance)
        else:
            distance_error = 0.0
        vx = self.kp_forward * distance_error
        if distance_error > 0.25:
            vx = max(vx, self.min_approach_speed)
        vx = clamp(vx, 0.0, self.max_approach_speed)

        gate_x = gate.position_camera.x if math.isfinite(gate.position_camera.x) else 0.0
        gate_y = gate.position_camera.y if math.isfinite(gate.position_camera.y) else 0.0
        vy_raw = self.lateral_sign * self.kp_lateral * gate_x
        vz_raw = self.vertical_sign * self.kp_vertical * gate_y
        vy = clamp(vy_raw, -self.max_lateral_speed, self.max_lateral_speed)
        vz = clamp(vz_raw, -self.max_vertical_speed, self.max_vertical_speed)

        check = self.alignment_check(gate)
        out_vx = self.forward_sign * vx

        rospy.loginfo_throttle(
            0.5,
            "ALIGN_CHK centered=%s close=%s dist_valid=%s stable=%d/%d "
            "err_uv=(%+.0f,%+.0f) tol=(%.0f,%.0f) dist=%.2fm trigger=%.2fm",
            check["centered"],
            check["close_enough"],
            check["distance_valid"],
            self.stable_count,
            self.stable_frames,
            check["err_u"],
            check["err_v"],
            self.align_pixel_tolerance_u,
            self.align_pixel_tolerance_v,
            gate.distance,
            self.pass_trigger_distance,
        )
        rospy.loginfo_throttle(
            0.5,
            "ALIGN_CTRL cam_xy=(%+.2f,%+.2f)[x_right,y_down] "
            "cmd_body_ned=(vx=%+.2f,vy=%+.2f,vz=%+.2f)[x_fwd,y_right,z_down] "
            "raw_lat=%+.2f raw_vert=%+.2f signs(fwd=%+.0f,lat=%+.0f,vert=%+.0f)",
            gate_x,
            gate_y,
            out_vx,
            vy,
            vz,
            vy_raw,
            vz_raw,
            self.forward_sign,
            self.lateral_sign,
            self.vertical_sign,
        )

        self.publish_body_velocity(out_vx, vy, vz)

    def publish_pass_velocity(self):
        out_vx = self.forward_sign * self.pass_speed
        if self.pass_start is not None:
            elapsed = (rospy.Time.now() - self.pass_start).to_sec()
        else:
            elapsed = 0.0
        rospy.loginfo_throttle(
            0.5,
            "PASS_CTRL elapsed=%.1f/%.1fs "
            "cmd_body_ned=(vx=%+.2f,vy=0,vz=0)[x_fwd,y_right,z_down] "
            "pass_speed=%.2f forward_sign=%+.0f",
            elapsed,
            self.pass_duration,
            out_vx,
            self.pass_speed,
            self.forward_sign,
        )
        self.publish_body_velocity(out_vx, 0.0, 0.0)

    def publish_body_velocity(self, vx, vy, vz):
        msg = PositionTarget()
        msg.header.stamp = rospy.Time.now()
        msg.coordinate_frame = PositionTarget.FRAME_BODY_NED
        msg.type_mask = (
            PositionTarget.IGNORE_PX
            | PositionTarget.IGNORE_PY
            | PositionTarget.IGNORE_PZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.FORCE
            | PositionTarget.IGNORE_YAW
            | PositionTarget.IGNORE_YAW_RATE
        )
        msg.velocity.x = vx
        msg.velocity.y = vy
        msg.velocity.z = vz
        self.setpoint_pub.publish(msg)

    def publish_hold(self):
        if self.hold_position is None:
            self.capture_hold_position()

        msg = PositionTarget()
        msg.header.stamp = rospy.Time.now()
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        msg.type_mask = (
            PositionTarget.IGNORE_VX
            | PositionTarget.IGNORE_VY
            | PositionTarget.IGNORE_VZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.FORCE
            | PositionTarget.IGNORE_YAW_RATE
        )
        msg.position.x = self.hold_position[0]
        msg.position.y = self.hold_position[1]
        msg.position.z = self.hold_position[2]
        msg.yaw = self.hold_position[3]
        self.setpoint_pub.publish(msg)

    def capture_hold_position(self):
        if self.odom is None:
            return
        p = self.odom.pose.pose.position
        self.hold_position = (p.x, p.y, p.z, self.current_yaw)

    def maybe_request_offboard(self):
        if not self.auto_offboard and not self.auto_arm:
            return
        if not self.mavros_state.connected:
            return
        now = rospy.Time.now()
        if (now - self.last_mode_request).to_sec() < 1.0:
            return

        if self.auto_offboard and self.mavros_state.mode != "OFFBOARD":
            try:
                self.mode_client(custom_mode="OFFBOARD")
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(1.0, "set_mode failed: %s", exc)
            self.last_mode_request = now
            return

        if self.auto_arm and not self.mavros_state.armed:
            try:
                self.arm_client(True)
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(1.0, "arming failed: %s", exc)
            self.last_mode_request = now


def main():
    rospy.init_node("ring_gate_controller")
    RingGateController().spin()


if __name__ == "__main__":
    main()
