#!/usr/bin/env python3

import math

import cv2
import message_filters
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point
from sensor_msgs.msg import CameraInfo, Image

from ring_gate_perception.msg import RingGate


class RingGateDetector:
    def __init__(self):
        self.bridge = CvBridge()
        self.camera_info = None

        self.color_topic = rospy.get_param("~color_topic", "/d435/color/image_raw")
        self.depth_topic = rospy.get_param(
            "~depth_topic", "/d435/aligned_depth_to_color/image_raw"
        )
        self.camera_info_topic = rospy.get_param(
            "~camera_info_topic", "/d435/color/camera_info"
        )

        self.ring_diameter_m = float(rospy.get_param("~ring_diameter_m", 1.0))
        self.detector_mode = rospy.get_param("~detector_mode", "black_pair")
        self.use_hsv = bool(rospy.get_param("~use_hsv", False))
        self.hsv_lower = np.array(rospy.get_param("~hsv_lower", [0, 0, 0]), dtype=np.uint8)
        self.hsv_upper = np.array(
            rospy.get_param("~hsv_upper", [179, 255, 255]), dtype=np.uint8
        )

        self.min_contour_area = float(rospy.get_param("~min_contour_area", 800.0))
        self.min_axis_px = float(rospy.get_param("~min_axis_px", 45.0))
        self.max_axis_ratio = float(rospy.get_param("~max_axis_ratio", 2.8))
        self.max_axis_fraction = float(rospy.get_param("~max_axis_fraction", 1.25))
        self.min_arc_length = float(rospy.get_param("~min_arc_length", 180.0))
        self.canny_low = int(rospy.get_param("~canny_low", 50))
        self.canny_high = int(rospy.get_param("~canny_high", 150))
        self.black_gray_threshold = int(rospy.get_param("~black_gray_threshold", 70))
        self.black_v_threshold = int(rospy.get_param("~black_v_threshold", 80))
        self.black_close_kernel = int(rospy.get_param("~black_close_kernel", 5))
        self.black_open_kernel = int(rospy.get_param("~black_open_kernel", 3))
        self.black_dilate_iterations = int(rospy.get_param("~black_dilate_iterations", 1))
        self.min_boundary_coverage = float(rospy.get_param("~min_boundary_coverage", 0.22))
        self.min_pair_axis_ratio = float(rospy.get_param("~min_pair_axis_ratio", 1.12))
        self.max_pair_axis_ratio = float(rospy.get_param("~max_pair_axis_ratio", 1.55))
        self.expected_pair_axis_ratio = float(
            rospy.get_param("~expected_pair_axis_ratio", 1.22)
        )
        self.max_pair_ratio_delta = float(rospy.get_param("~max_pair_ratio_delta", 0.22))
        self.pair_center_tolerance = float(rospy.get_param("~pair_center_tolerance", 0.12))
        self.min_confidence = float(rospy.get_param("~min_confidence", 0.45))
        self.min_stable_frames = int(rospy.get_param("~min_stable_frames", 3))
        self.max_center_jump_px = float(rospy.get_param("~max_center_jump_px", 80.0))
        self.max_axis_jump_ratio = float(rospy.get_param("~max_axis_jump_ratio", 0.28))
        self.max_distance_jump_ratio = float(
            rospy.get_param("~max_distance_jump_ratio", 0.35)
        )
        self.smoothing_alpha = float(rospy.get_param("~smoothing_alpha", 0.35))
        self.enable_optical_flow = bool(rospy.get_param("~enable_optical_flow", True))
        self.track_detected_time = float(rospy.get_param("~track_detected_time", 0.35))
        self.track_max_age = float(rospy.get_param("~track_max_age", 0.8))
        self.track_min_points = int(rospy.get_param("~track_min_points", 10))
        self.track_max_shift_px = float(rospy.get_param("~track_max_shift_px", 120.0))
        self.track_max_corners = int(rospy.get_param("~track_max_corners", 120))
        self.track_quality_level = float(rospy.get_param("~track_quality_level", 0.01))
        self.track_min_distance = float(rospy.get_param("~track_min_distance", 7.0))
        self.depth_band = float(rospy.get_param("~depth_band", 0.12))
        self.min_depth_samples = int(rospy.get_param("~min_depth_samples", 20))
        self.min_depth_m = float(rospy.get_param("~min_depth_m", 0.25))
        self.max_depth_m = float(rospy.get_param("~max_depth_m", 6.0))
        self.publish_debug = bool(rospy.get_param("~publish_debug", True))
        self.sync_slop = float(rospy.get_param("~sync_slop", 0.08))
        self.stable_candidate = None
        self.stable_count = 0
        self.prev_gray = None
        self.track_points = None
        self.track_candidate = None
        self.last_full_detection_time = rospy.Time(0)

        self.target_pub = rospy.Publisher("~target", RingGate, queue_size=1)
        self.debug_pub = rospy.Publisher("~debug_image", Image, queue_size=1)

        self.info_sub = rospy.Subscriber(
            self.camera_info_topic, CameraInfo, self.camera_info_cb, queue_size=1
        )
        self.color_sub = message_filters.Subscriber(self.color_topic, Image)
        self.depth_sub = message_filters.Subscriber(self.depth_topic, Image)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub], 5, self.sync_slop
        )
        self.sync.registerCallback(self.image_cb)

        rospy.loginfo("ring_gate_detector color: %s", self.color_topic)
        rospy.loginfo("ring_gate_detector depth: %s", self.depth_topic)
        rospy.loginfo("ring_gate_detector camera_info: %s", self.camera_info_topic)
        rospy.loginfo("ring_gate_detector mode: %s", self.detector_mode)

    def camera_info_cb(self, msg):
        self.camera_info = msg

    def image_cb(self, color_msg, depth_msg):
        try:
            color = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        except CvBridgeError as exc:
            rospy.logwarn_throttle(1.0, "cv_bridge failed: %s", exc)
            return

        gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
        result = self.detect(color, depth, color_msg.header, gray)
        self.prev_gray = gray
        self.target_pub.publish(result)

        if self.publish_debug and self.debug_pub.get_num_connections() > 0:
            debug = self.draw_debug(color.copy(), result)
            try:
                self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, "bgr8"))
            except CvBridgeError as exc:
                rospy.logwarn_throttle(1.0, "debug image publish failed: %s", exc)

    def detect(self, color, depth, header, gray):
        msg = RingGate()
        msg.header = header
        msg.detected = False
        msg.confidence = 0.0
        msg.image_height = color.shape[0]
        msg.image_width = color.shape[1]
        msg.position_camera = Point()
        msg.source = "none"

        if self.camera_info is None:
            rospy.logwarn_throttle(2.0, "waiting for camera_info")
            return msg

        stamp = header.stamp if header.stamp != rospy.Time(0) else rospy.Time.now()
        if self.detector_mode == "black_pair":
            mask = self.black_preprocess(color)
            candidate = self.best_black_pair(mask, color.shape[:2], depth)
        else:
            mask_or_edges, source = self.preprocess(color)
            contours = self.find_contours(mask_or_edges)
            candidate = self.best_single_candidate(contours, color.shape[:2], depth, source)

        if candidate is None:
            tracked = self.track_with_optical_flow(gray, stamp)
            if tracked is not None:
                age = max(0.0, (stamp - self.last_full_detection_time).to_sec())
                detected = age <= self.track_detected_time
                self.fill_msg_from_candidate(msg, tracked, detected)
                return msg
            self.reset_stability()
            return msg

        stable_candidate, stable = self.update_stability(candidate)
        self.fill_msg_from_candidate(msg, stable_candidate, stable)
        if msg.detected:
            self.last_full_detection_time = stamp
            self.init_optical_flow_tracker(gray, stable_candidate)
        return msg

    def fill_msg_from_candidate(self, msg, candidate, stable):
        ellipse = candidate["ellipse"]
        confidence = candidate["confidence"]
        distance_m = candidate["distance"]
        depth_samples = candidate["depth_samples"]
        source = candidate["source"] if stable else candidate["source"] + "_unstable"
        (u, v), axes, angle = ellipse
        axis_a, axis_b = axes
        major = max(axis_a, axis_b)
        minor = min(axis_a, axis_b)

        fx = self.camera_info.K[0]
        fy = self.camera_info.K[4]
        cx = self.camera_info.K[2]
        cy = self.camera_info.K[5]
        if fx <= 0.0 or fy <= 0.0 or distance_m <= 0.0:
            return msg

        msg.detected = bool(stable and confidence >= self.min_confidence)
        msg.confidence = float(confidence)
        msg.center_u = float(u)
        msg.center_v = float(v)
        msg.axis_major = float(major)
        msg.axis_minor = float(minor)
        msg.angle = float(angle)
        msg.distance = float(distance_m)
        msg.position_camera.x = float((u - cx) * distance_m / fx)
        msg.position_camera.y = float((v - cy) * distance_m / fy)
        msg.position_camera.z = float(distance_m)
        msg.depth_samples = int(depth_samples)
        msg.source = source
        return msg

    def update_stability(self, candidate):
        if self.stable_candidate is None:
            self.stable_candidate = candidate
            self.stable_count = 1
            return candidate, False

        if not self.is_same_target(self.stable_candidate, candidate):
            self.stable_candidate = candidate
            self.stable_count = 1
            return candidate, False

        self.stable_candidate = self.blend_candidates(self.stable_candidate, candidate)
        self.stable_count += 1
        stable = self.stable_count >= self.min_stable_frames
        return self.stable_candidate, stable

    def reset_stability(self):
        self.stable_candidate = None
        self.stable_count = 0
        self.track_points = None
        self.track_candidate = None

    def is_same_target(self, old, new):
        (old_u, old_v), (old_a, old_b), _ = old["ellipse"]
        (new_u, new_v), (new_a, new_b), _ = new["ellipse"]
        center_jump = math.hypot(new_u - old_u, new_v - old_v)
        old_major = max(old_a, old_b)
        new_major = max(new_a, new_b)
        old_distance = max(old["distance"], 1e-3)
        axis_jump_ratio = abs(new_major - old_major) / max(old_major, 1.0)
        distance_jump_ratio = abs(new["distance"] - old["distance"]) / old_distance
        return (
            center_jump <= self.max_center_jump_px
            and axis_jump_ratio <= self.max_axis_jump_ratio
            and distance_jump_ratio <= self.max_distance_jump_ratio
        )

    def blend_candidates(self, old, new):
        alpha = self.smoothing_alpha
        (old_u, old_v), (old_a, old_b), old_angle = old["ellipse"]
        (new_u, new_v), (new_a, new_b), new_angle = new["ellipse"]
        ellipse = (
            (
                old_u + alpha * (new_u - old_u),
                old_v + alpha * (new_v - old_v),
            ),
            (
                old_a + alpha * (new_a - old_a),
                old_b + alpha * (new_b - old_b),
            ),
            new_angle if abs(new_angle - old_angle) < 45.0 else old_angle,
        )
        return {
            "ellipse": ellipse,
            "confidence": old["confidence"] + alpha * (new["confidence"] - old["confidence"]),
            "distance": old["distance"] + alpha * (new["distance"] - old["distance"]),
            "depth_samples": new["depth_samples"],
            "source": new["source"],
        }

    def init_optical_flow_tracker(self, gray, candidate):
        if not self.enable_optical_flow:
            return

        mask = self.tracking_mask(gray.shape, candidate["ellipse"])
        points = cv2.goodFeaturesToTrack(
            gray,
            maxCorners=self.track_max_corners,
            qualityLevel=self.track_quality_level,
            minDistance=self.track_min_distance,
            mask=mask,
        )
        if points is None or len(points) < self.track_min_points:
            self.track_points = None
            self.track_candidate = candidate
            return

        self.track_points = points.astype(np.float32)
        self.track_candidate = self.copy_candidate(candidate)

    def tracking_mask(self, image_shape, ellipse):
        image_h, image_w = image_shape[:2]
        mask = np.zeros((image_h, image_w), dtype=np.uint8)
        (u, v), (major, minor), angle = ellipse
        center = (int(round(u)), int(round(v)))
        outer_axes = (
            max(2, int(round(major * 0.5 * 1.25))),
            max(2, int(round(minor * 0.5 * 1.25))),
        )
        inner_axes = (
            max(1, int(round(major * 0.5 * 0.78))),
            max(1, int(round(minor * 0.5 * 0.78))),
        )
        cv2.ellipse(mask, center, outer_axes, angle, 0, 360, 255, -1)
        cv2.ellipse(mask, center, inner_axes, angle, 0, 360, 0, -1)
        return mask

    def track_with_optical_flow(self, gray, stamp):
        if not self.enable_optical_flow:
            return None
        if self.prev_gray is None or self.track_candidate is None:
            return None
        if self.track_points is None or len(self.track_points) < self.track_min_points:
            return self.hold_last_candidate(stamp, "hold_no_points")

        age = max(0.0, (stamp - self.last_full_detection_time).to_sec())
        if age > self.track_max_age:
            return None

        next_points, status, _ = cv2.calcOpticalFlowPyrLK(
            self.prev_gray,
            gray,
            self.track_points,
            None,
            winSize=(21, 21),
            maxLevel=3,
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03),
        )
        if next_points is None or status is None:
            return self.hold_last_candidate(stamp, "hold_flow_failed")

        status = status.reshape(-1).astype(bool)
        good_old = self.track_points.reshape(-1, 2)[status]
        good_new = next_points.reshape(-1, 2)[status]
        if len(good_new) < self.track_min_points:
            self.track_points = next_points[status].reshape(-1, 1, 2)
            return self.hold_last_candidate(stamp, "hold_few_points")

        delta = np.median(good_new - good_old, axis=0)
        shift = float(np.linalg.norm(delta))
        if not np.isfinite(shift) or shift > self.track_max_shift_px:
            return self.hold_last_candidate(stamp, "hold_large_shift")

        self.track_points = good_new.reshape(-1, 1, 2).astype(np.float32)
        moved = self.move_candidate(self.track_candidate, float(delta[0]), float(delta[1]))
        moved["source"] = "flow_track"
        moved["confidence"] = self.decayed_confidence(moved["confidence"], age)
        self.track_candidate = moved
        return moved

    def hold_last_candidate(self, stamp, reason):
        if self.track_candidate is None:
            return None
        age = max(0.0, (stamp - self.last_full_detection_time).to_sec())
        if age > self.track_max_age:
            return None
        held = self.copy_candidate(self.track_candidate)
        held["source"] = reason
        held["confidence"] = self.decayed_confidence(held["confidence"], age)
        return held

    def decayed_confidence(self, confidence, age):
        if self.track_max_age <= 1e-3:
            return 0.0
        decay = max(0.0, 1.0 - 0.65 * age / self.track_max_age)
        return float(confidence * decay)

    @staticmethod
    def move_candidate(candidate, du, dv):
        moved = RingGateDetector.copy_candidate(candidate)
        (u, v), axes, angle = moved["ellipse"]
        moved["ellipse"] = ((u + du, v + dv), axes, angle)
        return moved

    @staticmethod
    def copy_candidate(candidate):
        return {
            "ellipse": candidate["ellipse"],
            "confidence": candidate["confidence"],
            "distance": candidate["distance"],
            "depth_samples": candidate["depth_samples"],
            "source": candidate["source"],
        }

    def black_preprocess(self, color):
        gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
        hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
        _, _, value = cv2.split(hsv)
        mask_gray = cv2.inRange(gray, 0, self.black_gray_threshold)
        mask_value = cv2.inRange(value, 0, self.black_v_threshold)
        mask = cv2.bitwise_or(mask_gray, mask_value)
        mask = cv2.medianBlur(mask, 3)

        if self.black_close_kernel > 1:
            k = self.odd_kernel(self.black_close_kernel)
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=1)
        if self.black_open_kernel > 1:
            k = self.odd_kernel(self.black_open_kernel)
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        if self.black_dilate_iterations > 0:
            kernel = np.ones((3, 3), np.uint8)
            mask = cv2.dilate(mask, kernel, iterations=self.black_dilate_iterations)
        return mask

    @staticmethod
    def odd_kernel(value):
        value = max(1, int(value))
        return value if value % 2 == 1 else value + 1

    def preprocess(self, color):
        if self.use_hsv:
            hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
            return mask, "hsv"

        gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
        gray = cv2.equalizeHist(gray)
        blurred = cv2.GaussianBlur(gray, (7, 7), 1.5)
        edges = cv2.Canny(blurred, self.canny_low, self.canny_high)
        kernel = np.ones((3, 3), np.uint8)
        edges = cv2.dilate(edges, kernel, iterations=1)
        edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel, iterations=1)
        return edges, "edge"

    @staticmethod
    def find_contours(binary):
        found = cv2.findContours(binary, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        if len(found) == 3:
            return found[1]
        return found[0]

    def best_single_candidate(self, contours, image_shape, depth, source):
        image_h, image_w = image_shape
        image_area = float(image_h * image_w)
        max_major = min(image_h, image_w) * self.max_axis_fraction
        candidates = []

        for contour in contours:
            if len(contour) < 30:
                continue

            area = abs(cv2.contourArea(contour))
            if area < self.min_contour_area:
                continue

            try:
                ellipse = cv2.fitEllipse(contour)
            except cv2.error:
                continue

            (u, v), (axis_a, axis_b), angle = ellipse
            if axis_a <= 0.0 or axis_b <= 0.0:
                continue

            major = max(axis_a, axis_b)
            minor = min(axis_a, axis_b)
            if major < self.min_axis_px or minor < self.min_axis_px * 0.35:
                continue
            if major > max_major:
                continue

            ratio = major / max(minor, 1e-3)
            if ratio > self.max_axis_ratio:
                continue

            distance_size = self.distance_from_known_diameter(major)
            if distance_size <= 0.0:
                continue

            distance_depth, depth_samples = self.depth_on_ellipse(depth, ellipse)
            distance_m = distance_size
            depth_score = 0.0
            if depth_samples >= self.min_depth_samples:
                depth_score = 1.0
                if 0.45 * distance_size <= distance_depth <= 1.8 * distance_size:
                    distance_m = 0.65 * distance_size + 0.35 * distance_depth

            area_score = min(area / (image_area * 0.18), 1.0)
            axis_score = min(major / max_major, 1.0)
            ratio_score = max(0.0, 1.0 - (ratio - 1.0) / (self.max_axis_ratio - 1.0))
            center_dx = (u - image_w * 0.5) / max(image_w * 0.5, 1.0)
            center_dy = (v - image_h * 0.5) / max(image_h * 0.5, 1.0)
            center_score = max(0.0, 1.0 - math.hypot(center_dx, center_dy))

            confidence = (
                0.35 * area_score
                + 0.25 * axis_score
                + 0.25 * ratio_score
                + 0.10 * center_score
                + 0.05 * depth_score
            )
            candidates.append(
                {
                    "confidence": confidence,
                    "ellipse": ellipse,
                    "distance": distance_m,
                    "depth_samples": depth_samples,
                    "source": source,
                }
            )

        if not candidates:
            return None

        return max(candidates, key=lambda item: item["confidence"])

    def best_black_pair(self, mask, image_shape, depth):
        records = self.ellipse_records_from_mask(mask, image_shape)
        if len(records) < 2:
            return None

        best = None
        for outer in records:
            for inner in records:
                if outer is inner:
                    continue
                if outer["major"] <= inner["major"]:
                    continue

                major_ratio = outer["major"] / max(inner["major"], 1.0)
                minor_ratio = outer["minor"] / max(inner["minor"], 1.0)
                avg_ratio = 0.5 * (major_ratio + minor_ratio)
                if not (self.min_pair_axis_ratio <= avg_ratio <= self.max_pair_axis_ratio):
                    continue
                if abs(major_ratio - minor_ratio) > self.max_pair_ratio_delta:
                    continue

                center_dist = math.hypot(
                    outer["center"][0] - inner["center"][0],
                    outer["center"][1] - inner["center"][1],
                )
                center_norm = center_dist / max(inner["major"], 1.0)
                if center_norm > self.pair_center_tolerance:
                    continue

                distance_size = self.distance_from_known_diameter(inner["major"])
                if distance_size <= 0.0:
                    continue

                distance_depth, depth_samples = self.depth_on_ellipse(depth, inner["ellipse"])
                distance_m = distance_size
                depth_score = 0.0
                if depth_samples >= self.min_depth_samples:
                    depth_score = 1.0
                    if 0.45 * distance_size <= distance_depth <= 1.8 * distance_size:
                        distance_m = 0.75 * distance_size + 0.25 * distance_depth

                ratio_span = max(
                    self.expected_pair_axis_ratio - self.min_pair_axis_ratio,
                    self.max_pair_axis_ratio - self.expected_pair_axis_ratio,
                    1e-3,
                )
                ratio_score = max(
                    0.0, 1.0 - abs(avg_ratio - self.expected_pair_axis_ratio) / ratio_span
                )
                center_score = max(0.0, 1.0 - center_norm / self.pair_center_tolerance)
                coverage_score = min(
                    (outer["coverage"] + inner["coverage"]) * 0.5 / 0.55,
                    1.0,
                )
                size_score = min(inner["major"] / (min(image_shape) * 0.72), 1.0)
                balance_score = max(0.0, 1.0 - abs(major_ratio - minor_ratio) / self.max_pair_ratio_delta)

                confidence = (
                    0.30 * coverage_score
                    + 0.25 * ratio_score
                    + 0.20 * center_score
                    + 0.15 * size_score
                    + 0.05 * balance_score
                    + 0.05 * depth_score
                )

                candidate = {
                    "confidence": confidence,
                    "ellipse": inner["ellipse"],
                    "distance": distance_m,
                    "depth_samples": depth_samples,
                    "source": "black_pair",
                }
                if best is None or candidate["confidence"] > best["confidence"]:
                    best = candidate
        return best

    def ellipse_records_from_mask(self, mask, image_shape):
        image_h, image_w = image_shape
        max_major = min(image_h, image_w) * self.max_axis_fraction
        contours = self.find_contours(mask)
        records = []

        for contour in contours:
            if len(contour) < 30:
                continue

            area = abs(cv2.contourArea(contour))
            arc = cv2.arcLength(contour, True)
            if area < self.min_contour_area or arc < self.min_arc_length:
                continue

            try:
                raw_ellipse = cv2.fitEllipse(contour)
            except cv2.error:
                continue

            ellipse = self.normalize_ellipse(raw_ellipse)
            (u, v), (major, minor), angle = ellipse
            if not (-0.05 * image_w <= u <= 1.05 * image_w):
                continue
            if not (-0.05 * image_h <= v <= 1.05 * image_h):
                continue
            if major < self.min_axis_px or minor < self.min_axis_px * 0.35:
                continue
            if major > max_major:
                continue

            axis_ratio = major / max(minor, 1e-3)
            if axis_ratio > self.max_axis_ratio:
                continue

            coverage = self.ellipse_outline_coverage(mask, ellipse)
            if coverage < self.min_boundary_coverage:
                continue

            records.append(
                {
                    "ellipse": ellipse,
                    "center": (u, v),
                    "major": major,
                    "minor": minor,
                    "angle": angle,
                    "coverage": coverage,
                    "area": area,
                    "arc": arc,
                }
            )

        return records

    @staticmethod
    def normalize_ellipse(ellipse):
        (u, v), (axis_a, axis_b), angle = ellipse
        if axis_a >= axis_b:
            return (u, v), (axis_a, axis_b), angle
        return (u, v), (axis_b, axis_a), (angle + 90.0) % 180.0

    def ellipse_outline_coverage(self, mask, ellipse):
        (u, v), (major, minor), angle = ellipse
        if major <= 0.0 or minor <= 0.0:
            return 0.0

        outline = np.zeros_like(mask)
        thickness = max(2, int(round(minor * 0.025)))
        center = (int(round(u)), int(round(v)))
        axes = (max(1, int(round(major * 0.5))), max(1, int(round(minor * 0.5))))
        cv2.ellipse(outline, center, axes, angle, 0, 360, 255, thickness)
        outline_pixels = outline > 0
        total = int(np.count_nonzero(outline_pixels))
        if total == 0:
            return 0.0
        hit = int(np.count_nonzero(mask[outline_pixels] > 0))
        return float(hit) / float(total)

    def distance_from_known_diameter(self, major_axis_px):
        fx = self.camera_info.K[0]
        if fx <= 0.0 or major_axis_px <= 1.0:
            return 0.0
        return fx * self.ring_diameter_m / major_axis_px

    def depth_on_ellipse(self, depth, ellipse):
        if depth is None or len(depth.shape) < 2:
            return 0.0, 0

        (u, v), (axis_a, axis_b), angle = ellipse
        depth_h, depth_w = depth.shape[:2]
        if not (0.0 <= u < depth_w and 0.0 <= v < depth_h):
            return 0.0, 0

        outer = np.zeros((depth_h, depth_w), dtype=np.uint8)
        inner = np.zeros((depth_h, depth_w), dtype=np.uint8)
        center = (int(round(u)), int(round(v)))
        outer_axes = (
            max(1, int(round(axis_a * 0.5 * (1.0 + self.depth_band)))),
            max(1, int(round(axis_b * 0.5 * (1.0 + self.depth_band)))),
        )
        inner_axes = (
            max(1, int(round(axis_a * 0.5 * (1.0 - self.depth_band)))),
            max(1, int(round(axis_b * 0.5 * (1.0 - self.depth_band)))),
        )
        cv2.ellipse(outer, center, outer_axes, angle, 0, 360, 255, -1)
        cv2.ellipse(inner, center, inner_axes, angle, 0, 360, 255, -1)
        ring_mask = cv2.subtract(outer, inner)

        depth_m = self.depth_to_meters(depth)
        samples = depth_m[ring_mask > 0]
        valid = samples[np.isfinite(samples)]
        valid = valid[(valid >= self.min_depth_m) & (valid <= self.max_depth_m)]
        if valid.size == 0:
            return 0.0, 0

        return float(np.median(valid)), int(valid.size)

    @staticmethod
    def depth_to_meters(depth):
        if depth.dtype == np.uint16:
            return depth.astype(np.float32) * 0.001
        return depth.astype(np.float32)

    @staticmethod
    def draw_debug(image, result):
        if result.detected:
            center = (int(round(result.center_u)), int(round(result.center_v)))
            axes = (
                max(1, int(round(result.axis_major * 0.5))),
                max(1, int(round(result.axis_minor * 0.5))),
            )
            cv2.ellipse(image, center, axes, result.angle, 0, 360, (0, 255, 0), 2)
            cv2.circle(image, center, 4, (0, 0, 255), -1)
            text = "ring %.2fm conf %.2f" % (result.distance, result.confidence)
            cv2.putText(
                image,
                text,
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )
        else:
            if result.axis_major > 0.0 and result.axis_minor > 0.0:
                center = (int(round(result.center_u)), int(round(result.center_v)))
                axes = (
                    max(1, int(round(result.axis_major * 0.5))),
                    max(1, int(round(result.axis_minor * 0.5))),
                )
                cv2.ellipse(image, center, axes, result.angle, 0, 360, (0, 255, 255), 2)
                cv2.circle(image, center, 4, (0, 255, 255), -1)
                text = "unstable %.2fm conf %.2f" % (result.distance, result.confidence)
                cv2.putText(
                    image,
                    text,
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                return image
            cv2.putText(
                image,
                "no ring",
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )
        return image


def main():
    rospy.init_node("ring_gate_detector")
    RingGateDetector()
    rospy.spin()


if __name__ == "__main__":
    main()
