#!/usr/bin/env python3

import math
import threading

import cv2
import numpy as np
import rospy
import torch
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point
from sensor_msgs.msg import CameraInfo, Image
from ultralytics import YOLO

from ring_gate_perception.msg import RingGate


class YoloRingDetector:
    def __init__(self):
        self.color_topic = rospy.get_param("~color_topic", "/d435/color/image_raw")
        self.depth_topic = rospy.get_param(
            "~depth_topic", "/d435/aligned_depth_to_color/image_raw"
        )
        self.camera_info_topic = rospy.get_param(
            "~camera_info_topic", "/d435/color/camera_info"
        )
        self.weights_path = rospy.get_param(
            "~weights_path", "/home/cwkj/competition_ws/best.pt"
        )
        self.device = rospy.get_param("~device", "cuda:0")
        self.ring_diameter_m = float(rospy.get_param("~ring_diameter_m", 1.0))
        self.distance_scale = float(rospy.get_param("~distance_scale", 1.0))
        self.use_depth = bool(rospy.get_param("~use_depth", True))
        self.conf_threshold = float(rospy.get_param("~conf_threshold", 0.5))
        self.imgsz = int(rospy.get_param("~imgsz", 640))
        self.iou_threshold = float(rospy.get_param("~iou_threshold", 0.45))
        self.target_class_id = int(rospy.get_param("~target_class_id", 0))
        self.select_strategy = rospy.get_param("~select_strategy", "max_area")
        self.depth_max_age = float(rospy.get_param("~depth_max_age", 0.2))
        self.depth_min_samples = int(rospy.get_param("~depth_min_samples", 30))
        self.depth_min_m = float(rospy.get_param("~depth_min_m", 0.25))
        self.depth_max_m = float(rospy.get_param("~depth_max_m", 8.0))
        self.depth_outlier_band = float(rospy.get_param("~depth_outlier_band", 0.08))
        self.depth_max_diff_ratio = float(
            rospy.get_param("~depth_max_diff_ratio", 0.40)
        )
        self.publish_debug = bool(rospy.get_param("~publish_debug", True))
        self.min_stable_frames = int(rospy.get_param("~min_stable_frames", 2))
        self.max_center_jump_px = float(rospy.get_param("~max_center_jump_px", 100.0))
        self.bbox_min_major_px = float(rospy.get_param("~bbox_min_major_px", 30.0))
        self.bbox_max_major_px = float(rospy.get_param("~bbox_max_major_px", 620.0))
        self.bbox_min_area_ratio = float(rospy.get_param("~bbox_min_area_ratio", 0.001))
        self.bbox_max_area_ratio = float(rospy.get_param("~bbox_max_area_ratio", 0.80))
        self.bbox_max_aspect_ratio = float(rospy.get_param("~bbox_max_aspect_ratio", 3.0))

        self.bridge = CvBridge()
        self.camera_info = None
        self.latest_depth = None
        self.latest_depth_stamp = rospy.Time(0)
        self.depth_lock = threading.Lock()
        self.stable_count = 0
        self.last_center = None

        if not torch.cuda.is_available() and self.device.startswith("cuda"):
            rospy.logwarn("CUDA not available, falling back to CPU")
            self.device = "cpu"

        rospy.loginfo("loading YOLO weights: %s", self.weights_path)
        self.model = YOLO(self.weights_path)
        self.model.to(self.device)
        rospy.loginfo("YOLO loaded on %s", self.device)
        self.warmup()

        self.target_pub = rospy.Publisher("~target", RingGate, queue_size=1)
        self.debug_pub = rospy.Publisher("~debug_image", Image, queue_size=1)

        rospy.Subscriber(
            self.camera_info_topic, CameraInfo, self.info_cb, queue_size=1
        )
        if self.use_depth:
            rospy.Subscriber(
                self.depth_topic, Image, self.depth_cb,
                queue_size=1, buff_size=2 ** 24,
            )
        rospy.Subscriber(
            self.color_topic, Image, self.color_cb, queue_size=1, buff_size=2 ** 24
        )

        rospy.loginfo("yolo_ring_detector color: %s", self.color_topic)
        if self.use_depth:
            rospy.loginfo("yolo_ring_detector depth: %s", self.depth_topic)
        else:
            rospy.loginfo("yolo_ring_detector depth: DISABLED (use_depth=false)")
        rospy.loginfo(
            "ring_diameter=%.3fm distance_scale=%.3f conf=%.2f imgsz=%d",
            self.ring_diameter_m,
            self.distance_scale,
            self.conf_threshold,
            self.imgsz,
        )

    def warmup(self):
        dummy = np.zeros((self.imgsz, self.imgsz, 3), dtype=np.uint8)
        try:
            self.model(
                dummy,
                imgsz=self.imgsz,
                conf=self.conf_threshold,
                iou=self.iou_threshold,
                verbose=False,
            )
            rospy.loginfo("YOLO warmup done")
        except Exception as exc:
            rospy.logwarn("YOLO warmup failed: %s", exc)

    def info_cb(self, msg):
        self.camera_info = msg

    def depth_cb(self, msg):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except CvBridgeError as exc:
            rospy.logwarn_throttle(1.0, "cv_bridge depth failed: %s", exc)
            return
        with self.depth_lock:
            self.latest_depth = depth
            self.latest_depth_stamp = msg.header.stamp

    def color_cb(self, msg):
        if self.camera_info is None:
            rospy.logwarn_throttle(2.0, "waiting for camera_info")
            return

        try:
            color = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            rospy.logwarn_throttle(1.0, "cv_bridge color failed: %s", exc)
            return

        result_msg = RingGate()
        result_msg.header = msg.header
        result_msg.image_width = color.shape[1]
        result_msg.image_height = color.shape[0]
        result_msg.detected = False
        result_msg.confidence = 0.0
        result_msg.position_camera = Point()
        result_msg.source = "none"

        bbox = self.run_inference(color)
        if bbox is None:
            self.stable_count = 0
            self.last_center = None
            result_msg.source = "none"
            self.target_pub.publish(result_msg)
            self.publish_debug_image(color, None, None, 0.0, 0.0)
            return

        x1, y1, x2, y2, conf = bbox
        center_u = 0.5 * (x1 + x2)
        center_v = 0.5 * (y1 + y2)
        axis_major = float(max(x2 - x1, y2 - y1))
        axis_minor = float(min(x2 - x1, y2 - y1))
        shape_ok, shape_reason = self.bbox_shape_ok(
            x1, y1, x2, y2, color.shape[1], color.shape[0]
        )

        fx = self.camera_info.K[0]
        fy = self.camera_info.K[4]
        cx_intr = self.camera_info.K[2]
        cy_intr = self.camera_info.K[5]
        if fx <= 0.0 or fy <= 0.0 or axis_major <= 1.0:
            self.target_pub.publish(result_msg)
            self.publish_debug_image(color, bbox, None, 0.0, 0.0)
            return

        distance_size_raw = fx * self.ring_diameter_m / axis_major
        distance_size = self.distance_scale * distance_size_raw

        if self.use_depth:
            distance_depth, depth_samples = self.depth_in_bbox_ring(
                int(x1), int(y1), int(x2), int(y2)
            )
        else:
            distance_depth, depth_samples = 0.0, 0

        if (
            self.use_depth
            and distance_depth > 0.0
            and depth_samples >= self.depth_min_samples
            and abs(distance_depth - distance_size) / max(distance_size, 1e-3)
            <= self.depth_max_diff_ratio
        ):
            distance_m = distance_depth
            source = "yolo+depth"
        else:
            distance_m = distance_size
            source = "yolo"

        stable = self.update_stability(center_u, center_v) if shape_ok else False

        result_msg.detected = bool(
            shape_ok and stable and conf >= self.conf_threshold
        )
        result_msg.confidence = float(conf)
        result_msg.center_u = float(center_u)
        result_msg.center_v = float(center_v)
        result_msg.axis_major = float(axis_major)
        result_msg.axis_minor = float(axis_minor)
        result_msg.angle = 0.0
        result_msg.distance = float(distance_m)
        result_msg.position_camera.x = float((center_u - cx_intr) * distance_m / fx)
        result_msg.position_camera.y = float((center_v - cy_intr) * distance_m / fy)
        result_msg.position_camera.z = float(distance_m)
        result_msg.depth_samples = int(depth_samples)
        if result_msg.detected:
            result_msg.source = source
        elif not shape_ok:
            result_msg.source = source + "_bbox_" + shape_reason
            self.stable_count = 0
        else:
            result_msg.source = source + "_unstable"

        self.target_pub.publish(result_msg)
        self.publish_debug_image(
            color, bbox, result_msg, distance_size_raw, distance_depth
        )

    def bbox_shape_ok(self, x1, y1, x2, y2, image_w, image_h):
        w = max(0.0, x2 - x1)
        h = max(0.0, y2 - y1)
        if w <= 1.0 or h <= 1.0:
            return False, "invalid"

        major = max(w, h)
        minor = min(w, h)
        area_ratio = (w * h) / max(float(image_w * image_h), 1.0)
        aspect = major / max(minor, 1.0)

        if major < self.bbox_min_major_px:
            return False, "small"
        if major > self.bbox_max_major_px:
            return False, "large"
        if area_ratio < self.bbox_min_area_ratio:
            return False, "area_small"
        if area_ratio > self.bbox_max_area_ratio:
            return False, "area_large"
        if aspect > self.bbox_max_aspect_ratio:
            return False, "aspect"
        return True, "ok"

    def run_inference(self, color):
        try:
            results = self.model(
                color,
                imgsz=self.imgsz,
                conf=self.conf_threshold,
                iou=self.iou_threshold,
                classes=[self.target_class_id],
                device=self.device,
                verbose=False,
            )
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "YOLO inference failed: %s", exc)
            return None
        if not results:
            return None
        boxes = results[0].boxes
        if boxes is None or len(boxes) == 0:
            return None

        xyxy = boxes.xyxy.detach().cpu().numpy()
        confs = boxes.conf.detach().cpu().numpy()
        widths = xyxy[:, 2] - xyxy[:, 0]
        heights = xyxy[:, 3] - xyxy[:, 1]
        areas = widths * heights
        image_h, image_w = color.shape[:2]
        valid_indices = []
        for idx in range(len(xyxy)):
            x1, y1, x2, y2 = xyxy[idx]
            ok, _ = self.bbox_shape_ok(x1, y1, x2, y2, image_w, image_h)
            if ok:
                valid_indices.append(idx)

        if len(valid_indices) == 0:
            rospy.logwarn_throttle(1.0, "YOLO boxes rejected by bbox size/aspect filters")
            return None

        valid_indices = np.array(valid_indices, dtype=np.int32)
        if self.select_strategy == "max_conf":
            best_idx = int(valid_indices[np.argmax(confs[valid_indices])])
        else:
            best_idx = int(valid_indices[np.argmax(areas[valid_indices])])

        x1, y1, x2, y2 = xyxy[best_idx]
        return float(x1), float(y1), float(x2), float(y2), float(confs[best_idx])

    def depth_in_bbox_ring(self, x1, y1, x2, y2):
        with self.depth_lock:
            depth = self.latest_depth
            stamp = self.latest_depth_stamp
        if depth is None:
            return 0.0, 0
        if stamp != rospy.Time(0):
            age = (rospy.Time.now() - stamp).to_sec()
            if age > self.depth_max_age:
                return 0.0, 0

        depth_h, depth_w = depth.shape[:2]
        rx1 = max(0, min(x1, depth_w))
        ry1 = max(0, min(y1, depth_h))
        rx2 = max(0, min(x2, depth_w))
        ry2 = max(0, min(y2, depth_h))
        if rx2 <= rx1 or ry2 <= ry1:
            return 0.0, 0

        depth_roi = depth[ry1:ry2, rx1:rx2]
        depth_m = self.depth_to_meters(depth_roi)

        h, w = depth_m.shape[:2]
        outer = np.zeros((h, w), dtype=np.uint8)
        inner = np.zeros((h, w), dtype=np.uint8)
        cx_px = w // 2
        cy_px = h // 2
        ax = max(1, int(w * 0.50))
        ay = max(1, int(h * 0.50))
        cv2.ellipse(outer, (cx_px, cy_px), (ax, ay), 0, 0, 360, 255, -1)
        cv2.ellipse(
            inner,
            (cx_px, cy_px),
            (max(1, int(ax * 0.55)), max(1, int(ay * 0.55))),
            0, 0, 360, 255, -1,
        )
        ring_mask = cv2.subtract(outer, inner)
        samples = depth_m[ring_mask > 0]

        valid = samples[np.isfinite(samples)]
        valid = valid[(valid >= self.depth_min_m) & (valid <= self.depth_max_m)]
        if valid.size < 10:
            return 0.0, int(valid.size)

        median_depth = float(np.median(valid))
        refined = valid[np.abs(valid - median_depth) < self.depth_outlier_band]
        if refined.size < 10:
            refined = valid
        return float(np.median(refined)), int(refined.size)

    @staticmethod
    def depth_to_meters(depth):
        if depth.dtype == np.uint16:
            return depth.astype(np.float32) * 0.001
        return depth.astype(np.float32)

    def update_stability(self, center_u, center_v):
        if self.last_center is None:
            self.last_center = (center_u, center_v)
            self.stable_count = 1
            return self.min_stable_frames <= 1
        du = center_u - self.last_center[0]
        dv = center_v - self.last_center[1]
        if math.hypot(du, dv) > self.max_center_jump_px:
            self.last_center = (center_u, center_v)
            self.stable_count = 1
            return self.min_stable_frames <= 1
        self.last_center = (center_u, center_v)
        self.stable_count += 1
        return self.stable_count >= self.min_stable_frames

    def publish_debug_image(self, color, bbox, result, distance_raw, distance_depth):
        if not self.publish_debug or self.debug_pub.get_num_connections() == 0:
            return
        debug = color.copy()
        if bbox is not None:
            x1, y1, x2, y2, conf = bbox
            color_box = (0, 255, 0) if (result is not None and result.detected) else (0, 255, 255)
            cv2.rectangle(debug, (int(x1), int(y1)), (int(x2), int(y2)), color_box, 2)

            if result is not None:
                cv2.circle(
                    debug,
                    (int(round(result.center_u)), int(round(result.center_v))),
                    4, (255, 0, 0), -1,
                )
                label1 = "ring %.2fm conf %.2f %s" % (
                    result.distance, result.confidence, result.source,
                )
                label2 = "raw %.2fm depth %.2fm scale %.2f" % (
                    distance_raw, distance_depth, self.distance_scale,
                )
                cv2.putText(
                    debug, label1, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, color_box, 2, cv2.LINE_AA,
                )
                cv2.putText(
                    debug, label2, (10, 60), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, color_box, 2, cv2.LINE_AA,
                )
        else:
            cv2.putText(
                debug, "no ring", (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 0, 255), 2, cv2.LINE_AA,
            )
        try:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, "bgr8"))
        except CvBridgeError as exc:
            rospy.logwarn_throttle(1.0, "debug image publish failed: %s", exc)


def main():
    rospy.init_node("ring_gate_detector")
    YoloRingDetector()
    rospy.spin()


if __name__ == "__main__":
    main()
