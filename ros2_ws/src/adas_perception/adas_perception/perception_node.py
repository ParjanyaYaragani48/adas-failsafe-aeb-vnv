#!/usr/bin/env python3
"""ROS 2 node fusing YOLO26 camera detections with CARLA 1.0 RADAR for CIPV & TTC."""

import time
from typing import List, Tuple

import cv2
import numpy as np
import rclpy
import torch
from adas_interfaces.msg import CipvTarget
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from ultralytics import YOLO

from adas_perception.fusion_core import (
    CameraIntrinsics,
    CipvEstimate,
    CipvSmoother,
    Detection2D,
    SensorExtrinsics,
    fuse_cipv,
    parse_radar_buffer,
    project_radar_to_image,
)

# COCO class IDs mapped to ADAS taxonomy
_COCO_TO_ADAS = {
    0: "pedestrian",
    1: "cyclist",
    2: "vehicle",  # car
    3: "cyclist",  # motorcycle
    5: "vehicle",  # bus
    7: "vehicle",  # truck
}


def image_msg_to_bgr(msg: Image) -> np.ndarray:
    """Convert ROS 2 sensor_msgs/Image to BGR uint8 without cv_bridge (NumPy 2 safe)."""
    h, w, step = msg.height, msg.width, msg.step
    enc = msg.encoding.lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)

    if enc == "bgra8":
        arr = raw.reshape((h, step // 4, 4))[:, :w, :3]
        return np.ascontiguousarray(arr)
    if enc == "rgba8":
        arr = raw.reshape((h, step // 4, 4))[:, :w, :4]
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
    if enc == "bgr8":
        arr = raw.reshape((h, step // 3, 3))[:, :w, :3]
        return np.ascontiguousarray(arr)
    if enc == "rgb8":
        arr = raw.reshape((h, step // 3, 3))[:, :w, :3]
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    raise ValueError(f"Unsupported image encoding: {msg.encoding}")


def bgr_to_image_msg(bgr: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = int(bgr.shape[1] * 3)
    msg.data = bgr.tobytes()
    return msg


class AdasPerceptionNode(Node):
    def __init__(self):
        super().__init__("adas_perception_node")

        self.declare_parameter("model_weights", "yolo26n.pt")
        self.declare_parameter("conf_threshold", 0.35)
        self.declare_parameter("imgsz", 640)
        self.declare_parameter("device", "0" if torch.cuda.is_available() else "cpu")
        self.declare_parameter("lane_half_width_m", 1.9)
        self.declare_parameter("max_range_m", 80.0)
        self.declare_parameter("radar_timeout_s", 0.3)
        self.declare_parameter("radar_velocity_positive_closing", False)
        self.declare_parameter("publish_debug_image", True)

        weights = self.get_parameter("model_weights").value
        self.conf_thr = float(self.get_parameter("conf_threshold").value)
        self.imgsz = int(self.get_parameter("imgsz").value)
        self.device = str(self.get_parameter("device").value)
        self.lane_half_w = float(self.get_parameter("lane_half_width_m").value)
        self.max_range_m = float(self.get_parameter("max_range_m").value)
        self.radar_timeout_s = float(self.get_parameter("radar_timeout_s").value)
        self.vel_pos_closing = bool(self.get_parameter("radar_velocity_positive_closing").value)
        self.pub_debug = bool(self.get_parameter("publish_debug_image").value)

        self.extrinsics = SensorExtrinsics()
        self.intrinsics = CameraIntrinsics()
        self.smoother = CipvSmoother(alpha=0.6, hold_s=0.25)

        self.latest_radar_pts = np.empty((0, 4), dtype=np.float32)
        self.last_radar_time_s = -1.0
        self._radar_fields_logged = False
        self._img_enc_logged = False

        self.get_logger().info(f"Loading detector '{weights}' on device='{self.device}'...")
        self.model = YOLO(weights)
        # Warm-up inference pass on dummy frame to avoid first-frame CUDA stall
        dummy = np.zeros((480, 640, 3), dtype=np.uint8)
        self.model.predict(dummy, imgsz=self.imgsz, device=self.device, verbose=False)
        self.get_logger().info("Detector warmed up and ready.")

        self.create_subscription(
            CameraInfo, "/carla/hero/rgb_front/camera_info", self._on_cam_info, qos_profile_sensor_data
        )
        self.create_subscription(
            PointCloud2, "/carla/hero/radar_front/point_cloud", self._on_radar, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/carla/hero/rgb_front/image", self._on_image, qos_profile_sensor_data
        )

        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.cipv_pub = self.create_publisher(CipvTarget, "/adas/cipv_target", reliable_qos)
        self.debug_pub = self.create_publisher(Image, "/adas/perception_debug/image", 2)

    def _on_cam_info(self, msg: CameraInfo):
        if msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self.intrinsics = CameraIntrinsics(
                fx=float(msg.k[0]),
                fy=float(msg.k[4]),
                cx=float(msg.k[2]),
                cy=float(msg.k[5]),
                width=int(msg.width),
                height=int(msg.height),
            )

    def _on_radar(self, msg: PointCloud2):
        if not self._radar_fields_logged:
            names = [f.name for f in msg.fields]
            self.get_logger().info(
                f"RADAR PointCloud2 fields={names}, point_step={msg.point_step}, "
                f"velocity_positive_closing={self.vel_pos_closing}"
            )
            self._radar_fields_logged = True

        fields: List[Tuple[str, int, int, int]] = [
            (f.name, f.offset, f.datatype, f.count) for f in msg.fields
        ]
        self.latest_radar_pts = parse_radar_buffer(
            bytes(msg.data),
            msg.point_step,
            fields,
            is_bigendian=msg.is_bigendian,
            velocity_positive_closing=self.vel_pos_closing,
        )
        self.last_radar_time_s = self.get_clock().now().nanoseconds * 1e-9

    def _on_image(self, msg: Image):
        t_start = time.perf_counter()
        if not self._img_enc_logged:
            self.get_logger().info(f"Camera frame {msg.width}x{msg.height} encoding={msg.encoding}")
            self._img_enc_logged = True

        bgr = image_msg_to_bgr(msg)
        results = self.model.predict(
            bgr,
            imgsz=self.imgsz,
            conf=self.conf_thr,
            classes=list(_COCO_TO_ADAS.keys()),
            device=self.device,
            verbose=False,
        )

        detections: List[Detection2D] = []
        boxes = results[0].boxes
        if boxes is not None and len(boxes) > 0:
            xyxy = boxes.xyxy.cpu().numpy()
            confs = boxes.conf.cpu().numpy()
            clss = boxes.cls.cpu().numpy().astype(int)
            for box, score, cls_id in zip(xyxy, confs, clss):
                label = _COCO_TO_ADAS.get(int(cls_id))
                if label is None:
                    continue
                detections.append(
                    Detection2D(
                        x1=float(box[0]),
                        y1=float(box[1]),
                        x2=float(box[2]),
                        y2=float(box[3]),
                        score=float(score),
                        label=label,
                    )
                )

        now_s = self.get_clock().now().nanoseconds * 1e-9
        radar_fresh = (
            self.last_radar_time_s >= 0.0 and (now_s - self.last_radar_time_s) <= self.radar_timeout_s
        )
        radar_pts = (
            self.latest_radar_pts if radar_fresh else np.empty((0, 4), dtype=np.float32)
        )

        raw_est = fuse_cipv(
            detections=detections,
            radar_pts=radar_pts,
            intrinsics=self.intrinsics,
            extrinsics=self.extrinsics,
            lane_half_width_m=self.lane_half_w,
            max_range_m=self.max_range_m,
        , allow_camera_only=True)
        est = self.smoother.update(raw_est, now_s)

        out = CipvTarget()
        # Preserve sensor stamp so Milestone 3 stale-timestamp fault injection works cleanly
        out.header.stamp = (
            msg.header.stamp if msg.header.stamp.sec > 0 else self.get_clock().now().to_msg()
        )
        out.header.frame_id = "hero"
        out.detected = bool(est.detected)
        out.distance_m = float(est.distance_m)
        out.rel_velocity_mps = float(est.rel_velocity_mps)
        out.ttc_s = float(est.ttc_s)
        out.confidence = float(est.confidence)
        out.source_mask = int(est.source_mask)
        out.classification = est.classification
        self.cipv_pub.publish(out)

        if self.pub_debug and self.debug_pub.get_subscription_count() > 0:
            latency_ms = (time.perf_counter() - t_start) * 1000.0
            annotated = self._draw_overlay(bgr, detections, radar_pts, est, latency_ms)
            self.debug_pub.publish(bgr_to_image_msg(annotated, out.header))

    def _draw_overlay(
        self,
        bgr: np.ndarray,
        detections: List[Detection2D],
        radar_pts: np.ndarray,
        est: CipvEstimate,
        latency_ms: float,
    ) -> np.ndarray:
        canvas = bgr.copy()

        # Draw all detections
        for det in detections:
            cv2.rectangle(
                canvas, (int(det.x1), int(det.y1)), (int(det.x2), int(det.y2)), (180, 180, 180), 1
            )

        # Draw projected RADAR points (cyan = receding/static-safe, red = closing fast)
        u, v, valid = project_radar_to_image(radar_pts, self.intrinsics, self.extrinsics)
        for px, py, rvel in zip(u[valid], v[valid], radar_pts[valid, 3]):
            color = (0, 0, 255) if rvel < -1.0 else (255, 220, 0)
            cv2.circle(canvas, (int(px), int(py)), 3, color, -1)

        # Highlight CIPV box and HUD
        if est.detected:
            color = (0, 0, 255) if est.ttc_s <= 1.4 else (0, 165, 255) if est.ttc_s <= 2.2 else (0, 255, 0)
            if est.bbox is not None:
                cv2.rectangle(canvas, (est.bbox[0], est.bbox[1]), (est.bbox[2], est.bbox[3]), color, 3)
            hud = (
                f"CIPV [{est.classification} m={est.source_mask}]  "
                f"d={est.distance_m:.1f}m  vrel={est.rel_velocity_mps:+.1f}m/s  "
                f"TTC={est.ttc_s:.2f}s  ({latency_ms:.1f}ms)"
            )
            cv2.putText(canvas, hud, (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.62, color, 2, cv2.LINE_AA)
        else:
            hud = f"CIPV: CLEAR  ({latency_ms:.1f}ms)"
            cv2.putText(canvas, hud, (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 0), 2, cv2.LINE_AA)
        return canvas


def main(args=None):
    rclpy.init(args=args)
    node = AdasPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
