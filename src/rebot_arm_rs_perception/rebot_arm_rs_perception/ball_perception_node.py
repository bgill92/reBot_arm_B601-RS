#!/usr/bin/env python3
"""ROS 2 classical blue-ball RGB-D perception node (pure subscriber, zero USB access).

Subscribes to aligned RGB, depth (`16UC1` mm or `32FC1` m), `CameraInfo`, and TF2
(`base_link` <- camera optical frame), detects the blue squishy ball via
`ball_perception.py`, and publishes:
  - /perception/ball_pose   (geometry_msgs/PoseStamped in base_link)
  - /perception/ball_marker (visualization_msgs/Marker SPHERE in base_link)
  - /perception/debug_image (sensor_msgs/Image rgb8 annotated preview)
"""

from __future__ import annotations

import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from rebot_arm_rs_perception.ball_perception import (
    BallDetection,
    BallPoseFilter,
    PerceptionConfig,
    decode_depth_image,
    detect_blue_ball,
    load_extrinsics_transform,
    render_detection_overlay,
)
from rebot_arm_rs_perception.orbbec_rgbd import CameraIntrinsics, RgbdFrame


def _default_perception_yaml() -> str:
    try:
        p = Path(get_package_share_directory("rebot_arm_rs_perception")) / "config" / "perception.yaml"
        if p.exists():
            return str(p)
    except Exception:
        pass
    return ""


def _default_extrinsics_yaml() -> str:
    try:
        p = Path(get_package_share_directory("rebot_arm_rs_roboplan")) / "config" / "camera_extrinsics.yaml"
        if p.exists():
            return str(p)
    except Exception:
        pass
    return ""


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _decode_rgb_image(msg: Image) -> np.ndarray:
    enc = msg.encoding.strip().lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc == "rgb8":
        return raw.reshape((msg.height, msg.width, 3)).copy()
    if enc == "bgr8":
        return raw.reshape((msg.height, msg.width, 3))[:, :, ::-1].copy()
    if enc == "rgba8":
        return raw.reshape((msg.height, msg.width, 4))[:, :, :3].copy()
    if enc == "bgra8":
        return raw.reshape((msg.height, msg.width, 4))[:, :, 2::-1].copy()
    raise ValueError(f"Unsupported color image encoding: {msg.encoding!r}")


class BallPerceptionNode(Node):
    def __init__(self) -> None:
        super().__init__("ball_perception_node")

        self.declare_parameter("perception_yaml", _default_perception_yaml())
        self.declare_parameter("extrinsics_yaml", _default_extrinsics_yaml())
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("color_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("max_sync_slop_s", 0.08)

        cfg_path = str(self.get_parameter("perception_yaml").value).strip()
        if cfg_path and Path(cfg_path).expanduser().exists():
            self._cfg = PerceptionConfig.from_yaml(cfg_path)
            self.get_logger().info(f"Loaded perception config from {cfg_path}")
        else:
            self._cfg = PerceptionConfig()

        # Expose key HSV & detection params for live `ros2 param set` tuning.
        self.declare_parameter("hsv_h_min", int(self._cfg.hsv_h_min))
        self.declare_parameter("hsv_h_max", int(self._cfg.hsv_h_max))
        self.declare_parameter("hsv_s_min", int(self._cfg.hsv_s_min))
        self.declare_parameter("hsv_s_max", int(self._cfg.hsv_s_max))
        self.declare_parameter("hsv_v_min", int(self._cfg.hsv_v_min))
        self.declare_parameter("hsv_v_max", int(self._cfg.hsv_v_max))
        self.declare_parameter("min_area_px", int(self._cfg.min_area_px))
        self.declare_parameter("min_circularity", float(self._cfg.min_circularity))
        self.declare_parameter(
            "known_diameter_m",
            float(self._cfg.known_diameter_m) if self._cfg.known_diameter_m is not None else 0.0,
        )
        self.declare_parameter("orientation_mode", str(self._cfg.orientation_mode))

        self._base_frame = str(self.get_parameter("base_frame").value)
        self._max_sync_slop_s = float(self.get_parameter("max_sync_slop_s").value)
        self._cfg_lock = threading.Lock()
        self._sync_lock = threading.Lock()

        self._filter = BallPoseFilter(
            window=self._cfg.filter_window,
            jump_reset_m=self._cfg.filter_jump_reset_m,
            timeout_s=self._cfg.filter_timeout_s,
        )
        self._fallback_T_base_cam: np.ndarray | None = None
        ext_path = str(self.get_parameter("extrinsics_yaml").value).strip()
        if ext_path and Path(ext_path).expanduser().exists():
            try:
                self._fallback_T_base_cam, _, _ = load_extrinsics_transform(ext_path)
            except Exception as exc:
                self.get_logger().warn(f"Could not load fallback extrinsics {ext_path}: {exc}")

        self._intrinsics: CameraIntrinsics | None = None
        self._latest_color: tuple[float, Image] | None = None
        self._latest_depth: tuple[float, Image] | None = None
        self._last_processed_pair: tuple[float, float] | None = None
        self._last_det_monotonic: float = 0.0
        self._marker_active = False
        self._warned_no_tf = False

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.create_subscription(Image, str(self.get_parameter("color_topic").value), self._color_cb, sensor_qos)
        self.create_subscription(Image, str(self.get_parameter("depth_topic").value), self._depth_cb, sensor_qos)
        self.create_subscription(
            CameraInfo, str(self.get_parameter("camera_info_topic").value), self._info_cb, sensor_qos
        )

        self._pose_pub = self.create_publisher(PoseStamped, "/perception/ball_pose", 10)
        self._marker_pub = self.create_publisher(Marker, "/perception/ball_marker", 10)
        self._debug_pub = self.create_publisher(Image, "/perception/debug_image", sensor_qos)

        self.add_on_set_parameters_callback(self._on_params_changed)
        self.get_logger().info("ball_perception_node ready; waiting for RGB-D + CameraInfo + TF.")

    def _on_params_changed(self, params) -> SetParametersResult:
        with self._cfg_lock:
            for p in params:
                name, val = p.name, p.value
                if name == "known_diameter_m":
                    self._cfg.known_diameter_m = float(val) if float(val) > 0.0 else None
                elif name == "orientation_mode":
                    if str(val) not in ("top_down", "identity"):
                        return SetParametersResult(successful=False, reason="orientation_mode must be top_down or identity")
                    self._cfg.orientation_mode = str(val)
                elif hasattr(self._cfg, name):
                    setattr(self._cfg, name, val)
        return SetParametersResult(successful=True)

    def _info_cb(self, msg: CameraInfo) -> None:
        if msg.width > 0 and msg.height > 0 and msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self._intrinsics = CameraIntrinsics(
                width=int(msg.width),
                height=int(msg.height),
                fx=float(msg.k[0]),
                fy=float(msg.k[4]),
                cx=float(msg.k[2]),
                cy=float(msg.k[5]),
            )

    def _color_cb(self, msg: Image) -> None:
        with self._sync_lock:
            self._latest_color = (_stamp_to_sec(msg.header.stamp), msg)
        self._try_process()

    def _depth_cb(self, msg: Image) -> None:
        with self._sync_lock:
            self._latest_depth = (_stamp_to_sec(msg.header.stamp), msg)
        self._try_process()

    def _lookup_T_base_cam(self, optical_frame: str) -> np.ndarray | None:
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base_frame, optical_frame, Time(), timeout=Duration(seconds=0.0)
            )
            t = tf.transform.translation
            q = tf.transform.rotation
            T = np.eye(4, dtype=np.float64)
            T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            T[:3, 3] = [t.x, t.y, t.z]
            self._warned_no_tf = False
            return T
        except Exception:
            if self._fallback_T_base_cam is not None:
                return self._fallback_T_base_cam
            if not self._warned_no_tf:
                self._warned_no_tf = True
                self.get_logger().warn(
                    f"Waiting for TF {self._base_frame} -> {optical_frame} (or extrinsics_yaml)..."
                )
            return None

    def _try_process(self) -> None:
        with self._sync_lock:
            if self._latest_color is None or self._latest_depth is None:
                return
            t_c, color_msg = self._latest_color
            t_d, depth_msg = self._latest_depth
            if abs(t_c - t_d) > self._max_sync_slop_s:
                return
            pair_key = (t_c, t_d)
            if pair_key == self._last_processed_pair:
                return
            self._last_processed_pair = pair_key

        intr = self._intrinsics
        if intr is None:
            return
        optical_frame = color_msg.header.frame_id or "gemini_color_optical_frame"
        T_base_cam = self._lookup_T_base_cam(optical_frame)
        if T_base_cam is None:
            return

        try:
            rgb = _decode_rgb_image(color_msg)
            depth_m = decode_depth_image(depth_msg.data, depth_msg.height, depth_msg.width, depth_msg.encoding)
        except Exception as exc:
            self.get_logger().warn(f"Skipping unreadable RGB-D frame: {exc}")
            return

        if rgb.shape[:2] != depth_m.shape[:2]:
            self.get_logger().warn(f"Color {rgb.shape[:2]} and depth {depth_m.shape[:2]} dimensions differ; skipping.")
            return

        now_mono = time.monotonic()
        frame = RgbdFrame(rgb=rgb, depth_m=depth_m, intrinsics=intr, timestamp=now_mono)

        with self._cfg_lock:
            cfg = self._cfg
            raw_det = detect_blue_ball(frame, T_base_cam, cfg)
            det = self._filter.update(raw_det, cfg.orientation_mode) if raw_det is not None else None
            timeout_s = cfg.filter_timeout_s

        if det is not None:
            self._last_det_monotonic = now_mono
            self._publish_detection(det, color_msg.header.stamp)
        elif self._marker_active and (now_mono - self._last_det_monotonic) > timeout_s:
            self._publish_delete_marker(color_msg.header.stamp)
            self._marker_active = False

        if self._debug_pub.get_subscription_count() > 0:
            overlay = render_detection_overlay(rgb, det, T_base_cam, intr)
            dbg = Image()
            dbg.header = color_msg.header
            dbg.height, dbg.width = overlay.shape[:2]
            dbg.encoding = "rgb8"
            dbg.is_bigendian = 0
            dbg.step = dbg.width * 3
            dbg.data = np.ascontiguousarray(overlay, dtype=np.uint8).tobytes()
            self._debug_pub.publish(dbg)

    def _publish_detection(self, det: BallDetection, stamp) -> None:
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self._base_frame
        pose_msg.pose.position.x = float(det.pose_base[0, 3])
        pose_msg.pose.position.y = float(det.pose_base[1, 3])
        pose_msg.pose.position.z = float(det.pose_base[2, 3])
        qx, qy, qz, qw = Rotation.from_matrix(det.pose_base[:3, :3]).as_quat()
        pose_msg.pose.orientation.x = float(qx)
        pose_msg.pose.orientation.y = float(qy)
        pose_msg.pose.orientation.z = float(qz)
        pose_msg.pose.orientation.w = float(qw)
        self._pose_pub.publish(pose_msg)

        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self._base_frame
        marker.ns = "ball_perception"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose = pose_msg.pose
        diam = float(2.0 * det.radius_m)
        marker.scale.x = diam
        marker.scale.y = diam
        marker.scale.z = diam
        marker.color.r = 0.15
        marker.color.g = 0.55
        marker.color.b = 1.0
        marker.color.a = 0.75
        self._marker_pub.publish(marker)
        self._marker_active = True

    def _publish_delete_marker(self, stamp) -> None:
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self._base_frame
        marker.ns = "ball_perception"
        marker.id = 0
        marker.action = Marker.DELETE
        self._marker_pub.publish(marker)


def main() -> None:
    rclpy.init()
    node = BallPerceptionNode()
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
