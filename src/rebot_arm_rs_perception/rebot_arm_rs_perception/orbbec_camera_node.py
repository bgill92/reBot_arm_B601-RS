#!/usr/bin/env python3
"""Dedicated ROS 2 Orbbec Gemini 335 RGB-D camera driver node (sole USB owner).

Streams aligned color + depth frames via `OrbbecRgbdCamera` and publishes standard
ROS 2 sensor topics plus latched `/tf_static` from `camera_extrinsics.yaml`:
  - /camera/color/image_raw   (sensor_msgs/Image, rgb8)
  - /camera/depth/image_raw   (sensor_msgs/Image, 16UC1 millimeters, aligned to color)
  - /camera/color/camera_info (sensor_msgs/CameraInfo)
  - /tf_static                (base_link -> gemini_color_optical_frame)
"""

from __future__ import annotations

import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

from rebot_arm_rs_perception.ball_perception import load_extrinsics_transform
from rebot_arm_rs_perception.orbbec_rgbd import CameraIntrinsics, OrbbecRgbdCamera


def _default_extrinsics_yaml() -> str:
    try:
        p = Path(get_package_share_directory("rebot_arm_rs_roboplan")) / "config" / "camera_extrinsics.yaml"
        if p.exists():
            return str(p)
    except Exception:
        pass
    return ""


class OrbbecCameraNode(Node):
    def __init__(self) -> None:
        super().__init__("orbbec_camera_node")

        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 15.0)
        self.declare_parameter("optical_frame", "gemini_color_optical_frame")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("extrinsics_yaml", _default_extrinsics_yaml())
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("reconnect_period_s", 2.0)

        self._width = int(self.get_parameter("width").value)
        self._height = int(self.get_parameter("height").value)
        self._fps = max(1.0, float(self.get_parameter("fps").value))
        self._optical_frame = str(self.get_parameter("optical_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._reconnect_s = max(0.5, float(self.get_parameter("reconnect_period_s").value))

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self._color_pub = self.create_publisher(Image, "/camera/color/image_raw", sensor_qos)
        self._depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", sensor_qos)
        self._info_pub = self.create_publisher(CameraInfo, "/camera/color/camera_info", sensor_qos)
        self._tf_broadcaster = StaticTransformBroadcaster(self)

        if bool(self.get_parameter("publish_tf").value):
            self._publish_extrinsics_tf()

        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def _publish_extrinsics_tf(self) -> None:
        yaml_str = str(self.get_parameter("extrinsics_yaml").value).strip()
        if not yaml_str:
            self.get_logger().warn("No extrinsics_yaml configured; skipping /tf_static broadcast.")
            return
        yaml_path = Path(yaml_str).expanduser()
        if not yaml_path.exists():
            self.get_logger().warn(
                f"Extrinsics file not found at {yaml_path}; run `pixi run calibrate-camera` first."
            )
            return
        try:
            T_base_cam, parent, child = load_extrinsics_transform(yaml_path)
        except Exception as exc:
            self.get_logger().error(f"Failed to load camera extrinsics from {yaml_path}: {exc}")
            return

        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = parent or self._base_frame
        msg.child_frame_id = child or self._optical_frame
        msg.transform.translation.x = float(T_base_cam[0, 3])
        msg.transform.translation.y = float(T_base_cam[1, 3])
        msg.transform.translation.z = float(T_base_cam[2, 3])
        qx, qy, qz, qw = Rotation.from_matrix(T_base_cam[:3, :3]).as_quat()
        msg.transform.rotation.x = float(qx)
        msg.transform.rotation.y = float(qy)
        msg.transform.rotation.z = float(qz)
        msg.transform.rotation.w = float(qw)
        self._tf_broadcaster.sendTransform(msg)
        self._optical_frame = msg.child_frame_id
        self.get_logger().info(
            f"Published /tf_static {msg.header.frame_id} -> {msg.child_frame_id} from {yaml_path.name}"
        )

    @staticmethod
    def _build_camera_info(intr: CameraIntrinsics, stamp, frame_id: str) -> CameraInfo:
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = frame_id
        info.width = int(intr.width)
        info.height = int(intr.height)
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [
            float(intr.fx), 0.0, float(intr.cx),
            0.0, float(intr.fy), float(intr.cy),
            0.0, 0.0, 1.0,
        ]
        info.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
        ]
        info.p = [
            float(intr.fx), 0.0, float(intr.cx), 0.0,
            0.0, float(intr.fy), float(intr.cy), 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
        return info

    def _capture_loop(self) -> None:
        min_period = 1.0 / self._fps
        while not self._stop.is_set() and rclpy.ok():
            cam = OrbbecRgbdCamera(width=self._width, height=self._height, fps=30)
            try:
                intr = cam.start()
                self.get_logger().info(
                    f"Orbbec Gemini RGB-D streaming {intr.width}x{intr.height} "
                    f"(fx={intr.fx:.1f}, fy={intr.fy:.1f}) at up to {self._fps:.1f} Hz"
                )
                last_pub = 0.0
                while not self._stop.is_set() and rclpy.ok():
                    frame = cam.grab(timeout_ms=300)
                    if frame is None:
                        continue
                    now = time.monotonic()
                    if (now - last_pub) < min_period:
                        continue

                    stamp = self.get_clock().now().to_msg()
                    h, w = frame.rgb.shape[:2]

                    color_msg = Image()
                    color_msg.header.stamp = stamp
                    color_msg.header.frame_id = self._optical_frame
                    color_msg.height = h
                    color_msg.width = w
                    color_msg.encoding = "rgb8"
                    color_msg.is_bigendian = 0
                    color_msg.step = w * 3
                    color_msg.data = np.ascontiguousarray(frame.rgb, dtype=np.uint8).tobytes()

                    depth_mm = np.clip(np.round(frame.depth_m * 1000.0), 0.0, 65535.0).astype(np.uint16)
                    depth_msg = Image()
                    depth_msg.header.stamp = stamp
                    depth_msg.header.frame_id = self._optical_frame
                    depth_msg.height = h
                    depth_msg.width = w
                    depth_msg.encoding = "16UC1"
                    depth_msg.is_bigendian = 0
                    depth_msg.step = w * 2
                    depth_msg.data = np.ascontiguousarray(depth_mm, dtype=np.uint16).tobytes()

                    info_msg = self._build_camera_info(frame.intrinsics, stamp, self._optical_frame)

                    self._color_pub.publish(color_msg)
                    self._depth_pub.publish(depth_msg)
                    self._info_pub.publish(info_msg)
                    last_pub = now
            except Exception as exc:
                self.get_logger().warn(
                    f"Orbbec camera unavailable ({exc}); retrying in {self._reconnect_s:.1f} s..."
                )
                self._stop.wait(timeout=self._reconnect_s)
            finally:
                cam.stop()

    def shutdown(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)


def main() -> None:
    rclpy.init()
    node = OrbbecCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
