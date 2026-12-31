#!/usr/bin/env python3
"""Standalone Viser app for single-pose warm-start + ICP camera extrinsics calibration.

Streams the live aligned Orbbec Gemini 335 colored point cloud into a 3D Viser scene
alongside the reBot B601-RS URDF mesh. Drag the 6-DOF gizmo (or pick a preset) to
roughly line the point cloud up onto the stationary arm, click Refine (ICP) to snap it
automatically, inspect both 3D overlap and 2D RGB URDF contour overlay, and Save &
Publish TF (`base_link -> gemini_color_optical_frame`).

Works with live `/joint_states` (inspect/real/mock/sim) OR completely offline with
48 V off assuming the arm rests at HOME (`[0]*7`).
"""

from __future__ import annotations

import argparse
import os
import subprocess
import threading
import time
import webbrowser
from pathlib import Path

import numpy as np
import viser
from pinocchio.visualize import ViserVisualizer
from scipy.spatial.transform import Rotation

from extrinsics_calibration import (
    CAMERA_PRESETS,
    DEFAULT_CHILD_FRAME,
    DEFAULT_EXTRINSICS_PATH,
    DEFAULT_PARENT_FRAME,
    CalibrationResult,
    UrdfSurfaceModel,
    load_extrinsics_yaml,
    preset_camera_pose,
    refine_single_pose_icp,
    render_rgb_urdf_overlay,
    save_extrinsics_yaml,
    se3_to_xyz_rpy_deg,
    xyz_rpy_deg_to_se3,
)
from orbbec_rgbd import OrbbecRgbdCamera, RgbdFrame, backproject_rgbd


def _se3_to_pos_wxyz(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    xyzw = Rotation.from_matrix(T[:3, :3]).as_quat()
    wxyz = np.array([xyzw[3], xyzw[0], xyzw[1], xyzw[2]], dtype=np.float64)
    return np.asarray(T[:3, 3], dtype=np.float64).copy(), wxyz


def _pos_wxyz_to_se3(pos: np.ndarray, wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = (float(v) for v in wxyz)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rotation.from_quat([x, y, z, w]).as_matrix()
    T[:3, 3] = [float(pos[0]), float(pos[1]), float(pos[2])]
    return T


def _load_urdf_xml_and_package_dirs() -> tuple[str, list[str]]:
    try:
        from ament_index_python.packages import get_package_share_directory

        share_dir = Path(get_package_share_directory("rebot_arm_rs_roboplan"))
    except Exception:
        share_dir = Path(__file__).resolve().parent.parent

    xacro_path = share_dir / "urdf" / "rebot_arm_rs.urdf.xacro"
    if not xacro_path.exists():
        raise FileNotFoundError(f"Could not find URDF xacro at {xacro_path}")

    urdf_xml = subprocess.check_output(
        ["xacro", str(xacro_path), "hardware_interface:=mock"],
        text=True,
    )
    return urdf_xml, [str(share_dir.parent)]


class _OptionalRosBridge:
    """Optional ROS 2 /joint_states listener + /tf_static broadcaster (safe if ROS is absent)."""

    def __init__(self, enabled: bool = True, joint_timeout: float = 2.0):
        self._enabled = enabled
        self._joint_timeout = float(joint_timeout)
        self._lock = threading.Lock()
        self._latest: dict[str, float] = {}
        self._last_rx: float = 0.0
        self._node = None
        self._tf_broadcaster = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.available = False

        if not enabled:
            return
        try:
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import JointState
            from tf2_ros import StaticTransformBroadcaster

            if not rclpy.ok():
                rclpy.init()
            self._rclpy = rclpy
            self._node = Node("rebot_camera_calibrator")
            self._node.create_subscription(JointState, "/joint_states", self._js_cb, 20)
            self._tf_broadcaster = StaticTransformBroadcaster(self._node)
            self.available = True
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        except Exception:
            self.available = False

    def _js_cb(self, msg) -> None:
        now = time.monotonic()
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                if np.isfinite(pos):
                    self._latest[name] = float(pos)
            self._last_rx = now

    def _spin(self) -> None:
        while not self._stop.is_set() and self._rclpy.ok():
            try:
                self._rclpy.spin_once(self._node, timeout_sec=0.05)
            except Exception:
                break

    def get_joint_vector(self, joint_names: list[str]) -> tuple[np.ndarray, bool]:
        """Return (q, is_live). Falls back to HOME zeros when /joint_states is stale/absent."""
        with self._lock:
            fresh = self._last_rx > 0.0 and (time.monotonic() - self._last_rx) <= self._joint_timeout
            if fresh and all(name in self._latest for name in joint_names):
                return np.array([self._latest[name] for name in joint_names], dtype=np.float64), True
        return np.zeros(len(joint_names), dtype=np.float64), False

    def publish_static_tf(
        self,
        T_base_cam: np.ndarray,
        parent_frame: str = DEFAULT_PARENT_FRAME,
        child_frame: str = DEFAULT_CHILD_FRAME,
    ) -> bool:
        if not self.available or self._tf_broadcaster is None or self._node is None:
            return False
        from geometry_msgs.msg import TransformStamped

        msg = TransformStamped()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = parent_frame
        msg.child_frame_id = child_frame
        msg.transform.translation.x = float(T_base_cam[0, 3])
        msg.transform.translation.y = float(T_base_cam[1, 3])
        msg.transform.translation.z = float(T_base_cam[2, 3])
        qx, qy, qz, qw = Rotation.from_matrix(T_base_cam[:3, :3]).as_quat()
        msg.transform.rotation.x = float(qx)
        msg.transform.rotation.y = float(qy)
        msg.transform.rotation.z = float(qz)
        msg.transform.rotation.w = float(qw)
        self._tf_broadcaster.sendTransform(msg)
        return True

    def shutdown(self) -> None:
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
        if self.available:
            try:
                if self._rclpy.ok():
                    self._rclpy.shutdown()
            except Exception:
                pass


class CameraCalibrationApp:
    """Interactive Viser single-pose warm-start + ICP camera calibration tool."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 8081,
        yaml_path: Path = DEFAULT_EXTRINSICS_PATH,
        windowless: bool = False,
        enable_ros: bool = True,
        camera_fps: float = 8.0,
    ):
        self._host = host
        self._port = int(port)
        self._yaml_path = Path(yaml_path).expanduser()
        self._windowless = bool(windowless)
        self._camera_fps = max(1.0, float(camera_fps))

        self._lock = threading.Lock()
        self._camera_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._updating_ui = False
        self._refining = False

        urdf_xml, package_dirs = _load_urdf_xml_and_package_dirs()
        self._surface = UrdfSurfaceModel(urdf_xml, package_dirs=package_dirs, total_samples=7000)
        self._ros = _OptionalRosBridge(enabled=enable_ros)

        self._T_base_cam: np.ndarray = preset_camera_pose("Front-Right")
        self._undo_T: np.ndarray | None = None
        self._last_result: CalibrationResult | None = None
        self._last_frame: RgbdFrame | None = None
        self._camera_status = "Connecting to Orbbec Gemini 335..."
        self._status_note = "Drag the 6-DOF gizmo to line the colored point cloud up onto the arm, then click Refine (ICP)."
        self._loaded_from_disk = False

        if self._yaml_path.exists():
            try:
                loaded = load_extrinsics_yaml(self._yaml_path)
                self._T_base_cam = loaded["T_base_cam"]
                self._loaded_from_disk = True
                self._status_note = (
                    f"Loaded saved pose from `{self._yaml_path.name}`. "
                    "Verify overlap and re-snap if the tripod moved."
                )
            except Exception as exc:
                self._status_note = f"Could not load saved YAML (`{exc}`); using Front-Right preset."

        self._camera = OrbbecRgbdCamera(width=640, height=480, fps=30)
        self._setup_viser()

        if self._loaded_from_disk:
            self._ros.publish_static_tf(self._T_base_cam)

        self._cam_thread = threading.Thread(target=self._camera_loop, daemon=True)
        self._cam_thread.start()
        self._joint_thread = threading.Thread(target=self._joint_sync_loop, daemon=True)
        self._joint_thread.start()

        url = f"http://{self._server.get_host()}:{self._server.get_port()}"
        print(f"Camera Extrinsics Calibration UI ready at {url}", flush=True)
        if not self._windowless and (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()

    # ------------------------------------------------------------ Viser scene

    def _setup_viser(self) -> None:
        self._server = viser.ViserServer(host=self._host, port=self._port)
        self._server.scene.set_up_direction("+z")
        self._server.scene.add_grid(
            "/grid",
            width=2.0,
            height=2.0,
            plane="xy",
            cell_size=0.1,
            section_size=0.5,
            cell_color=(150, 155, 165),
            section_color=(95, 100, 115),
        )

        # Live / HOME URDF model
        self._robot_viz = ViserVisualizer(self._surface.model, self._surface.cmodel, self._surface.vmodel)
        self._robot_viz.initViewer(viewer=self._server, open=False, loadModel=False)
        self._robot_viz.loadViewerModel(
            rootNodeName="robot",
            frame_axis_length=0.07,
            frame_axis_radius=0.003,
        )
        self._robot_viz.display(np.zeros(self._surface.model.nq, dtype=np.float64))

        pos, wxyz = _se3_to_pos_wxyz(self._T_base_cam)
        self._cam_frame = self._server.scene.add_frame(
            "/camera_frame",
            show_axes=True,
            axes_length=0.10,
            axes_radius=0.004,
            position=pos,
            wxyz=wxyz,
        )
        self._frustum = self._server.scene.add_camera_frustum(
            "/camera_frame/frustum",
            fov=float(np.deg2rad(60.0)),
            aspect=640.0 / 480.0,
            scale=0.10,
            color=(95, 175, 255),
        )
        self._pcd_handle = self._server.scene.add_point_cloud(
            "/camera_frame/point_cloud",
            points=np.zeros((1, 3), dtype=np.float32),
            colors=np.full((1, 3), 180, dtype=np.uint8),
            point_size=0.006,
            point_shape="circle",
            visible=False,
        )
        self._gizmo = self._server.scene.add_transform_controls(
            "/camera_gizmo",
            scale=0.22,
            line_width=2.5,
            depth_test=False,
            position=pos,
            wxyz=wxyz,
        )
        self._gizmo.on_update(self._on_gizmo_update)

        self._build_gui()

    def _build_gui(self) -> None:
        gui = self._server.gui
        gui.configure_theme(control_width="medium", dark_mode=True)

        self._status_md = gui.add_markdown("**Status:** Starting...")
        self._yaml_text = gui.add_text("Extrinsics YAML", initial_value=str(self._yaml_path))

        with gui.add_folder("1. Warm Start (Line Up Point Cloud)"):
            self._load_btn = gui.add_button("Load Pose from File", color="blue")
            preset_names = list(CAMERA_PRESETS.keys())
            self._preset_dropdown = gui.add_dropdown("Preset Viewpoint", options=preset_names, initial_value=preset_names[0])
            self._apply_preset_btn = gui.add_button("Apply Preset")
            self._show_gizmo_cb = gui.add_checkbox("Show 6-DOF Gizmo", initial_value=True)
            self._show_cloud_cb = gui.add_checkbox("Show Live Point Cloud", initial_value=True)
            self._point_size_slider = gui.add_slider("Point size (mm)", min=2.0, max=15.0, step=0.5, initial_value=6.0)
            self._max_depth_slider = gui.add_slider("Cloud max range (m)", min=0.6, max=2.5, step=0.1, initial_value=1.6)

            xyz, rpy = se3_to_xyz_rpy_deg(self._T_base_cam)
            self._x_slider = gui.add_slider("Cam X (m)", min=-1.8, max=1.8, step=0.005, initial_value=float(np.clip(xyz[0], -1.8, 1.8)))
            self._y_slider = gui.add_slider("Cam Y (m)", min=-1.8, max=1.8, step=0.005, initial_value=float(np.clip(xyz[1], -1.8, 1.8)))
            self._z_slider = gui.add_slider("Cam Z (m)", min=-0.2, max=1.8, step=0.005, initial_value=float(np.clip(xyz[2], -0.2, 1.8)))
            self._roll_slider = gui.add_slider("Roll (deg)", min=-180.0, max=180.0, step=0.5, initial_value=float(rpy[0]))
            self._pitch_slider = gui.add_slider("Pitch (deg)", min=-180.0, max=180.0, step=0.5, initial_value=float(rpy[1]))
            self._yaw_slider = gui.add_slider("Yaw (deg)", min=-180.0, max=180.0, step=0.5, initial_value=float(rpy[2]))

        with gui.add_folder("2. Automatic ICP Snap"):
            self._strip_table_cb = gui.add_checkbox("Strip Table Plane (RANSAC)", initial_value=True)
            self._table_cut_slider = gui.add_slider("Table cut Z (mm)", min=-40.0, max=80.0, step=1.0, initial_value=15.0)
            self._median_frames_slider = gui.add_slider("Depth median frames", min=5, max=25, step=1, initial_value=15)
            self._refine_btn = gui.add_button("Refine (ICP)", color="blue")
            self._undo_btn = gui.add_button("Undo / Revert to Warm Start", disabled=True)

        with gui.add_folder("3. Save & Publish TF"):
            self._save_btn = gui.add_button("Save & Publish TF", color="green")

        with gui.add_folder("Camera RGB + 2D URDF Overlay"):
            self._overlay_cb = gui.add_checkbox("Show 2D URDF Outline", initial_value=True)
            self._rgb_image = gui.add_image(
                np.zeros((2, 2, 3), dtype=np.uint8),
                label="RGB + URDF",
                format="jpeg",
                jpeg_quality=80,
                visible=False,
            )

        # Callbacks
        self._load_btn.on_click(lambda _: self._handle_load())
        self._apply_preset_btn.on_click(lambda _: self._apply_preset())
        self._show_gizmo_cb.on_update(lambda _: setattr(self._gizmo, "visible", bool(self._show_gizmo_cb.value)))
        self._show_cloud_cb.on_update(lambda _: setattr(self._pcd_handle, "visible", bool(self._show_cloud_cb.value)))
        self._point_size_slider.on_update(
            lambda _: setattr(self._pcd_handle, "point_size", float(self._point_size_slider.value) * 1e-3)
        )
        for s in (
            self._x_slider,
            self._y_slider,
            self._z_slider,
            self._roll_slider,
            self._pitch_slider,
            self._yaw_slider,
        ):
            s.on_update(self._on_pose_slider_update)

        self._refine_btn.on_click(lambda _: threading.Thread(target=self._handle_refine, daemon=True).start())
        self._undo_btn.on_click(lambda _: self._handle_undo())
        self._save_btn.on_click(lambda _: self._handle_save())

    # ------------------------------------------------------- pose sync helpers

    def _set_camera_pose(self, T_base_cam: np.ndarray, sync_gizmo: bool = True, sync_sliders: bool = True) -> None:
        T = np.asarray(T_base_cam, dtype=np.float64).copy()
        pos, wxyz = _se3_to_pos_wxyz(T)
        with self._lock:
            self._T_base_cam = T

        self._cam_frame.position = pos
        self._cam_frame.wxyz = wxyz

        self._updating_ui = True
        try:
            if sync_gizmo:
                self._gizmo.position = pos
                self._gizmo.wxyz = wxyz
            if sync_sliders:
                xyz, rpy = se3_to_xyz_rpy_deg(T)
                self._x_slider.value = float(np.clip(xyz[0], -1.8, 1.8))
                self._y_slider.value = float(np.clip(xyz[1], -1.8, 1.8))
                self._z_slider.value = float(np.clip(xyz[2], -0.2, 1.8))
                self._roll_slider.value = float(rpy[0])
                self._pitch_slider.value = float(rpy[1])
                self._yaw_slider.value = float(rpy[2])
        finally:
            self._updating_ui = False

    def _on_gizmo_update(self, _event) -> None:
        if self._updating_ui:
            return
        T = _pos_wxyz_to_se3(self._gizmo.position, self._gizmo.wxyz)
        self._set_camera_pose(T, sync_gizmo=False, sync_sliders=True)

    def _on_pose_slider_update(self, _event) -> None:
        if self._updating_ui:
            return
        xyz = np.array([self._x_slider.value, self._y_slider.value, self._z_slider.value], dtype=np.float64)
        rpy = np.array([self._roll_slider.value, self._pitch_slider.value, self._yaw_slider.value], dtype=np.float64)
        self._set_camera_pose(xyz_rpy_deg_to_se3(xyz, rpy), sync_gizmo=True, sync_sliders=False)

    def _apply_preset(self) -> None:
        name = str(self._preset_dropdown.value)
        self._set_camera_pose(preset_camera_pose(name))
        self._status_note = f"Applied `{name}` preset. Fine-tune with gizmo, then click Refine (ICP)."

    # -------------------------------------------------------- ICP / Save / Undo

    def _handle_refine(self) -> None:
        if self._refining:
            return
        self._refining = True
        self._refine_btn.disabled = True
        self._status_note = "Capturing 15-frame median depth & running Point-to-Plane ICP..."
        self._refresh_status_md()

        try:
            n_frames = int(self._median_frames_slider.value)
            max_depth = float(self._max_depth_slider.value)
            strip_table = bool(self._strip_table_cb.value)
            min_z = float(self._table_cut_slider.value) * 1e-3

            with self._camera_lock:
                frame = self._camera.capture_median_depth(
                    n_frames=n_frames,
                    min_depth=0.25,
                    max_depth=max_depth,
                )

            pts_cam, _ = backproject_rgbd(
                frame.depth_m,
                frame.intrinsics,
                rgb=None,
                stride=2,
                min_depth=0.25,
                max_depth=max_depth,
            )
            q, is_live = self._ros.get_joint_vector(self._surface.joint_names)
            model_pts, model_normals = self._surface.sample_world(q)

            with self._lock:
                warm_T = self._T_base_cam.copy()
                self._undo_T = warm_T.copy()

            result = refine_single_pose_icp(
                pts_cam=pts_cam,
                model_pts_base=model_pts,
                model_normals_base=model_normals,
                init_T_base_cam=warm_T,
                strip_table=strip_table,
                min_z=min_z,
            )
            with self._lock:
                self._last_result = result
                self._last_frame = frame

            self._set_camera_pose(result.T_base_cam)
            self._undo_btn.disabled = False

            pose_src = "live `/joint_states`" if is_live else "offline `HOME`"
            warn_txt = ""
            if result.warnings:
                warn_txt = "\n\n**Warnings:**\n" + "\n".join(f"- {w}" for w in result.warnings)
            self._status_note = (
                f"ICP converged in `{result.elapsed_s:.2f} s` ({result.iterations} iters, {pose_src}):  \n"
                f"Median: `{result.median_err_mm:.2f} mm` | RMS: `{result.rms_err_mm:.2f} mm` | "
                f"Inliers (<10 mm): `{result.inlier_count}` ({result.inlier_ratio * 100:.0f}%) | "
                f"Cond: `{result.condition_number:.1f}`"
                f"{warn_txt}"
            )
        except Exception as exc:
            self._status_note = f"ICP failed: `{exc}`"
        finally:
            self._refining = False
            self._refine_btn.disabled = False
            self._refresh_status_md()

    def _handle_undo(self) -> None:
        with self._lock:
            prev = self._undo_T
        if prev is None:
            return
        self._set_camera_pose(prev)
        self._status_note = "Reverted to pre-ICP warm-start pose."
        self._refresh_status_md()

    def _handle_save(self) -> None:
        with self._lock:
            T = self._T_base_cam.copy()
            result = self._last_result
            intr = self._camera.intrinsics
        out_path = Path(str(self._yaml_text.value).strip() or str(self._yaml_path)).expanduser()
        try:
            saved = save_extrinsics_yaml(out_path, T, intrinsics=intr, result=result)
            tf_ok = self._ros.publish_static_tf(T)
            tf_note = (
                f"Published `/tf_static` `{DEFAULT_PARENT_FRAME} -> {DEFAULT_CHILD_FRAME}`."
                if tf_ok
                else "ROS TF unavailable (offline mode)."
            )
            self._status_note = f"Saved `{saved}`. {tf_note}"
        except Exception as exc:
            self._status_note = f"Save failed: `{exc}`"
        self._refresh_status_md()

    def _handle_load(self) -> None:
        in_path = Path(str(self._yaml_text.value).strip() or str(self._yaml_path)).expanduser()
        try:
            loaded = load_extrinsics_yaml(in_path)
            self._set_camera_pose(loaded["T_base_cam"], sync_gizmo=True, sync_sliders=True)
            self._show_gizmo_cb.value = True
            self._gizmo.visible = True
            self._show_cloud_cb.value = True
            self._ros.publish_static_tf(loaded["T_base_cam"])
            self._status_note = f"Loaded `{in_path}` — drag the 6-DOF gizmo or sliders to adjust."
        except Exception as exc:
            self._status_note = f"Load failed: `{exc}`"
        self._refresh_status_md()

    # ------------------------------------------------------ background loops

    def _joint_sync_loop(self) -> None:
        while not self._stop_event.is_set():
            q, is_live = self._ros.get_joint_vector(self._surface.joint_names)
            self._robot_viz.display(q)
            self._refresh_status_md(is_live=is_live)
            self._stop_event.wait(0.15)

    def _refresh_status_md(self, is_live: bool | None = None) -> None:
        if is_live is None:
            _, is_live = self._ros.get_joint_vector(self._surface.joint_names)
        joint_txt = (
            "Live `/joint_states`"
            if is_live
            else "**Offline `HOME` (`[0]*7`)** — verify arm rests at HOME"
        )
        self._status_md.content = (
            f"**Joint source:** {joint_txt}  \n"
            f"**Camera:** {self._camera_status}\n\n"
            f"{self._status_note}"
        )

    def _camera_loop(self) -> None:
        try:
            with self._camera_lock:
                intr = self._camera.start()
            fov_y = float(2.0 * np.arctan2(intr.height, 2.0 * intr.fy))
            self._frustum.fov = fov_y
            self._frustum.aspect = float(intr.width) / float(intr.height)
            self._camera_status = f"Orbbec Gemini `{intr.width}x{intr.height}` aligned RGB-D"
        except Exception as exc:
            self._camera_status = f"Unavailable (`{exc}`)"
            self._refresh_status_md()
            return

        period = 1.0 / self._camera_fps
        last_push = 0.0
        while not self._stop_event.is_set():
            if self._refining:
                self._stop_event.wait(0.05)
                continue
            try:
                with self._camera_lock:
                    frame = self._camera.grab(timeout_ms=250)
            except Exception as exc:
                self._camera_status = f"Read error (`{exc}`)"
                self._stop_event.wait(0.3)
                continue
            if frame is None:
                continue

            now = time.monotonic()
            if (now - last_push) < period:
                continue
            last_push = now

            with self._lock:
                self._last_frame = frame
                T_cur = self._T_base_cam.copy()

            max_depth = float(self._max_depth_slider.value)
            if bool(self._show_cloud_cb.value):
                # Stride 4 -> ~19k max points for smooth interactive drag in the browser.
                pts, colors = backproject_rgbd(
                    frame.depth_m,
                    frame.intrinsics,
                    rgb=frame.rgb,
                    stride=4,
                    min_depth=0.25,
                    max_depth=max_depth,
                )
                if len(pts) > 0:
                    self._pcd_handle.points = pts
                    self._pcd_handle.colors = colors
                    if not self._pcd_handle.visible:
                        self._pcd_handle.visible = True

            rgb_vis = frame.rgb
            if bool(self._overlay_cb.value):
                q, _ = self._ros.get_joint_vector(self._surface.joint_names)
                m_pts, m_normals = self._surface.sample_world(q)
                rgb_vis = render_rgb_urdf_overlay(frame.rgb, frame.intrinsics, T_cur, m_pts, m_normals)

            self._rgb_image.image = rgb_vis
            if not self._rgb_image.visible:
                self._rgb_image.visible = True

        with self._camera_lock:
            self._camera.stop()

    def run_forever(self) -> None:
        try:
            while not self._stop_event.is_set():
                time.sleep(0.2)
        except KeyboardInterrupt:
            pass
        finally:
            self.shutdown()

    def shutdown(self) -> None:
        self._stop_event.set()
        if self._cam_thread.is_alive():
            self._cam_thread.join(timeout=2.0)
        if self._joint_thread.is_alive():
            self._joint_thread.join(timeout=1.0)
        self._server.stop()
        self._ros.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Interactive single-pose Orbbec camera extrinsics calibrator.")
    parser.add_argument("--host", default="127.0.0.1", help="Viser bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8081, help="Viser port (default: 8081)")
    parser.add_argument("--yaml", type=Path, default=DEFAULT_EXTRINSICS_PATH, help="Extrinsics YAML output path")
    parser.add_argument("--windowless", action="store_true", help="Do not auto-open a browser tab")
    parser.add_argument("--no-ros", action="store_true", help="Skip ROS 2 /joint_states and /tf_static")
    parser.add_argument("--fps", type=float, default=8.0, help="Live point cloud refresh rate (Hz)")
    args = parser.parse_args()

    app = CameraCalibrationApp(
        host=args.host,
        port=args.port,
        yaml_path=args.yaml,
        windowless=args.windowless,
        enable_ros=not args.no_ros,
        camera_fps=args.fps,
    )
    app.run_forever()


if __name__ == "__main__":
    main()
