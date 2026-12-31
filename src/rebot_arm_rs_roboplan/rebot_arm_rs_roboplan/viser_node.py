#!/usr/bin/env python3
"""Interactive Viser web control UI for rebot_arm_rs_roboplan.

Renders the live arm (from /joint_states) and a translucent ghost target/preview
arm in a browser via Viser + Pinocchio, with a 6-DOF gripper_tcp drag gizmo,
joint sliders, Plan -> Preview -> Execute workflow, and gripper controls.

Executes through the existing ros2_control stack:
- arm     -> /rebot_arm_rs_trajectory_controller/follow_joint_trajectory
- gripper -> /rebot_arm_rs_gripper_controller/gripper_cmd (joint7, 0.0 = closed .. 5.0 rad = open)
"""

from __future__ import annotations

import os
import tempfile
import threading
import time
import webbrowser
from pathlib import Path

import numpy as np
import pinocchio as pin
import rclpy
import viser
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from geometry_msgs.msg import PoseStamped
from pinocchio.visualize import ViserVisualizer
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory as JointTrajectoryMsg
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker

import roboplan.cartesian_planning as cartesian_planning
import roboplan.core as core
import roboplan.rrt as rrt
import roboplan.simple_ik as simple_ik
import roboplan.toppra as toppra
from roboplan.visualization import se3_to_viser_wxyz, visualizeJointTrajectory

_ROBOPLAN_SHARE = get_package_share_directory("rebot_arm_rs_roboplan")

_PLANNER_JOINT = "Joint (RRT-Connect + TOPP-RA)"
_PLANNER_CARTESIAN = "Cartesian (OInK)"


def _wxyz_pos_to_se3(wxyz: np.ndarray, pos: np.ndarray) -> np.ndarray:
    """Convert Viser (w, x, y, z) quaternion + position to a Fortran-order 4x4 SE(3)."""
    w, x, y, z = (float(v) for v in wxyz)
    q = pin.Quaternion(w, x, y, z)
    q.normalize()
    tform = np.eye(4, dtype=np.float64, order="F")
    tform[:3, :3] = q.toRotationMatrix()
    tform[:3, 3] = [float(pos[0]), float(pos[1]), float(pos[2])]
    return tform


def _rot_angle_error(rot_a: np.ndarray, rot_b: np.ndarray) -> float:
    cos = (np.trace(rot_a.T @ rot_b) - 1.0) / 2.0
    return float(np.arccos(np.clip(cos, -1.0, 1.0)))


class RoboplanViserNode(Node):
    def __init__(self):
        super().__init__("roboplan_viser")

        self.declare_parameter("urdf", "")
        self.declare_parameter("srdf", str(Path(_ROBOPLAN_SHARE) / "config" / "rebot_arm_rs.srdf"))
        self.declare_parameter(
            "joint_limits",
            str(Path(_ROBOPLAN_SHARE) / "config" / "roboplan_joint_limits.yaml"),
        )
        self.declare_parameter("group", "arm")
        self.declare_parameter("tip_frame", "gripper_tcp")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("gripper_joint", "joint7")
        self.declare_parameter("gripper_open_position", 5.0)
        self.declare_parameter("gripper_closed_position", 0.0)
        self.declare_parameter("gripper_unit_label", "0=closed, 5.0 rad=open")
        self.declare_parameter("gripper_velocity", 0.0)
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8080)
        self.declare_parameter("windowless", False)
        self.declare_parameter("camera", True)
        self.declare_parameter("camera_fps", 15.0)
        self.declare_parameter("color_topic", "/camera/color/image_raw")
        self.declare_parameter("debug_image_topic", "/perception/debug_image")
        self.declare_parameter("ball_pose_topic", "/perception/ball_pose")
        self.declare_parameter("ball_marker_topic", "/perception/ball_marker")
        self.declare_parameter("perception_overlay", True)
        self.declare_parameter("ball_timeout", 1.0)
        self.declare_parameter("velocity_scale", 0.2)
        self.declare_parameter("acceleration_scale", 0.2)
        self.declare_parameter("max_planning_time", 5.0)
        self.declare_parameter("rrt_max_nodes", 10000)
        self.declare_parameter("cartesian_waypoints", 25)
        self.declare_parameter("cartesian_pose_tolerance", 0.02)
        self.declare_parameter("start_drift_tolerance", 0.05)
        self.declare_parameter("joint_state_timeout", 2.0)
        self.declare_parameter("trajectory_action", "/rebot_arm_rs_trajectory_controller/follow_joint_trajectory")
        self.declare_parameter("gripper_action", "/rebot_arm_rs_gripper_controller/gripper_cmd")

        self._group = self.get_parameter("group").value
        self._tip_frame = self.get_parameter("tip_frame").value
        self._base_frame = self.get_parameter("base_frame").value
        self._gripper_joint = self.get_parameter("gripper_joint").value
        self._gripper_open = float(self.get_parameter("gripper_open_position").value)
        self._gripper_closed = float(self.get_parameter("gripper_closed_position").value)
        self._gripper_min = min(self._gripper_open, self._gripper_closed)
        self._gripper_max = max(self._gripper_open, self._gripper_closed)
        self._gripper_unit_label = str(self.get_parameter("gripper_unit_label").value)

        # Locks: _state_lock protects /joint_states snapshots; _scene_lock serializes
        # all roboplan Scene / planner mutations; _plan_lock protects planned_traj & exec handle.
        self._state_lock = threading.Lock()
        self._scene_lock = threading.Lock()
        self._plan_lock = threading.Lock()

        self._latest: dict[str, float] = {}
        self._last_joint_state_time: float = 0.0
        self._synced_initial = False
        self._updating_ui = False

        self._planned_traj: core.JointTrajectory | None = None
        self._planned_start_q: np.ndarray | None = None
        self._active_jtc_handle = None
        self._executing = False
        self._preview_stop = threading.Event()
        self._preview_thread: threading.Thread | None = None
        self._perception_lock = threading.Lock()
        self._camera_min_period = 1.0 / max(1.0, float(self.get_parameter("camera_fps").value))
        self._last_camera_push: float = 0.0
        self._last_debug_rx: float = 0.0
        self._camera_feed_enabled = bool(self.get_parameter("camera").value)
        self._use_perception_overlay = bool(self.get_parameter("perception_overlay").value)
        self._ball_pose_pos: np.ndarray | None = None
        self._ball_pose_wxyz: np.ndarray | None = None
        self._ball_radius_m: float = 0.03
        self._rendered_ball_radius_m: float = 0.03
        self._last_ball_rx: float = 0.0
        self._table_added = False
        self._status_text = "Waiting for /joint_states..."
        self._target_note = "Ready"

        self._build_scene_and_models()
        self.group_joints = list(self.scene.getJointGroupInfo(self._group).joint_names)
        self._all_joints = list(self.scene.getJointNames())
        self._joint_limits = self._extract_group_limits()
        self._target_group_q = np.zeros(len(self.group_joints), dtype=np.float64)
        self._target_tform = np.eye(4, dtype=np.float64, order="F")

        # Interactive IK solver (collisions checked separately so gizmo dragging stays smooth).
        ik_opts = simple_ik.SimpleIkOptions(
            group_name=self._group,
            max_iters=60,
            max_time=0.015,
            max_restarts=1,
            check_collisions=False,
        )
        self._ik = simple_ik.SimpleIk(self.scene, ik_opts)

        # ROS interfaces
        self.create_subscription(JointState, "/joint_states", self._joint_states_cb, 50)
        client_group = ReentrantCallbackGroup()
        self._jtc_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.get_parameter("trajectory_action").value,
            callback_group=client_group,
        )
        self._gripper_client = ActionClient(
            self,
            ParallelGripperCommand,
            self.get_parameter("gripper_action").value,
            callback_group=client_group,
        )

        # Viser server + viewers + controls
        self._setup_viser()

        # ROS 2 camera & perception subscribers (read-only visualization; camera USB owned by orbbec_camera_node).
        self._sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self._color_sub = self.create_subscription(
            Image, str(self.get_parameter("color_topic").value), self._color_image_cb, self._sensor_qos
        )
        self._debug_sub = None
        if self._camera_feed_enabled and self._use_perception_overlay:
            self._ensure_debug_sub(True)
        self.create_subscription(
            PoseStamped, str(self.get_parameter("ball_pose_topic").value), self._ball_pose_cb, 10
        )
        self.create_subscription(
            Marker, str(self.get_parameter("ball_marker_topic").value), self._ball_marker_cb, 10
        )

        # Periodic 20 Hz UI/robot sync timer
        self.create_timer(0.05, self._display_tick)

        browser_host = "127.0.0.1" if self._server.get_host() in ("0.0.0.0", "::") else self._server.get_host()
        url = f"http://{browser_host}:{self._server.get_port()}"
        self.get_logger().info(f"RoboPlan Viser UI ready at {url}")
        if not bool(self.get_parameter("windowless").value):
            if os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"):
                threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()
            else:
                self.get_logger().info(
                    "No GUI display detected (DISPLAY/WAYLAND_DISPLAY unset); skipping browser launch."
                )

    # ------------------------------------------------------------ scene setup

    def _build_scene_and_models(self):
        urdf_text = self.get_parameter("urdf").value
        if not urdf_text:
            raise RuntimeError("parameter 'urdf' is empty; launch roboplan_viser.launch.py or pass processed URDF")

        pkg_prefix = get_package_prefix("rebot_arm_rs_roboplan")
        pkg_share_parent = str(Path(get_package_share_directory("rebot_arm_rs_roboplan")).parent)

        tmp_path = None
        try:
            with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as handle:
                handle.write(urdf_text)
                tmp_path = handle.name

            description = core.loadUrdfSceneDescription(tmp_path, package_paths=[pkg_prefix])
            self.scene = core.Scene("rebot_arm_rs", description)
            self.scene.importJointLimitsFromConfig(
                core.loadJointLimitsConfig(self.get_parameter("joint_limits").value)
            )
            self.scene.importSrdf(Path(self.get_parameter("srdf").value).read_text())

            # Build Pinocchio models with mimic=True so nq == 7 matches Scene.getJointNames()
            # and gripper fingers move automatically with joint7.
            self._live_model, self._live_cmodel, self._live_vmodel = pin.buildModelsFromUrdf(
                tmp_path, package_dirs=[pkg_share_parent], mimic=True
            )
            self._ghost_model, self._ghost_cmodel, self._ghost_vmodel = pin.buildModelsFromUrdf(
                tmp_path, package_dirs=[pkg_share_parent], mimic=True
            )
        finally:
            if tmp_path and os.path.exists(tmp_path):
                os.unlink(tmp_path)

    def _extract_group_limits(self) -> dict[str, tuple[float, float]]:
        lo, hi = self.scene.getPositionLimitVectors()
        limits: dict[str, tuple[float, float]] = {}
        for name in self.group_joints:
            idx = self._all_joints.index(name)
            limits[name] = (float(lo[idx]), float(hi[idx]))
        return limits

    def _setup_viser(self):
        host = str(self.get_parameter("host").value)
        port = int(self.get_parameter("port").value)
        self._server = viser.ViserServer(host=host, port=port)

        self._server.scene.set_up_direction("+z")
        self._server.scene.add_grid(
            "/grid",
            width=2.0,
            height=2.0,
            plane="xy",
            cell_size=0.1,
            section_size=0.5,
            cell_color=(160, 160, 165),
            section_color=(100, 100, 110),
        )

        # Live robot visualizer (true URDF colors)
        self._live_viz = ViserVisualizer(self._live_model, self._live_cmodel, self._live_vmodel)
        self._live_viz.initViewer(viewer=self._server, open=False, loadModel=False)
        self._live_viz.loadViewerModel(
            rootNodeName="robot",
            collision_color=[0.95, 0.45, 0.15, 0.35],
            frame_axis_length=0.08,
            frame_axis_radius=0.004,
        )

        # Ghost / target / preview robot visualizer (translucent cyan)
        self._ghost_viz = ViserVisualizer(self._ghost_model, self._ghost_cmodel, self._ghost_vmodel)
        self._ghost_viz.initViewer(viewer=self._server, open=False, loadModel=False)
        self._ghost_viz.loadViewerModel(
            rootNodeName="ghost",
            visual_color=[0.15, 0.78, 1.0, 0.42],
            collision_color=[1.0, 0.2, 0.2, 0.45],
            frame_axis_length=0.08,
            frame_axis_radius=0.004,
        )

        q0 = np.zeros(len(self._all_joints), dtype=np.float64)
        self._live_viz.display(q0)
        self._ghost_viz.display(q0)

        with self._scene_lock:
            self._target_tform = np.asfortranarray(
                self.scene.forwardKinematics(q0, self._tip_frame), dtype=np.float64
            )
        init_pos, init_wxyz = se3_to_viser_wxyz(self._target_tform)

        # 6-DOF draggable gizmo on gripper_tcp
        self._gizmo = self._server.scene.add_transform_controls(
            "/target_tcp",
            scale=0.14,
            line_width=2.5,
            depth_test=False,
            position=init_pos,
            wxyz=init_wxyz,
        )
        self._gizmo.on_update(self._on_gizmo_update)

        # Visual table mesh (hidden until table obstacle checkbox is enabled)
        self._table_mesh = self._server.scene.add_box(
            "/table_obstacle",
            dimensions=(1.6, 1.6, 0.04),
            position=(0.0, 0.0, -0.025),
            color=(95, 100, 110),
            opacity=0.35,
            visible=False,
        )

        # Read-only 3D perception visualization (hidden until /perception/ball_pose arrives)
        self._ball_sphere = self._server.scene.add_icosphere(
            "/perception/ball",
            radius=self._rendered_ball_radius_m,
            color=(40, 145, 255),
            position=(0.0, 0.0, 0.0),
            opacity=0.72,
            visible=False,
        )
        self._ball_frame = self._server.scene.add_frame(
            "/perception/ball_pose",
            axes_length=0.075,
            axes_radius=0.003,
            visible=False,
        )

        self._build_gui()

    def _build_gui(self):
        gui = self._server.gui
        gui.configure_theme(control_width="medium", dark_mode=True)

        self._status_md = gui.add_markdown("**Status:** Waiting for `/joint_states`...")

        with gui.add_folder("Plan & Execute"):
            self._planner_dropdown = gui.add_dropdown(
                "Planner",
                options=[_PLANNER_JOINT, _PLANNER_CARTESIAN],
                initial_value=_PLANNER_JOINT,
            )
            self._vel_scale_slider = gui.add_slider(
                "Velocity scale",
                min=0.05,
                max=1.0,
                step=0.05,
                initial_value=float(self.get_parameter("velocity_scale").value),
            )
            self._acc_scale_slider = gui.add_slider(
                "Accel scale",
                min=0.05,
                max=1.0,
                step=0.05,
                initial_value=float(self.get_parameter("acceleration_scale").value),
            )
            self._shortcut_cb = gui.add_checkbox("Shortcut RRT path", initial_value=True)

            self._plan_btn = gui.add_button("Plan", color="blue")
            self._preview_btn = gui.add_button("Animate Preview", disabled=True)
            self._execute_btn = gui.add_button("Execute", color="green", disabled=True)
            self._stop_btn = gui.add_button("Stop / Cancel", color="red", disabled=True)
            self._sync_btn = gui.add_button("Sync Target to Live")
            self._home_btn = gui.add_button("Target: Home (0)")

        with gui.add_folder("Target Joints (rad)", expand_by_default=False):
            self._joint_sliders: dict[str, viser.GuiSliderHandle] = {}
            for name in self.group_joints:
                lo, hi = self._joint_limits[name]
                slider = gui.add_slider(name, min=round(lo, 3), max=round(hi, 3), step=0.01, initial_value=0.0)
                slider.on_update(self._make_slider_cb(name))
                self._joint_sliders[name] = slider

        with gui.add_folder(f"Gripper ({self._gripper_unit_label})"):
            gripper_step = max(0.01, round((self._gripper_max - self._gripper_min) / 20.0, 3))
            self._gripper_slider = gui.add_slider(
                "Position",
                min=self._gripper_min,
                max=self._gripper_max,
                step=gripper_step,
                initial_value=self._gripper_min,
            )
            self._gripper_move_btn = gui.add_button("Move Gripper")
            self._gripper_open_btn = gui.add_button(f"Open ({self._gripper_open:.1f})")
            self._gripper_close_btn = gui.add_button(f"Close ({self._gripper_closed:.1f})")

        with gui.add_folder("Camera & Perception (ROS 2)", expand_by_default=bool(self.get_parameter("camera").value)):
            self._camera_status_md = gui.add_markdown(
                f"Waiting for `{self.get_parameter('color_topic').value}`..."
                if bool(self.get_parameter("camera").value)
                else "Feed hidden (`camera:=false`)"
            )
            self._ball_status_md = gui.add_markdown("**Ball:** Not detected")
            self._camera_image = gui.add_image(
                np.zeros((2, 2, 3), dtype=np.uint8),
                label="RGB",
                format="jpeg",
                jpeg_quality=80,
                visible=False,
            )
            self._camera_enable_cb = gui.add_checkbox(
                "Show camera feed", initial_value=bool(self.get_parameter("camera").value)
            )
            self._perception_overlay_cb = gui.add_checkbox(
                "Show perception overlay", initial_value=bool(self.get_parameter("perception_overlay").value)
            )
            self._show_ball_3d_cb = gui.add_checkbox("Show 3D ball & pose", initial_value=True)

        with gui.add_folder("Display & Scene", expand_by_default=False):
            self._show_ghost_cb = gui.add_checkbox("Show ghost robot", initial_value=True)
            self._show_gizmo_cb = gui.add_checkbox("Show target gizmo", initial_value=True)
            self._show_coll_cb = gui.add_checkbox("Show collision meshes", initial_value=False)
            self._show_frames_cb = gui.add_checkbox("Show robot frames", initial_value=False)
            self._table_cb = gui.add_checkbox("Table obstacle (z < -5 mm)", initial_value=False)

        # Wire callbacks
        self._plan_btn.on_click(lambda _: threading.Thread(target=self._handle_plan, daemon=True).start())
        self._preview_btn.on_click(lambda _: self._start_preview())
        self._execute_btn.on_click(lambda _: threading.Thread(target=self._handle_execute, daemon=True).start())
        self._stop_btn.on_click(lambda _: self._handle_stop())
        self._sync_btn.on_click(lambda _: self._sync_target_to_live())
        self._home_btn.on_click(lambda _: self._set_target_joints(np.zeros(len(self.group_joints))))

        self._gripper_move_btn.on_click(
            lambda _: threading.Thread(
                target=self._send_gripper_goal, args=(float(self._gripper_slider.value),), daemon=True
            ).start()
        )
        self._gripper_open_btn.on_click(
            lambda _: threading.Thread(
                target=self._send_gripper_goal, args=(self._gripper_open,), daemon=True
            ).start()
        )
        self._gripper_close_btn.on_click(
            lambda _: threading.Thread(
                target=self._send_gripper_goal, args=(self._gripper_closed,), daemon=True
            ).start()
        )

        self._camera_enable_cb.on_update(lambda _: self._on_camera_toggle(bool(self._camera_enable_cb.value)))
        self._perception_overlay_cb.on_update(
            lambda _: self._on_overlay_toggle(bool(self._perception_overlay_cb.value))
        )
        self._show_ball_3d_cb.on_update(lambda _: self._refresh_ball_visuals())

        self._show_ghost_cb.on_update(lambda _: self._ghost_viz.displayVisuals(bool(self._show_ghost_cb.value)))
        self._show_gizmo_cb.on_update(lambda _: setattr(self._gizmo, "visible", bool(self._show_gizmo_cb.value)))
        self._show_coll_cb.on_update(lambda _: self._live_viz.displayCollisions(bool(self._show_coll_cb.value)))
        self._show_frames_cb.on_update(lambda _: self._live_viz.displayFrames(bool(self._show_frames_cb.value)))
        self._table_cb.on_update(lambda _: self._toggle_table(bool(self._table_cb.value)))

    # --------------------------------------------------------- joint state IO

    def _joint_states_cb(self, msg: JointState):
        now = time.monotonic()
        with self._state_lock:
            for name, pos in zip(msg.name, msg.position):
                if np.isfinite(pos):
                    self._latest[name] = float(pos)
            self._last_joint_state_time = now

    def _live_full_q(self) -> np.ndarray | None:
        timeout = float(self.get_parameter("joint_state_timeout").value)
        with self._state_lock:
            if self._last_joint_state_time == 0.0 or (time.monotonic() - self._last_joint_state_time) > timeout:
                return None
            q = np.empty(len(self._all_joints), dtype=np.float64)
            for i, name in enumerate(self._all_joints):
                val = self._latest.get(name)
                if val is None or not np.isfinite(val):
                    return None
                q[i] = val
            return q

    def _full_q_from_group(self, group_q: np.ndarray, gripper_override: float | None = None) -> np.ndarray:
        live = self._live_full_q()
        gripper_val = gripper_override
        if gripper_val is None:
            if live is not None:
                gripper_val = float(live[self._all_joints.index(self._gripper_joint)])
            else:
                gripper_val = 0.0
        q = np.empty(len(self._all_joints), dtype=np.float64)
        for i, name in enumerate(self._all_joints):
            if name in self.group_joints:
                q[i] = float(group_q[self.group_joints.index(name)])
            elif name == self._gripper_joint:
                q[i] = gripper_val
            else:
                q[i] = 0.0
        return q

    def _display_tick(self):
        self._refresh_ball_visuals()
        live_q = self._live_full_q()
        if live_q is None:
            self._status_text = "Waiting for fresh `/joint_states`..."
            self._refresh_status_markdown(None)
            return

        self._live_viz.display(live_q)

        if not self._synced_initial:
            self._synced_initial = True
            self._sync_target_to_live()
            self._status_text = "Connected. Drag the TCP gizmo or sliders, then click Plan."

        self._refresh_status_markdown(live_q)

    def _refresh_status_markdown(self, live_q: np.ndarray | None):
        if live_q is None:
            self._status_md.content = f"**Status:** {self._status_text}"
            return
        with self._scene_lock:
            tcp = self.scene.forwardKinematics(live_q, self._tip_frame)
        p = tcp[:3, 3]
        g_idx = self._all_joints.index(self._gripper_joint)
        self._status_md.content = (
            f"**Status:** {self._status_text}\n\n"
            f"**Target:** {self._target_note}\n\n"
            f"**Live TCP:** `({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m`  \n"
            f"**Gripper:** `{live_q[g_idx]:.2f}` ({self._gripper_unit_label})"
        )

    # ------------------------------------------------------- target controls

    def _clear_plan(self):
        self._preview_stop.set()
        with self._plan_lock:
            self._planned_traj = None
            self._planned_start_q = None
        self._preview_btn.disabled = True
        self._execute_btn.disabled = True
        try:
            self._server.scene.remove_by_name("/planned_path")
        except Exception:
            pass

    def _sync_target_to_live(self):
        live_q = self._live_full_q()
        if live_q is None:
            self._status_text = "Cannot sync: no fresh `/joint_states`."
            return
        group_q = np.array([live_q[self._all_joints.index(j)] for j in self.group_joints], dtype=np.float64)
        self._set_target_joints(group_q)
        self._status_text = "Target synced to live robot pose."

    def _set_target_joints(self, group_q: np.ndarray):
        self._clear_plan()
        self._target_group_q = np.asarray(group_q, dtype=np.float64).copy()
        full_q = self._full_q_from_group(self._target_group_q)
        with self._scene_lock:
            tform = np.asfortranarray(self.scene.forwardKinematics(full_q, self._tip_frame), dtype=np.float64)
            colliding = bool(self.scene.hasCollisions(full_q))
        self._target_tform = tform
        pos, wxyz = se3_to_viser_wxyz(tform)

        self._updating_ui = True
        try:
            for name, val in zip(self.group_joints, self._target_group_q):
                self._joint_sliders[name].value = float(val)
            self._gizmo.position = pos
            self._gizmo.wxyz = wxyz
        finally:
            self._updating_ui = False

        self._ghost_viz.display(full_q)
        self._target_note = "SELF-COLLISION at target!" if colliding else "Valid (collision-free)"

    def _make_slider_cb(self, joint_name: str):
        def _cb(_event):
            if self._updating_ui:
                return
            q = np.array([float(self._joint_sliders[j].value) for j in self.group_joints], dtype=np.float64)
            self._set_target_joints(q)
        return _cb

    def _on_gizmo_update(self, _event):
        if self._updating_ui:
            return
        self._clear_plan()
        tform = _wxyz_pos_to_se3(self._gizmo.wxyz, self._gizmo.position)
        self._target_tform = tform

        goal_cfg = core.CartesianConfiguration(self._base_frame, self._tip_frame, tform)
        start_cfg = core.JointConfiguration(self.group_joints, self._target_group_q.copy())
        sol_cfg = core.JointConfiguration(self.group_joints, self._target_group_q.copy())

        with self._scene_lock:
            seed_full = self._full_q_from_group(self._target_group_q)
            self.scene.setJointPositions(seed_full)
            solved = bool(self._ik.solveIk(goal_cfg, start_cfg, sol_cfg))
            if solved:
                sol_q = np.asarray(sol_cfg.positions, dtype=np.float64)
                full_q = self._full_q_from_group(sol_q)
                colliding = bool(self.scene.hasCollisions(full_q))
            else:
                sol_q = None
                full_q = None
                colliding = False

        if solved and sol_q is not None and full_q is not None:
            self._target_group_q = sol_q
            self._updating_ui = True
            try:
                for name, val in zip(self.group_joints, sol_q):
                    self._joint_sliders[name].value = float(val)
            finally:
                self._updating_ui = False
            self._ghost_viz.display(full_q)
            self._target_note = "IK ok — COLLISION at target!" if colliding else "IK ok (collision-free)"
        else:
            self._target_note = "IK unreachable (try moving gizmo closer)"

    def _toggle_table(self, enabled: bool):
        self._clear_plan()
        with self._scene_lock:
            if enabled and not self._table_added:
                tform = np.eye(4, dtype=np.float64, order="F")
                tform[:3, 3] = [0.0, 0.0, -0.025]
                self.scene.addBoxGeometry(
                    "table_obstacle",
                    self._base_frame,
                    core.Box(1.6, 1.6, 0.04),
                    tform,
                    np.array([0.4, 0.4, 0.45, 0.4], dtype=np.float64),
                )
                # base_link sits on the table surface; exempt it from table collision.
                try:
                    self.scene.setCollisions("table_obstacle", self._base_frame, False)
                except Exception as exc:
                    self.get_logger().warn(f"Could not exempt {self._base_frame} from table collision: {exc}")
                self._table_added = True
            elif not enabled and self._table_added:
                self.scene.removeGeometry("table_obstacle")
                self._table_added = False
        self._table_mesh.visible = enabled
        self._status_text = f"Table collision obstacle {'enabled' if enabled else 'disabled'}."

    # --------------------------------------------------------------- planning

    def _handle_plan(self):
        if self._executing:
            self._status_text = "Cannot plan while a trajectory is executing."
            return

        live_q = self._live_full_q()
        if live_q is None:
            self._status_text = "Cannot plan: no fresh `/joint_states`."
            return

        self._clear_plan()
        self._plan_btn.disabled = True
        self._status_text = "Planning..."

        start_group_q = np.array([live_q[self._all_joints.index(j)] for j in self.group_joints], dtype=np.float64)
        vel_scale = float(self._vel_scale_slider.value)
        acc_scale = float(self._acc_scale_slider.value)
        mode = str(self._planner_dropdown.value)

        try:
            with self._scene_lock:
                self.scene.setJointPositions(live_q)
                if mode == _PLANNER_JOINT:
                    traj = self._plan_joint_locked(start_group_q, self._target_group_q.copy(), vel_scale, acc_scale)
                else:
                    traj = self._plan_cartesian_locked(live_q, self._target_tform.copy(), vel_scale, acc_scale)

                if self._collides_locked(traj, live_q):
                    raise RuntimeError("planned trajectory collides (SRDF/obstacles); refusing to accept")

                # Render TCP polyline in Viser
                visualizeJointTrajectory(
                    self._ghost_viz,
                    self.scene,
                    traj,
                    [self._tip_frame],
                    color=(40, 220, 90),
                    name="/planned_path",
                )

            times = np.asarray(traj.times)
            duration = float(times[-1]) if times.size else 0.0
            with self._plan_lock:
                self._planned_traj = traj
                self._planned_start_q = start_group_q

            end_q = np.asarray(traj.positions)[-1]
            self._ghost_viz.display(self._full_q_from_group(end_q))
            self._preview_btn.disabled = False
            self._execute_btn.disabled = False
            self._status_text = (
                f"Plan ready ({mode.split()[0]}): {len(times)} pts, {duration:.2f} s "
                f"(vel={vel_scale:.2f}x). Preview or Execute."
            )
        except Exception as exc:
            self.get_logger().warn(f"Plan failed: {exc}")
            self._status_text = f"Plan failed: {exc}"
        finally:
            self._plan_btn.disabled = False

    def _plan_joint_locked(
        self, q_start: np.ndarray, q_goal: np.ndarray, vel_scale: float, acc_scale: float
    ) -> core.JointTrajectory:
        for name, val in zip(self.group_joints, q_goal):
            lo, hi = self._joint_limits[name]
            if not lo <= val <= hi:
                raise RuntimeError(f"{name}={val:.3f} outside [{lo:.3f}, {hi:.3f}]")

        goal_full = self._full_q_from_group(q_goal)
        if self.scene.hasCollisions(goal_full):
            raise RuntimeError("target configuration is in collision")

        if float(np.linalg.norm(q_goal - q_start)) < 1e-4:
            raise RuntimeError("target is already at the current joint configuration")

        options = rrt.RRTOptions(
            group_name=self._group,
            max_nodes=int(self.get_parameter("rrt_max_nodes").value),
            max_planning_time=float(self.get_parameter("max_planning_time").value),
            collision_check_step_size=0.02,
            rrt_connect=True,
        )
        path = rrt.RRT(self.scene, options).plan(
            core.JointConfiguration(self.group_joints, q_start),
            core.JointConfiguration(self.group_joints, q_goal),
        )
        if len(path.positions) < 2:
            raise RuntimeError("RRT-Connect found no collision-free path")

        if bool(self._shortcut_cb.value) and len(path.positions) > 2:
            sc_opts = core.PathShortcuttingOptions(group_name=self._group, max_step_size=0.02)
            path = core.PathShortcutter(self.scene, sc_opts).shortcut(path)

        parameterizer = toppra.PathParameterizerTOPPRA(self.scene, self._group)
        toppra_opts = toppra.TOPPRAOptions(dt=0.01, velocity_scale=vel_scale, acceleration_scale=acc_scale)
        return parameterizer.generate(path, toppra_opts)

    def _plan_cartesian_locked(
        self, live_full_q: np.ndarray, t_goal: np.ndarray, vel_scale: float, acc_scale: float
    ) -> core.JointTrajectory:
        t_start = np.asfortranarray(self.scene.forwardKinematics(live_full_q, self._tip_frame), dtype=np.float64)
        count = max(2, int(self.get_parameter("cartesian_waypoints").value))
        tforms = [
            np.asfortranarray(core.interpolatePose(t_start, t_goal, i / (count - 1)), dtype=np.float64)
            for i in range(count)
        ]
        path = core.CartesianPath([self._base_frame], [self._tip_frame], [tforms])
        options = cartesian_planning.CartesianPlannerOptions(
            group_name=self._group,
            velocity_scale=vel_scale,
            acceleration_scale=acc_scale,
        )
        trajectory = cartesian_planning.CartesianPathPlanner(self.scene, options).plan(
            path, core.JointConfiguration(self._all_joints, live_full_q)
        )
        positions = np.asarray(trajectory.positions)
        if positions.size == 0:
            raise RuntimeError("Cartesian planner returned an empty trajectory")
        t_end = self.scene.forwardKinematics(self._full_q_from_group(positions[-1]), self._tip_frame)
        pos_err = float(np.linalg.norm(t_end[:3, 3] - t_goal[:3, 3]))
        rot_err = _rot_angle_error(t_end[:3, :3], t_goal[:3, :3])
        tol = float(self.get_parameter("cartesian_pose_tolerance").value)
        if pos_err > tol or rot_err > 0.05:
            raise RuntimeError(f"Cartesian target not reached (pos err {pos_err:.3f} m, rot err {rot_err:.3f} rad)")
        return trajectory

    def _collides_locked(self, trajectory: core.JointTrajectory, live_full_q: np.ndarray) -> bool:
        gripper_val = float(live_full_q[self._all_joints.index(self._gripper_joint)])
        positions = np.asarray(trajectory.positions)
        for i in range(len(positions) - 1):
            q_a = self._full_q_from_group(positions[i], gripper_override=gripper_val)
            q_b = self._full_q_from_group(positions[i + 1], gripper_override=gripper_val)
            if core.hasCollisionsAlongPath(self.scene, q_a, q_b, 0.02):
                return True
        return False

    # ------------------------------------------------------- preview & execute

    def _start_preview(self):
        with self._plan_lock:
            traj = self._planned_traj
        if traj is None:
            return
        self._preview_stop.set()
        if self._preview_thread is not None and self._preview_thread.is_alive():
            self._preview_thread.join(timeout=0.5)
        self._preview_stop.clear()
        self._preview_thread = threading.Thread(target=self._run_preview, args=(traj,), daemon=True)
        self._preview_thread.start()

    def _run_preview(self, traj: core.JointTrajectory):
        positions = np.asarray(traj.positions)
        times = np.asarray(traj.times)
        if len(times) == 0:
            return
        self._ghost_viz.displayVisuals(True)
        t0 = time.monotonic()
        for i, t in enumerate(times):
            if self._preview_stop.is_set():
                return
            wait = (t0 + float(t)) - time.monotonic()
            if wait > 0:
                self._preview_stop.wait(timeout=wait)
                if self._preview_stop.is_set():
                    return
            self._ghost_viz.display(self._full_q_from_group(positions[i]))

    def _to_ros_trajectory(self, trajectory: core.JointTrajectory) -> JointTrajectoryMsg:
        msg = JointTrajectoryMsg()
        msg.joint_names = list(trajectory.joint_names)
        positions = np.asarray(trajectory.positions)
        velocities = np.asarray(trajectory.velocities)
        times = np.asarray(trajectory.times)
        for i, t in enumerate(times):
            pt = JointTrajectoryPoint()
            sec, frac = divmod(float(t), 1.0)
            pt.time_from_start.sec = int(sec)
            pt.time_from_start.nanosec = int(frac * 1e9)
            pt.positions = positions[i].tolist()
            pt.velocities = velocities[i].tolist()
            msg.points.append(pt)
        return msg

    def _handle_execute(self):
        with self._plan_lock:
            traj = self._planned_traj
            planned_start = self._planned_start_q
        if traj is None or planned_start is None:
            self._status_text = "No valid plan to execute."
            return
        if self._executing:
            return

        live_q = self._live_full_q()
        if live_q is None:
            self._status_text = "Refusing to execute: `/joint_states` is stale."
            return
        cur_group_q = np.array([live_q[self._all_joints.index(j)] for j in self.group_joints], dtype=np.float64)
        drift = float(np.max(np.abs(cur_group_q - planned_start)))
        drift_tol = float(self.get_parameter("start_drift_tolerance").value)
        if drift > drift_tol:
            self._status_text = f"Arm moved {drift:.3f} rad since planning (>{drift_tol} rad); please re-Plan."
            self._clear_plan()
            return

        self._preview_stop.set()
        self._executing = True
        self._plan_btn.disabled = True
        self._execute_btn.disabled = True
        self._stop_btn.disabled = False
        self._status_text = "Executing trajectory..."

        try:
            if not self._jtc_client.wait_for_server(timeout_sec=5.0):
                raise RuntimeError("trajectory controller action server unavailable")

            goal = FollowJointTrajectory.Goal()
            goal.trajectory = self._to_ros_trajectory(traj)
            send_future = self._jtc_client.send_goal_async(goal)
            while not send_future.done():
                time.sleep(0.02)
            handle = send_future.result()
            if handle is None or not handle.accepted:
                raise RuntimeError("trajectory controller rejected the goal")

            with self._plan_lock:
                self._active_jtc_handle = handle

            res_future = handle.get_result_async()
            while not res_future.done():
                time.sleep(0.02)
            wrapper = res_future.result()
            if wrapper.status == GoalStatus.STATUS_SUCCEEDED:
                self._status_text = "Execution succeeded."
            elif wrapper.status == GoalStatus.STATUS_CANCELED:
                self._status_text = "Execution canceled."
            else:
                self._status_text = f"Trajectory controller returned status {wrapper.status}."
        except Exception as exc:
            self.get_logger().warn(f"Execution failed: {exc}")
            self._status_text = f"Execution failed: {exc}"
        finally:
            with self._plan_lock:
                self._active_jtc_handle = None
            self._executing = False
            self._plan_btn.disabled = False
            self._stop_btn.disabled = True
            self._clear_plan()

    def _handle_stop(self):
        self._preview_stop.set()
        with self._plan_lock:
            handle = self._active_jtc_handle
        if handle is not None:
            handle.cancel_goal_async()
            self._status_text = "Cancel requested..."

    # --------------------------------------------------------------- gripper

    def _send_gripper_goal(self, position: float):
        position = float(np.clip(position, self._gripper_min, self._gripper_max))
        self._status_text = f"Moving gripper to {position:.2f}..."
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self._gripper_joint]
        goal.command.position = [position]
        velocity = float(self.get_parameter("gripper_velocity").value)
        if velocity > 0.0:
            goal.command.velocity = [velocity]

        if not self._gripper_client.wait_for_server(timeout_sec=5.0):
            self._status_text = "Gripper action server unavailable."
            return
        send_future = self._gripper_client.send_goal_async(goal)
        deadline = time.monotonic() + 20.0
        while not send_future.done() and time.monotonic() < deadline:
            time.sleep(0.03)
        if not send_future.done():
            self._status_text = "Gripper goal timed out waiting for acceptance."
            return
        handle = send_future.result()
        if not handle.accepted:
            self._status_text = "Gripper controller rejected the goal."
            return
        res_future = handle.get_result_async()
        while not res_future.done() and time.monotonic() < deadline:
            time.sleep(0.03)
        if not res_future.done():
            handle.cancel_goal_async()
            self._status_text = "Gripper motion timed out."
            return
        wrapper = res_future.result()
        outcome = wrapper.result
        if wrapper.status == GoalStatus.STATUS_SUCCEEDED and outcome.reached_goal:
            self._status_text = f"Gripper reached {position:.2f}."
        else:
            self._status_text = f"Gripper finished (status={wrapper.status}, stalled={outcome.stalled})."

    # ---------------------------------------------- ROS 2 camera & perception

    def _ensure_debug_sub(self, subscribe: bool) -> None:
        if subscribe and self._debug_sub is None:
            self._debug_sub = self.create_subscription(
                Image,
                str(self.get_parameter("debug_image_topic").value),
                self._debug_image_cb,
                self._sensor_qos,
            )
        elif not subscribe and self._debug_sub is not None:
            self.destroy_subscription(self._debug_sub)
            self._debug_sub = None
            self._last_debug_rx = 0.0

    def _on_camera_toggle(self, enabled: bool):
        self._camera_feed_enabled = enabled
        self._ensure_debug_sub(enabled and self._use_perception_overlay)
        if not enabled:
            self._camera_image.visible = False
            self._camera_status_md.content = "Feed paused"
        else:
            self._camera_status_md.content = f"Waiting for `{self.get_parameter('color_topic').value}`..."

    def _on_overlay_toggle(self, enabled: bool):
        self._use_perception_overlay = enabled
        self._ensure_debug_sub(self._camera_feed_enabled and enabled)

    @staticmethod
    def _decode_ros_rgb(msg: Image) -> np.ndarray | None:
        enc = msg.encoding.strip().lower()
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        if enc == "rgb8":
            return raw.reshape((msg.height, msg.width, 3))
        if enc == "bgr8":
            return raw.reshape((msg.height, msg.width, 3))[:, :, ::-1].copy()
        if enc == "rgba8":
            return raw.reshape((msg.height, msg.width, 4))[:, :, :3]
        if enc == "bgra8":
            return raw.reshape((msg.height, msg.width, 4))[:, :, 2::-1].copy()
        return None

    def _push_camera_image(self, msg: Image, source_label: str) -> None:
        now = time.monotonic()
        if (now - self._last_camera_push) < self._camera_min_period:
            return
        rgb = self._decode_ros_rgb(msg)
        if rgb is None:
            return
        self._camera_image.image = rgb
        if not self._camera_image.visible:
            self._camera_image.visible = True
        self._camera_status_md.content = f"Streaming `{msg.width}x{msg.height}` ({source_label})"
        self._last_camera_push = now

    def _color_image_cb(self, msg: Image) -> None:
        if not self._camera_feed_enabled:
            return
        # Prefer /perception/debug_image when overlay is enabled and recently active.
        if self._use_perception_overlay and (time.monotonic() - self._last_debug_rx) < 0.75:
            return
        self._push_camera_image(msg, "raw RGB")

    def _debug_image_cb(self, msg: Image) -> None:
        self._last_debug_rx = time.monotonic()
        if not self._camera_feed_enabled or not self._use_perception_overlay:
            return
        self._push_camera_image(msg, "perception overlay")

    def _ball_pose_cb(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        with self._perception_lock:
            self._ball_pose_pos = np.array([p.x, p.y, p.z], dtype=np.float64)
            self._ball_pose_wxyz = np.array([q.w, q.x, q.y, q.z], dtype=np.float64)
            self._last_ball_rx = time.monotonic()

    def _ball_marker_cb(self, msg: Marker) -> None:
        with self._perception_lock:
            if msg.action == Marker.DELETE:
                self._last_ball_rx = 0.0
                return
            if msg.scale.x > 0.0:
                self._ball_radius_m = 0.5 * float(msg.scale.x)

    def _refresh_ball_visuals(self) -> None:
        timeout = float(self.get_parameter("ball_timeout").value)
        with self._perception_lock:
            fresh = self._last_ball_rx > 0.0 and (time.monotonic() - self._last_ball_rx) <= timeout
            pos = self._ball_pose_pos.copy() if (fresh and self._ball_pose_pos is not None) else None
            wxyz = self._ball_pose_wxyz.copy() if (fresh and self._ball_pose_wxyz is not None) else None
            radius = float(self._ball_radius_m)

        show = bool(self._show_ball_3d_cb.value) and pos is not None and wxyz is not None
        if show and pos is not None and wxyz is not None:
            if abs(radius - self._rendered_ball_radius_m) > 0.002:
                self._rendered_ball_radius_m = radius
                self._ball_sphere = self._server.scene.add_icosphere(
                    "/perception/ball",
                    radius=radius,
                    color=(40, 145, 255),
                    position=pos,
                    opacity=0.72,
                    visible=True,
                )
            else:
                self._ball_sphere.position = pos
                self._ball_sphere.visible = True
            self._ball_frame.position = pos
            self._ball_frame.wxyz = wxyz
            self._ball_frame.visible = True
            self._ball_status_md.content = (
                f"**Ball (`base_link`):** `({pos[0]:+.3f}, {pos[1]:+.3f}, {pos[2]:+.3f}) m`  \n"
                f"**Est. diameter:** `{2000.0 * radius:.1f} mm`"
            )
        else:
            self._ball_sphere.visible = False
            self._ball_frame.visible = False
            self._ball_status_md.content = "**Ball:** Not detected"


def main():
    rclpy.init()
    node = RoboplanViserNode()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node._preview_stop.set()
        node._server.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
