# `rebot_arm_rs_roboplan`

ROS 2 Jazzy package providing the robot description (`rebot_arm_rs.urdf.xacro`), `ros2_control` bringup (PickNik RobStride hardware, mock hardware, or MuJoCo 4), Pinocchio/RoboPlan motion planning (RViz + interactive Viser web UI), and single-pose markerless Orbbec Gemini 335 camera extrinsics calibration for the Seeed reBot Arm B601-RS.

Run all commands through the workspace pixi environment from the repo root.

## Package Layout

```
rebot_arm_rs_roboplan/
├── action/
│   └── PlanAndExecute.action          # Joint-space or Cartesian gripper_tcp planning action
├── config/
│   ├── camera_extrinsics.yaml         # Default saved base_link -> gemini_color_optical_frame transform
│   ├── controllers.yaml               # 100 Hz controller_manager, JTC, gripper, KDL gravity comp
│   ├── rebot_arm_rs.srdf              # arm group (joint1..joint6) & self-collision matrix
│   ├── relax_safe_poses.yaml          # Guarded HOME torque-off pose (+/-0.08 rad, 0.3 s stillness)
│   ├── roboplan.rviz                  # RViz configuration
│   └── roboplan_joint_limits.yaml     # Conservative TOPP-RA velocity/acceleration limits
├── launch/
│   ├── robot.launch.py                # ros2_control bringup (real / mock / mujoco)
│   ├── roboplan.launch.py             # planner_node + RViz
│   └── roboplan_viser.launch.py       # Interactive Viser control UI + optional Orbbec RGB
├── rebot_arm_rs_roboplan/
│   ├── planner_node.py                # RRT-Connect / OInK Cartesian / TOPP-RA ROS action & gripper service
│   ├── viser_node.py                  # Browser 3D control UI (http://127.0.0.1:8080)
│   ├── calibrate_camera.py            # Standalone Viser extrinsics calibrator (http://127.0.0.1:8081)
│   ├── extrinsics_calibration.py      # Single-pose RANSAC table strip + 3-stage Cauchy ICP + RGB overlay
│   └── orbbec_rgbd.py                 # pyorbbecsdk2 aligned RGB-D capture & temporal median depth helper
├── test/
│   └── test_extrinsics_calibration.py # Offline synthetic depth-camera calibration pytest suite
└── urdf/
    └── rebot_arm_rs.urdf.xacro        # Arm + official parallel gripper (joint7 in motor rad) + gripper_tcp
```

Visual and collision STL meshes are installed at build time from `external_packages/rebot_arm_rs_ros2/rebot_arm_rs_description`.

## Launch Files

### `robot.launch.py`
Starts `robot_state_publisher`, `ros2_control_node`, `joint_state_broadcaster`, `rebot_arm_rs_trajectory_controller`, `rebot_arm_rs_gripper_controller`, and (in `real` mode) `gravity_compensation_controller`.

| Argument | Default | Description |
|---|---|---|
| `use_mock_hardware` | `false` | Use `mock_components/GenericSystem` (no CAN). |
| `use_mujoco` | `false` | Use `mujoco_ros2_control/MujocoSystemInterface` with `/clock` + `use_sim_time`. |
| `headless` | `false` | Hide the MuJoCo Simulate viewer (`use_mujoco:=true`). |
| `initial_keyframe` | `default` | Initial MJCF keyframe (`default` or `contact_smoke`). |
| `can_interface` | `can0` | SocketCAN device (`real` mode only). |
| `torque_enable` | `true` | `false` launches readable-but-limp inspection mode (`pixi run inspect`). |
| `activate_trajectory_controller` | `false` | `true` activates JTC + gripper controller on startup; `false` spawns them inactive. |

### `roboplan_viser.launch.py` (`pixi run roboplan-viser`)
Starts the browser UI at `http://127.0.0.1:8080` with a 6-DOF `gripper_tcp` gizmo, joint sliders, Plan → Preview → Execute workflow, gripper controls, optional table obstacle, and live Orbbec RGB preview.

- `mock:=true` (default): starts `robot.launch.py` in mock mode.
- `sim:=true`: starts `rebot_arm_rs_sim/launch/sim.launch.py` (`headless:=true` supported; Orbbec camera defaults off).
- `mock:=false`: connects to an already running `pixi run real activate_trajectory_controller:=true`.
- Extra args: `host`, `port`, `windowless`, `camera` (`auto`/`true`/`false`), `camera_fps`, `velocity_scale`, `acceleration_scale`.

### `roboplan.launch.py` (`pixi run roboplan`)
Starts `planner_node` + RViz (`mock:=true` default, `sim:=true` for MuJoCo 4, `mock:=false` for real hardware).

- Action: `/plan_and_execute` (`rebot_arm_rs_roboplan/action/PlanAndExecute`) — accepts either `joint_positions` (6 arm joints in rad) or `target_pose` (`PoseStamped` for `gripper_tcp`).
- Service: `/gripper` (`std_srvs/srv/SetBool`) — `true` closes (`0.0 rad`), `false` opens (`5.0 rad`).

## Camera Extrinsics Calibration (`calibrate_camera`)

Standalone Viser tool for calibrating a tripod-mounted **Orbbec Gemini 335** (`base_link` → `gemini_color_optical_frame`) with **no fiducial markers** and **zero arm movement**.

```bash
pixi run calibrate-camera
# Optional flags:
pixi run calibrate-camera --port 8081 --yaml src/rebot_arm_rs_roboplan/config/camera_extrinsics.yaml --windowless --no-ros --fps 8
```

### Workflow
1. Ensure `roboplan-viser` is stopped (only one process may open the Orbbec USB device).
2. Point the tripod-mounted camera at the stationary arm (3/4 or side view; avoid looking straight along the arm's X-axis). The app tracks live `/joint_states` when available and falls back to offline `HOME` (`[0]*7`) otherwise, so 48 V can remain off.
3. In the Viser sidebar (`http://127.0.0.1:8081`):
   - Click **Load Pose from File** (to start from `config/camera_extrinsics.yaml`) or pick a **Preset Viewpoint** and drag the **6-DOF Gizmo** / XYZ-RPY sliders until the live colored point cloud roughly overlaps the URDF mesh.
   - Click **Refine (ICP)** to capture a 15-frame median depth snapshot, strip the tabletop plane via RANSAC, and run 3-stage coarse-to-fine Cauchy ICP (`p2p` → `hybrid` → front-face `p2l`).
   - Verify alignment in 3D and via the **Show 2D URDF Outline** overlay on the RGB preview; use **Undo / Revert to Warm Start** or fine-nudge sliders if needed.
   - Click **Save & Publish TF** to write `config/camera_extrinsics.yaml` and publish `/tf_static` (`base_link` → `gemini_color_optical_frame`).

### Saved YAML Format
`config/camera_extrinsics.yaml` stores `parent_frame`, `child_frame`, `timestamp_utc`, `translation_xyz`, `quaternion_xyzw`, `matrix_4x4`, active color `intrinsics`, and calibration `metrics` (`median_err_mm`, `rms_err_mm`, `inlier_ratio`, `inlier_count`, `condition_number`, `warnings`).

## Tests

```bash
pixi run build
pixi run test-calibration
```

`test_extrinsics_calibration.py` runs offline against synthetic pinhole Z-buffer depth renders of the real `rebot_arm_rs` URDF meshes (with table, wall, nearby clutter, Gaussian depth noise, and outliers) to verify table stripping, ICP convergence across 5 tripod viewpoints, conditioning warnings, RGB silhouette overlay, and YAML round-trip.

## License

MIT (`package.xml`). Robot visual/collision meshes installed from `external_packages/rebot_arm_rs_ros2` retain their upstream `CERN-OHL-W-2.0` license.
