# reBot Arm B601-RS

Pixi workspace (ROS 2 Jazzy via RoboStack) for the Seeed reBot Arm B601-RS: RobStride RS-06 on
J1–J3 and RS-00 on J4–J6, the official parallel gripper on motor 7 (RS-00), CAN via a PCAN-USB
adapter on `can0`. RoboPlan plans for `gripper_tcp`.

The arm runs on PickNik's open-source C++ `ros2_control` stack
([`robstride_hardware_interface`](https://github.com/PickNikRobotics/robstride_hardware_interface),
[`RobstrideSDK`](https://github.com/PickNikRobotics/RobstrideSDK),
`kdl_gravity_compensation_controller`), with [RoboPlan](https://github.com/open-planning/roboplan)
(Pinocchio motion planning, interactive Viser web UI, and RViz) on top.

## Setup

```bash
git clone --recurse-submodules git@github.com:bgill92/reBot_arm_B601-RS.git
cd reBot_arm_B601-RS
pixi install   # first run builds the RobStride driver stack from submodules (a few minutes)
```

Requires Linux x86-64 with glibc ≥ 2.39 (Ubuntu 24.04) and [pixi](https://pixi.sh). In an existing
clone without submodules: `git submodule update --init`.

## Layout

```
├── pixi.toml                # environment + tasks
├── AGENTS.md                # rules for coding agents (environment, dependencies, hardware safety)
├── UPSTREAM_BUGS.md         # third-party bugs worked around here, to fix upstream
├── docs/
│   └── picknik_driver_evaluation.md # historical PickNik vs xiayip evaluation & commissioning record
├── external_packages/       # git submodules & vendored upstream packages, never edited
│   ├── robstride_sdk/           # PickNik RobStride CAN SDK (pixi-build-ros, Apache-2.0)
│   ├── robstride_interfaces/    # RobStride ROS 2 msgs/srvs (pixi-build-ros, Apache-2.0)
│   ├── robstride_hardware_interface/ # PickNik ros2_control driver (pixi-build-ros, Apache-2.0)
│   ├── kdl_gravity_compensation_controller/ # vendored verbatim from moveit_pro_rebot_ws (BSD-3-Clause)
│   ├── mujoco_vendor/           # pal-robotics/mujoco_vendor v0.1.3 -> MuJoCo 4.2.0 (Apache-2.0)
│   ├── mujoco_ros2_control/     # ros-controls/mujoco_ros2_control system interface (Apache-2.0)
│   ├── rebot_arm_rs_ros2/       # unbuilt mesh-only submodule (visual/collision STLs + CERN-OHL-W-2.0)
│   └── overrides/               # pixi-build wrappers that patch upstream packaging bugs
└── src/
    ├── rebot_arm_rs_perception/ # see src/rebot_arm_rs_perception/README.md
    │   ├── config/              # Classical blue-ball HSV, ROI, and sphere-fit parameters
    │   ├── launch/              # Dedicated Orbbec RGB-D camera + perception stack bringup
    │   ├── rebot_arm_rs_perception/ # Orbbec RGB-D helper/node and blue-ball 3D perception node
    │   └── test/                # Offline synthetic RGB-D perception & IK tests
    ├── rebot_arm_rs_roboplan/   # see src/rebot_arm_rs_roboplan/README.md
    │   ├── urdf/                # Robot and gripper URDF description
    │   ├── config/              # SRDF, joint limits, ROS 2 controllers, safe poses, extrinsics, RViz
    │   ├── launch/
    │   │   ├── robot.launch.py          # ros2_control robot bringup
    │   │   ├── roboplan.launch.py       # RoboPlan planner and RViz
    │   │   └── roboplan_viser.launch.py # Interactive Viser web control UI
    │   ├── action/              # Motion planning action definition
    │   ├── rebot_arm_rs_roboplan/       # Planner, Viser UI, and camera calibration nodes/modules
    │   └── test/                # Camera extrinsics calibration tests
    └── rebot_arm_rs_sim/        # see src/rebot_arm_rs_sim/README.md
        ├── launch/sim.launch.py # MuJoCo simulation bringup
        ├── scripts/             # MJCF model generator and sim reset utility
        └── test/                # MuJoCo model and contact tests
```

`overrides/` holds one `pixi.toml` per patched package: it builds the untouched submodule source
with a packaging fix. Each workaround is listed in `UPSTREAM_BUGS.md`; delete it once the fix lands
upstream and the submodule is bumped.

## Tasks

| Task | What it does |
|---|---|
| `pixi run can-up` | Brings up `can0` at 1 Mbit/s. Needs sudo: run it in your own terminal. |
| `pixi run can-down` | Brings down `can0`. Needs sudo: run it in your own terminal (cut 48 V and stop `real`/`inspect` first). |
| `pixi run scan` | Lists the RobStride motors on `can0` (IDs 1–7). |
| `pixi run gateway` | Backend for MotorBridge Studio (web UI). Holds the bus while running. |
| `pixi run build` | colcon-builds `src/` (and installs meshes from `external_packages/rebot_arm_rs_ros2`). Run automatically by the tasks below. |
| `pixi run mock` | Mock hardware (100 Hz, `joint7` motor radians), no visualizer. Nothing touches CAN. |
| `pixi run sim` | MuJoCo 4.2.0 physics simulation + `ros2_control` (`headless:=true` to hide viewer, `initial_keyframe:=contact_smoke`). Nothing touches CAN. |
| `pixi run sim-studio` | Opens the generated reBot MJCF in MuJoCo 4's Filament-based **MuJoCo Studio** viewer. |
| `pixi run sim-reset` | Controller-safe MuJoCo keyframe reset (`pixi run sim-reset default` or `pixi run sim-reset contact_smoke`). |
| `pixi run test-sim` | Runs MuJoCo 4.2.0 model contract, jaw contact transmission, and URDF safety tests. |
| `pixi run inspect` | Real arm readable-but-limp inspection (`torque_enable:=false`, safe to move by hand). Owns `can0`. |
| `pixi run real` | Real arm + KDL gravity comp. **Enables torque on launch** (holds on deactivate; pass `activate_trajectory_controller:=true` for trajectories). Safe stop = cut 48 V. |
| `pixi run relax` | Calls `/robstride_hardware_interface/relax`: guarded torque-off when all 7 joints sit stationary at `HOME` (±0.08 rad). |
| `pixi run engage` | Calls `/robstride_hardware_interface/engage`: bounds-checked measured-pose engage (restores configured `kp`/`kd`). |
| `pixi run state` | One-shot snapshot of `/robstride_hardware_interface/robstride_state` (`enabled`, `run_state`, `fault_bits`, `comm_state`). |
| `pixi run home` | Moves all arm joints to 0 (the rest pose) over 8 s, straight in joint space, no collision check. |
| `pixi run roboplan` | RoboPlan planner + RViz (`mock:=true` default, `sim:=true` for MuJoCo 4, `mock:=false` for real arm). |
| `pixi run roboplan-viser` | Interactive Viser web control UI (`http://127.0.0.1:8080`, auto-opens browser; `sim:=true` for MuJoCo 4, `mock:=false` for real arm, `windowless:=true` to disable browser launch, `camera:=false` / `perception:=false` to disable camera/perception launch). |
| `pixi run perception` | Dedicated Orbbec Gemini 335 ROS 2 RGB-D camera node + classical blue-ball 3D perception node (`/perception/ball_pose`, `/perception/ball_marker`, `/perception/debug_image`, `/tf_static`; pass `rviz:=true` to open RViz). |
| `pixi run test-perception` | Offline synthetic RGB-D pytest suite for blue-ball 3D center accuracy and Pinocchio IK reachability. |
| `pixi run calibrate-camera` | Standalone Viser extrinsics calibrator (`http://127.0.0.1:8081`) for a tripod-mounted Orbbec Gemini 335: single-pose warm-start + ICP (`base_link` → `gemini_color_optical_frame`), zero arm motion. |
| `pixi run test-calibration` | Offline synthetic depth-camera pytest suite for the camera extrinsics calibration solver. |

Only one program may use `can0` at a time: `real`, `inspect`, `scan` and `gateway` exclude each other.

## Motion planning (RoboPlan)

`src/rebot_arm_rs_roboplan` uses [roboplan](https://github.com/open-planning/roboplan)
(Pinocchio-based classical planning: RRT, Cartesian paths via OInK, TOPP-RA timing) for motion
planning, paired with an interactive Viser web UI and an RViz + ROS 2 action/service interface.

The planner builds a roboplan `Scene` from `urdf/rebot_arm_rs.urdf.xacro` and
`config/rebot_arm_rs.srdf`, subscribes to `/joint_states`, and executes through the `ros2_control`
stack:

- arm goals (`joint1`–`joint6`, the SRDF `arm` group) → `/rebot_arm_rs_trajectory_controller/follow_joint_trajectory`
- gripper open/close → `/rebot_arm_rs_gripper_controller/gripper_cmd` (`ParallelGripperCommand` on
  `joint7` in raw motor radians: `0.0` = closed, `5.0 rad` = conservative open). `joint7` rides its
  own controller, **not** the arm trajectory: the JTC only commands `joint1`–`joint6` and the
  gripper controller owns `joint7`'s command interface.

TOPP-RA limits live in `config/roboplan_joint_limits.yaml` and are conservative placeholders —
re-derive them from the motor manuals and per-unit testing before pushing speed on real hardware.
Planning checks collisions against the SRDF pairs and the whole timed trajectory is re-checked
before execution; infeasible goals (out of limits, self-collision, unreachable Cartesian target)
fail cleanly without sending anything to the arm.

Note on execution monitoring: a RoboPlan run performs pre-planned collision checking plus JTC
position tracking; there is no runtime obstacle or path-error monitoring beyond the JTC's own
constraints.

### Mock usage

**Interactive Viser web UI** (drag `gripper_tcp` gizmo or joint sliders → **Plan** → **Animate Preview** → **Execute**, plus gripper controls, velocity scaling, and live Orbbec RGB camera feed via `pyorbbecsdk2`):

```bash
pixi run roboplan-viser                    # opens browser UI at http://127.0.0.1:8080
pixi run roboplan-viser windowless:=true   # serve UI without launching a browser window
pixi run roboplan-viser camera:=false      # disable Orbbec camera stream
```

If an Orbbec camera fails to open on Linux with a permission/`No device found` error, install
its udev rules once (needs `sudo`, run in your own terminal):

```bash
pixi run python -c "import os, subprocess, pyorbbecsdk; subprocess.run(['sudo', 'python3', os.path.join(os.path.dirname(pyorbbecsdk.__file__), 'shared', 'setup_env.py')], check=True)"
```

**CLI + RViz:**

```bash
pixi run roboplan            # mock hardware + planner + RViz

# joint-space goal (arm group, rad):
ros2 action send_goal /plan_and_execute rebot_arm_rs_roboplan/action/PlanAndExecute \
  "{joint_positions: [0.3, 0.2, 0.5, 0.3, 0.1, 0.0]}"

# Cartesian goal (gripper_tcp pose in base_link):
ros2 action send_goal /plan_and_execute rebot_arm_rs_roboplan/action/PlanAndExecute \
  "{target_pose: {header: {frame_id: base_link}, pose: {position: {x: 0.22, y: -0.05, z: 0.54}, \
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}"

# gripper (true = close [0.0 rad], false = open [5.0 rad]):
ros2 service call /gripper std_srvs/srv/SetBool "{data: true}"
```

### Camera extrinsics calibration (Orbbec Gemini 335)

To calibrate a tripod-mounted **Orbbec Gemini 335** to `base_link` without fiducial markers or moving the arm, stop `roboplan-viser` (only one process may open the Orbbec USB device) and run:

```bash
pixi run calibrate-camera                    # opens Viser UI at http://127.0.0.1:8081
pixi run test-calibration                    # offline synthetic depth-camera pytest suite
```

The tool streams the live aligned RGB-D point cloud alongside the `rebot_arm_rs` URDF mesh (using live `/joint_states` when available, or falling back to offline `HOME` `[0]*7` so 48 V can stay off). Use **Load Pose from File** or a viewpoint preset, drag the 6-DOF gizmo (~5 s) to roughly overlap the arm, click **Refine (ICP)** (15-frame temporal median depth + RANSAC table removal + 3-stage Cauchy ICP), inspect both the 3D fit and the **2D URDF Outline** on the RGB preview, and click **Save & Publish TF** to write `src/rebot_arm_rs_roboplan/config/camera_extrinsics.yaml` and broadcast `/tf_static` (`base_link` → `gemini_color_optical_frame`). See [src/rebot_arm_rs_roboplan/README.md](src/rebot_arm_rs_roboplan/README.md) for CLI options and YAML format.

### MuJoCo 4 simulation

`src/rebot_arm_rs_sim` builds a MuJoCo **4.2.0** MJCF model (`mujoco/scene.xml`) directly from
`rebot_arm_rs.urdf.xacro` (adapted from PickNik's BSD-3-Clause `rebot_b601_rs_sim` pipeline, with
inverse jaw equality `joint7 = 125 * gripper_joint{1,2}` and the isolated `contact_smoke` PLA-pad
fixture) and drives it via `ros-controls/mujoco_ros2_control` + `pal-robotics/mujoco_vendor` 0.1.3.

```bash
pixi run roboplan-viser sim:=true                 # Viser UI + MuJoCo 4 Simulate window (Orbbec camera off by default)
pixi run roboplan-viser sim:=true headless:=true  # Viser UI + headless MuJoCo 4 physics
pixi run roboplan sim:=true                       # RoboPlan CLI + RViz + MuJoCo 4 Simulate window
pixi run sim                                      # Standalone MuJoCo 4 + ros2_control (no planner UI)
pixi run sim-reset contact_smoke                  # Controller-safe reset to raised pose with 50 mm jaw contact block
pixi run sim-reset default                        # Controller-safe reset back to zeroed HOME
pixi run sim-studio                               # Inspect scene.xml in MuJoCo 4's Filament-based MuJoCo Studio
pixi run test-sim                                 # Run MuJoCo 4.2.0 model contract & contact transmission tests
```

### Real hardware (you run these, not an agent)

Follow "Testing on the real arm" up to step 4 (`pixi run real activate_trajectory_controller:=true`),
then, in a second terminal: `pixi run roboplan-viser mock:=false` (or `pixi run roboplan mock:=false`)
and send **one small move first**. Abort = cut the 48 V: with `hold_torque_on_deactivate: true` and
`motor_can_timeout_ms: 0`, Ctrl-C alone leaves engaged motors holding.

### Why not drop ros2_control for a vendor SDK

Researched and rejected for now. There is no official vendor arm SDK: RobStride's
`robstride-dynamics` (PyPI, MIT) is motor-level Python only, and the Seeed-endorsed no-ROS stack
(MotorBridge + `reBotArm_control_py` Pinocchio kinematics, no license file + `LAN-GER/rebot_control`,
MIT, no software joint limits) would mean re-writing trajectory generation, joint-limit/workspace
enforcement, enable confirmation (RobStride enables are unacked), fault clearing and gripper
calibration, and losing mock hardware and the driver's pre-enable safety checks. Revisit only if
leaving ROS becomes a hard requirement.

Note: `roboplan-python` is pinned to `0.8.0` because pre-1.0 API churn is expected; bump the pin
deliberately after reading the roboplan changelog.

## Testing on the real arm

**Before you start:** the arm resting in its HOME pose, gripper fingers closed (`~0.0 rad`), 48 V
off, PCAN adapter plugged in, its termination slider on **120R**, and nothing else using `can0`
(no `gateway`, MotorBridge Studio or `scan` running). Keep a hand near the 48 V switch.

### 1. Bring up CAN (your own terminal, needs sudo)

```bash
pixi run can-up
```

It should print `can0 UP`. Re-run it after any USB replug or laptop sleep; a launch that fails with
`Network is down` means this step is needed.

### 2. Power on and check the motors

Switch the 48 V on, then:

```bash
pixi run scan
```

All 7 motors should be listed, IDs 1–7. Make sure `scan` has exited before continuing.

### 3. Limp inspection (optional) or start in HOLD (terminal 1)

To inspect live joint telemetry with motors **unpowered** (safe to move by hand):

```bash
pixi run inspect
```

Check `pixi run state` (confirm `comm_state: 0`, all 7 IDs present, `enabled: false`, `fault_bits: 0`).
From limp inspect mode you can engage torque at the measured pose via `pixi run engage` and relax
back to limp at `HOME` via `pixi run relax`.

Or start directly in HOLD (enables all 7 motors + KDL gravity compensation; trajectory/gripper
controllers spawn inactive):

```bash
pixi run real
```

`RobstrideHardware` checks measured angles against URDF joint limits before engaging (tolerance
~0.00038 rad). The arm should hold calmly with little or no lift.

### 4. Allow trajectories (terminal 1)

Stop `inspect`/`real` (if engaged, relax at `HOME` first or Ctrl-C — engaged motors keep holding),
then:

```bash
pixi run real activate_trajectory_controller:=true
```

### 5. Plan with RoboPlan (terminal 2)

```bash
pixi run roboplan-viser mock:=false
```

This opens the Viser web UI at `http://127.0.0.1:8080`. The interactive 6-DOF gizmo sits on
`gripper_tcp` (between the fingers). Drag it a little (or adjust **Target Joints**), click
**Plan**, check **Animate Preview**, then **Execute**. Keep velocity and acceleration scaling low
(the default is 0.2).

To drive the arm via ROS 2 actions/services with RViz instead, run `pixi run roboplan mock:=false`
and send goals to `/plan_and_execute` (see [Motion planning (RoboPlan)](#motion-planning-roboplan)).

### Gripper (optional)

In the Viser UI's **Gripper (0=closed, 5.0 rad=open)** folder, click **Open (5.0)** or
**Close (0.0)**, or drag the **Position** slider and click **Move Gripper** (`joint7` raw motor
radians; see [Gripper calibration](#gripper-calibration)).

From the CLI instead (with `roboplan` running, use `/gripper`; or call the controller action
directly):

```bash
pixi run bash -c "source install/setup.bash && ros2 action send_goal /rebot_arm_rs_gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand '{command: {name: [joint7], position: [2.0]}}'"
```

### 6. Put the arm down

1. Move arm to rest (`HOME`) and close the gripper (`joint7 = 0.0`): in the Viser UI click
   **Target: Home (0)** → **Plan** → **Execute**, then **Close (0.0)**. Or, from a pose where
   folding straight back can't hit anything:
   ```bash
   pixi run home
   ```
2. Check all 7 joints sit within ±0.08 rad of 0.0 and are stationary:
   ```bash
   pixi run bash -c 'source install/setup.bash && ros2 topic echo --once /joint_states'
   ```
3. Call guarded torque-off at `HOME`:
   ```bash
   pixi run relax
   ```
   Confirm `success: true` (matched pose `HOME`) and the motors go limp safely on the rest stop.
4. **Switch off the 48 V.**
5. Ctrl-C `real` and `roboplan-viser` (or `roboplan`).
6. Optionally bring `can0` down (your own terminal, needs sudo): `pixi run can-down`.

**If something goes wrong: cut the 48 V.** With `hold_torque_on_deactivate: true` and
`motor_can_timeout_ms: 0`, Ctrl-C alone leaves engaged motors holding their last target.

## Safety notes

- `real` holds torque on deactivate (`hold_torque_on_deactivate: true`) so Ctrl-C does not drop a
  raised arm. Use `pixi run relax` only when parked at `HOME`, or cut 48 V to stop.
- `freeze_on_joint_loss: true` freezes healthy joints and disables a lost joint on CAN loss; Type
  `0x15` CAN fault frames are decoded in `/robstride_hardware_interface/robstride_state`.
- Thermal protection latches at 100 °C and clears below 75 °C at verified rest.
- Measured joint angles must be inside URDF limits to engage (`J2 >= -0.02`, `J3 >= -0.01` rad
  resting-stop allowances; tolerance ~0.00038 rad).
- The gripper (`joint7`, `kp=12, kd=0.5`, position-only) has no force limit; closing fully on a
  rigid object squeezes without an effort cap.

## Gripper calibration

`joint7` is exposed directly in **raw motor radians** (`0.0` = closed, positive = open; URDF
feedback bounds `-0.15..6.10 rad`, conservative configured open target `5.0 rad`). Because the driver
does not apply a software zero offset, motor 7 must be zeroed at fully closed (`0.0 rad`).

**Verifying zeroing and physical travel:**

1. Run `pixi run inspect` (motors stay limp) and watch `/joint_states` for `joint7` (or stop
   `inspect`/`real` and read param `0x7019` directly via `motorbridge`):
   ```bash
   pixi run python -c 'from motorbridge import Controller; c = Controller("can0"); m = c.add_robstride_motor(7, 0xFD, "rs-00"); print(m.robstride_get_param_f32(0x7019, timeout_ms=300))'
   ```
2. Move the fingers fully closed by hand and confirm `joint7 ≈ 0.0 rad` (within `±0.08 rad` for the
   `HOME` relax gate).
3. Move them fully open by hand and confirm the physical stop is ≥ `5.0 rad` (and verify whether
   PickNik's `5.41 rad` sits safely inside the open stop before raising the open target).
4. Always test with a small gripper move first (e.g. `0.5 rad` from closed).

**Recovering from a gripper fault:** stop `real`/`inspect`, cycle the 48 V, check `pixi run scan`
lists motor 7, and move the fingers by hand to check nothing is damaged before powering the gripper
again.

## Troubleshooting

- **No motors found:** PCAN termination slider on 120R; CAN wiring red → CANH, black → CANL; the
  Motor1↔Motor2 cable connected; 48 V on.
- **`Network is down`:** run `pixi run can-up` again.
- **A launch fails with the bus busy, or motors respond oddly:** stop `gateway`, MotorBridge Studio,
  `scan`, `inspect`, and `real`; only one program may use `can0`.
- **Engage rejected on joint bounds:** check `/joint_states` in `pixi run inspect`; J2/J3 resting
  angles must sit inside `[-0.02, 3.543]` / `[-0.01, 4.1813]` rad.
- **`relax` rejected:** all 7 joints (`joint1`–`joint7`) must be within `±0.08 rad` of `0.0` and
  stationary for 0.3 s (`config/relax_safe_poses.yaml`).

## TODO

- [ ] **Force-limited grasp.** Commanding `joint7` to `0.0` on an object squeezes without an effort
  cap, and `parallel_gripper_action_controller` holds the target after a stall (see
  `UPSTREAM_BUGS.md`). Client-side stopgap until effort-limited gripper control lands:
  - [ ] Measure free-air closing effort on `/joint_states` (`joint7` effort in Nm) and pick a
    contact threshold ~2× above it.
  - [ ] Write a `grasp` script and pixi task (`pixi run grasp --max-effort <Nm> --grip <Nm>`) that
    steps `joint7` closed, watches `/joint_states` effort, cancels on contact, and optionally holds
    a small position offset (`grip / jaw_kp`, with `jaw_kp=12`) for controlled grip force.
  - [ ] Test on cardboard at slow speed first.
- [ ] **Velocity feedforward & compliant/impedance control on PickNik stack** (explore adding MIT
  velocity feedforward and compliant/float controllers using `robstride_hardware_interface`'s
  `effort` + `kp`/`kd` GPIO command interfaces).
- [x] **Evaluate and adopt PickNik's open-source RobStride hardware driver** (see
  [docs/picknik_driver_evaluation.md](docs/picknik_driver_evaluation.md)): commissioned limp
  inspection, `~/engage`, KDL gravity hold, small moves, and guarded `~/relax` on hardware;
  promoted PickNik to the sole/default backend and removed the xiayip control stack.
