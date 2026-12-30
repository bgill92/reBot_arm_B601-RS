# reBot Arm B601-RS

Pixi workspace (ROS 2 Jazzy via RoboStack) for the Seeed reBot Arm B601-RS: RobStride RS-06 on
J1–J3 and RS-00 on J4–J6, the official parallel gripper on motor 7 (RS-00), CAN via a PCAN-USB
adapter on `can0`. The robot model is xiayip's arm + gripper with a `gripper_tcp` frame added;
RoboPlan plans for `gripper_tcp`.

The arm runs on [xiayip/rebot_arm_rs_ros2](https://github.com/xiayip/rebot_arm_rs_ros2), a native
C++ `ros2_control` stack, with [RoboPlan](https://github.com/open-planning/roboplan) (Pinocchio
motion planning, interactive Viser web UI, and RViz) on top.

## Setup

```bash
git clone --recurse-submodules git@github.com:bgill92/reBot_arm_B601-RS.git
cd reBot_arm_B601-RS
pixi install   # first run builds the arm stack from the submodules (a few minutes)
```

Requires Linux x86-64 with glibc ≥ 2.39 (Ubuntu 24.04) and [pixi](https://pixi.sh). In an existing
clone without submodules: `git submodule update --init`.

## Layout

```
├── pixi.toml                # environment + tasks
├── AGENTS.md                # rules for coding agents (environment, dependencies, hardware safety)
├── UPSTREAM_BUGS.md         # third-party bugs worked around here, to fix upstream
├── external_packages/       # git submodules, never edited
│   ├── rebot_arm_rs_ros2/       # arm driver, description, bringup (pixi-build-ros)
│   ├── shared_can_hardware/     # ros2_control SocketCAN layer (pixi-build-ros)
│   ├── zephyr_controllers/      # MIT / damping / impedance controllers (pixi-build-ros)
│   └── overrides/               # pixi-build wrappers that patch upstream packaging bugs
└── src/
    └── rebot_arm_rs_roboplan/
        ├── urdf/                # arm + official gripper + gripper_tcp (xiayip macros)
        ├── config/              # SRDF (tip gripper_tcp), TOPP-RA joint limits, RViz config
        ├── launch/
        │   ├── robot.launch.py          # xiayip bringup with our model + gripper controller
        │   ├── roboplan.launch.py       # RoboPlan action/service planner + RViz
        │   └── roboplan_viser.launch.py # interactive Viser web control UI
        ├── action/              # PlanAndExecute.action
        └── rebot_arm_rs_roboplan/       # planner_node.py, viser_node.py
```


`overrides/` holds one `pixi.toml` per patched package: it builds the untouched submodule source
with a fix (an extra compiler flag or a missing dependency). Each workaround is listed in
`UPSTREAM_BUGS.md`; delete it once the fix lands upstream and the submodule is bumped.

## Tasks

| Task | What it does |
|---|---|
| `pixi run can-up` | Brings up `can0` at 1 Mbit/s. Needs sudo: run it in your own terminal. |
| `pixi run can-down` | Brings down `can0`. Needs sudo: run it in your own terminal (cut 48 V and stop `real` first). |
| `pixi run scan` | Lists the RobStride motors on `can0` (IDs 1–7). |
| `pixi run gateway` | Backend for MotorBridge Studio (web UI). Holds the bus while running. |
| `pixi run build` | colcon-builds `src/`. Run automatically by the tasks below. |
| `pixi run mock` | Mock hardware, no visualizer (use `roboplan-viser` or `roboplan` to see the robot). Nothing touches CAN. |
| `pixi run real` | Real arm and gripper. **Enables all 7 motors on launch.** Starts in HOLD; pass `activate_trajectory_controller:=true` to accept trajectories. |
| `pixi run home` | Moves all joints to 0 (the rest pose) over 8 s, straight in joint space, no collision check. |
| `pixi run roboplan` | RoboPlan planner + RViz on mock hardware (`mock:=false` to plan against the real arm). |
| `pixi run roboplan-viser` | Interactive Viser web control UI (`http://127.0.0.1:8080`, auto-opens browser; `mock:=false` for real arm, `windowless:=true` to disable browser launch). |

Only one program may use `can0` at a time: `real`, `scan` and `gateway` exclude each other.

## Motion planning (RoboPlan)

`src/rebot_arm_rs_roboplan` uses [roboplan](https://github.com/open-planning/roboplan)
(Pinocchio-based classical planning: RRT, Cartesian paths via OInK, TOPP-RA timing) for motion
planning, paired with an interactive Viser web UI and an RViz + ROS 2 action/service interface.

The planner builds a roboplan `Scene` from `urdf/rebot_arm_rs_gripper.urdf.xacro` and
`config/rebot_arm_rs.srdf`, subscribes to `/joint_states`, and executes through the `ros2_control`
stack:

- arm goals (joint1–6, the SRDF `arm` group) → `/rebot_arm_rs_trajectory_controller/follow_joint_trajectory`
- gripper open/close → `/rebot_arm_rs_gripper_controller/gripper_cmd` (`ParallelGripperCommand`,
  normalized 0 = open / 1 = closed). Joint7 rides its own controller, **not** the arm trajectory:
  the JTC only commands joint1–6 and the gripper controller owns joint7's command interface.

TOPP-RA limits live in `config/roboplan_joint_limits.yaml` and are conservative placeholders
(floored by the impedance controller's commissioned rate limits), **not** manual-derived values —
re-derive them before pushing speed on real hardware. Planning checks collisions against the SRDF
pairs and the whole timed trajectory is re-checked before execution; infeasible goals (out of
limits, self-collision, unreachable Cartesian target) fail cleanly without sending anything to the
arm.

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

# gripper (true = close, false = open):
ros2 service call /gripper std_srvs/srv/SetBool "{data: true}"
```

### Real hardware (you run these, not an agent)

Follow "Testing on the real arm" up to step 4 (`pixi run real activate_trajectory_controller:=true`),
then, in a second terminal: `pixi run roboplan-viser mock:=false` (or `pixi run roboplan mock:=false`)
and send **one small move first**. Abort = cut the 48 V: the driver never disables the motors, not
even on Ctrl-C.

### Why not drop ros2_control for a vendor SDK

Researched and rejected for now. There is no official vendor arm SDK: RobStride's
`robstride-dynamics` (PyPI, MIT) is motor-level Python only, and the Seeed-endorsed no-ROS stack
(MotorBridge + `reBotArm_control_py` Pinocchio kinematics, no license file + `LAN-GER/rebot_control`,
MIT, no software joint limits) would mean re-writing trajectory generation, joint-limit/workspace
enforcement, enable confirmation (RobStride enables are unacked), fault clearing and gripper
calibration, and losing mock hardware and the driver's pre-enable safety checks — an estimated
1–2+ weeks with unresolved safety gaps (e.g. `CAN_TIMEOUT` bus-loss behavior unverified on this
firmware). Revisit only if leaving ROS becomes a hard requirement.

Note: `roboplan-python` is pinned to `0.8.0` because pre-1.0 API churn is expected; bump the pin
deliberately after reading the roboplan changelog.

## Testing on the real arm

**Before you start:** the arm resting in its home pose, 48 V off, PCAN adapter plugged in, its
termination slider on **120R**, and nothing else using `can0` (no `gateway`, MotorBridge Studio
or `scan` running). Keep a hand near the arm for the first run.

### 1. Bring up CAN (your own terminal, needs sudo)

```bash
pixi run can-up
```

It should print `can0 UP`. Re-run it after any USB replug or laptop sleep; a launch that fails with
`CAN read failed on can0: Network is down` means this step is needed.

### 2. Power on and check the motors

Switch the 48 V on, then:

```bash
pixi run scan
```

All 7 motors should be listed, IDs 1–7.

### 3. Start the driver in HOLD (terminal 1)

```bash
pixi run real
```

This enables all 7 motors (arm and gripper) as soon as it starts and holds the current pose; it
does not accept trajectories yet. In the log:

- **Good:** `Checking pre-enable feedback`, then `Outputs enabled`.
- **Fails before enabling:** it names the joint and the reason (e.g. `moved more than 0.025 rad
  while disabled`, `missing fresh MIT status`). No motor has been enabled in that case.

The arm should hold still, with little or no lift when it enables.

### 4. Allow trajectories (terminal 1)

Ctrl-C (the motors keep holding), then:

```bash
pixi run real activate_trajectory_controller:=true
```

Motors that are already running aren't re-enabled.

### 5. Plan with RoboPlan (terminal 2)

```bash
pixi run roboplan-viser mock:=false
```

This opens the Viser web UI at `http://127.0.0.1:8080`. The interactive 6-DOF gizmo sits on
`gripper_tcp` (between the fingers). Drag it a little (or adjust **Target Joints**), click
**Plan**, check **Animate Preview**, then **Execute**. Keep velocity and acceleration scaling low
(the default is 0.2). Motion should be smooth and execution shouldn't time out.

To drive the arm via ROS 2 actions/services with RViz instead, run `pixi run roboplan mock:=false`
and send goals to `/plan_and_execute` (see [Motion planning (RoboPlan)](#motion-planning-roboplan)).

### Gripper (optional)

In the Viser UI's **Gripper** folder, click **Open (0.0)** or **Close (1.0)**, or drag the
**Position** slider and click **Move Gripper** (normalized: 0 = open, 1 = closed; see
[Gripper calibration](#gripper-calibration)).

From the CLI instead (with `roboplan` running, use `/gripper`; or call the controller action
directly):

```bash
pixi run bash -c "source install/setup.bash && ros2 action send_goal /rebot_arm_rs_gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand '{command: {name: [gripper_command_joint], position: [0.5]}}'"
```

### 6. Put the arm down

1. Move to rest: in the Viser UI click **Target: Home (0)**, then **Plan** and **Execute**. Or,
   from a pose where folding straight back can't hit anything:
   ```bash
   pixi run home
   ```
2. Check it is resting on its stop (J2 and J3 about 0):
   ```bash
   pixi run bash -c 'source install/setup.bash && ros2 topic echo --once /joint_states'
   ```
3. **Switch off the 48 V.**
4. Then Ctrl-C `real` and `roboplan-viser` (or `roboplan`).
5. Optionally bring `can0` down (your own terminal, needs sudo): `pixi run can-down`.

The order matters: this driver never sends a disable, even on Ctrl-C, so the motors keep holding
their last command until the power is cut. Cutting power is the disable, and it is safe because the
arm is already on its stop. (J2/J3 are not commanded below 0; if the mechanical stop sits slightly
lower, the arm may settle about 0.01 rad, a few millimetres at the gripper.)

**If something goes wrong: cut the 48 V.** Ctrl-C alone leaves the motors holding.

## Safety notes

- `real` enables on launch and never disables. Faults are only logged: nothing stops the
  controllers on a motor fault or stale feedback.
- Commands are clamped to joint limits, each position step to 0.02 rad (4 rad/s at the 200 Hz
  loop), and MIT values to each motor model's limits.
- Don't use damping mode to land the arm: its soft limits push J2/J3 up near their 0 limit, which
  is the rest pose.

## Gripper calibration

`gripper_command_joint` is normalized (0 = open, 1 = closed); the driver maps it linearly onto motor
7's position between two endpoints. Those endpoints depend on where motor 7 was zeroed, so they are
per-unit. Upstream hard-codes closed 0.0 / open 5.0 rad. On this arm the fingers measure
**closed 2.18 rad, open 8.54 rad**, so the upstream values drove "close" 2.2 rad past the closed
stop and the motor stalled into `gripper_command_joint reported a CAN device fault`.

This repo's model, `src/rebot_arm_rs_roboplan/urdf/rebot_arm_rs_gripper.urdf.xacro`, redefines
upstream's `rebot_arm_rs_official_gripper_interfaces` macro with this unit's endpoints:
`gripper_closed_position` 2.2 and `gripper_open_position` 8.4 (the `xacro:arg`s at the top; small
margins keep commands off the stops).

**Measuring the endpoints** (after re-zeroing motor 7, or on a different gripper):

1. Stop `real` (it owns `can0`); the 48 V stays on. Motor 7 stays disabled throughout.
2. Move the fingers to fully closed by hand, then read motor 7's position (param `0x7019`, read-only):
   ```bash
   pixi run python -c 'from motorbridge import Controller; c = Controller("can0"); m = c.add_robstride_motor(7, 0xFD, "rs-00"); print(m.robstride_get_param_f32(0x7019, timeout_ms=300))'
   ```
3. Move them to fully open by hand and read it again.
4. Set the two `xacro:arg` defaults slightly inside those readings, `pixi run build`, and test with
   a small gripper command first (e.g. 0.1 away from the current value).

**Recovering from a gripper fault:** stop `real`, cycle the 48 V, check `pixi run scan` lists motor
7, and move the fingers by hand to check nothing is damaged before powering the gripper again.

## Troubleshooting

- **No motors found:** PCAN termination slider on 120R; CAN wiring red → CANH, black → CANL; the
  Motor1↔Motor2 cable connected; 48 V on.
- **`Network is down`:** run `pixi run can-up` again.
- **A launch fails with the bus busy, or motors respond oddly:** stop `gateway`, MotorBridge Studio
  and `scan`; only one program may use `can0`.
- **`gripper_command_joint reported a CAN device fault`:** the gripper was driven past a stop;
  re-measure its endpoints, see [Gripper calibration](#gripper-calibration).

## TODO

- [ ] **Re-zero motor 7 (gripper) at fully closed**, so closed reads 0.0 rad as upstream assumes.
  Setting a RobStride mechanical zero writes motor flash: do it with the fingers closed by hand
  and the motor disabled (e.g. from MotorBridge Studio via `pixi run gateway`). Then update
  everything that depends on motor 7's zero:
  - [ ] Re-measure both endpoints ([Gripper calibration](#gripper-calibration)); expect closed
    ≈ 0.0 and open ≈ 6.36 rad.
  - [ ] Update the `gripper_closed_position` / `gripper_open_position` defaults in
    `src/rebot_arm_rs_roboplan/urdf/rebot_arm_rs_gripper.urdf.xacro`. If they match upstream (0.0 /
    5.0, i.e. upstream's open is acceptable at ~80 % of the travel), delete the macro override
    there and use upstream's.
  - [ ] Update the measured values in the [Gripper calibration](#gripper-calibration) section.
  - [ ] Update the gripper endpoint entry in `UPSTREAM_BUGS.md` (the upstream issue, endpoints as
    xacro args, still stands; only the workaround changes).
  - [ ] Test on hardware: small command first, then full open/close from the CLI and from the Viser UI.
- [ ] **Force-limited grasp.** Commanding the gripper fully closed on an object squeezes at the
  motor's full torque, and keeps squeezing after the controller reports a stall (see
  `UPSTREAM_BUGS.md`: no gripper torque limit; stall keeps the target). Client-side stopgap until
  upstream adds a torque limit:
  - [ ] Measure free-air closing effort: run `real`, then
    `pixi run bash -c 'source install/setup.bash && ros2 topic echo /joint_states --field effort'`
    (first value = `gripper_command_joint`, motor torque in Nm). Close the empty gripper and note
    the peak |effort|. The contact threshold goes about 2× above it.
  - [ ] Write a `grasp` script and pixi task (`pixi run grasp --max-effort <Nm> --grip <Nm>`):
    1. send a slow close goal (`velocity` field);
    2. watch `/joint_states` effort;
    3. when |effort| exceeds `--max-effort`, cancel the goal (the controller then holds the current
       position, about zero squeeze);
    4. optionally send a goal just past contact for a set grip force: motor overshoot =
       grip / `mit_kp` (50), normalized = overshoot / (open − closed endpoint).

    It reacts at `/joint_states` rate, so expect an overshoot of about 1–2 Nm at slow speeds, and
    nothing limits force if the script dies mid-close.
  - [ ] Test on cardboard at slow speed, then raise the speed.
  - [ ] Remove the script once upstream exports a gripper torque limit.
- [ ] **Evaluate PickNik's open-source RobStride hardware driver** (from
  [PickNikRobotics/moveit_pro_rebot_ws](https://github.com/PickNikRobotics/moveit_pro_rebot_ws),
  no MoveIt Pro required): `PickNikRobotics/robstride_hardware_interface` (`ce6e8811`),
  `PickNikRobotics/RobstrideSDK` (`9d070193`), `kmj060703/robstride_interfaces` (`8278bb1b`)
  (all Apache-2.0) and `kdl_gravity_compensation_controller` (BSD-3-Clause). All ROS/C++
  dependencies are already in this pixi env.
  - **Gains:** `torque_enable:=false` limp inspection mode; guarded `~/relax` & `~/engage` at
    HOME; `freeze_on_joint_loss` + decoded CAN fault frames; thermal latch (`100°C`/`75°C`);
    power-cycle turn-wrap recovery, soft limits, velocity deadband; softer jaw gains
    (`kp=12, kd=0.5`); proper open-source licenses.
  - **Trade-offs:** position-only trajectory commands (no velocity feedforward in MIT mode),
    no `zephyr_controllers` impedance/damping stack, nominal KDL gravity comp until fitted, and
    motor-radian gripper (`0.0` closed → `~5.41 rad` open) with no driver-side offset.
  - [ ] Prerequisite: finish **Re-zero motor 7 at fully closed** above (driver enforces URDF
    bounds in motor radians).
  - [ ] Add the submodules under `external_packages/` + `kdl_gravity_compensation_controller` and
    wire them into the build as a side-by-side `ros2_control` backend.
  - [ ] Add a PickNik `<ros2_control>` URDF block, 100 Hz `controllers.yaml` (`JTC` +
    `kdl_gravity_compensation_controller` + gripper), `relax_safe_poses.yaml`, and `inspect` /
    `relax` / `engage` pixi tasks.
  - [ ] Update RoboPlan / Viser gripper targets if switching `joint7` to motor radians.
  - [ ] Commission on hardware: verify motor IDs, joint axis signs, limits, and temperatures
    limp (`torque_enable:=false`) before first `~/engage`, gravity-hold check, and `~/relax`.
