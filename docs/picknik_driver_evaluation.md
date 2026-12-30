# PickNik RobStride Driver Evaluation

Side-by-side integration, trade-off analysis, phased real-hardware commissioning runbook, and
evaluation scorecard comparing PickNik Robotics' open-source RobStride `ros2_control` stack
(`backend:=picknik`) against the default xiayip stack (`backend:=xiayip`) on the Seeed reBot Arm
B601-RS. No MoveIt Pro installation is required.

## Pinned upstream packages

| Package | Location | Upstream revision | License |
|---|---|---|---|
| `robstride_sdk` | `external_packages/robstride_sdk` (submodule) | `PickNikRobotics/RobstrideSDK@9d070193` | Apache-2.0 |
| `robstride_interfaces` | `external_packages/robstride_interfaces` (submodule) | `kmj060703/robstride_interfaces@8278bb1b` | Apache-2.0 |
| `robstride_hardware_interface` | `external_packages/robstride_hardware_interface` (submodule) | `PickNikRobotics/robstride_hardware_interface@ce6e8811` | Apache-2.0 |
| `kdl_gravity_compensation_controller` | `external_packages/kdl_gravity_compensation_controller` (vendored verbatim) | `PickNikRobotics/moveit_pro_rebot_ws@31ea9091` | BSD-3-Clause |

`kdl_gravity_compensation_controller` is vendored verbatim (with `LICENSE` and `UPSTREAM_REF.txt`)
to avoid pulling `moveit_pro_rebot_ws`'s Git LFS blobs and nested `OrbbecSDK_ROS2` submodule.

## Feature & trade-off matrix

| Capability | `backend:=xiayip` (default) | `backend:=picknik` (evaluation) |
|---|---|---|
| Control loop rate | 200 Hz | 100 Hz (lower 1 Mbps CAN bus load) |
| Limp inspection mode | None (always enables on launch) | `torque_enable:=false` (`pixi run picknik-inspect`) |
| Disable / relax | Never disables (cut 48 V) | Guarded `~/relax` at `HOME` (±0.08 rad + stillness) & measured-pose `~/engage` |
| Shutdown / Ctrl-C | Leaves motors holding | `hold_torque_on_deactivate: true` with `motor_can_timeout_ms: 0` (leaves motors holding; safe stop = cut 48 V) |
| Joint-loss & fault handling | Logs only; continues running | `freeze_on_joint_loss: true` (holds healthy joints, disables lost joint) + decoded Type `0x15` CAN faults |
| Thermal protection | Temperature state only | Latched `~/thermal_tripped` at 100 °C, clearable below 75 °C at verified rest |
| Power-cycle turn-wrap | Raw motor angle | One-turn wrap recovery centered on URDF limits |
| Velocity noise filtering | Low-pass filter in damping controller | Per-joint `velocity_deadband` (0.26–0.28 rad/s RS-06, 0.13–0.14 rad/s RS-00) |
| Trajectory feedforward | Position + velocity in MIT mode | Position-only JTC (no velocity feedforward in MIT mode) |
| Gravity compensation | Commissioned affine J2/J3/J4 Pinocchio model | Nominal KDL model (`base_link` → `gripper_end`, 0.1504 kg jaw payload) until fitted |
| Compliant / impedance stack | `zephyr_controllers` (impedance + damping) | None (plain JTC + KDL gravity feedforward) |
| Gripper interface & gains | `gripper_command_joint` normalized (`0`=open, `1`=closed), `kp=50, kd=4`, velocity iface | `joint7` raw motor radians (`0.0`=closed, `5.0 rad` conservative open; bounds `-0.15..6.10`), `kp=12, kd=0.5`, position-only |
| Resting-stop URDF bounds | J2/J3 lower `0.0` (clamped, not rejected) | J2 lower `-0.02`, J3 lower `-0.01`, J3 upper `4.1813` (required by strict measured-bounds gate, tolerance ~0.00038 rad) |
| Licensing | No `LICENSE` files in upstream repos | Apache-2.0 (`robstride_*`) + BSD-3-Clause (`kdl_gravity_compensation_controller`) |

## Offline verification status

- **Build (`pixi install` + `pixi run build`)**: all 4 PickNik packages and `rebot_arm_rs_roboplan`
  build cleanly alongside xiayip.
- **Upstream C++ unit tests** (scratch colcon build, `BUILD_TESTING=ON`):
  - `robstride_sdk`: `test_fault_feedback` — 8/8 passed.
  - `robstride_hardware_interface`: `test_thermal_latch` 7/7, `test_feedforward` 2/2,
    `test_joint_coordinates` 7/7, `test_relaxation` 16/16, `test_deactivate_torque` 1/7 non-vcan passed.
  - `kdl_gravity_compensation_controller`: `test_gravity_model` 7/7,
    `test_gravity_compensation_controller` 31/31, `test_controller_chaining` 8/8 passed.
  - `vcan` tests (51 cases across `test_deactivate_torque`, `test_fake_follower`,
    `test_relax_services`): skipped without root/`CAP_NET_ADMIN` (`vcan` kernel module not loaded).
- **Model & offline mock integration**: `rebot_arm_rs_picknik.urdf.xacro` matches xiayip
  `base_link -> gripper_tcp` FK within `1e-9`; mock bringup, RoboPlan, gripper, and Viser UI
  verified for both `backend:=xiayip` and `backend:=picknik`.

## Phased real-arm commissioning procedure

**Operator-executed only — never run by a coding agent.**

> **Safe abort at every phase: switch off the 48 V supply immediately.**
> With `hold_torque_on_deactivate: true` and `motor_can_timeout_ms: 0`, Ctrl-C alone leaves engaged
> motors holding their last target. Only one process may own `can0` at a time (stop `gateway`,
> `scan`, and xiayip `real` before launching PickNik).

### Prerequisites

1. Arm resting stably on its HOME mechanical stop, gripper fingers closed, 48 V **off**, PCAN-USB
   termination slider on **120R**, clear workspace, hand near the 48 V cutoff switch.
2. Bring up `can0` in your terminal (needs `sudo`):
   ```bash
   pixi run can-up
   ```
3. Switch 48 V **on**, then verify all 7 motors respond:
   ```bash
   pixi run scan
   ```
   Confirm IDs 1–7 are listed, then make sure `scan` has exited.

### Phase A — Limp inspection (`torque_enable:=false`)

Motors stay unpowered and free to move by hand while reporting live CAN telemetry.

1. Terminal 1 — launch limp inspect mode:
   ```bash
   pixi run picknik-inspect
   ```
   Verify `joint_state_broadcaster` and `gravity_compensation_controller` activate without errors
   (effort commands are ignored while untorqued), and `rebot_arm_rs_trajectory_controller` /
   `rebot_arm_rs_gripper_controller` spawn inactive.
2. Terminal 2 — check driver state:
   ```bash
   pixi run picknik-state
   ```
   Confirm `comm_state: 0`, all 7 IDs (`1..7`) present, `enabled` all `false`, `fault_bits` all `0`.
3. Check resting joint angles and signs:
   ```bash
   pixi run bash -c 'source install/setup.bash && ros2 topic echo --once /joint_states'
   ```
   - Verify J2 resting angle is inside `[-0.02, 3.543]` rad and J3 resting angle is inside
     `[-0.01, 4.1813]` rad (if either sits slightly below `-0.02`/`-0.01`, note the measured value
     before attempting Phase B; `RobstrideHardware` rejects engage if outside URDF bounds by >0.00038 rad).
   - Gently move each joint (`joint1`–`joint6`) a few degrees by hand while watching `/joint_states`
     (or run `pixi run roboplan-viser mock:=false backend:=picknik` to inspect live 3D pose) and
     verify every joint sign matches the physical motion.
4. Measure motor 7 (`joint7`) travel by hand:
   - Fully closed: confirm `joint7 ≈ 0.0 rad` (within `±0.08 rad` for `HOME` relax pose).
   - Fully open: record the reading at the physical open stop. Confirm it is `≥ 5.0 rad` (conservative
     configured open target) and note whether PickNik's `5.41 rad` sits safely inside this unit's stop.
5. Check temperatures (all well below `75 °C`):
   ```bash
   pixi run bash -c 'source install/setup.bash && for id in 1 2 3 4 5 6 7; do ros2 service call /robstride_hardware_interface/get_data_from_robstride robstride_interfaces/srv/GetDataFromRobstride "{id: $id}"; done'
   ```

### Phase B — First engage & KDL gravity hold

1. Return the arm gently onto its HOME stop and close the gripper fingers to `~0.0 rad`.
2. Confirm no faults (`pixi run picknik-state`) and resting `/joint_states` are inside URDF bounds.
3. Keep one hand near the 48 V switch and call:
   ```bash
   pixi run picknik-engage
   ```
   Verify `success: true`, record `elapsed_ms` and `max_step_rad`, and confirm `pixi run picknik-state`
   shows all 7 motors `enabled: true` (`run_state: 2`, `fault_bits: 0`).
4. Verify the arm holds calmly at HOME with little/no lift or buzzing, and confirm
   `gravity_compensation_controller` is `active`:
   ```bash
   pixi run bash -c 'source install/setup.bash && ros2 control list_controllers'
   ```
5. Test guarded relax back to limp at HOME before moving on:
   ```bash
   pixi run picknik-relax
   ```
   Verify `success: true` (matched pose `HOME`) and Ctrl-C `picknik-inspect`.

### Phase C — Small-move trajectory & gripper test

1. Terminal 1 — launch real PickNik driver with trajectory & gripper controllers active:
   ```bash
   pixi run picknik-real activate_trajectory_controller:=true
   ```
   Confirm `Outputs` / `RobstrideHardware` enables cleanly with `comm_state: 0` and all controllers
   (`joint_state_broadcaster`, `gravity_compensation_controller`,
   `rebot_arm_rs_trajectory_controller`, `rebot_arm_rs_gripper_controller`) report `active`.
2. Terminal 2 — launch Viser UI (or RViz planner) against the running PickNik backend:
   ```bash
   pixi run roboplan-viser mock:=false backend:=picknik
   ```
3. Keep velocity and acceleration scaling at `0.2` (default).
4. **First arm move (small)**: set Target Joints to a small clear lift (e.g. `joint2: 0.3, joint3: 0.3`,
   others `0.0`), click **Plan** → **Animate Preview** → **Execute**.
   - Check smoothness, acoustic noise, tracking (no JTC path-tolerance abort), and static hold sag
     under nominal KDL gravity compensation.
   - Try a second moderate pose (e.g. `joint1: 0.2, joint2: 0.6, joint3: 0.8, joint4: 0.2`) and a
     small Cartesian move (`3–5 cm`), noting tracking error and motor temperatures.
5. **Gripper test (free air, no object — no force limit)**:
   - In Viser's **Gripper (0=closed, 5.0 rad=open)** folder, move incrementally first: slider to
     `0.5 rad` → **Move Gripper**, then `2.0 rad`, then **Open (5.0)**, then **Close (0.0)**.
   - Confirm jaw travel, smooth deceleration with softer gains (`kp=12, kd=0.5`), and zero CAN faults.
6. Return arm to **Target: Home (0)** (`0, 0, 0, 0, 0, 0`) and **Close (0.0)** the gripper.

### Phase D — Guarded `~/relax`, re-engage, and shutdown

1. Verify `/joint_states` shows all 7 joints (`joint1`–`joint7`) within `±0.08 rad` of `0.0` and
   resting on the HOME stop; wait ≥ 1 s so the `0.3 s` stillness window fills.
2. Call guarded relax:
   ```bash
   pixi run picknik-relax
   ```
   Confirm `success: true`, matched pose `HOME`, `/robstride_hardware_interface/relaxed` is `true`,
   and all 7 motors are limp without dropping.
3. Verify measured-pose re-engage:
   ```bash
   pixi run picknik-engage
   ```
   Confirm `success: true` (`restored configured kp/kd`), record `elapsed_ms` and `max_step_rad`.
4. Relax once more to park limp at HOME:
   ```bash
   pixi run picknik-relax
   ```
5. **Switch off the 48 V supply.**
6. Ctrl-C `picknik-real` and `roboplan-viser`.
7. Optionally bring `can0` down in your terminal (needs `sudo`):
   ```bash
   pixi run can-down
   ```

## Comparison scorecard

Fill in during real-arm commissioning (Task 8) and record the final adoption verdict (Task 9).

| Criterion | `backend:=xiayip` | `backend:=picknik` | Notes / measurements |
|---|---|---|---|
| Limp startup & pre-enable checks | Pre-enable feedback check; always enables | `picknik-inspect` (`torque_enable:=false`) | |
| J2/J3 resting-stop readings (rad) | Clamped at `0.0` | Bounds `-0.02` / `-0.01` | J2 = ___ rad, J3 = ___ rad |
| Motor 7 physical travel (rad) | Normalized `0..1` over `0.0..5.0` | Raw rad (`0.0`..`5.0` conservative) | Closed = ___ rad, full open = ___ rad |
| Engage behavior (`elapsed_ms`, `max_step_rad`, lift) | | | |
| Gravity hold accuracy / static sag | Commissioned affine J2/J3/J4 | Nominal KDL + 0.1504 kg payload | |
| Trajectory tracking & smoothness (0.2x / higher) | 200 Hz pos+vel MIT | 100 Hz pos-only MIT | |
| Gripper control feel & reliability | `kp=50, kd=4`, vel iface | `kp=12, kd=0.5`, pos-only | |
| Guarded `~/relax` & re-engage reliability | N/A (cut 48 V only) | `picknik-relax` / `picknik-engage` | |
| Fault / thermal observability & CAN load | Log-only, 200 Hz | Freeze + decoded faults + thermal latch, 100 Hz | Peak temps = ___ °C |
| Maintenance & licensing | No upstream LICENSE | Apache-2.0 + BSD-3-Clause | |

### Final verdict (Task 9)

- **Decision**: `[x] Adopt PickNik as default` / `[ ] Keep side-by-side` / `[ ] Stay on xiayip and remove PickNik`
- **Rationale**: All 4 commissioning phases (limp `picknik-inspect`, `~/engage` + KDL gravity hold, small-move trajectory & gripper test, guarded `~/relax` & re-engage) completed cleanly on real hardware. Operator selected PickNik's Apache-2.0/BSD-3-Clause stack as the target backend.
- **Follow-up actions**:
  - Clean up the repo to promote PickNik as the sole/default backend and remove the xiayip control stack (tracked in a follow-up bead; note mesh provenance if removing `rebot_arm_rs_description`).
  - Evaluate adding velocity feedforward and compliant/impedance control on top of PickNik's `robstride_hardware_interface` (`effort` + `kp`/`kd` GPIO command interfaces).
