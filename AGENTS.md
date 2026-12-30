# AGENTS.md

Seeed reBot Arm B601-RS (RobStride motors, gripper on motor 7, PCAN on `can0`) running PickNik's
open-source C++ `ros2_control` stack (`robstride_hardware_interface` +
`kdl_gravity_compensation_controller`) with RoboPlan (Pinocchio + Viser web UI / RViz).
`README.md` has the tasks, the hardware test procedure and the gripper calibration; read it before
touching hardware or launch files.

## Environment

ROS 2 Jazzy (RoboStack), colcon and the C/C++ toolchain come from the pixi environment in
`pixi.toml`. There is no system ROS install. Run everything inside it:

```bash
pixi run build                                   # colcon: src/
pixi run mock                                    # mock hardware, no CAN
pixi run sim                                     # MuJoCo 4.2.0 physics sim, no CAN
pixi run test-sim                                # MuJoCo 4.2.0 model & contact pytest suite
pixi run roboplan-viser                          # RoboPlan + Viser web UI (mock; `sim:=true` for MuJoCo 4)
pixi run roboplan                                # RoboPlan action/service planner + RViz (mock; `sim:=true` for MuJoCo 4)
pixi run bash -c "source install/setup.bash && ros2 ..."
```

Never call `ros2`, `colcon` or the compilers from the host shell, and never use apt or pip.

## Where dependencies come from

Each dependency has exactly one source:

| What | Source | Built by |
|---|---|---|
| PickNik RobStride stack (`robstride_sdk`, `robstride_interfaces`, `robstride_hardware_interface`) | submodules in `external_packages/` | pixi-build-ros, via `[dependencies]` (`robstride_hardware_interface` via `external_packages/overrides/robstride_hardware_interface`) |
| `kdl_gravity_compensation_controller` (BSD-3-Clause) | vendored verbatim in `external_packages/kdl_gravity_compensation_controller/` (from `moveit_pro_rebot_ws@31ea9091`) | pixi-build-ros, via `[dependencies]` |
| MuJoCo 4.2.0 `ros2_control` stack (`mujoco_vendor` v0.1.3, `mujoco_ros2_control*`) | submodules in `external_packages/mujoco_vendor` and `external_packages/mujoco_ros2_control` | pixi-build-ros, via `[dependencies]` (and `external_packages/overrides/mujoco_*`) |
| Robot STL meshes & `CERN-OHL-W-2.0` license | `external_packages/rebot_arm_rs_ros2` submodule (unbuilt asset source only) | installed by `src/rebot_arm_rs_roboplan/CMakeLists.txt` |
| ROS deps of `src/` packages | their `package.xml` | installed by the `[dev]` table |
| Tools & Python packages (`colcon`, `ros2controlcli`, `roboplan-python`, `viser`, `mujoco==4.2.0`, `motorbridge`, `pyorbbecsdk2`) | `pixi.toml` | pixi |

Rules:

- **Never edit files in `external_packages/<submodule>/` or `external_packages/kdl_gravity_compensation_controller/`.**
  To change upstream behaviour, override it from `src/` or wrap the package in
  `external_packages/overrides/<pkg>/pixi.toml`.
- **Every upstream bug you work around goes in `UPSTREAM_BUGS.md`**, with the fix and where the
  workaround lives, so it can be removed when the fix lands.
- New ROS dependency of `src/`: add it to that `package.xml`, then `pixi install`. New `src/`
  package: also add a `[dev]` entry.
- `[workspace.build-variants]` (Python 3.12, mutex 0.19, glibc 2.39, GCC 15) must match the
  environment, or pixi-build produces packages the env can't install. See the comments there.
- pixi-build gotchas (path must be the `package.xml` file, wrappers break sibling discovery,
  prefix-length underflow) are in `UPSTREAM_BUGS.md` and the wrapper manifests.

## Code in this repo

`src/rebot_arm_rs_roboplan/` and `src/rebot_arm_rs_sim/` (plus `docs/picknik_driver_evaluation.md`):

- `src/rebot_arm_rs_roboplan/`:
  - `urdf/rebot_arm_rs.urdf.xacro`: arm + official parallel gripper + `gripper_tcp` using meshes
    installed from `external_packages/rebot_arm_rs_ros2/rebot_arm_rs_description`, with PickNik
    nominal inertials, J2/J3 resting-stop allowances (`-0.02`/`-0.01 rad`), `joint7` in raw motor
    radians (`-0.15..6.10 rad`, `0.008 m/rad` mimic), and `RobstrideHardware` /
    `mock_components/GenericSystem` / `mujoco_ros2_control/MujocoSystemInterface`.
  - `config/`: `rebot_arm_rs.srdf`, TOPP-RA `roboplan_joint_limits.yaml`, 100 Hz `controllers.yaml`,
    `relax_safe_poses.yaml`, `roboplan.rviz`. The SRDF robot name (`rebot_arm_rs`) must match the
    URDF's.
  - `launch/robot.launch.py`: `ros2_control` bringup (`real` with KDL gravity comp, `mock`, or
    `mujoco` with `/clock` + `use_sim_time`).
  - `launch/roboplan.launch.py` / `launch/roboplan_viser.launch.py`: RoboPlan planner+RViz and
    Viser web UI; default to `mock:=true`, or `sim:=true` for MuJoCo 4.2.0.
  - `action/PlanAndExecute.action` and `rebot_arm_rs_roboplan/` (`planner_node.py`, `viser_node.py`):
    Pinocchio/RoboPlan motion planning and execution over `ros2_control`.
- `src/rebot_arm_rs_sim/`:
  - `scripts/generate_mjcf.py`: build-time URDF-to-MJCF generator (adapted from PickNik's
    `rebot_b601_rs_sim`, BSD-3-Clause) producing `share/rebot_arm_rs_sim/mujoco/scene.xml` with
    inverse jaw coupling (`joint7 = 125 * gripper_joint{1,2}`) and the `contact_smoke` PLA-pad fixture.
  - `scripts/reset_sim.py`: controller-safe keyframe reset via `/mujoco_ros2_control_node/reset_world`.
  - `launch/sim.launch.py` & `test/test_mujoco_model.py`: MuJoCo 4.2.0 launch and pytest contract suite.

## Hardware safety

The real arm can hurt people and itself. Agents follow these:

- **Do not run anything that enables motors or touches the real arm/CAN hardware** (`pixi run real`,
  `pixi run inspect`, `pixi run engage`, `pixi run relax`, `pixi run state`, `pixi run home`,
  `pixi run scan`, `pixi run gateway`, action goals or controller switches against a running real
  driver). Give the command to the user instead. Mock mode (`mock`, `roboplan`, `roboplan-viser`
  with `mock:=true`) and MuJoCo simulation (`sim`, `sim-studio`, `sim-reset`, `test-sim`,
  `roboplan`/`roboplan-viser` with `sim:=true`) are fine.
- **`sudo` commands (`pixi run can-up`, `pixi run can-down`) are run by the user in their own
  terminal**, not via an agent shell.
- **Verify semantics before giving a hardware command.** Read upstream source for direction,
  units and limits, and check per-unit calibration:
  - Gripper (`joint7`) is raw motor radians **0.0 = closed, positive = open** (start conservative
    at `5.0 rad` open until `5.41 rad` is verified limp on this unit; position-only, `kp=12, kd=0.5`).
  - `RobstrideHardware` enforces URDF `<joint><limit>` on `torque_enable:=true` and `~/engage`
    (tolerance ~0.00038 rad); J2/J3 lower bounds include `-0.02`/`-0.01 rad` resting-stop allowances.
  - First moves on hardware are small.
- `real` (`hold_torque_on_deactivate: true`, `motor_can_timeout_ms: 0`) does NOT disable motors on
  Ctrl-C. Guarded `pixi run relax` disables all 7 motors when stationary at `HOME` (±0.08 rad), and
  safe stop is always cutting the 48 V. Say so whenever a procedure ends.
- Only one program may own `can0`: `real`, `inspect`, `scan` and `gateway` exclude each other.
- The gripper has no force limit; closing fully on an object squeezes without an effort cap.

## License

`src/` packages are MIT (`<license>MIT</license>` in each `package.xml`). Submodules and vendored
packages keep their own licenses: `robstride_*` (Apache-2.0),
`kdl_gravity_compensation_controller` (BSD-3-Clause), and official gripper meshes
(`CERN-OHL-W-2.0`; see `UPSTREAM_BUGS.md` for `xiayip/rebot_arm_rs_ros2` root LICENSE status).
