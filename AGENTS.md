# AGENTS.md

Seeed reBot Arm B601-RS (RobStride motors, gripper on motor 7, PCAN on `can0`) running xiayip's
native C++ `ros2_control` stack with RoboPlan (Pinocchio + Viser web UI / RViz). `README.md` has
the tasks, the hardware test procedure and the gripper calibration; read it before touching
hardware or launch files.

## Environment

ROS 2 Jazzy (RoboStack), colcon and the C/C++ toolchain come from the pixi environment in
`pixi.toml`. There is no system ROS install. Run everything inside it:

```bash
pixi run build                                   # colcon: src/
pixi run mock                                    # mock hardware, no CAN
pixi run roboplan-viser                          # RoboPlan + Viser web UI on mock hardware
pixi run roboplan                                # RoboPlan action/service planner + RViz on mock
pixi run bash -c "source install/setup.bash && ros2 ..."
```

Never call `ros2`, `colcon` or the compilers from the host shell, and never use apt or pip.

## Where dependencies come from

Each dependency has exactly one source:

| What | Source | Built by |
|---|---|---|
| xiayip arm stack (driver, description, bringup, protocol), `shared_can_hardware`, `zephyr_controllers` | submodules in `external_packages/` | pixi-build-ros, via `[dependencies]` → `external_packages/overrides/rebot_arm_rs_bringup` |
| ROS deps of `src/` packages | their `package.xml` | installed by the `[dev]` table |
| Tools & Python packages (`colcon`, `ros2controlcli`, `roboplan-python`, `viser`, `motorbridge`, `pyorbbecsdk2`) | `pixi.toml` | pixi |

Rules:

- **Never edit files in `external_packages/<submodule>/`.** To change upstream behaviour, override
  it from `src/` (e.g. the URDF redefines an upstream xacro macro) or wrap the package in
  `external_packages/overrides/<pkg>/pixi.toml`.
- **Every upstream bug you work around goes in `UPSTREAM_BUGS.md`**, with the fix and where the
  workaround lives, so it can be removed when the fix lands.
- New ROS dependency of `src/`: add it to that `package.xml`, then `pixi install`. New `src/`
  package: also add a `[dev]` entry.
- `[workspace.build-variants]` (Python 3.12, mutex 0.19, glibc 2.39, GCC 15) must match the
  environment, or pixi-build produces packages the env can't install. See the comments there.
- pixi-build gotchas (path must be the `package.xml` file, wrappers break sibling discovery,
  duplicate records) are in `UPSTREAM_BUGS.md` and the wrapper manifests.

## Code in this repo

Only `src/rebot_arm_rs_roboplan/`:

- `urdf/rebot_arm_rs_gripper.urdf.xacro`: the single robot model (xiayip's arm + flange +
  official gripper + `gripper_tcp`). Uses upstream's gripper endpoints (0.0 closed / 5.0 open rad)
  now that motor 7 is zeroed at fully closed.
- `config/`: SRDF (groups `arm`, tip `gripper_tcp`, and `gripper`), TOPP-RA joint limits, RViz
  config. The SRDF robot name must match the URDF's.
- `launch/robot.launch.py`: xiayip's bringup with our model, plus the gripper controller.
- `launch/roboplan.launch.py`: RoboPlan planner node + RViz; starts `robot.launch.py` itself when
  `mock:=true`.
- `launch/roboplan_viser.launch.py`: interactive Viser web control UI (with optional Orbbec RGB
  stream); starts `robot.launch.py` itself when `mock:=true`.
- `action/PlanAndExecute.action` and `rebot_arm_rs_roboplan/` (`planner_node.py`, `viser_node.py`):
  Pinocchio/RoboPlan motion planning and execution over `ros2_control`.

## Hardware safety

The real arm can hurt people and itself. Agents follow these:

- **Do not run anything that enables motors or moves the real arm** (`pixi run real`,
  `pixi run home`, action goals or controller switches against a running `real`). Give the
  command to the user instead. Mock mode is fine.
- **`sudo` commands (`pixi run can-up`, `pixi run can-down`) are run by the user in their own
  terminal**, not via an agent shell.
- **Verify semantics before giving a hardware command.** Read upstream source for direction,
  units and limits, and check per-unit calibration. Example: the gripper is normalized
  **0 = open, 1 = closed**, and its motor endpoints are per-unit (upstream's 0.0/5.0 rad drove this
  unit past its stop into a fault). First moves on hardware are small.
- The driver **never disables motors**, not even on Ctrl-C, and only logs faults. The safe stop is
  cutting the 48 V. Say so whenever a procedure ends.
- Only one program may own `can0`: `real`, `scan` and `gateway` exclude each other.
- The gripper has no force limit; closing fully on an object squeezes at full motor torque.

## License

`src/` packages are MIT (`<license>MIT</license>` in each `package.xml`). Submodules keep their
own licenses; the xiayip repos currently have none (see `UPSTREAM_BUGS.md`).
