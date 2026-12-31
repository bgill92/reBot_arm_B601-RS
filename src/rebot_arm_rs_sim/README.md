# `rebot_arm_rs_sim`

MuJoCo **4.2.0** physics simulation package for the Seeed reBot Arm B601-RS, integrated with `ros2_control` via `ros-controls/mujoco_ros2_control` and `pal-robotics/mujoco_vendor` (v0.1.3).

Run all commands through the workspace pixi environment from the repo root.

## Package Layout

```
rebot_arm_rs_sim/
├── CMakeLists.txt              # Build-time xacro -> URDF -> MJCF generation
├── launch/
│   └── sim.launch.py           # MuJoCo 4.2.0 + ros2_control bringup
├── scripts/
│   ├── generate_mjcf.py        # URDF-to-MJCF compiler (adapted from PickNik rebot_b601_rs_sim, BSD-3-Clause)
│   └── reset_sim.py            # Controller-safe keyframe reset utility
└── test/
    └── test_mujoco_model.py    # MuJoCo 4.2.0 model contract, jaw contact, and safety pytest suite
```

## Build-Time Model Pipeline

During `pixi run build`, CMake expands `src/rebot_arm_rs_roboplan/urdf/rebot_arm_rs.urdf.xacro` (`hardware_interface:=mock`) and invokes `scripts/generate_mjcf.py` to generate `install/rebot_arm_rs_sim/share/rebot_arm_rs_sim/mujoco/scene.xml`:

- Compiles the arm links (`joint1`–`joint6`), parallel gripper actuator (`joint7` in raw motor radians, `0.0` closed .. `5.0+ rad` open), and passive fingers (`gripper_joint1`, `gripper_joint2`) with inverse equality coupling (`joint7 = 125 * gripper_joint{1,2}`).
- Uses MuJoCo gravity compensation (`gravcomp="1"`) in place of the real-hardware KDL gravity compensation controller.
- Provides two keyframes:
  - `default`: zeroed `HOME` resting pose.
  - `contact_smoke`: raised arm pose with a 50 mm PLA-pad test block between the jaws for contact-transmission verification.

## Usage

```bash
pixi run sim                                      # MuJoCo 4 Simulate window + ros2_control (JTC + gripper active)
pixi run sim headless:=true                       # Headless physics simulation
pixi run sim initial_keyframe:=contact_smoke      # Start at the jaw contact test fixture
pixi run sim-reset default                        # Controller-safe reset to HOME
pixi run sim-reset contact_smoke                  # Controller-safe reset to contact_smoke fixture
pixi run sim-studio                               # Inspect generated scene.xml in MuJoCo Studio
```

To drive the simulation with RoboPlan:

```bash
pixi run roboplan-viser sim:=true                 # Viser web UI + MuJoCo 4
pixi run roboplan-viser sim:=true headless:=true  # Viser web UI + headless MuJoCo 4
pixi run roboplan sim:=true                       # RoboPlan CLI + RViz + MuJoCo 4
```

### `sim.launch.py` Arguments

| Argument | Default | Description |
|---|---|---|
| `headless` | `false` | Hide the MuJoCo Simulate viewer window. |
| `initial_keyframe` | `default` | Initial MJCF keyframe (`default` or `contact_smoke`). |
| `mujoco_model` | `share/rebot_arm_rs_sim/mujoco/scene.xml` | Path to MJCF scene file. |
| `activate_trajectory_controller` | `true` | Spawn JTC and parallel gripper controllers active. |

### `reset_sim.py` (`pixi run sim-reset`)
Deactivates JTC and gripper controllers, calls `/mujoco_ros2_control_node/reset_world` with the requested keyframe name, and re-activates controllers so stale trajectory targets do not snap the arm after reset.

## Tests

```bash
pixi run test-sim
```

`test_mujoco_model.py` verifies MuJoCo 4.2.0 version, joint/actuator contracts, measured jaw feedback bounds, reset hold & jaw coupling, native jaw contact blocking motor 7 (not just passive fingers), slow-loop jaw tracking, and that non-real URDFs (`mock`, `mujoco`) never include SocketCAN hardware transport.

## License

MIT (`package.xml`), with `scripts/generate_mjcf.py` adapted from PickNik's BSD-3-Clause `rebot_b601_rs_sim` pipeline and meshes retaining their upstream `CERN-OHL-W-2.0` license.
