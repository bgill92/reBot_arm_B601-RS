# Upstream bugs

Bugs found in third-party dependencies, to turn into upstream issues or PRs. Workarounds in this
repo are listed so they can be removed once a fix lands.

## Blocking builds

- [ ] **ros-controls/control_toolbox** (`jazzy` branch, 4.11.1): `control_toolbox/low_pass_filter.hpp`
  calls `assert()` (lines 222, 225) without `#include <cassert>`. Any includer compiled with
  `-DNDEBUG` (Release) fails with `'assert' was not declared in this scope` unless something else
  pulls in `<cassert>` first.
  - Fix: add `#include <cassert>`.
  - Workaround: `external_packages/overrides/mit_{damping,impedance}_controller` build with
    `CXXFLAGS=-include cassert`.
- [ ] **xiayip/zephyr_controllers** `gravity_compensation_model`: CMakeLists calls
  `ament_export_dependencies(eigen3_cmake_module pinocchio)`, but `package.xml` lists
  `eigen3_cmake_module` only as `<buildtool_depend>`. Packaged builds (conda/deb) don't install it
  for dependents, so their `find_package(gravity_compensation_model)` fails.
  - Fix: add `<buildtool_export_depend>eigen3_cmake_module</buildtool_export_depend>`.
  - Workaround: `external_packages/overrides/gravity_compensation_model` adds it as a run dependency.
- [ ] **xiayip/rebot_arm_rs_ros2** `rebot_arm_hmi_bridge`: `package.xml` has
  `<buildtool_depend>ament_python</buildtool_depend>`. `ament_python` is a build type, not a
  package or rosdep key, so dependency resolution fails (e.g. pixi-build-ros looks for
  `ros-jazzy-ament-python`).
  - Fix: remove the line; `<export><build_type>ament_python</build_type></export>` is enough.
  - Workaround: depend on `rebot_arm_rs_bringup` instead of the `rebot_arm_rs` meta-package.
- [ ] **prefix-dev/pixi-build-backends** `pixi-build-ros` (pixi 0.77.1): with
  `[package.build.source] path = "../somewhere"`, workspace sibling discovery resolves
  `<depend>` names relative to the *manifest* directory instead of the source directory. Example:
  it looked for `external_packages/overrides/gravity_compensation_model/package.xml`. It even does
  this for `<test_depend>`s with testing off.
  - Workaround: each wrapper in `external_packages/overrides/` lists its sibling deps explicitly.

## Usability

- [ ] **xiayip/rebot_arm_rs_ros2** `rebot_arm_rs_bringup/launch/bringup.launch.py`: the gripper
  controller is spawned only when the `description_file` argument equals
  `'rebot_arm_rs_with_official_parallel_gripper.urdf.xacro'`. Any other description with the
  gripper, such as one that adds a TCP frame or is passed by absolute path, enables motor 7 but
  leaves it with no controller.
  - Fix: a `with_official_gripper` launch argument (or detect the gripper joint in the URDF).
  - Workaround: `src/rebot_arm_rs_roboplan/launch/robot.launch.py` spawns
    `rebot_arm_rs_gripper_controller` itself.

- [ ] **xiayip/rebot_arm_rs_ros2** `rebot_arm_rs.ros2_control.xacro`: the official gripper's
  motor endpoints are hard-coded (`closed_position` 0.0, `open_position` 5.0 rad). They depend on
  where each unit's motor 7 was zeroed. Originally on this arm they were 2.18 / 8.54 rad, so "close"
  drove the motor 2.2 rad past its closed stop and it stalled into a CAN device fault.
  - Fix: make the endpoints xacro arguments, and document how to measure them (param `0x7019`
    with the fingers moved by hand).
  - Workaround: re-zeroed motor 7 at fully closed so upstream's 0.0 / 5.0 rad defaults apply (the
    earlier `rebot_arm_rs_official_gripper_interfaces` macro override in
    `src/rebot_arm_rs_roboplan/urdf/rebot_arm_rs_gripper.urdf.xacro` has been removed).

- [ ] **xiayip/rebot_arm_rs_ros2** `rebot_robstride_protocol` (`RebotGripperProtocol`): the gripper
  has no grip-force or torque limit. It exports only `position` and `velocity` command interfaces,
  and the MIT command uses a fixed `mit_kp` 50. Closing on an object squeezes with
  `kp × (target − actual)`, which hits the RS-00's torque limit. Here, commanded fully closed on a
  small cardboard box, it kept closing with no force limit. Force-limiting controllers (ros2_controllers'
  `max_effort_interface`, zephyr's `normalized_gripper_controller` `max_effort`) need an effort
  command interface.
  - Fix: export an effort/torque-limit command interface that the protocol enforces, e.g. by
    clamping `kp × error` and `t_ff` per cycle, or by writing the motor's torque-limit parameter
    (check whether the firmware applies it in MIT mode).
  - Workaround: none yet (see README TODO: client-side force-limited grasp).
- [ ] **ros-controls/ros2_controllers** `parallel_gripper_action_controller` (Jazzy):
  with `allow_stalling: true`, a stall returns the goal as *succeeded* but leaves the original
  position target commanded. A position-only gripper then keeps squeezing at whatever force that
  target produces, indefinitely. Cancelling the goal does call `set_hold_position()`.
  - Fix: on a stall, hold the current position (or `current + small offset` for a set grip force)
    instead of the original target.
  - Workaround: cancel the goal after contact (see README TODO).

## Licensing

- [ ] **xiayip/rebot_arm_rs_ros2**, **xiayip/shared_can_hardware**, **xiayip/zephyr_controllers**:
  no LICENSE file (the package.xml `<license>` tags aren't a grant). Ask the author to add one.

## Behaviour (Seeed driver, no longer used here)

- [ ] **Seeed-Projects/reBotArmController_ROS2**: `ros_actions.execute_follow_joint_trajectory`
  steps through waypoints, sending each as a position target with zero velocity feedforward. The
  500 Hz control loop also skips cycles while `set_joint_position_target` holds the lock. Result:
  jerky MoveIt execution that overruns MoveIt's duration monitor.
  - Fix: interpolate by time and send q and qd each cycle.
- [ ] **Seeed-Projects/reBotArmController_ROS2**: node shutdown (Ctrl-C) runs `safe_home`, which
  calls `start_endpos_control` and re-enables motors that the user had just disabled. The arm
  lifts, then drops when the process exits.
- [ ] **vectorBH6/reBotArm_control_py**: `rebotarm_endpose_controller._loop_cb` multiplies the
  J2/J3 gravity feedforward by a hard-coded 1.55. On an RS arm resting on its stop, this lifts the
  arm about 0.01–0.02 rad when it enables.
