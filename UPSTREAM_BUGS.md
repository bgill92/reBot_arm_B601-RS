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
