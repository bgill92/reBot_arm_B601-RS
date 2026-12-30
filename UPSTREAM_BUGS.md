# Upstream bugs

Bugs found in third-party dependencies currently used by this repo, to turn into upstream issues or
PRs. Workarounds in this repo are listed so they can be removed once a fix lands.

## Blocking builds

- [ ] **prefix-dev/pixi-build-backends** `pixi-build-ros` (pixi 0.77.1): with
  `[package.build.source] path = "../somewhere"`, workspace sibling discovery resolves
  `<depend>` names relative to the *manifest* directory instead of the source directory, and does
  not auto-discover cross-repo sibling packages.
  - Workaround: `external_packages/overrides/{robstride_hardware_interface,mujoco_3d_lidar,mujoco_ros2_control_plugins,mujoco_ros2_control}/pixi.toml`
    list their cross-repo / cross-subdir sibling dependencies explicitly.
- [ ] **prefix-dev/pixi-build-backends** `pixi-build-ros`: bundled RoboStack rosdep map does not
  map `patchelf` (declared as `<buildtool_depend>patchelf</buildtool_depend>` by
  `pal-robotics/mujoco_vendor`), causing `pixi-build-ros` to look for nonexistent `ros-jazzy-patchelf`.
  - Fix: add `patchelf: { conda: [patchelf] }` to RoboStack's rosdep mapping.
  - Workaround: `external_packages/overrides/mujoco_vendor/pixi.toml` sets
    `[package.build.config] extra-package-mappings = [{ patchelf = { conda = ["patchelf"] } }]`.
- [ ] **prefix-dev/pixi** `pixi_build_backend` (`pixi-build-ros` 0.8.2, pixi 0.77.1):
  `crates/pixi_build_backend/src/tools.rs:463` panics with an unsigned underflow
  (`end byte index ... is out of bounds for string of length 260`) when the workspace path plus
  `.pixi/build/work/<pkg>-<hash>` exceeds conda's 260-byte prefix placeholder budget (triggered by
  `ros-jazzy-kdl-gravity-compensation-controller` in deep git worktrees).
  - Fix: guard the prefix-length subtraction against underflow (or return a clear error).
  - Workaround: `.pixi/config.toml` sets `detached-environments = true` so `.pixi/build/work`
    lives under the shorter cache path.
- [ ] **xiayip/rebot_arm_rs_ros2** `rebot_arm_rs_description`: `package.xml` declares
  `<exec_depend>shared_can_ros2</exec_depend>` even for description/mesh-only consumers, preventing
  the package from being built by `pixi-build-ros` without the xiayip `shared_can_hardware` stack.
  - Fix: split pure visual/collision mesh assets from `<ros2_control>` xacros that depend on
    `shared_can_ros2`.
  - Workaround: `external_packages/rebot_arm_rs_ros2` is kept unbuilt as a mesh-only submodule;
    `src/rebot_arm_rs_roboplan/CMakeLists.txt` installs only its `meshes/` and `LICENSES/`
    directories directly into `share/rebot_arm_rs_roboplan`.

- [ ] **pal-robotics/mujoco_vendor** `0.1.3` under `pixi-build-ros` / rattler-build: the
  `install(CODE ... create_symlink)` block creating `lib/mujoco_vendor/*` symlinks does not survive
  conda packaging, so `ros2 run mujoco_vendor <exe>` reports `No executable found` even though
  binaries exist under `$CONDA_PREFIX/opt/mujoco_vendor/bin/`.
  - Workaround: `pixi run sim-studio` invokes `$CONDA_PREFIX/opt/mujoco_vendor/bin/mujoco_studio`
    directly with `--model_file=...`.

## Usability

- [ ] **ros-controls/ros2_controllers** `parallel_gripper_action_controller` (Jazzy):
  with `allow_stalling: true`, a stall returns the goal as *succeeded* but leaves the original
  position target commanded. A position-only gripper then keeps squeezing at whatever force that
  target produces, indefinitely. Cancelling the goal does call `set_hold_position()`.
  - Fix: on a stall, hold the current position (or `current + small offset` for a set grip force)
    instead of the original target.
  - Workaround: cancel the goal after contact (see README TODO).

## Licensing

- [ ] **xiayip/rebot_arm_rs_ros2** (used only for STL meshes under `rebot_arm_rs_description/`):
  no root `LICENSE` file in the repository (`rebot_arm_rs_description/package.xml` lists
  `Apache-2.0` + `CERN-OHL-W-2.0` and ships `LICENSES/CERN-OHL-W-2.0.txt` for the official Seeed
  gripper hardware assets). Ask the author to add a root `LICENSE` file.
