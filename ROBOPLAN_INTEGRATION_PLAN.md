# Replace MoveIt2 with RoboPlan (open-planning/roboplan) — integration plan + mock spike

> Status: implemented 2026-12-18 (mock spike). Deviations from the text below are recorded at the end.

## Goal

Establish whether [open-planning/roboplan](https://github.com/open-planning/roboplan)
(Pinocchio-based classical motion planner; IK, RRT/CON-CBiRRT-style sampling, Cartesian
planning, TOPP-RA timing; MIT, actively developed, ROS 2 Jazzy + pixi/RoboStack native) can
generate trajectories and drive the reBot Arm B601-RS as a credible replacement for MoveIt 2,
proven end-to-end on mock hardware with minimal new code, while keeping ros2_control as the
hardware layer. The MoveIt stack stays fully working; roboplan is added alongside it.

## Verdict the research already produced

(Keep as context in an `UPSTREAM_BUGS.md`-style note or the plan PR description.)

- **The VLM/LLM "RoboPlan" paper does not exist** — the real RoboPlan is a non-AI motion-planning
  library. Task/LLM autonomy is out of scope; if wanted later it is a separate layer above
  roboplan skills (roboplan explicitly has no "task composition" layer yet).
- **roboplan ↔ this stack is a near-perfect fit**: ros2_control `FollowJointTrajectory` +
  `/joint_states` + URDF/SRDF are exactly its integration surface; same pixi/conda-forge
  workflow; Jazzy is a primary target. Estimated effort: **~1–2 dev-days for the mock spike,
  +0.5 day hardware bring-up session**. Pre-1.0 API churn and no execution-time collision
  monitoring are the main caveats.
- **SDK path (drop ros2_control) evaluated and rejected for now**: no official vendor arm SDK
  exists. RobStride's official SDK (`robstride-dynamics`, PyPI, MIT) is motor-level Python only;
  the Seeed-endorsed no-ROS stack (MotorBridge + `reBotArm_control_py` Pinocchio kinematics
  [no license file] + `LAN-GER/rebot_control` MIT loop [no software joint limits]) could drive
  the bus, but you would re-write trajectory generation, joint-limit/workspace enforcement,
  enable confirmation (RobStride enables are unacked), fault clearing, gripper calibration, and
  lose mock hardware + the driver's pre-enable safety checks. Estimated **1–2+ weeks with
  unresolved safety gaps** (e.g. `CAN_TIMEOUT` bus-loss behavior unverified on this firmware).
  Revisit only after the roboplan path pays off or if leaving ROS becomes a hard requirement.

## Non-Goals

- LLM/VLM task autonomy ("pick up the red cube") — no such open-source "RoboPlan" exists; a
  skill/agent layer would be separate future work.
- Removing MoveIt 2 from the repo, or any benchmarking harness (functional spike only, per user).
- Any no-ROS/direct-SDK implementation (verdict above is documentation only).
- Running anything against the real arm — all hardware commands are handed to the user
  (AGENTS.md).

## Changes

### Environment (`pixi.toml`)

Add `roboplan-python` from conda-forge to `[dependencies]` (channel already present; Python
pinned 3.12.*). If solver conflicts arise with RoboStack/pinocchio (the known pixi-build-variant
sensitivity in this repo), fallback = source-build roboplan core via an
`external_packages/overrides/` wrapper and record it in `UPSTREAM_BUGS.md`.

### New package `src/rebot_arm_rs_roboplan/` (ament_python, MIT `package.xml`, built by the existing `pixi run build` colcon task)

- `planner_node.py` (rclpy, ~200 lines, modeled on roboplan-ros's `plan_and_execute_node.py`,
  adapted rather than vendored): builds a roboplan `Scene` from `/robot_description` + our SRDF
  (`arm` group, base → `gripper_tcp` tip), subscribes to `/joint_states` (de-duplicate: two
  publishers exist — trust `joint_state_broadcaster` values), exposes a simple plan-to-pose +
  execute interface (rclpy action or service), and sends the full 7-joint trajectory to
  `/velocity_scaling_joint_trajectory/follow_joint_trajectory`.
- **Gripper**: no `GripperCommand` controller — joint7 rides in the same trajectory, normalized
  **0 = open / 1 = closed** with this unit's existing URDF endpoints. The node's open/close
  helpers interpolate joint7 waypoints into the arm trajectory.
- `config/roboplan_joint_limits.yaml`: velocity/acceleration for TOPP-RA. These limits exist
  nowhere in the current configs — author conservative values (start ≈1.0 rad/s arm joints, slow
  gripper), sourced from the RS-06/RS-00 manuals where available; flagged for re-derivation
  before real use.
- `launch/roboplan.launch.py`: includes `robot.launch.py` (`mock_hardware:=true` by default),
  `controller_manager` spawn of `joint_state_broadcaster` + `velocity_scaling_joint_trajectory`,
  the planner node, and RViz with a JointState + marker display (reuse `moveit.rviz` minus MoveIt
  plugins, or a minimal new config — implementer's choice).

### Pixi tasks

`pixi run roboplan` (mock planner demo). A `roboplan-real` variant is *not* created; real-hardware
use = the existing `pixi run real activate_trajectory_controller:=true` plus the planner node,
documented in README as user-executed commands.

### Docs

README section "Planning with roboplan (experimental)" — mock usage, the hardware hand-off
sequence, the safety notes (driver never disables motors; safe stop = cut 48 V; first moves
small), and the SDK-path research verdict with source links.

## Rollback / Recovery

- Trigger: roboplan breaks the shared environment (conda solve conflict) or confuses the hardware
  bring-up.
- Recovery: roboplan is strictly additive — remove the pixi dependency and
  `src/rebot_arm_rs_roboplan/`; `pixi run moveit` / `real` are untouched and remain the
  known-good path.
- Recovery check: `pixi run moveit` plans and executes on mock exactly as before.

## Verification

- `pixi install` resolves with `roboplan-python` in the env (Python 3.12, linux-64);
  `python -c "import roboplan"` succeeds inside `pixi run bash`.
- Mock end-to-end: `pixi run roboplan` starts mock hardware; send a joint-space goal and a
  Cartesian pose goal → plans, executes through the JTC action, `/joint_states` reaches the goal
  within tolerance; RViz shows the moving robot.
- Gripper: open/close helpers produce monotonic joint7 segments in executed trajectories
  (0 → 1 → 0).
- Negative case: an infeasible/limited Cartesian target returns a clean failure (no crash, no
  motor command sent).
- Collision sanity: a self-collision-reaching plan is rejected using SRDF collision pairs.
- Hardware (executed by the user, not agents): `pixi run real` in HOLD →
  `activate_trajectory_controller:=true` → one small joint-space plan first, then a small
  Cartesian move; abort = 48 V off (driver never disables motors).

## Assumptions

- `roboplan-python` conda-forge package is compatible with this env's Python 3.12 / glibc 2.39 /
  GCC 15 variants; the source-build fallback applies otherwise.
- roboplan-ros is *not* vendored; its `plan_and_execute_node.py` is used as a read-only
  reference (API may churn pre-1.0 — pin `roboplan-python` to a specific version).
- Execution safety during roboplan runs equals "JTC position tracking + pre-planned collision
  checking"; MoveIt's execution-time monitoring is intentionally given up in the spike, and this
  is stated in the README.
- TOPP-RA limits start conservative and are hardware-tunable; no per-unit motor endpoint changes
  are made in this spike.

## Implementation notes (deviations, user-approved 2026-12-18)

1. **Execution path.** No `velocity_scaling_joint_trajectory` controller exists in this stack, and
   joint7's command interface is owned by `rebot_arm_rs_gripper_controller`
   (`parallel_gripper_action_controller/GripperActionController`, `ParallelGripperCommand` action).
   A 7-joint JTC would claim-conflict with it. Instead: arm trajectories (joint1–6, the SRDF `arm`
   group) go to `/rebot_arm_rs_trajectory_controller/follow_joint_trajectory`; gripper open/close
   helpers send `ParallelGripperCommand` goals (position 0/1, velocity 0.25) to
   `/rebot_arm_rs_gripper_controller/gripper_cmd`. Joint7 does not ride in the arm trajectory.
2. **Package type.** `ament_cmake`, not `ament_python`: the plan's "rclpy action or service"
   interface (`PlanAndExecute.action`) needs rosidl generation.
3. **Version pin.** `roboplan-python ==0.8.0` (not 0.9.0): 0.9.0 requires octomap ≥2.0.1, which
   conflicts with `ros-jazzy-geometric-shapes` (octomap 1.10.x) pulled in by the MoveIt stack.
   0.8.0 is the newest that co-solves; noted in `pixi.toml` and the README.
4. **RViz.** Minimal new `config/roboplan.rviz` (Grid + RobotModel from the `robot_description`
   parameter), not a stripped `moveit.rviz`.
5. Verification extras: joint limits and target-pose frames are validated with clean failure
   messages before planning; the whole timed trajectory is re-checked for self-collision
   (`hasCollisionsAlongPath`) before execution; RRT rejects collision-reached goals itself.
