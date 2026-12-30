#!/usr/bin/env python3
"""Experimental roboplan planner for the reBot B601-RS (mock spike, see README).

Plans collision-free trajectories with roboplan (Pinocchio) and executes them
through the existing ros2_control stack:

- arm goals   -> /rebot_arm_rs_trajectory_controller/follow_joint_trajectory
                 (joint1..joint6, the SRDF "arm" group = exactly the JTC's joints)
- gripper     -> /rebot_arm_rs_gripper_controller/gripper_cmd
                 (ParallelGripperCommand on the normalized gripper_command_joint,
                 0 = open .. 1 = closed; the JTC does not command joint7)

Interface:
- action  plan_and_execute : joint_positions (6) or target_pose (gripper_tcp in
  base_link frame); plans, collision-checks the whole trajectory, executes.
- service gripper (SetBool): data=true closes, false opens the gripper.

Deviations from ROBOPLAN_INTEGRATION_PLAN.md (user-approved): no
velocity_scaling_joint_trajectory exists in this stack, and joint7 rides its own
ParallelGripperCommand controller, so joint7 is NOT part of the executed arm
trajectory.
"""

import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient, ActionServer, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory as JointTrajectoryMsg
from trajectory_msgs.msg import JointTrajectoryPoint

import roboplan.cartesian_planning as cartesian_planning
import roboplan.core as core
import roboplan.rrt as rrt
import roboplan.toppra as toppra

from rebot_arm_rs_roboplan.action import PlanAndExecute

_MOVEIT_SHARE = get_package_share_directory("rebot_arm_rs_moveit")


class PlanningError(RuntimeError):
    """A goal could not be planned or checked; nothing was sent to the arm."""


def _pose_to_tform(pose: Pose) -> np.ndarray:
    tform = np.eye(4)
    tform[:3, :3] = _quat_to_rot(pose.orientation)
    tform[:3, 3] = (pose.position.x, pose.position.y, pose.position.z)
    return tform


def _quat_to_rot(q) -> np.ndarray:
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _rot_angle_error(rot_a: np.ndarray, rot_b: np.ndarray) -> float:
    cos = (np.trace(rot_a.T @ rot_b) - 1.0) / 2.0
    return float(np.arccos(np.clip(cos, -1.0, 1.0)))


class RoboplanPlanner(Node):
    def __init__(self):
        super().__init__("roboplan_planner")
        self.declare_parameter("urdf", "")  # processed URDF text; launch runs xacro
        self.declare_parameter("srdf", str(Path(_MOVEIT_SHARE) / "config" / "rebot_arm_rs.srdf"))
        self.declare_parameter(
            "joint_limits",
            str(Path(get_package_share_directory("rebot_arm_rs_roboplan")) / "config" / "roboplan_joint_limits.yaml"),
        )
        self.declare_parameter("group", "arm")
        self.declare_parameter("tip_frame", "gripper_tcp")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("gripper_joint", "gripper_command_joint")
        self.declare_parameter("gripper_velocity", 0.25)  # normalized rate, [0, 1]/s
        self.declare_parameter("max_planning_time", 5.0)
        self.declare_parameter("rrt_max_nodes", 10000)
        self.declare_parameter("cartesian_waypoints", 20)
        self.declare_parameter("cartesian_pose_tolerance", 0.02)  # m, achieved-vs-target
        self.declare_parameter("trajectory_action", "/rebot_arm_rs_trajectory_controller/follow_joint_trajectory")
        self.declare_parameter("gripper_action", "/rebot_arm_rs_gripper_controller/gripper_cmd")

        self._group = self.get_parameter("group").value
        self._tip_frame = self.get_parameter("tip_frame").value
        self._base_frame = self.get_parameter("base_frame").value
        self._gripper_joint = self.get_parameter("gripper_joint").value

        self._build_scene()
        self.group_joints = list(self.scene.getJointGroupInfo(self._group).joint_names)

        # Two /joint_states publishers exist (bringup's own + joint_state_broadcaster);
        # both carry the same hardware state, so keep the newest value per joint name.
        self._latest: dict[str, float] = {}
        self.create_subscription(JointState, "/joint_states", self._joint_states_cb, 50)

        # Reentrant groups: the action/service callbacks below block while waiting
        # for action results, and a MUTEX-group client waitable could never execute
        # behind them (the gripper service would deadlock until its deadline).
        client_group = ReentrantCallbackGroup()
        self._jtc_client = ActionClient(self, FollowJointTrajectory, self.get_parameter("trajectory_action").value,
                                        callback_group=client_group)
        self._gripper_client = ActionClient(self, ParallelGripperCommand, self.get_parameter("gripper_action").value,
                                            callback_group=client_group)
        self._action_server = ActionServer(
            self, PlanAndExecute, "plan_and_execute", self._execute_goal, cancel_callback=self._cancel_goal
        )
        self.create_service(SetBool, "gripper", self._gripper_cb)
        self.get_logger().info(
            f"roboplan planner ready: group '{self._group}' joints={self.group_joints}, "
            f"tip={self._tip_frame}, executing via {self.get_parameter('trajectory_action').value}"
        )

    # ------------------------------------------------------------------ scene

    def _build_scene(self):
        urdf_text = self.get_parameter("urdf").value
        if not urdf_text:
            raise RuntimeError("parameter 'urdf' is empty; launch roboplan.launch.py or pass the processed URDF")
        with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as handle:
            handle.write(urdf_text)
            urdf_path = handle.name
        description = core.loadUrdfSceneDescription(
            urdf_path, package_paths=[get_package_prefix("rebot_arm_rs_description")]
        )
        self.scene = core.Scene("rebot_arm_rs", description)
        self.scene.importJointLimitsFromConfig(core.loadJointLimitsConfig(self.get_parameter("joint_limits").value))
        self.scene.importSrdf(Path(self.get_parameter("srdf").value).read_text())

    def _joint_states_cb(self, msg: JointState):
        for name, position in zip(msg.name, msg.position):
            self._latest[name] = position

    def _full_q(self, group_q: np.ndarray) -> np.ndarray:
        """Full scene configuration (group joints + current gripper value)."""
        joints = self.scene.getJointNames()
        q = np.empty(len(joints))
        for i, name in enumerate(joints):
            if name in self.group_joints:
                q[i] = group_q[self.group_joints.index(name)]
            elif name == self._gripper_joint:
                q[i] = self._require(self._latest.get(name), name)
            else:
                raise PlanningError(f"unexpected joint {name!r} in scene")
        return q

    def _current_group_q(self) -> np.ndarray:
        return np.array([self._require(self._latest.get(j), j) for j in self.group_joints])

    def _require(self, value, name: str) -> float:
        if value is None or not np.isfinite(value):
            raise PlanningError(f"no valid /joint_states value for {name!r}; is the stack running?")
        return float(value)

    # ---------------------------------------------------------------- planning

    def _plan(self, goal: PlanAndExecute.Goal) -> core.JointTrajectory:
        if goal.joint_positions:
            return self._plan_joint(np.asarray(goal.joint_positions, dtype=float))
        return self._plan_cartesian(goal.target_pose)

    def _plan_joint(self, goal_q: np.ndarray) -> core.JointTrajectory:
        if goal_q.shape != (len(self.group_joints),):
            raise PlanningError(
                f"joint_positions must have {len(self.group_joints)} entries ({self.group_joints}), "
                f"got {goal_q.shape[0]}"
            )
        if not np.all(np.isfinite(goal_q)):
            raise PlanningError("joint_positions contains NaN/inf")
        lo, hi = self.scene.getPositionLimitVectors()
        for name, value, lower, upper in zip(self.group_joints, goal_q, lo, hi):
            if not lower <= value <= upper:
                raise PlanningError(f"goal {name}={value:.3f} outside joint limits [{lower:.3f}, {upper:.3f}]")
        q_start = self._current_group_q()
        self.scene.setJointPositions(self._full_q(q_start))
        options = rrt.RRTOptions(
            group_name=self._group,
            max_nodes=self.get_parameter("rrt_max_nodes").value,
            max_planning_time=self.get_parameter("max_planning_time").value,
            collision_check_step_size=0.02,
        )
        path = rrt.RRT(self.scene, options).plan(
            core.JointConfiguration(self.group_joints, q_start),
            core.JointConfiguration(self.group_joints, goal_q),
        )
        if len(path.positions) < 2:
            raise PlanningError("RRT found no collision-free path (goal blocked or unreachable?)")
        return self._parameterize(path)

    def _plan_cartesian(self, pose_stamped) -> core.JointTrajectory:
        frame = pose_stamped.header.frame_id
        if frame not in ("", self._base_frame, "world"):
            raise PlanningError(f"target_pose frame {frame!r} not supported; use '{self._base_frame}'")
        q_start = self._current_group_q()
        self.scene.setJointPositions(self._full_q(q_start))
        t_start = self.scene.forwardKinematics(self._full_q(q_start), self._tip_frame)
        t_goal = _pose_to_tform(pose_stamped.pose)
        count = max(2, self.get_parameter("cartesian_waypoints").value)
        tforms = [core.interpolatePose(t_start, t_goal, i / (count - 1)) for i in range(count)]
        # One segment: base -> tip, interpolated waypoints.
        path = core.CartesianPath([self._base_frame], [self._tip_frame], [tforms])
        options = cartesian_planning.CartesianPlannerOptions(group_name=self._group)
        # The cartesian planner wants the FULL model configuration (nq = 7, incl. gripper).
        trajectory = cartesian_planning.CartesianPathPlanner(self.scene, options).plan(
            path, core.JointConfiguration(self.scene.getJointNames(), self._full_q(q_start))
        )
        positions = np.asarray(trajectory.positions)
        if positions.size == 0:
            raise PlanningError("cartesian planner returned an empty trajectory (target unreachable?)")
        # OInK can stall short of the target; reject instead of executing a partial move.
        t_end = self.scene.forwardKinematics(self._full_q(positions[-1]), self._tip_frame)
        pos_error = float(np.linalg.norm(t_end[:3, 3] - t_goal[:3, 3]))
        rot_error = _rot_angle_error(t_end[:3, :3], t_goal[:3, :3])
        tolerance = self.get_parameter("cartesian_pose_tolerance").value
        if pos_error > tolerance or rot_error > 0.05:
            raise PlanningError(
                f"cartesian target not reached (position error {pos_error:.3f} m > {tolerance} m, "
                f"orientation error {rot_error:.3f} rad); target likely outside the workspace"
            )
        return trajectory

    def _parameterize(self, path: core.JointPath) -> core.JointTrajectory:
        parameterizer = toppra.PathParameterizerTOPPRA(self.scene, self._group)
        return parameterizer.generate(path, toppra.TOPPRAOptions(dt=0.01))

    def _collides(self, trajectory: core.JointTrajectory) -> bool:
        """Post-hoc self-collision check of the whole timed trajectory (SRDF pairs)."""
        positions = np.asarray(trajectory.positions)
        for i in range(len(positions) - 1):
            if core.hasCollisionsAlongPath(self.scene, self._full_q(positions[i]), self._full_q(positions[i + 1]), 0.02):
                return True
        return False

    # -------------------------------------------------------------- execution

    def _to_message(self, trajectory: core.JointTrajectory) -> JointTrajectoryMsg:
        msg = JointTrajectoryMsg()
        msg.joint_names = list(trajectory.joint_names)
        positions = np.asarray(trajectory.positions)
        velocities = np.asarray(trajectory.velocities)
        times = np.asarray(trajectory.times)
        for i, t in enumerate(times):
            point = JointTrajectoryPoint()
            sec, frac = divmod(float(t), 1.0)
            point.time_from_start.sec = int(sec)
            point.time_from_start.nanosec = int(frac * 1e9)
            point.positions = positions[i].tolist()
            point.velocities = velocities[i].tolist()
            msg.points.append(point)
        return msg

    def _execute_goal(self, goal_handle):
        result = PlanAndExecute.Result()
        try:
            trajectory = self._plan(goal_handle.request)
            if self._collides(trajectory):
                raise PlanningError("planned trajectory collides with itself (SRDF pairs); refusing to execute")
        except PlanningError as error:
            self.get_logger().warn(f"plan rejected: {error}")
            result.success = False
            result.message = str(error)
            goal_handle.abort()
            return result
        except Exception as error:  # roboplan raises various internal errors on infeasible goals
            self.get_logger().warn(f"planning failed: {error}")
            result.success = False
            result.message = f"planning failed: {error}"
            goal_handle.abort()
            return result

        try:
            result.message = self._execute(trajectory, goal_handle)
            result.success = result.message == "executed"
        except Exception as error:  # includes a canceled-or-dead action client mid-execution
            import traceback
            self.get_logger().warn(f"execution failed: {type(error).__name__}: {error}\n{traceback.format_exc()}")
            result.success = False
            result.message = f"execution failed: {error}"
        if result.success:
            goal_handle.succeed()
        elif "canceled" in result.message:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    def _execute(self, trajectory: core.JointTrajectory, goal_handle) -> str:
        """Send the trajectory to the JTC and wait; raises on infrastructure failure."""
        msg = self._to_message(trajectory)
        self.get_logger().info(f"plan ok: {len(msg.points)} points, {msg.points[-1].time_from_start.sec + 1e-9 * msg.points[-1].time_from_start.nanosec:.2f} s; executing")
        if not self._jtc_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("trajectory controller action server unavailable")

        jtc_goal = FollowJointTrajectory.Goal()
        jtc_goal.trajectory = msg
        goal_future = self._jtc_client.send_goal_async(jtc_goal)
        jtc_handle = self._wait_for(goal_future, goal_handle)
        if goal_handle.is_cancel_requested:
            # Best effort: the JTC goal may have been accepted in the meantime.
            if goal_future.done() and goal_future.result() is not None:
                goal_future.result().cancel_goal_async()
            return "canceled before the trajectory goal was accepted"
        if not jtc_handle.accepted:
            raise RuntimeError("trajectory controller rejected the goal (see controller_manager log)")

        wrapper = self._wait_for(jtc_handle.get_result_async(), goal_handle)
        if goal_handle.is_cancel_requested:
            jtc_handle.cancel_goal_async()
            return "canceled during execution"
        if wrapper.status != GoalStatus.STATUS_SUCCEEDED:
            return f"trajectory controller returned {wrapper.status}"
        return "executed"

    def _wait_for(self, future, goal_handle):
        """Block until `future` resolves; None if a cancel request arrived first."""
        while not future.done():
            if goal_handle.is_cancel_requested:
                self.get_logger().warn("cancel requested")
                return None
            time.sleep(0.05)
        return future.result()

    def _cancel_goal(self, goal_handle):
        return GoalResponse.CANCEL

    # --------------------------------------------------------------- gripper

    def _gripper_cb(self, request, response):
        position = 1.0 if request.data else 0.0  # 0 = open, 1 = closed (normalized)
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self._gripper_joint]
        goal.command.position = [position]
        goal.command.velocity = [self.get_parameter("gripper_velocity").value]
        if not self._gripper_client.wait_for_server(timeout_sec=5.0):
            response.success = False
            response.message = "gripper action server unavailable"
            return response
        handle_future = self._gripper_client.send_goal_async(goal)
        deadline = time.monotonic() + 30.0
        while not handle_future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not handle_future.done():
            response.success = False
            response.message = "gripper goal not accepted in time"
            return response
        handle = handle_future.result()
        if not handle.accepted:
            response.success = False
            response.message = "gripper controller rejected the goal"
            return response
        result_future = handle.get_result_async()
        while not result_future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not result_future.done():
            handle.cancel_goal_async()
            response.success = False
            response.message = "gripper motion timed out"
            return response
        wrapper = result_future.result()
        outcome = wrapper.result
        response.success = wrapper.status == GoalStatus.STATUS_SUCCEEDED and outcome.reached_goal
        response.message = (
            f"{'closed' if request.data else 'opened'}"
            + ("" if response.success else f" (status {wrapper.status}, stalled={outcome.stalled})")
        )
        return response


def main():
    rclpy.init()
    node = RoboplanPlanner()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()