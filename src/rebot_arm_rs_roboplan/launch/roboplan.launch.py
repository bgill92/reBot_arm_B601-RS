"""RoboPlan planner + RViz for the reBot B601-RS (mock hardware by default).

- Default (mock:=true, sim:=false): starts robot.launch.py in mock mode.
- sim:=true: starts MuJoCo 4.2.0 simulation (rebot_arm_rs_sim/launch/sim.launch.py)
  and runs planner_node + RViz with use_sim_time:=true.
- mock:=false, sim:=false: assumes `pixi run real activate_trajectory_controller:=true`
  is already running and starts only the planner node + RViz against it.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = Path(get_package_share_directory("rebot_arm_rs_roboplan"))
URDF = HERE / "urdf" / "rebot_arm_rs.urdf.xacro"
SRDF = HERE / "config" / "rebot_arm_rs.srdf"
JOINT_LIMITS = HERE / "config" / "roboplan_joint_limits.yaml"


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ("true", "1", "yes", "on")


def _launch_setup(context):
    use_sim = _as_bool(LaunchConfiguration("sim").perform(context))
    use_mock = _as_bool(LaunchConfiguration("mock").perform(context))

    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", str(URDF), " hardware_interface:=mock"]),
        value_type=str,
    )

    actions = []
    if use_sim:
        sim_share = Path(get_package_share_directory("rebot_arm_rs_sim"))
        actions.append(
            IncludeLaunchDescription(
                str(sim_share / "launch" / "sim.launch.py"),
                launch_arguments={
                    "headless": LaunchConfiguration("headless"),
                    "initial_keyframe": LaunchConfiguration("initial_keyframe"),
                }.items(),
            )
        )
    elif use_mock:
        actions.append(
            IncludeLaunchDescription(
                str(HERE / "launch" / "robot.launch.py"),
                launch_arguments={"use_mock_hardware": "true", "activate_trajectory_controller": "true"}.items(),
            )
        )

    actions.extend([
        Node(
            package="rebot_arm_rs_roboplan",
            executable="planner_node",
            output="screen",
            parameters=[{
                "urdf": robot_description,
                "srdf": str(SRDF),
                "joint_limits": str(JOINT_LIMITS),
                "use_sim_time": use_sim,
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", str(HERE / "config" / "roboplan.rviz")],
            parameters=[{"robot_description": robot_description, "use_sim_time": use_sim}],
        ),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mock", default_value="true"),
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("initial_keyframe", default_value="default"),
        OpaqueFunction(function=_launch_setup),
    ])
