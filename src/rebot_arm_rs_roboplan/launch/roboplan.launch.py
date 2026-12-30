"""RoboPlan planner + RViz for the reBot B601-RS (mock hardware by default).

mock:=true (default) starts robot.launch.py in mock mode with trajectory and
gripper controllers active.

mock:=false assumes `pixi run real activate_trajectory_controller:=true` is
already running and only starts the planner node + RViz against it.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = Path(get_package_share_directory("rebot_arm_rs_roboplan"))
URDF = HERE / "urdf" / "rebot_arm_rs.urdf.xacro"
SRDF = HERE / "config" / "rebot_arm_rs.srdf"
JOINT_LIMITS = HERE / "config" / "roboplan_joint_limits.yaml"


def generate_launch_description():
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", str(URDF), " use_mock_hardware:=true"]),
        value_type=str,
    )
    return LaunchDescription([
        DeclareLaunchArgument("mock", default_value="true"),
        IncludeLaunchDescription(
            str(HERE / "launch" / "robot.launch.py"),
            launch_arguments={"use_mock_hardware": "true", "activate_trajectory_controller": "true"}.items(),
            condition=IfCondition(LaunchConfiguration("mock")),
        ),
        Node(
            package="rebot_arm_rs_roboplan",
            executable="planner_node",
            output="screen",
            parameters=[{
                "urdf": robot_description,
                "srdf": str(SRDF),
                "joint_limits": str(JOINT_LIMITS),
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", str(HERE / "config" / "roboplan.rviz")],
            parameters=[{"robot_description": robot_description}],
        ),
    ])
