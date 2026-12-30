"""Viser web control UI for rebot_arm_rs_roboplan (mock hardware by default).

mock:=true (default) starts xiayip's mock bringup via robot.launch.py and serves
the interactive Viser browser UI at http://<host>:<port>.

mock:=false assumes `pixi run real activate_trajectory_controller:=true` is
already running and connects only the Viser UI + planner node to it.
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
MOVEIT_SHARE = Path(get_package_share_directory("rebot_arm_rs_moveit"))
URDF_XACRO = MOVEIT_SHARE / "urdf" / "rebot_arm_rs_gripper.urdf.xacro"
SRDF = MOVEIT_SHARE / "config" / "rebot_arm_rs.srdf"


def generate_launch_description():
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", str(URDF_XACRO), " use_mock_hardware:=true"]),
        value_type=str,
    )
    return LaunchDescription([
        DeclareLaunchArgument("mock", default_value="true"),
        DeclareLaunchArgument("host", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="8080"),
        DeclareLaunchArgument("windowless", default_value="false"),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("camera_fps", default_value="15.0"),
        DeclareLaunchArgument("velocity_scale", default_value="0.2"),
        DeclareLaunchArgument("acceleration_scale", default_value="0.2"),
        IncludeLaunchDescription(
            str(MOVEIT_SHARE / "launch" / "robot.launch.py"),
            launch_arguments={"use_mock_hardware": "true", "activate_trajectory_controller": "true"}.items(),
            condition=IfCondition(LaunchConfiguration("mock")),
        ),
        Node(
            package="rebot_arm_rs_roboplan",
            executable="viser_node",
            output="screen",
            parameters=[{
                "urdf": robot_description,
                "srdf": str(SRDF),
                "joint_limits": str(HERE / "config" / "roboplan_joint_limits.yaml"),
                "host": LaunchConfiguration("host"),
                "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
                "windowless": ParameterValue(LaunchConfiguration("windowless"), value_type=bool),
                "camera": ParameterValue(LaunchConfiguration("camera"), value_type=bool),
                "camera_fps": ParameterValue(LaunchConfiguration("camera_fps"), value_type=float),
                "velocity_scale": ParameterValue(LaunchConfiguration("velocity_scale"), value_type=float),
                "acceleration_scale": ParameterValue(LaunchConfiguration("acceleration_scale"), value_type=float),
            }],
        ),
    ])
