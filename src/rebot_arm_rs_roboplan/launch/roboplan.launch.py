"""roboplan planner demo on mock hardware (experimental; see README).

mock:=true (default) also starts xiayip's bringup (mock hardware, trajectory
controller active) via robot.launch.py.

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
MOVEIT_SHARE = Path(get_package_share_directory("rebot_arm_rs_moveit"))
# Same model robot.launch.py / moveit.launch.py use; only the ros2_control tag differs.
URDF_XACRO = MOVEIT_SHARE / "urdf" / "rebot_arm_rs_gripper.urdf.xacro"
SRDF = MOVEIT_SHARE / "config" / "rebot_arm_rs.srdf"


def generate_launch_description():
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", str(URDF_XACRO), " use_mock_hardware:=true"]),
        value_type=str,
    )
    return LaunchDescription([
        DeclareLaunchArgument("mock", default_value="true"),
        IncludeLaunchDescription(
            str(MOVEIT_SHARE / "launch" / "robot.launch.py"),
            launch_arguments={"use_mock_hardware": "true", "activate_trajectory_controller": "true"}.items(),
            condition=IfCondition(LaunchConfiguration("mock")),
        ),
        Node(package="rebot_arm_rs_roboplan", executable="planner_node", output="screen",
             parameters=[{
                 "urdf": robot_description,
                 "srdf": str(SRDF),
                 "joint_limits": str(HERE / "config" / "roboplan_joint_limits.yaml"),
             }]),
        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", str(HERE / "config" / "roboplan.rviz")],
             parameters=[{"robot_description": robot_description}]),
    ])