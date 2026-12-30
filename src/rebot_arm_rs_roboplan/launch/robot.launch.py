"""ros2_control bringup for the Seeed reBot Arm B601-RS (PickNik RobStride driver).

Uses PickNik's robstride_hardware_interface and kdl_gravity_compensation_controller.

Args:
- use_mock_hardware (default false): swap RobstrideHardware for mock_components/GenericSystem.
- can_interface (default can0): SocketCAN bus for all 7 motors.
- torque_enable (default true): false brings the arm up readable and limp for inspection.
- activate_trajectory_controller (default false): true activates JTC + gripper controller;
  false spawns them inactive (HOLD / inspect mode).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = Path(get_package_share_directory("rebot_arm_rs_roboplan"))
URDF_XACRO = HERE / "urdf" / "rebot_arm_rs.urdf.xacro"
CONTROLLERS = HERE / "config" / "controllers.yaml"
RELAX_POSES = HERE / "config" / "relax_safe_poses.yaml"


def generate_launch_description():
    use_mock = LaunchConfiguration("use_mock_hardware")
    activate_jtc = LaunchConfiguration("activate_trajectory_controller")

    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"), " ", str(URDF_XACRO),
            " use_mock_hardware:=", use_mock,
            " can_interface:=", LaunchConfiguration("can_interface"),
            " torque_enable:=", LaunchConfiguration("torque_enable"),
            " relax_safe_poses_file:=", str(RELAX_POSES),
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_mock_hardware", default_value="false"),
        DeclareLaunchArgument("can_interface", default_value="can0"),
        DeclareLaunchArgument("torque_enable", default_value="true"),
        DeclareLaunchArgument("activate_trajectory_controller", default_value="false"),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            output="screen",
            parameters=[str(CONTROLLERS)],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
        ),
        # KDL gravity compensation claims hardware effort interfaces (real hardware only).
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=["gravity_compensation_controller", "-c", "/controller_manager"],
            condition=UnlessCondition(use_mock),
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=["rebot_arm_rs_trajectory_controller", "-c", "/controller_manager"],
            condition=IfCondition(activate_jtc),
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=["rebot_arm_rs_trajectory_controller", "--inactive", "-c", "/controller_manager"],
            condition=UnlessCondition(activate_jtc),
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=["rebot_arm_rs_gripper_controller", "-c", "/controller_manager"],
            condition=IfCondition(activate_jtc),
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=["rebot_arm_rs_gripper_controller", "--inactive", "-c", "/controller_manager"],
            condition=UnlessCondition(activate_jtc),
        ),
    ])
