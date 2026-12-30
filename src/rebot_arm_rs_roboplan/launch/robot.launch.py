"""xiayip's rebot_arm_rs_bringup with our model (arm + official gripper + gripper_tcp).

Bringup only spawns the gripper controller when description_file is exactly its own gripper
filename, so it is spawned here instead (see UPSTREAM_BUGS.md).

Args pass through to bringup: use_mock_hardware, can_interface, activate_trajectory_controller.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

URDF = Path(get_package_share_directory("rebot_arm_rs_roboplan")) / "urdf" / "rebot_arm_rs_gripper.urdf.xacro"


def generate_launch_description():
    bringup = Path(get_package_share_directory("rebot_arm_rs_bringup")) / "launch" / "bringup.launch.py"
    args = {"use_mock_hardware": "false", "can_interface": "can0", "activate_trajectory_controller": "false"}
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in args.items()],
        IncludeLaunchDescription(
            str(bringup),
            launch_arguments={
                **{k: LaunchConfiguration(k) for k in args},
                "description_file": str(URDF),  # absolute path; bringup joins it onto its urdf dir
            }.items(),
        ),
        Node(package="controller_manager", executable="spawner", output="screen",
             arguments=["rebot_arm_rs_gripper_controller", "-c", "/controller_manager"]),
    ])
