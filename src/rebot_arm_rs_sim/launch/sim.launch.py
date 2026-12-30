"""MuJoCo 4.2.0 physics simulation bringup for the Seeed reBot Arm B601-RS.

Delegates to rebot_arm_rs_roboplan/launch/robot.launch.py with hardware_interface
switched to mujoco_ros2_control/MujocoSystemInterface and the build-generated
rebot_arm_rs_sim/mujoco/scene.xml model.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration

ROBOPLAN_SHARE = Path(get_package_share_directory("rebot_arm_rs_roboplan"))
SIM_SHARE = Path(get_package_share_directory("rebot_arm_rs_sim"))
DEFAULT_SCENE = SIM_SHARE / "mujoco" / "scene.xml"


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("initial_keyframe", default_value="default"),
        DeclareLaunchArgument("mujoco_model", default_value=str(DEFAULT_SCENE)),
        DeclareLaunchArgument("activate_trajectory_controller", default_value="true"),
        IncludeLaunchDescription(
            str(ROBOPLAN_SHARE / "launch" / "robot.launch.py"),
            launch_arguments={
                "use_mujoco": "true",
                "use_mock_hardware": "false",
                "headless": LaunchConfiguration("headless"),
                "initial_keyframe": LaunchConfiguration("initial_keyframe"),
                "mujoco_model": LaunchConfiguration("mujoco_model"),
                "activate_trajectory_controller": LaunchConfiguration("activate_trajectory_controller"),
            }.items(),
        ),
    ])
