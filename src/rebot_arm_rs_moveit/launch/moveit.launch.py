"""MoveIt + RViz against xiayip's native ros2_control stack (rebot_arm_rs_ros2).

mock:=true  (default) also starts that stack on mock hardware.
mock:=false assumes `pixi run real` (robot.launch.py) is already running.

Kinematics, joint limits and OMPL configs come from Seeed's rebotarm_moveit_config; the robot
model is urdf/rebot_arm_rs_gripper.urdf.xacro (xiayip's arm + gripper + gripper_tcp); robot.launch.py
loads the same file so MoveIt, TF and /joint_states all agree.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    here = Path(get_package_share_directory("rebot_arm_rs_moveit"))
    # xiayip arm + official gripper + gripper_tcp; robot.launch.py loads the same file.
    urdf = here / "urdf" / "rebot_arm_rs_gripper.urdf.xacro"

    cfg = (
        MoveItConfigsBuilder("rebot_arm_rs", package_name="rebotarm_moveit_config")
        .robot_description(
            file_path=str(urdf),
            mappings={"use_mock_hardware": "true"},  # only the ros2_control tag differs; MoveIt ignores it
        )
        .robot_description_semantic(file_path=str(here / "config" / "rebot_arm_rs.srdf"))
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits_rs.yaml")
        .trajectory_execution(file_path=str(here / "config" / "moveit_controllers.yaml"))
        .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    params = cfg.to_dict()
    # Seeed's joint_limits_rs.yaml covers joint1-6 only; MoveIt's time parameterization also needs
    # an acceleration limit for the (normalized, 0 = open .. 1 = closed) gripper joint.
    params["robot_description_planning"]["joint_limits"]["gripper_command_joint"] = {
        "has_velocity_limits": True, "max_velocity": 1.0,
        "has_acceleration_limits": True, "max_acceleration": 2.0,
    }

    return LaunchDescription([
        DeclareLaunchArgument("mock", default_value="true"),
        IncludeLaunchDescription(
            str(here / "launch" / "robot.launch.py"),
            launch_arguments={"use_mock_hardware": "true", "activate_trajectory_controller": "true"}.items(),
            condition=IfCondition(LaunchConfiguration("mock")),
        ),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "world", "--child-frame-id", "base_link"]),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen", parameters=[params]),
        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", str(here / "config" / "moveit.rviz")], parameters=[params]),
    ])
