"""Launch dedicated Orbbec RGB-D camera driver + classical blue-ball perception stack."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ("true", "1", "yes", "on")


def _launch_setup(context):
    perc_share = Path(get_package_share_directory("rebot_arm_rs_perception"))
    roboplan_share = Path(get_package_share_directory("rebot_arm_rs_roboplan"))

    enable_camera = _as_bool(LaunchConfiguration("enable_camera").perform(context))
    enable_perception = _as_bool(LaunchConfiguration("enable_perception").perform(context))
    launch_rviz = _as_bool(LaunchConfiguration("rviz").perform(context))

    extrinsics_yaml = LaunchConfiguration("extrinsics_yaml").perform(context).strip()
    if not extrinsics_yaml:
        extrinsics_yaml = str(roboplan_share / "config" / "camera_extrinsics.yaml")

    perception_yaml = LaunchConfiguration("perception_yaml").perform(context).strip()
    if not perception_yaml:
        perception_yaml = str(perc_share / "config" / "perception.yaml")

    actions = []
    if enable_camera:
        actions.append(
            Node(
                package="rebot_arm_rs_perception",
                executable="orbbec_camera_node",
                output="screen",
                parameters=[{
                    "fps": ParameterValue(LaunchConfiguration("camera_fps"), value_type=float),
                    "extrinsics_yaml": extrinsics_yaml,
                    "publish_tf": True,
                }],
            )
        )

    if enable_perception:
        actions.append(
            Node(
                package="rebot_arm_rs_perception",
                executable="ball_perception_node",
                output="screen",
                parameters=[{
                    "perception_yaml": perception_yaml,
                    "extrinsics_yaml": extrinsics_yaml,
                }],
            )
        )

    if launch_rviz:
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                output="screen",
                arguments=["-d", str(roboplan_share / "config" / "roboplan.rviz")],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("enable_camera", default_value="true"),
        DeclareLaunchArgument("enable_perception", default_value="true"),
        DeclareLaunchArgument("camera_fps", default_value="15.0"),
        DeclareLaunchArgument("extrinsics_yaml", default_value=""),
        DeclareLaunchArgument("perception_yaml", default_value=""),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=_launch_setup),
    ])
