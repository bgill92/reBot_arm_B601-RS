"""Viser web control UI for rebot_arm_rs_roboplan (mock hardware by default).

- Default (mock:=true, sim:=false): starts robot.launch.py in mock mode and serves
  the interactive Viser browser UI at http://<host>:<port>.
- sim:=true: starts MuJoCo 4.2.0 simulation (rebot_arm_rs_sim/launch/sim.launch.py),
  runs viser_node with use_sim_time:=true, and disables Orbbec camera auto-connect
  unless `camera:=true` is passed explicitly.
- mock:=false, sim:=false: assumes `pixi run real activate_trajectory_controller:=true`
  is already running and connects only the Viser UI to it.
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
    camera_arg = LaunchConfiguration("camera").perform(context).strip().lower()
    enable_camera = (not use_sim) if camera_arg == "auto" else _as_bool(camera_arg)
    perception_arg = LaunchConfiguration("perception").perform(context).strip().lower()
    enable_perception = enable_camera if perception_arg == "auto" else _as_bool(perception_arg)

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

    if enable_camera or enable_perception:
        perc_share = Path(get_package_share_directory("rebot_arm_rs_perception"))
        actions.append(
            IncludeLaunchDescription(
                str(perc_share / "launch" / "perception.launch.py"),
                launch_arguments={
                    "enable_camera": "true" if enable_camera else "false",
                    "enable_perception": "true" if enable_perception else "false",
                    "camera_fps": LaunchConfiguration("camera_fps"),
                }.items(),
            )
        )

    actions.append(
        Node(
            package="rebot_arm_rs_roboplan",
            executable="viser_node",
            output="screen",
            parameters=[{
                "urdf": robot_description,
                "srdf": str(SRDF),
                "joint_limits": str(JOINT_LIMITS),
                "host": LaunchConfiguration("host"),
                "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
                "windowless": ParameterValue(LaunchConfiguration("windowless"), value_type=bool),
                "camera": enable_camera or enable_perception,
                "perception_overlay": enable_perception,
                "camera_fps": ParameterValue(LaunchConfiguration("camera_fps"), value_type=float),
                "velocity_scale": ParameterValue(LaunchConfiguration("velocity_scale"), value_type=float),
                "acceleration_scale": ParameterValue(LaunchConfiguration("acceleration_scale"), value_type=float),
                "use_sim_time": use_sim,
            }],
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mock", default_value="true"),
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("initial_keyframe", default_value="default"),
        DeclareLaunchArgument("host", default_value="127.0.0.1"),
        DeclareLaunchArgument("port", default_value="8080"),
        DeclareLaunchArgument("windowless", default_value="false"),
        DeclareLaunchArgument("camera", default_value="auto"),
        DeclareLaunchArgument("perception", default_value="auto"),
        DeclareLaunchArgument("camera_fps", default_value="15.0"),
        DeclareLaunchArgument("velocity_scale", default_value="0.2"),
        DeclareLaunchArgument("acceleration_scale", default_value="0.2"),
        OpaqueFunction(function=_launch_setup),
    ])
