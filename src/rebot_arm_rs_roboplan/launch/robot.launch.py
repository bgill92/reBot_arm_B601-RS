"""ros2_control bringup for the Seeed reBot Arm B601-RS.

Supports three hardware backends:
- real (default): PickNik robstride_hardware_interface + kdl_gravity_compensation_controller.
- mock (use_mock_hardware:=true): mock_components/GenericSystem (no CAN, no physics).
- mujoco (use_mujoco:=true): mujoco_ros2_control/MujocoSystemInterface (MuJoCo 4.2.0 physics,
  /clock + use_sim_time, no CAN; gravcomp="1" in MJCF replaces KDL gravity comp).

Args:
- use_mock_hardware (default false): swap RobstrideHardware for mock_components/GenericSystem.
- use_mujoco (default false): swap RobstrideHardware for mujoco_ros2_control/MujocoSystemInterface.
- headless (default false): hide MuJoCo Simulate window when use_mujoco:=true.
- initial_keyframe (default default): initial MJCF keyframe when use_mujoco:=true.
- mujoco_model (default ""): path to MJCF scene.xml (defaults to rebot_arm_rs_sim/mujoco/scene.xml).
- can_interface (default can0): SocketCAN bus for all 7 motors (real hardware only).
- torque_enable (default true): false brings real arm up readable and limp for inspection.
- activate_trajectory_controller (default false): true activates JTC + gripper controller;
  false spawns them inactive (HOLD / inspect mode).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = Path(get_package_share_directory("rebot_arm_rs_roboplan"))
URDF_XACRO = HERE / "urdf" / "rebot_arm_rs.urdf.xacro"
CONTROLLERS = HERE / "config" / "controllers.yaml"
RELAX_POSES = HERE / "config" / "relax_safe_poses.yaml"


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ("true", "1", "yes", "on")


def _launch_setup(context):
    use_mujoco = _as_bool(LaunchConfiguration("use_mujoco").perform(context))
    use_mock = _as_bool(LaunchConfiguration("use_mock_hardware").perform(context))
    activate_jtc = _as_bool(LaunchConfiguration("activate_trajectory_controller").perform(context))

    if use_mujoco:
        hw_backend = "mujoco"
        mujoco_model = LaunchConfiguration("mujoco_model").perform(context)
        if not mujoco_model:
            mujoco_model = str(Path(get_package_share_directory("rebot_arm_rs_sim")) / "mujoco" / "scene.xml")
    elif use_mock:
        hw_backend = "mock"
        mujoco_model = ""
    else:
        hw_backend = "real"
        mujoco_model = ""

    xacro_cmd = [
        FindExecutable(name="xacro"), " ", str(URDF_XACRO),
        " hardware_interface:=", hw_backend,
        " can_interface:=", LaunchConfiguration("can_interface"),
        " torque_enable:=", LaunchConfiguration("torque_enable"),
        " relax_safe_poses_file:=", str(RELAX_POSES),
    ]
    if use_mujoco:
        xacro_cmd += [
            " mujoco_model:=", mujoco_model,
            " mujoco_headless:=", LaunchConfiguration("headless"),
            " mujoco_initial_keyframe:=", LaunchConfiguration("initial_keyframe"),
        ]

    robot_description = ParameterValue(Command(xacro_cmd), value_type=str)
    use_sim_time = use_mujoco

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description, "use_sim_time": use_sim_time}],
        ),
    ]

    if use_mujoco:
        nodes.append(
            Node(
                package="mujoco_ros2_control",
                executable="ros2_control_node",
                emulate_tty=True,
                output="screen",
                parameters=[{"use_sim_time": True}, str(CONTROLLERS)],
                on_exit=Shutdown(),
            )
        )
    else:
        nodes.append(
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                output="screen",
                parameters=[str(CONTROLLERS)],
            )
        )

    nodes.append(
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
        )
    )

    # KDL gravity compensation claims hardware effort interfaces (real hardware only).
    if hw_backend == "real":
        nodes.append(
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=["gravity_compensation_controller", "-c", "/controller_manager"],
            )
        )

    jtc_args = ["rebot_arm_rs_trajectory_controller", "-c", "/controller_manager"]
    gripper_args = ["rebot_arm_rs_gripper_controller", "-c", "/controller_manager"]
    if not activate_jtc:
        jtc_args.insert(1, "--inactive")
        gripper_args.insert(1, "--inactive")

    nodes.extend([
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=jtc_args,
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=gripper_args,
        ),
    ])

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_mock_hardware", default_value="false"),
        DeclareLaunchArgument("use_mujoco", default_value="false"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("initial_keyframe", default_value="default"),
        DeclareLaunchArgument("mujoco_model", default_value=""),
        DeclareLaunchArgument("can_interface", default_value="can0"),
        DeclareLaunchArgument("torque_enable", default_value="true"),
        DeclareLaunchArgument("activate_trajectory_controller", default_value="false"),
        OpaqueFunction(function=_launch_setup),
    ])
