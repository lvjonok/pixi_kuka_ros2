# ruff: noqa: I001

import os
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


FRI_PORTS = {"lbr": 30200, "leader": 30200, "follower": 30201}


def _system_config(fri_port: int) -> str:
    """config/lbr_system_config.yaml with this arm's port, as a file for xacro."""
    share = get_package_share_path("pixi_kuka_ros2")
    config = yaml.safe_load((share / "config" / "lbr_system_config.yaml").read_text())
    path = Path(tempfile.gettempdir()) / f"lbr_system_config_{fri_port}.yaml"
    path.write_text(yaml.safe_dump(config | {"port_id": fri_port}))
    return str(path)


def _nodes(context) -> list:
    namespace = LaunchConfiguration("namespace").perform(context)

    controllers = PathJoinSubstitution(
        [FindPackageShare("pixi_kuka_ros2"), "config", "controllers.yaml"]
    )
    controllers_umi = PathJoinSubstitution(
        [FindPackageShare("pixi_kuka_ros2"), "config", "controllers_umi.yaml"]
    )
    pair_leader = PathJoinSubstitution(
        [FindPackageShare("pixi_kuka_ros2"), "config", "pair_leader.yaml"]
    )
    hardware_overrides = PathJoinSubstitution(
        [FindPackageShare("pixi_kuka_ros2"), "config", "hardware_overrides.yaml"]
    )
    # tool:=none is upstream's bare iiwa14. tool:=umi is the same arm and ros2_control block plus
    # the UMI, with the Cartesian endpoint at the camera (config/controllers_umi.yaml).
    tool = LaunchConfiguration("tool").perform(context)
    if tool == "umi":
        robot_xacro = PathJoinSubstitution(
            [
                FindPackageShare("iris_robots_description"),
                "robots",
                "kuka_iiwa14",
                "iiwa14_umi.urdf.xacro",
            ]
        )
        tool_args = " ros2_control:=true"
    else:
        robot_xacro = PathJoinSubstitution(
            [
                FindPackageShare("lbr_ros2_control"),
                "system_integration",
                "iiwa14",
                "iiwa14.xacro",
            ]
        )
        tool_args = ""
    robot_description = {
        # str, explicitly: launch otherwise YAML-parses the document, and the UMI description's
        # comments do not survive that.
        "robot_description": ParameterValue(
            Command(
                [
                    FindExecutable(name="xacro"),
                    " ",
                    robot_xacro,
                    " robot_name:=lbr",
                    " mode:=hardware",
                    tool_args,
                    " system_config_path:=",
                    _system_config(FRI_PORTS[namespace]),
                ]
            ),
            value_type=str,
        )
    }

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=namespace,
        output="screen",
        parameters=[robot_description, {"use_sim_time": False}],
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace=namespace,
        output="screen",
        parameters=[
            {"use_sim_time": False},
            controllers,
            *([controllers_umi] if tool == "umi" else []),
            *([pair_leader] if namespace == "leader" else []),
            hardware_overrides,
        ],
        remappings=[("~/robot_description", "robot_description")],
    )

    active_controllers = Node(
        package="controller_manager",
        executable="spawner",
        namespace=namespace,
        output="screen",
        arguments=[
            "--controller-manager",
            "controller_manager",
            # The hardware interface blocks until the FRI app runs on the smartPAD, and the
            # spawner's defaults give up after five 20 s attempts.
            "--controller-manager-timeout",
            "600",
            "--switch-timeout",
            "600",
            "--activate-as-group",
            "joint_state_broadcaster",
            "estimated_wrench_interface",
            "lbr_state_broadcaster",
            "force_torque_broadcaster",
            "fri_position_passthrough_controller",
            "joint_trajectory_controller",
            "pose_broadcaster",
            "twist_broadcaster",
        ],
    )

    inactive_crisp_controllers = Node(
        package="controller_manager",
        executable="spawner",
        namespace=namespace,
        output="screen",
        arguments=[
            "--controller-manager",
            "controller_manager",
            "--controller-manager-timeout",
            "600",
            "--switch-timeout",
            "600",
            "--inactive",
            "cartesian_impedance_controller",
            *(["joint_follow_controller"] if namespace == "follower" else []),
        ],
    )

    # KUKA's external-torque estimate as a plain JointState (<ns>/kuka_external_torque), for
    # recorders without lbr_fri_idl. Reads lbr_state from lbr_state_broadcaster above.
    ext_torque_relay = Node(
        package="pixi_kuka_ros2",
        executable="kuka_ext_torque_relay.py",
        namespace=namespace,
        output="screen",
    )

    return [
        # The spawners of one ROS_HOME take turns on a file lock, and one that waits for its cabinet
        # keeps it.
        SetEnvironmentVariable("ROS_HOME", f"{os.environ['ROS_HOME']}/{namespace}"),
        robot_state_publisher,
        controller_manager,
        active_controllers,
        inactive_crisp_controllers,
        ext_torque_relay,
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="lbr",
                choices=list(FRI_PORTS),
                description="lbr: the arm alone. leader, follower: one arm of a pair.",
            ),
            DeclareLaunchArgument(
                "tool",
                default_value="none",
                choices=["none", "umi"],
                description="none: bare flange, endpoint lbr_link_ee. umi: UMI fitted, "
                "endpoint lbr_umi_camera.",
            ),
            OpaqueFunction(function=_nodes),
        ]
    )
