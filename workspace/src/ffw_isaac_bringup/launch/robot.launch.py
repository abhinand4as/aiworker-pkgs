"""ROS side of the SG2: robot_state_publisher, controller spawners, scan merger, RViz, teleop.

`hardware:=isaac` (default) expects Isaac Sim to host the Controller Manager (sim.launch.py,
Phase 4); the spawners wait until wait_for_sim sees /clock advancing and the manager answering.
`hardware:=mock` runs ros2_control_node with mock_components instead, so the same controllers and
YAML run without a simulator (tier-2 tests, quick checks).

Scans: Isaac publishes each lidar's full turn on its `isaac_topic` (config/isaac/sensors.yaml);
one laser_filters chain per lidar crops it to upstream's 270 deg on /scan_left, /scan_right
(docs/decisions/0002-lidar-fov-crop.md), and dual_laser_merger merges those into /scan.

Jazzy's ros2_control_node reads its URDF only from /robot_description, so in mock mode
robot_state_publisher publishes description.for_mock(): identical links and joints, only the
<hardware> plugin differs.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from ffw_bringup.launch_utils import start_after_success
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ffw_isaac_bringup import controllers, description, robot_spec as spec, sensors_spec

PACKAGE = "ffw_isaac_bringup"
HARDWARE_CHOICES = ("isaac", "mock")
BOOL_CHOICES = ("true", "false")

# Spawners wait this long (wall seconds) for the manager's services; Isaac may still be loading.
SPAWNER_TIMEOUT_S = "120"

# Same values as upstream's ffw_sg2_follower_ai_gazebo.launch.py, so /scan matches Gazebo's.
LASER_MERGER_PARAMS = {
    "laser_1_topic": "/scan_left",
    "laser_2_topic": "/scan_right",
    "merged_scan_topic": "/scan",
    "merged_cloud_topic": "/scan_cloud",
    "target_frame": spec.BASE_LINK,
    "angle_min": -3.141592654,
    "angle_max": 3.141592654,
    "angle_increment": 0.006544985,
    "scan_time": 0.1,
    "range_min": 0.05,
    "range_max": 20.0,
    "use_inf": True,
    "tolerance": 0.05,
    "queue_size": 10,
    "enable_shadow_filter": True,
    "enable_average_filter": True,
}


def _crop_filters(share: str, use_sim_time: bool) -> list[Node]:
    sensors = sensors_spec.load(os.path.join(share, "config", "isaac", "sensors.yaml"))
    return [
        Node(
            package="laser_filters",
            executable="scan_to_scan_filter_chain",
            name=f"{lidar.name}_fov_crop",
            parameters=[
                sensors_spec.crop_filter_params(lidar.profile),
                {"use_sim_time": use_sim_time},
            ],
            remappings=[("scan", lidar.isaac_topic), ("scan_filtered", lidar.topic)],
            output="screen",
        )
        for lidar in sensors.lidars
    ]


def _spawner(names: tuple[str, ...], use_sim_time: bool) -> Node:
    return Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            *names,
            "--controller-manager",
            f"/{spec.CONTROLLER_MANAGER}",
            "--controller-manager-timeout",
            SPAWNER_TIMEOUT_S,
        ],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )


def _after(prerequisite: Node, action) -> RegisterEventHandler:
    return RegisterEventHandler(
        OnProcessExit(
            target_action=prerequisite, on_exit=start_after_success([prerequisite], action)
        )
    )


def _choice(context: LaunchContext, name: str, choices: tuple[str, ...]) -> str:
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value not in choices:
        raise ValueError(f"{name}:={value!r} is not one of {', '.join(choices)}")
    return value


def _setup(context: LaunchContext) -> list:
    hardware = _choice(context, "hardware", HARDWARE_CHOICES)
    rviz = _choice(context, "rviz", BOOL_CHOICES) == "true"
    teleop = _choice(context, "teleop", BOOL_CHOICES) == "true"
    # Isaac publishes /clock; with mock hardware nothing does, so mock runs on wall time.
    use_sim_time = hardware == "isaac"
    share = get_package_share_directory(PACKAGE)

    urdf = description.render_xacro()
    variant = "mock" if hardware == "mock" else "rsp"
    urdf = description.for_mock(urdf) if hardware == "mock" else description.for_rsp(urdf)
    description.validate(urdf, variant)

    actions: list = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": urdf, "use_sim_time": use_sim_time}],
            output="screen",
        )
    ]

    first_stage, motion_stage = controllers.spawn_list()
    jsb_spawner = _spawner(first_stage, use_sim_time)
    motion_spawner = _spawner(motion_stage, use_sim_time)

    if hardware == "mock":
        merged = controllers.merge(
            controllers.upstream_path(), os.path.join(share, "config", "controllers_isaac.yaml")
        )
        params = controllers.write(
            controllers.with_use_sim_time(merged, False), controllers.default_run_dir()
        )
        actions += [
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                name=spec.CONTROLLER_MANAGER,
                parameters=[str(params)],
                output="screen",
            ),
            jsb_spawner,
        ]
    else:
        wait = Node(
            package=PACKAGE,
            executable="wait_for_sim.py",
            arguments=["--controller-manager", f"/{spec.CONTROLLER_MANAGER}"],
            output="screen",
        )
        actions += [wait, _after(wait, jsb_spawner)]
    actions.append(_after(jsb_spawner, motion_spawner))

    if hardware == "isaac":
        actions += _crop_filters(share, use_sim_time)
    actions.append(
        Node(
            package="dual_laser_merger",
            executable="dual_laser_merger_node",
            parameters=[LASER_MERGER_PARAMS, {"use_sim_time": use_sim_time}],
            output="screen",
        )
    )
    if rviz:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, "launch", "rviz.launch.py")),
                launch_arguments={"use_sim_time": str(use_sim_time).lower()}.items(),
            )
        )
    if teleop:
        actions.append(
            Node(
                package="teleop_twist_keyboard",
                executable="teleop_twist_keyboard",
                prefix="xterm -e",
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "hardware",
                default_value="isaac",
                choices=list(HARDWARE_CHOICES),
                description="isaac: controllers in Isaac Sim; mock: ros2_control_node + mock_components",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="true", choices=list(BOOL_CHOICES), description="Start RViz"
            ),
            DeclareLaunchArgument(
                "teleop",
                default_value="false",
                choices=list(BOOL_CHOICES),
                description="teleop_twist_keyboard in an xterm, publishing /cmd_vel",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
