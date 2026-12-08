"""The entry point: Isaac Sim with the SG2 (sim.launch.py) plus its ROS side (robot.launch.py).

robot.launch.py's spawners wait for wait_for_sim.py, so they start once /clock advances and the
in-process Controller Manager answers (architecture 7.1.6). `hardware:=mock` skips the simulator
and runs the same controllers against mock_components instead.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PACKAGE = "ffw_isaac_bringup"
BOOL_CHOICES = ("true", "false")
HARDWARE_CHOICES = ("isaac", "mock")
SIM_ARGS = (
    "world",
    "spawn",
    "headless",
    "cameras",
    "regenerate_usd",
    "robot_usd",
    "spawn_x",
    "spawn_y",
    "spawn_yaw",
    "allow_untested_isaac",
    "run_dir",
)


def _include(share: str, name: str, args: dict[str, str]) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", name)),
        launch_arguments=args.items(),
    )


def _setup(context: LaunchContext) -> list:
    share = get_package_share_directory(PACKAGE)
    value = {
        name: LaunchConfiguration(name).perform(context)
        for name in (*SIM_ARGS, "rviz", "teleop", "hardware")
    }
    robot = _include(
        share,
        "robot.launch.py",
        {k: value[k] for k in ("hardware", "rviz", "teleop")},
    )
    if value["hardware"] == "mock":
        return [robot]
    return [_include(share, "sim.launch.py", {k: value[k] for k in SIM_ARGS}), robot]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="test_arena",
                description="name in worlds/ (test_arena, empty), a USD path or a URL",
            ),
            DeclareLaunchArgument(
                "spawn",
                default_value="default",
                description="spawn.yaml preset for the world (test_arena: default, table)",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                choices=list(BOOL_CHOICES),
                description="Isaac without UI",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="true", choices=list(BOOL_CHOICES), description="Start RViz"
            ),
            DeclareLaunchArgument(
                "cameras",
                default_value="false",
                choices=list(BOOL_CHOICES),
                description="camera sensors (accepted, not simulated yet: plan backlog 1)",
            ),
            DeclareLaunchArgument(
                "hardware",
                default_value="isaac",
                choices=list(HARDWARE_CHOICES),
                description="isaac: Isaac Sim hosts the controllers; mock: no simulator",
            ),
            DeclareLaunchArgument(
                "regenerate_usd",
                default_value="auto",
                choices=["auto", "always", "never"],
                description="auto: re-import when stale; always; never: use the cached USD",
            ),
            DeclareLaunchArgument(
                "teleop",
                default_value="false",
                choices=list(BOOL_CHOICES),
                description="teleop_twist_keyboard in an xterm, publishing /cmd_vel",
            ),
            DeclareLaunchArgument(
                "robot_usd",
                default_value="",
                description="another robot USD, for diagnosis only (not tests or demos)",
            ),
            DeclareLaunchArgument(
                "spawn_x", default_value="", description="base x in m; empty: spawn.yaml"
            ),
            DeclareLaunchArgument(
                "spawn_y", default_value="", description="base y in m; empty: spawn.yaml"
            ),
            DeclareLaunchArgument(
                "spawn_yaw", default_value="", description="base yaw in rad; empty: spawn.yaml"
            ),
            DeclareLaunchArgument(
                "allow_untested_isaac",
                default_value="false",
                choices=list(BOOL_CHOICES),
                description="start an Isaac other than 6.2.x",
            ),
            DeclareLaunchArgument(
                "run_dir",
                default_value="",
                description="directory for controllers.yaml and sim_status.json; empty: new",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
