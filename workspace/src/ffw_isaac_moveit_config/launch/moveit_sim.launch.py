"""The entry point: the SG2 in Isaac Sim (ffw_isaac_bringup) + move_group + RViz MotionPlanning.

Defaults put the robot in test_arena at the `table` spawn, 0.6 m from the table, so arm motions
planned in RViz have something to reach towards. `hardware:=mock` runs the same controllers against
mock hardware instead of Isaac (no GPU; wall time), which is what tier-2 tests use.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource

from ffw_isaac_moveit_config import launching

BRINGUP = "ffw_isaac_bringup"
HARDWARE_CHOICES = ("isaac", "mock")
BRINGUP_ARGS = ("hardware", "world", "spawn", "headless", "teleop", "regenerate_usd", "run_dir")
ARGS = (
    ("hardware", "isaac", "isaac: Isaac Sim hosts the controllers; mock: no simulator"),
    ("world", "test_arena", "ffw_isaac_bringup world: a name in worlds/, a USD path or a URL"),
    ("spawn", "table", "spawn.yaml preset (test_arena: default, table)"),
    ("headless", "false", "Isaac without UI"),
    ("rviz", "true", "RViz with config/moveit.rviz"),
    ("teleop", "false", "teleop_twist_keyboard in an xterm, publishing /cmd_vel"),
    (
        "pipeline",
        launching.DEFAULT_PIPELINE,
        "default planning pipeline: ompl, pilz_industrial_motion_planner or chomp",
    ),
    ("regenerate_usd", "auto", "auto: re-import the robot USD when stale; always; never"),
    ("run_dir", "", "bring-up run directory; empty: new"),
)


def _setup(context: LaunchContext) -> list:
    hardware = launching.choice(context, "hardware", HARDWARE_CHOICES)
    pipeline = launching.choice(context, "pipeline", launching.PIPELINES)
    rviz = launching.flag(context, "rviz")
    # Isaac publishes /clock; mock hardware runs on wall time (as robot.launch.py).
    use_sim_time = hardware == "isaac"
    # MoveIt's configuration is checked before Isaac starts.
    cfg = launching.configs(launching.write_urdf(), pipeline)

    value = {name: launching.text(context, name) for name in BRINGUP_ARGS}
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(BRINGUP), "launch", "bringup.launch.py")
        ),
        launch_arguments={**value, "rviz": "false"}.items(),
    )
    actions = [bringup, *launching.move_group_after_controllers(cfg, use_sim_time)]
    if rviz:
        actions.append(launching.rviz(cfg, use_sim_time))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in ARGS),
            OpaqueFunction(function=_setup),
        ]
    )
