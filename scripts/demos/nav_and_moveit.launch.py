"""One stack for the combined demo: Isaac Sim + AMCL + Nav2 + move_group + one RViz with both panels.

Lives under scripts/demos/ rather than in a package: navigation and MoveIt each depend on
ffw_isaac_bringup but not on each other, and combined runs stay here until an application package
exists to own them (architecture 4). Run it through `nav-and-moveit.sh`, which sources env.sh.

Only nav_sim.launch.py includes bring-up, so there is one Isaac and one Controller Manager.
move_group waits for the trajectory controllers itself; Nav2 waits for the robot. Teleop is not
offered: Nav2 is the /cmd_vel writer (architecture 3.1).
"""

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource

from ffw_isaac_moveit_config import launching

RVIZ_CONFIG = Path(__file__).resolve().with_name("nav_and_moveit.rviz")
NAV_ARGS = ("world", "spawn", "map", "headless", "regenerate_usd", "run_dir")
ARGS = (
    ("world", "test_arena", "ffw_isaac_bringup world: a name in worlds/, a USD path or a URL"),
    ("spawn", "default", "spawn.yaml preset (test_arena: default, table)"),
    ("map", "", "localization map .yaml; empty: maps/<world>.yaml"),
    ("headless", "false", "Isaac without UI"),
    ("rviz", "true", "one RViz with Nav2 and MotionPlanning (nav_and_moveit.rviz)"),
    (
        "pipeline",
        launching.DEFAULT_PIPELINE,
        "default planning pipeline: ompl, pilz_industrial_motion_planner or chomp",
    ),
    ("regenerate_usd", "auto", "auto: re-import the robot USD when stale; always; never"),
    ("run_dir", "", "bring-up run directory; empty: new"),
)


def _setup(context: LaunchContext) -> list:
    pipeline = launching.choice(context, "pipeline", launching.PIPELINES)
    rviz = launching.flag(context, "rviz")
    # MoveIt's configuration is checked before Isaac starts (navigation checks its own next).
    cfg = launching.configs(launching.write_urdf(), pipeline)

    nav_sim = os.path.join(
        get_package_share_directory("ffw_isaac_navigation"), "launch", "nav_sim.launch.py"
    )
    value = {name: launching.text(context, name) for name in NAV_ARGS}
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav_sim),
            launch_arguments={
                **value,
                "mode": "localization",
                "nav": "true",
                "teleop": "false",
                "rviz": "false",
            }.items(),
        ),
        *launching.move_group_after_controllers(cfg, use_sim_time=True),
    ]
    if rviz:
        # MoveIt's RViz node, so MotionPlanning gets the SRDF and kinematics as parameters; the
        # Nav2 panel and tools need none.
        actions.append(launching.rviz(cfg, use_sim_time=True, config=RVIZ_CONFIG))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in ARGS),
            OpaqueFunction(function=_setup),
        ]
    )
