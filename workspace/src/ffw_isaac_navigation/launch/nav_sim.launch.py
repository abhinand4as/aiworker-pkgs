"""The entry point: Isaac Sim with the SG2 (ffw_isaac_bringup) + the navigation stack + RViz.

`mode:=mapping teleop:=true` builds a map while you drive (save it with scripts/save_map);
`mode:=localization nav:=true` navigates on the committed map to goals set in RViz. Navigation
arguments are validated before Isaac starts. teleop and Nav2 both write /cmd_vel, so they are not
allowed together (one writer at a time, architecture 3.1).
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource

from ffw_isaac_navigation import launching, nav_params, stack

NAV_ARGS = (
    "mode",
    "nav",
    "map",
    "world",
    "spawn",
    "spawn_x",
    "spawn_y",
    "spawn_yaw",
    "params_overrides",
)
BRINGUP_ARGS = (
    "world",
    "spawn",
    "spawn_x",
    "spawn_y",
    "spawn_yaw",
    "headless",
    "teleop",
    "regenerate_usd",
    "run_dir",
)
ARGS = (
    ("mode", "mapping", "mapping: slam_toolbox; localization: map_server + AMCL"),
    ("nav", "false", "also start Nav2 (not with teleop)"),
    ("map", "", "localization map .yaml; empty: maps/<world>.yaml"),
    ("world", "test_arena", "ffw_isaac_bringup world: a name in worlds/, a USD path or a URL"),
    ("spawn", "default", "spawn.yaml preset (test_arena: default, table)"),
    ("spawn_x", "", "base x in m; empty: spawn.yaml"),
    ("spawn_y", "", "base y in m; empty: spawn.yaml"),
    ("spawn_yaw", "", "base yaw in rad; empty: spawn.yaml"),
    ("params_overrides", "", "JSON shaped like config/*.yaml, merged over them"),
    ("headless", "false", "Isaac without UI"),
    ("rviz", "true", "RViz with config/rviz/navigation.rviz"),
    ("teleop", "false", "teleop_twist_keyboard in an xterm (not with nav)"),
    ("regenerate_usd", "auto", "auto: re-import the robot USD when stale; always; never"),
    ("run_dir", "", "bring-up run directory; empty: new"),
)


def _include(package: str, name: str, args: dict[str, str]) -> IncludeLaunchDescription:
    path = os.path.join(get_package_share_directory(package), "launch", name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=args.items()
    )


def _setup(context: LaunchContext) -> list:
    nav = launching.flag(context, "nav")
    teleop = launching.flag(context, "teleop")
    rviz = launching.flag(context, "rviz")
    if nav and teleop:
        raise ValueError(
            "nav:=true and teleop:=true would both write /cmd_vel; pick one (architecture 3.1)"
        )
    value = {name: launching.text(context, name) for name in {*NAV_ARGS, *BRINGUP_ARGS}}
    # Navigation first: its arguments are checked before Isaac starts.
    actions = [
        _include(nav_params.PACKAGE, "nav_stack.launch.py", {k: value[k] for k in NAV_ARGS}),
        _include(
            launching.BRINGUP,
            "bringup.launch.py",
            {**{k: value[k] for k in BRINGUP_ARGS}, "rviz": "false", "hardware": "isaac"},
        ),
    ]
    if rviz:
        actions.append(stack.rviz(launching.share() / "config" / "rviz" / "navigation.rviz"))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in ARGS),
            stack.use_sim_time(),
            OpaqueFunction(function=_setup),
        ]
    )
