"""map_server + AMCL (omni motion model) against a committed map, publishing TF map -> odom.

The map is maps/<world>.yaml unless map:= names one. Committed maps are in the world frame, so
AMCL starts at the robot's spawn pose from ffw_isaac_bringup's spawn.yaml (same world, spawn and
spawn_x/y/yaw arguments as bringup.launch.py). Expects the robot to be up; nav_stack.launch.py adds
the wait for it.
"""

from __future__ import annotations

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction

from ffw_isaac_navigation import launching, nav_params, stack

ARGS = (
    ("world", "test_arena", "world the robot is in: names the map and the spawn pose"),
    ("spawn", "default", "spawn.yaml preset the robot started from (AMCL's initial pose)"),
    ("spawn_x", "", "start x in m; empty: spawn.yaml"),
    ("spawn_y", "", "start y in m; empty: spawn.yaml"),
    ("spawn_yaw", "", "start yaw in rad; empty: spawn.yaml"),
    ("map", "", "map .yaml file; empty: maps/<world>.yaml"),
    ("params_overrides", "", "JSON shaped like config/*.yaml, merged over them"),
)


def _setup(context: LaunchContext) -> list:
    share = launching.share()
    computed, map_yaml = launching.localization_computed(context, share)
    files = nav_params.prepare(
        share,
        ["localization"],
        launching.text(context, "params_overrides"),
        launching.run_dir(),
        computed={"localization": computed},
    )
    pose = computed["amcl"]["ros__parameters"]["initial_pose"]
    return [
        LogInfo(msg=f"localization: map {map_yaml}, initial pose {pose}"),
        *stack.localization(files["localization"]),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in ARGS),
            stack.use_sim_time(),
            OpaqueFunction(function=_setup),
        ]
    )
