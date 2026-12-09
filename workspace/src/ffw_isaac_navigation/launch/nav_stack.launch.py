"""The navigation stack without a simulator: mapping or localization, optionally Nav2.

`mode:=mapping` runs slam_toolbox; `mode:=localization` runs map_server + AMCL on a committed map.
`nav:=true` adds Nav2. Everything waits for wait_for_robot.py (/clock, TF odom -> base_link,
/scan), so this can start together with bringup.launch.py or against one already running.
nav_sim.launch.py is the usual entry point.
"""

from __future__ import annotations

from ffw_bringup.launch_utils import start_after_success
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit

from ffw_isaac_navigation import launching, nav_params, stack

ARGS = (
    ("mode", "mapping", "mapping: slam_toolbox; localization: map_server + AMCL"),
    ("nav", "false", "also start Nav2"),
    ("map", "", "localization map .yaml; empty: maps/<world>.yaml"),
    ("world", "test_arena", "world the robot is in: names the map and the spawn pose"),
    ("spawn", "default", "spawn.yaml preset the robot started from (AMCL's initial pose)"),
    ("spawn_x", "", "start x in m; empty: spawn.yaml"),
    ("spawn_y", "", "start y in m; empty: spawn.yaml"),
    ("spawn_yaw", "", "start yaw in rad; empty: spawn.yaml"),
    ("params_overrides", "", "JSON shaped like config/*.yaml, merged over them"),
)


def actions_for(context: LaunchContext) -> list:
    """The stack's actions for the launch arguments in `context` (nav_sim.launch.py reuses it)."""
    mode = launching.choice(context, "mode", nav_params.MODES)
    nav = launching.flag(context, "nav")
    share = launching.share()
    overrides = launching.text(context, "params_overrides")
    names = ["slam"] if mode == "mapping" else ["localization"]
    if nav:
        names.append("nav2")
    computed = {}
    if mode == "localization":
        computed["localization"], map_yaml = launching.localization_computed(context, share)
        summary = f"localization on {map_yaml}"
    else:
        if launching.text(context, "map"):
            raise ValueError("map:= applies to mode:=localization only")
        summary = "mapping (slam_toolbox)"
    files = nav_params.prepare(share, names, overrides, launching.run_dir(), computed=computed)

    started = stack.slam(files["slam"]) if mode == "mapping" else []
    if mode == "localization":
        started = stack.localization(files["localization"])
    if nav:
        started += stack.nav2(files["nav2"])
        summary += " + Nav2"

    gate = stack.wait_for_robot()
    return [
        LogInfo(msg=f"nav_stack: {summary}; waiting for the robot"),
        gate,
        RegisterEventHandler(
            OnProcessExit(
                target_action=gate,
                on_exit=start_after_success([gate], GroupAction(started, scoped=False)),
            )
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in ARGS),
            stack.use_sim_time(),
            OpaqueFunction(function=actions_for),
        ]
    )
