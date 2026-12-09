"""The navigation stack's ROS nodes, built in one place so every launch file starts them alike.

slam.launch.py, localization.launch.py, nav2.launch.py and nav_stack.launch.py all build their
nodes here from the parameter files nav_params.prepare() wrote, so including a launch file and
calling these functions give the same graph.

Velocity commands (architecture 3.1 rule 7): the controller and behavior servers publish on
`cmd_vel_nav`, and the velocity smoother is the stack's only writer of `/cmd_vel`. The
collision_monitor that nav2_bringup puts between them is left out: upstream ships it with its only
polygon disabled, so it would pass commands through unchanged. Nav2 1.3's route and docking
servers are left out too; nothing here uses them.

Imports launch and launch_ros only: no rclpy, so tier-1 tests can build every action.
"""

from __future__ import annotations

import os

from launch_ros.actions import Node, SetParameter

PACKAGE = "ffw_isaac_navigation"

# Wall seconds wait_for_robot gives Isaac to start, import the robot if stale, and spawn the
# controllers. Measured startup: ~35 s with a cached USD, ~56 s with an import (Phase 5).
ROBOT_WAIT_TIMEOUT_S = 300.0

SLAM_NODES = ("slam_toolbox",)
LOCALIZATION_NODES = ("map_server", "amcl")
# Lifecycle order: servers before the navigators that call them (as nav2_bringup).
NAV2_NODES = (
    "controller_server",
    "smoother_server",
    "planner_server",
    "behavior_server",
    "velocity_smoother",
    "bt_navigator",
    "waypoint_follower",
)

_NAV_CMD_VEL = ("cmd_vel", "cmd_vel_nav")


def use_sim_time() -> SetParameter:
    """Every node started after this action in the same scope runs on /clock."""
    return SetParameter(name="use_sim_time", value=True)


def wait_for_robot(timeout_s: float = ROBOT_WAIT_TIMEOUT_S) -> Node:
    """Exits 0 once /clock runs, TF odom -> base_link resolves and /scan arrives."""
    return Node(
        package=PACKAGE,
        executable="wait_for_robot.py",
        arguments=["--timeout", str(timeout_s)],
        output="screen",
    )


def _lifecycle_manager(name: str, nodes: tuple[str, ...]) -> Node:
    return Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name=f"lifecycle_manager_{name}",
        parameters=[{"autostart": True, "node_names": list(nodes)}],
        output="screen",
    )


def slam(params: str | os.PathLike) -> list:
    """slam_toolbox (online async, mapping) under a Nav2 lifecycle manager.

    Upstream configures and activates it with launch events right after the process starts. Here
    that lost the race: slam_toolbox configured before launch's subscription to its transition
    events matched, so the activate step never fired (2026-12-09). grove-g1 avoids it with a timer;
    the lifecycle manager waits for the node's services and retries instead, and its `is_active`
    service tells tests and RViz users when mapping is live, as for AMCL and Nav2.
    """
    return [
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[str(params), {"use_lifecycle_manager": True}],
            output="screen",
        ),
        _lifecycle_manager("slam", SLAM_NODES),
    ]


def localization(params: str | os.PathLike) -> list:
    """map_server + AMCL (omni model), under their own lifecycle manager."""
    p = [str(params)]
    return [
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            parameters=p,
            output="screen",
        ),
        Node(package="nav2_amcl", executable="amcl", name="amcl", parameters=p, output="screen"),
        _lifecycle_manager("localization", LOCALIZATION_NODES),
    ]


def nav2(params: str | os.PathLike) -> list:
    """Planner, MPPI controller, smoother, behaviors, BT navigator, waypoint follower, velocity
    smoother, and their lifecycle manager."""
    p = [str(params)]

    def server(package: str, name: str, remappings: list | None = None) -> Node:
        return Node(
            package=package,
            executable=name,
            name=name,
            parameters=p,
            remappings=remappings or [],
            output="screen",
        )

    return [
        server("nav2_controller", "controller_server", [_NAV_CMD_VEL]),
        server("nav2_smoother", "smoother_server"),
        server("nav2_planner", "planner_server"),
        server("nav2_behaviors", "behavior_server", [_NAV_CMD_VEL]),
        server(
            "nav2_velocity_smoother",
            "velocity_smoother",
            [_NAV_CMD_VEL, ("cmd_vel_smoothed", "cmd_vel")],
        ),
        server("nav2_bt_navigator", "bt_navigator"),
        server("nav2_waypoint_follower", "waypoint_follower"),
        _lifecycle_manager("navigation", NAV2_NODES),
    ]


def rviz(config: str | os.PathLike) -> Node:
    return Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(config)],
        output="log",
    )
