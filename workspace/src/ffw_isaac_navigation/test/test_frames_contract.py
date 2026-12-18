"""The navigation configs agree with the robot they drive (architecture 11, "Navigation").

Frames and topics come from swerve_drive_controller's merged parameters (upstream YAML +
ffw_isaac_bringup's overlay), the footprint from ffw_isaac_bringup's robot_spec, so an upstream
rename or a footprint change fails here instead of as a TF timeout in the simulator.
"""

from __future__ import annotations

import ast
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory

from ffw_isaac_bringup import controllers, robot_spec as spec
from ffw_isaac_navigation import stack

P = "ros__parameters"
SCAN_TOPIC = "/scan"  # dual_laser_merger's merged_scan_topic (ffw_isaac_bringup robot.launch.py)
ODOM_TOPIC = "/odom"  # swerve_drive_controller publishes `odom` in the root namespace


@pytest.fixture(scope="module")
def swerve() -> dict:
    overlay = (
        Path(get_package_share_directory("ffw_isaac_bringup")) / "config" / "controllers_isaac.yaml"
    )
    merged = controllers.merge(controllers.upstream_path(), overlay)
    return controllers.controller_params(merged, spec.SWERVE_CONTROLLER)


def _params(docs: dict, file: str, *path: str) -> dict:
    node = docs[file]
    for key in path:
        node = node[key]
    return node[P]


def test_frames_match_swerve_odometry(docs: dict, swerve: dict) -> None:
    base, odom = swerve["base_frame_id"], swerve["odom_frame_id"]
    assert (base, odom) == (spec.BASE_LINK, "odom")
    assert swerve["enable_odom_tf"] is True, "Nav2 needs TF odom -> base_link from the controller"

    slam = _params(docs, "slam", "slam_toolbox")
    assert (slam["base_frame"], slam["odom_frame"], slam["map_frame"]) == (base, odom, "map")
    amcl = _params(docs, "localization", "amcl")
    assert (amcl["base_frame_id"], amcl["odom_frame_id"], amcl["global_frame_id"]) == (
        base,
        odom,
        "map",
    )
    nav = docs["nav2"]
    assert _params(docs, "nav2", "bt_navigator")["robot_base_frame"] == base
    assert _params(docs, "nav2", "bt_navigator")["global_frame"] == "map"
    local = _params(docs, "nav2", "local_costmap", "local_costmap")
    glob = _params(docs, "nav2", "global_costmap", "global_costmap")
    assert (local["robot_base_frame"], local["global_frame"]) == (base, odom)
    assert (glob["robot_base_frame"], glob["global_frame"]) == (base, "map")
    behavior = _params(docs, "nav2", "behavior_server")
    assert (behavior["robot_base_frame"], behavior["local_frame"]) == (base, odom)
    assert "collision_monitor" not in nav and "amcl" not in nav


def test_odometry_and_scan_topics(docs: dict) -> None:
    assert _params(docs, "nav2", "bt_navigator")["odom_topic"] == ODOM_TOPIC
    assert _params(docs, "nav2", "controller_server")["odom_topic"] == ODOM_TOPIC
    assert _params(docs, "slam", "slam_toolbox")["scan_topic"] == SCAN_TOPIC
    assert _params(docs, "localization", "amcl")["scan_topic"] == SCAN_TOPIC
    for costmap in ("local_costmap", "global_costmap"):
        layer = _params(docs, "nav2", costmap, costmap)["obstacle_layer"]
        assert layer["scan"]["topic"] == SCAN_TOPIC, costmap


def test_holonomic_models(docs: dict) -> None:
    assert _params(docs, "localization", "amcl")["robot_model_type"] == "nav2_amcl::OmniMotionModel"
    server = _params(docs, "nav2", "controller_server")
    mppi = [server[name] for name in server["controller_plugins"]]
    assert mppi, "no controller plugins"
    for controller in mppi:
        assert controller["plugin"] == "nav2_mppi_controller::MPPIController"
        assert controller["motion_model"] == "Omni"
    assert server["min_y_velocity_threshold"] < 0.01, "y velocity is motion on a swerve base"


# test_holonomic_goal's goal is 1 m beside the robot; the heading critics must be off by then.
SIDEWAYS_GOAL_M = 1.0


def test_heading_critics_spare_short_sideways_goals(docs: dict) -> None:
    """The SG2 faces its path on the way but still strafes to a goal beside it."""
    server = _params(docs, "nav2", "controller_server")
    for name in server["controller_plugins"]:
        c = server[name]
        for critic in ("PathAngleCritic", "PreferForwardCritic"):
            assert critic in c["critics"], (name, critic)
            assert c[critic]["threshold_to_consider"] > SIDEWAYS_GOAL_M, (name, critic)
        assert c["PathAngleCritic"]["mode"] == 0, "forward preference"
        assert 0.0 < c["vy_max"] < c["vx_max"], "sideways is for corrections"


def test_footprint_is_the_robots(docs: dict) -> None:
    for costmap in ("local_costmap", "global_costmap"):
        params = _params(docs, "nav2", costmap, costmap)
        assert "robot_radius" not in params, f"{costmap}: footprint, not upstream's radius"
        polygon = tuple(tuple(p) for p in ast.literal_eval(params["footprint"]))
        assert polygon == spec.BASE_FOOTPRINT, costmap


def test_inflation_covers_the_footprint(docs: dict) -> None:
    circumscribed = max((x * x + y * y) ** 0.5 for x, y in spec.BASE_FOOTPRINT)
    for costmap in ("local_costmap", "global_costmap"):
        inflation = _params(docs, "nav2", costmap, costmap)["inflation_layer"]
        assert inflation["inflation_radius"] > circumscribed, costmap


def test_velocity_limits_nest(docs: dict, swerve: dict) -> None:
    """MPPI <= velocity smoother <= swerve_drive_controller's documented limits."""
    smoother = _params(docs, "nav2", "velocity_smoother")
    vmax, vmin = smoother["max_velocity"], smoother["min_velocity"]
    assert vmax == [0.5, 0.5, 1.0], "plan Phase 7 / architecture 7.2"
    assert vmin == [-v for v in vmax]
    limits = (
        swerve["linear"]["x"]["max_velocity"],
        swerve["linear"]["y"]["max_velocity"],
        swerve["angular"]["z"]["max_velocity"],
    )
    assert all(s <= lim for s, lim in zip(vmax, limits, strict=True)), (vmax, limits)

    server = _params(docs, "nav2", "controller_server")
    for name in server["controller_plugins"]:
        c = server[name]
        assert c["vx_max"] <= vmax[0] and c["vy_max"] <= vmax[1] and c["wz_max"] <= vmax[2], name
        assert -c["vx_min"] <= vmax[0], name


def test_lifecycle_lists_match_the_files(docs: dict) -> None:
    nav_nodes = {k for k in docs["nav2"] if not k.endswith("costmap")}
    assert set(stack.NAV2_NODES) == nav_nodes
    assert set(stack.LOCALIZATION_NODES) == set(docs["localization"])
    assert set(stack.SLAM_NODES) == set(docs["slam"])


# MPPI's commands near obstacles and goals: (0.077, 0.056, 0.01) at the test_arena doorway.
SMALLEST_NAV_COMMAND = 0.05  # m/s or rad/s per axis


def test_swerve_deadband_passes_nav2_commands(swerve: dict) -> None:
    """swerve_drive_controller zeroes each /cmd_vel axis below its deadband (default 0.1)."""
    assert swerve["linear_vel_deadband"] < SMALLEST_NAV_COMMAND
    assert swerve["angular_vel_deadband"] < SMALLEST_NAV_COMMAND
