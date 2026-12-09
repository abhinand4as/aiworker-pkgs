"""Launch-argument handling shared by this package's launch files.

Every launch file computes in an OpaqueFunction and fails early with a message naming the bad
argument (CLAUDE.md style), so the parsing lives here once.
"""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.substitutions import LaunchConfiguration

from ffw_isaac_bringup import controllers, spawn

from . import nav_params

BOOL_CHOICES = ("true", "false")
BRINGUP = "ffw_isaac_bringup"


def share() -> Path:
    return Path(get_package_share_directory(nav_params.PACKAGE))


def text(context: LaunchContext, name: str) -> str:
    return LaunchConfiguration(name).perform(context).strip()


def choice(context: LaunchContext, name: str, choices: tuple[str, ...]) -> str:
    value = text(context, name).lower()
    if value not in choices:
        raise ValueError(f"{name}:={value!r} is not one of {', '.join(choices)}")
    return value


def flag(context: LaunchContext, name: str) -> bool:
    return choice(context, name, BOOL_CHOICES) == "true"


def optional_float(context: LaunchContext, name: str) -> float | None:
    value = text(context, name)
    if not value:
        return None
    try:
        return float(value)
    except ValueError as e:
        raise ValueError(f"{name}:={value!r} is not a number") from e


def run_dir() -> Path:
    """A new directory for this launch's parameter files (next to bring-up's run dirs)."""
    return controllers.default_run_dir() / "nav"


def spawn_pose(context: LaunchContext) -> spawn.Spawn:
    """The robot's start pose for `world`/`spawn`/`spawn_x/y/yaw`, as sim.launch.py resolves it.

    Committed maps are in the world frame, so this is also AMCL's initial pose.
    """
    world = text(context, "world")
    if not world:
        raise ValueError("world:= is empty")
    spawn_yaml = Path(get_package_share_directory(BRINGUP)) / "config" / "isaac" / "spawn.yaml"
    preset = text(context, "spawn") or spawn.DEFAULT_PRESET
    return spawn.resolve(spawn_yaml, spawn.world_key(world), preset).with_overrides(
        x=optional_float(context, "spawn_x"),
        y=optional_float(context, "spawn_y"),
        yaw=optional_float(context, "spawn_yaw"),
    )


def localization_computed(context: LaunchContext, pkg_share: Path) -> tuple[dict, Path]:
    """(values localization.yaml needs from the launch, the map file)."""
    pose = spawn_pose(context)
    map_yaml = nav_params.resolve_map(
        pkg_share, spawn.world_key(text(context, "world")), text(context, "map")
    )
    computed = nav_params.deep_merge(
        nav_params.initial_pose_params(pose.x, pose.y, pose.yaw),
        nav_params.map_server_params(map_yaml),
    )
    return computed, map_yaml
