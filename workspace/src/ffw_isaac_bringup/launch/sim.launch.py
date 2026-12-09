"""Isaac Sim 6.2.0 with the SG2: merges controller YAML, resolves world and robot USD, starts Isaac.

Isaac runs as `$ISAACSIM_PATH/python.sh <share>/isaac/sim_app.py` and inherits this launch's
environment, so it must be started from a shell with scripts/lib/env.sh sourced (system Jazzy
and our overlay): that is how its in-process Controller Manager finds ffw_swerve_drive_controller.
When Isaac exits, for whatever reason, the whole launch shuts down.

Everything is computed before Isaac starts and fails here with a message, not in the Isaac log:
unknown world or spawn preset, bad spawn.yaml or sensors.yaml, a stale or missing robot USD
(re-imported when `regenerate_usd:=auto`), or an Isaac other than 6.2.x.

`world` is a name in worlds/ (test_arena, empty), a USD file path, or a URL such as an
environment on NVIDIA's Isaac Sim 6.2 asset server (worlds/README.md). Worlds without an entry
in spawn.yaml start the robot at the origin; spawn_x/y/yaw move it.
"""

from __future__ import annotations

import json
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

from ffw_isaac_bringup import controllers, robot_usd, sensors_spec, spawn, usd_cache

PACKAGE = "ffw_isaac_bringup"
BOOL_CHOICES = ("true", "false")
REGENERATE_CHOICES = ("auto", "always", "never")
SUPPORTED_ISAAC = "6.2."
STATUS_NAME = "sim_status.json"
DEFAULT_WORLD = "test_arena"
URL_SCHEMES = ("http://", "https://", "omniverse://")
# Wall seconds launch waits after SIGINT before SIGTERM. python.sh does not exec, so the signal
# reaches bash, not Isaac; bash only dies on SIGTERM, and sim_app.py's parent-death signal then
# stops Isaac cleanly.
SIGTERM_TIMEOUT_S = "3"


def _text(context: LaunchContext, name: str) -> str:
    return LaunchConfiguration(name).perform(context).strip()


def _choice(context: LaunchContext, name: str, choices: tuple[str, ...]) -> str:
    value = _text(context, name).lower()
    if value not in choices:
        raise ValueError(f"{name}:={value!r} is not one of {', '.join(choices)}")
    return value


def _optional_float(context: LaunchContext, name: str) -> float | None:
    value = _text(context, name)
    if not value:
        return None
    try:
        return float(value)
    except ValueError as e:
        raise ValueError(f"{name}:={value!r} is not a number") from e


def resolve_world(share: Path, world: str) -> tuple[str, str, bool]:
    """(USD path or URL for Isaac, spawn.yaml key, shipped in worlds/).

    A name is a file in worlds/; a path is used as given (its stem is the spawn.yaml key); a URL
    goes to Isaac unchecked (Isaac's log says if it cannot be fetched).
    """
    if not world:
        raise ValueError("world:= is empty")
    if world.startswith(URL_SCHEMES):
        return world, Path(world).stem, False
    if "/" in world or world.endswith((".usd", ".usda", ".usdc")):
        path = Path(world).expanduser().resolve()
        if not path.is_file():
            raise ValueError(f"world {path} does not exist")
        return str(path), path.stem, path.parent == share / "worlds"
    path = share / "worlds" / f"{world}.usda"
    if not path.is_file():
        names = sorted(p.stem for p in (share / "worlds").glob("*.usda"))
        raise ValueError(f"world '{world}' is not one of {names} (or give a USD path or URL)")
    return str(path), world, True


def resolve_spawn(spawn_yaml: Path, key: str, shipped: bool, preset: str) -> spawn.Spawn:
    """The preset for a world spawn.yaml knows; the origin for any other world."""
    import yaml

    data = yaml.safe_load(spawn_yaml.read_text())
    if shipped or key in (data.get("worlds") or {}):
        return spawn.parse(data, key, preset)
    if preset != spawn.DEFAULT_PRESET:
        raise ValueError(
            f"spawn:={preset}: world '{key}' has no presets in spawn.yaml; "
            "use spawn_x/spawn_y/spawn_yaw"
        )
    return spawn.Spawn()


def check_isaac(allow_untested: bool) -> str:
    version = usd_cache.isaac_version(robot_usd.isaacsim_path())
    if not version.startswith(SUPPORTED_ISAAC) and not allow_untested:
        raise RuntimeError(
            f"Isaac Sim {version} at {robot_usd.isaacsim_path()}: only {SUPPORTED_ISAAC}x is "
            "supported (allow_untested_isaac:=true to try anyway)"
        )
    return version


def resolve_robot(override: str, regenerate: str) -> Path:
    if override:
        return robot_usd.resolve(robot_usd=override)
    if regenerate == "never":
        entry = usd_cache.current()
        if entry is None:
            raise RuntimeError(
                "regenerate_usd:=never but no robot USD is cached; "
                "run `ros2 run ffw_isaac_bringup import_robot`"
            )
        return entry.usd
    return robot_usd.ensure(force=regenerate == "always").usd


def _setup(context: LaunchContext) -> list:
    share = Path(get_package_share_directory(PACKAGE))
    headless = _choice(context, "headless", BOOL_CHOICES) == "true"
    cameras = _choice(context, "cameras", BOOL_CHOICES) == "true"
    regenerate = _choice(context, "regenerate_usd", REGENERATE_CHOICES)
    allow_untested = _choice(context, "allow_untested_isaac", BOOL_CHOICES) == "true"
    world_path, world_key, shipped = resolve_world(share, _text(context, "world"))
    preset = _text(context, "spawn") or spawn.DEFAULT_PRESET
    pose = resolve_spawn(share / "config" / "isaac" / "spawn.yaml", world_key, shipped, preset)
    pose = pose.with_overrides(
        x=_optional_float(context, "spawn_x"),
        y=_optional_float(context, "spawn_y"),
        yaw=_optional_float(context, "spawn_yaw"),
    )

    sensors_spec.load(share / "config" / "isaac" / "sensors.yaml")  # fail here, not in Isaac
    version = check_isaac(allow_untested)
    usd = resolve_robot(_text(context, "robot_usd"), regenerate)

    run_dir = Path(_text(context, "run_dir") or controllers.default_run_dir())
    merged = controllers.merge(
        controllers.upstream_path(), share / "config" / "controllers_isaac.yaml"
    )
    controllers_yaml = controllers.write(merged, run_dir)
    status = run_dir / STATUS_NAME

    cmd = [
        str(robot_usd.isaacsim_path() / "python.sh"),
        str(share / "isaac" / "sim_app.py"),
        "--world",
        world_path,
        "--robot-usd",
        str(usd),
        "--controllers",
        str(controllers_yaml),
        "--spawn",
        json.dumps({"x": pose.x, "y": pose.y, "z": pose.z, "yaw": pose.yaw, "joints": pose.joints}),
        "--config-dir",
        str(share / "config" / "isaac"),
        "--status-file",
        str(status),
    ]
    if headless:
        cmd.append("--headless")
    if cameras:
        cmd.append("--cameras")

    isaac = ExecuteProcess(
        cmd=cmd,
        name="isaac_sim",
        output="screen",
        additional_env={"PYTHONUNBUFFERED": "1"},
        sigterm_timeout=SIGTERM_TIMEOUT_S,
    )
    return [
        LogInfo(
            msg=f"Isaac Sim {version}: world {world_path} (spawn {preset}: x {pose.x}, y {pose.y}, "
            f"yaw {pose.yaw}), robot {usd}, run dir {run_dir} "
            f"(AMENT_PREFIX_PATH has {len(os.environ.get('AMENT_PREFIX_PATH', '').split(':'))} "
            "entries)"
        ),
        isaac,
        RegisterEventHandler(
            OnProcessExit(
                target_action=isaac,
                on_exit=[EmitEvent(event=Shutdown(reason="Isaac Sim exited"))],
            )
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=DEFAULT_WORLD,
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
                "cameras",
                default_value="false",
                choices=list(BOOL_CHOICES),
                description="camera sensors (accepted, not simulated yet: plan backlog 1)",
            ),
            DeclareLaunchArgument(
                "regenerate_usd",
                default_value="auto",
                choices=list(REGENERATE_CHOICES),
                description="auto: re-import when stale; always; never: use the cached USD",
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
                description="directory for this run's controllers.yaml and sim_status.json; "
                "empty: a new one under $XDG_RUNTIME_DIR/aiw",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
