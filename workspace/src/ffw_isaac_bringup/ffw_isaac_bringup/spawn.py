"""Spawn pose and initial joints per world and preset, from config/isaac/spawn.yaml.

Each world has named presets (every world has `default`; `test_arena` adds `table`), chosen with
the `spawn` launch argument. Validated on the ROS side, in sim.launch.py, so a typo in a joint
name fails the launch with a message instead of an Isaac log line. Pure Python: Isaac's
interpreter imports it too.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

from . import robot_spec as spec

DEFAULT_PRESET = "default"
_BASE_KEYS = ("x", "y", "z", "yaw")


class SpawnError(ValueError):
    """spawn.yaml is malformed or has no entry for the requested world or preset."""


@dataclass(frozen=True)
class Spawn:
    """base_link pose (m, rad) and initial joint positions (rad, m for prismatic joints)."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0
    joints: dict[str, float] = field(default_factory=dict)

    def with_overrides(
        self, x: float | None = None, y: float | None = None, yaw: float | None = None
    ) -> Spawn:
        return Spawn(
            x=self.x if x is None else x,
            y=self.y if y is None else y,
            z=self.z,
            yaw=self.yaw if yaw is None else yaw,
            joints=dict(self.joints),
        )


def _number(where: str, value: object) -> float:
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value):
        raise SpawnError(f"{where} must be a finite number, got {value!r}")
    return float(value)


def _parse_preset(where: str, entry: object) -> Spawn:
    if entry is None:
        entry = {}
    if not isinstance(entry, dict):
        raise SpawnError(f"{where} must be a mapping with 'base' and 'joints'")
    unknown = set(entry) - {"base", "joints"}
    if unknown:
        raise SpawnError(f"{where}: unknown keys {sorted(unknown)}")
    base = entry.get("base") or {}
    if not isinstance(base, dict) or set(base) - set(_BASE_KEYS):
        raise SpawnError(f"{where}.base: keys must be {list(_BASE_KEYS)}")
    joints = entry.get("joints") or {}
    if not isinstance(joints, dict):
        raise SpawnError(f"{where}.joints must be a mapping")
    unknown_joints = set(joints) - set(spec.CONTROLLABLE_JOINTS)
    if unknown_joints:
        raise SpawnError(
            f"{where}.joints: {sorted(unknown_joints)} are not controllable SG2 joints "
            "(mimic followers follow their leader)"
        )
    return Spawn(
        **{k: _number(f"{where}.base.{k}", base.get(k, 0.0)) for k in _BASE_KEYS},
        joints={j: _number(f"{where}.joints.{j}", v) for j, v in joints.items()},
    )


def presets(data: dict, world: str) -> dict[str, Spawn]:
    """Every preset of `world`, validated."""
    worlds = data.get("worlds") if isinstance(data, dict) else None
    if not isinstance(worlds, dict) or not worlds:
        raise SpawnError("spawn.yaml needs a non-empty 'worlds' mapping")
    if world not in worlds:
        raise SpawnError(f"spawn.yaml has no entry for world '{world}' (has: {sorted(worlds)})")
    entry = worlds[world]
    if not isinstance(entry, dict) or DEFAULT_PRESET not in entry:
        raise SpawnError(f"worlds.{world} needs a '{DEFAULT_PRESET}' preset")
    return {name: _parse_preset(f"worlds.{world}.{name}", e) for name, e in entry.items()}


def parse(data: dict, world: str, preset: str = DEFAULT_PRESET) -> Spawn:
    known = presets(data, world)
    if preset not in known:
        raise SpawnError(f"world '{world}' has no spawn preset '{preset}' (has: {sorted(known)})")
    return known[preset]


def load(path: str | Path, world: str, preset: str = DEFAULT_PRESET) -> Spawn:
    import yaml

    with open(path) as f:
        return parse(yaml.safe_load(f), world, preset)


def world_key(world: str) -> str:
    """The spawn.yaml key of a `world` launch argument: a name, a USD path, or a URL."""
    return Path(world).stem


def resolve(
    path: str | Path, key: str, preset: str = DEFAULT_PRESET, shipped: bool = False
) -> Spawn:
    """The preset for a world spawn.yaml knows; the origin for any other world.

    Shared by sim.launch.py (where Isaac puts the robot) and ffw_isaac_navigation (AMCL's initial
    pose), so the two cannot disagree. `shipped`: the world comes from worlds/, so a missing
    spawn.yaml entry is an error rather than the origin.
    """
    import yaml

    with open(path) as f:
        data = yaml.safe_load(f)
    if shipped or key in ((data or {}).get("worlds") or {}):
        return parse(data, key, preset)
    if preset != DEFAULT_PRESET:
        raise SpawnError(
            f"spawn:={preset}: world '{key}' has no presets in spawn.yaml; "
            "use spawn_x/spawn_y/spawn_yaw"
        )
    return Spawn()
