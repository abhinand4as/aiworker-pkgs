"""Spawn pose and initial joints per world, from config/isaac/spawn.yaml.

Validated on the ROS side, in sim.launch.py, so a typo in a joint name fails the launch with a
message instead of an Isaac log line. Pure Python: Isaac's interpreter imports it too.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

from . import robot_spec as spec

_BASE_KEYS = ("x", "y", "z", "yaw")


class SpawnError(ValueError):
    """spawn.yaml is malformed or has no entry for the requested world."""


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


def parse(data: dict, world: str) -> Spawn:
    worlds = data.get("worlds") if isinstance(data, dict) else None
    if not isinstance(worlds, dict) or not worlds:
        raise SpawnError("spawn.yaml needs a non-empty 'worlds' mapping")
    if world not in worlds:
        raise SpawnError(f"spawn.yaml has no entry for world '{world}' (has: {sorted(worlds)})")
    entry = worlds[world] or {}
    unknown = set(entry) - {"base", "joints"}
    if unknown:
        raise SpawnError(f"worlds.{world}: unknown keys {sorted(unknown)}")
    base = entry.get("base") or {}
    if set(base) - set(_BASE_KEYS):
        raise SpawnError(f"worlds.{world}.base: keys must be {list(_BASE_KEYS)}")
    joints = entry.get("joints") or {}
    if not isinstance(joints, dict):
        raise SpawnError(f"worlds.{world}.joints must be a mapping")
    unknown_joints = set(joints) - set(spec.CONTROLLABLE_JOINTS)
    if unknown_joints:
        raise SpawnError(
            f"worlds.{world}.joints: {sorted(unknown_joints)} are not controllable SG2 joints "
            "(mimic followers follow their leader)"
        )
    return Spawn(
        **{k: _number(f"worlds.{world}.base.{k}", base.get(k, 0.0)) for k in _BASE_KEYS},
        joints={j: _number(f"worlds.{world}.joints.{j}", v) for j, v in joints.items()},
    )


def load(path: str | Path, world: str) -> Spawn:
    import yaml

    with open(path) as f:
        return parse(yaml.safe_load(f), world)
