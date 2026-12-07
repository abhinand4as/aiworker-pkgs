"""Drive gains from config/isaac/drive_gains.yaml, resolved per joint and converted to USD units.

The gains decide two things at once: how stiffly a joint tracks its command, and which command
interface Isaac's Controller Manager infers for it (stiffness > 0 -> position; stiffness 0 and
damping > 0 -> velocity; neither -> effort; mimic follower -> none). Keeping that inference in one
function lets test_gains_interfaces compare it with the controllers we spawn.

The YAML is SI per radian (per metre for prismatic joints). USD angular drives are per degree;
`JointGains.usd()` is the only place that converts. This module does not touch USD: the sim app
(Phase 4) and the import drop test write the values. Pure Python so Isaac's interpreter imports it.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path

from . import robot_spec as spec

_DEG_PER_RAD = 180.0 / math.pi
_GROUP_KEYS = {"joints", "stiffness", "damping", "max_force", "max_velocity", "follower"}


class GainsError(ValueError):
    """drive_gains.yaml is malformed or does not cover the joints exactly once."""


@dataclass(frozen=True)
class UsdDrive:
    """Drive attribute values in USD units: per degree for angular drives, SI for linear ones."""

    stiffness: float
    damping: float
    max_force: float | None
    max_velocity: float | None


@dataclass(frozen=True)
class JointGains:
    """One joint's gains in YAML units (SI, per radian or per metre)."""

    joint: str
    group: str
    stiffness: float = 0.0
    damping: float = 0.0
    max_force: float | None = None
    max_velocity: float | None = None
    follower: bool = False

    @property
    def interface(self) -> str | None:
        """Command interface the Controller Manager infers from this drive; None for followers."""
        if self.follower:
            return None
        if self.stiffness > 0.0:
            return "position"
        if self.damping > 0.0:
            return "velocity"
        return "effort"

    @property
    def linear(self) -> bool:
        return self.joint in spec.LINEAR_JOINTS

    def usd(self) -> UsdDrive | None:
        """Values for the joint's USD DriveAPI; None for a mimic follower (no drive from us).

        Angular stiffness and damping are torque per radian in the YAML and per degree in USD, so
        they scale by pi/180; a velocity limit in rad/s becomes deg/s. Forces and linear values
        are unchanged.
        """
        if self.follower:
            return None
        if self.linear:
            return UsdDrive(self.stiffness, self.damping, self.max_force, self.max_velocity)
        return UsdDrive(
            stiffness=self.stiffness / _DEG_PER_RAD,
            damping=self.damping / _DEG_PER_RAD,
            max_force=self.max_force,
            max_velocity=None if self.max_velocity is None else self.max_velocity * _DEG_PER_RAD,
        )


@dataclass(frozen=True)
class Group:
    name: str
    pattern: re.Pattern[str]
    stiffness: float
    damping: float
    max_force: float | None
    max_velocity: float | None
    follower: bool


def _number(group: str, key: str, value: object, *, optional: bool) -> float | None:
    if value is None and optional:
        return None
    if isinstance(value, bool) or not isinstance(value, int | float):
        raise GainsError(f"group '{group}': {key} must be a number, got {value!r}")
    if value < 0 or not math.isfinite(value):
        raise GainsError(f"group '{group}': {key} must be finite and >= 0, got {value}")
    return float(value)


def parse(data: dict) -> tuple[Group, ...]:
    """Validate the YAML structure; return the groups in file order."""
    groups = data.get("groups") if isinstance(data, dict) else None
    if not isinstance(groups, dict) or not groups:
        raise GainsError("drive_gains.yaml needs a non-empty 'groups' mapping")
    out = []
    for name, body in groups.items():
        if not isinstance(body, dict):
            raise GainsError(f"group '{name}' must be a mapping")
        unknown = set(body) - _GROUP_KEYS
        if unknown:
            raise GainsError(f"group '{name}': unknown keys {sorted(unknown)}")
        if not isinstance(body.get("joints"), str):
            raise GainsError(f"group '{name}': 'joints' must be a regex string")
        follower = body.get("follower", False)
        if not isinstance(follower, bool):
            raise GainsError(f"group '{name}': follower must be true or false")
        if follower:
            extra = set(body) - {"joints", "follower"}
            if extra:
                raise GainsError(
                    f"group '{name}': a follower group takes no gains, got {sorted(extra)}"
                )
        elif "stiffness" not in body or "damping" not in body:
            raise GainsError(f"group '{name}': stiffness and damping are required")
        out.append(
            Group(
                name=name,
                pattern=re.compile(body["joints"]),
                stiffness=_number(name, "stiffness", body.get("stiffness", 0.0), optional=False),
                damping=_number(name, "damping", body.get("damping", 0.0), optional=False),
                max_force=_number(name, "max_force", body.get("max_force"), optional=True),
                max_velocity=_number(name, "max_velocity", body.get("max_velocity"), optional=True),
                follower=follower,
            )
        )
    return tuple(out)


def load(path: str | Path) -> tuple[Group, ...]:
    import yaml

    with open(path) as f:
        return parse(yaml.safe_load(f))


def resolve(
    groups: tuple[Group, ...], joints: tuple[str, ...] = spec.ALL_MOVABLE_JOINTS
) -> dict[str, JointGains]:
    """Gains for each joint. Raises if a joint matches no group or several, or a group matches none."""
    problems = []
    out: dict[str, JointGains] = {}
    used: set[str] = set()
    for joint in joints:
        matches = [g for g in groups if g.pattern.fullmatch(joint)]
        used.update(g.name for g in matches)
        if len(matches) != 1:
            problems.append(f"{joint}: matches {[g.name for g in matches] or 'no group'}")
            continue
        g = matches[0]
        out[joint] = JointGains(
            joint=joint,
            group=g.name,
            stiffness=g.stiffness,
            damping=g.damping,
            max_force=g.max_force,
            max_velocity=g.max_velocity,
            follower=g.follower,
        )
    unused = [g.name for g in groups if g.name not in used]
    if unused:
        problems.append(f"groups matching no joint: {unused}")
    if problems:
        raise GainsError(
            "drive_gains.yaml does not cover each joint once:\n  " + "\n  ".join(problems)
        )
    return out
