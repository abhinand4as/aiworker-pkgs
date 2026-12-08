"""spawn.yaml is validated before Isaac starts, so a typo fails the launch with a message."""

from __future__ import annotations

from pathlib import Path

import pytest

from ffw_isaac_bringup import spawn


def test_shipped_worlds_load(pkg_src: Path) -> None:
    worlds = sorted(p.stem for p in (pkg_src / "worlds").glob("*.usda"))
    assert worlds, "no worlds/*.usda"
    for world in worlds:
        s = spawn.load(pkg_src / "config" / "isaac" / "spawn.yaml", world)
        assert s.z == 0.0, "the drop test settles base_link at z ~ 0"


def test_values_and_overrides() -> None:
    data = {"worlds": {"w": {"base": {"x": 1, "yaw": 0.5}, "joints": {"lift_joint": 0.1}}}}
    s = spawn.parse(data, "w")
    assert (s.x, s.y, s.z, s.yaw, s.joints) == (1.0, 0.0, 0.0, 0.5, {"lift_joint": 0.1})
    o = s.with_overrides(y=2.0)
    assert (o.x, o.y, o.yaw) == (1.0, 2.0, 0.5)
    assert s.with_overrides() == s


@pytest.mark.parametrize(
    ("data", "message"),
    [
        ({}, "worlds"),
        ({"worlds": {"other": {}}}, "no entry for world 'w'"),
        ({"worlds": {"w": {"pose": {}}}}, "unknown keys"),
        ({"worlds": {"w": {"base": {"roll": 0}}}}, "keys must be"),
        ({"worlds": {"w": {"base": {"x": "1"}}}}, "finite number"),
        ({"worlds": {"w": {"base": {"x": float("nan")}}}}, "finite number"),
        ({"worlds": {"w": {"joints": {"arm_l_joint9": 0}}}}, "arm_l_joint9"),
        ({"worlds": {"w": {"joints": {"gripper_l_joint2": 0}}}}, "mimic followers"),
    ],
)
def test_malformed_is_rejected(data: dict, message: str) -> None:
    with pytest.raises(spawn.SpawnError, match=message):
        spawn.parse(data, "w")
