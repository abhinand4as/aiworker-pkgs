"""spawn.yaml is validated before Isaac starts, so a typo fails the launch with a message."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from ffw_isaac_bringup import spawn


def test_shipped_worlds_load(pkg_src: Path) -> None:
    worlds = sorted(p.stem for p in (pkg_src / "worlds").glob("*.usda"))
    assert worlds, "no worlds/*.usda"
    data = yaml.safe_load((pkg_src / "config" / "isaac" / "spawn.yaml").read_text())
    assert set(data["worlds"]) == set(worlds), "one spawn.yaml entry per shipped world"
    for world in worlds:
        for name, s in spawn.presets(data, world).items():
            assert s.z == 0.0, f"{world}.{name}: the drop test settles base_link at z ~ 0"


def test_values_overrides_and_presets() -> None:
    data = {
        "worlds": {
            "w": {
                "default": {"base": {"x": 1, "yaw": 0.5}, "joints": {"lift_joint": 0.1}},
                "other": {"base": {"y": -2}},
            }
        }
    }
    s = spawn.parse(data, "w")
    assert (s.x, s.y, s.z, s.yaw, s.joints) == (1.0, 0.0, 0.0, 0.5, {"lift_joint": 0.1})
    o = s.with_overrides(y=2.0)
    assert (o.x, o.y, o.yaw) == (1.0, 2.0, 0.5)
    assert s.with_overrides() == s
    assert spawn.parse(data, "w", "other") == spawn.Spawn(y=-2.0)


@pytest.mark.parametrize(
    ("data", "preset", "message"),
    [
        ({}, "default", "worlds"),
        ({"worlds": {"other": {"default": {}}}}, "default", "no entry for world 'w'"),
        ({"worlds": {"w": {"table": {}}}}, "table", "needs a 'default' preset"),
        ({"worlds": {"w": {"default": {}}}}, "table", "no spawn preset 'table'"),
        ({"worlds": {"w": {"default": {"pose": {}}}}}, "default", "unknown keys"),
        ({"worlds": {"w": {"default": [1]}}}, "default", "must be a mapping"),
        ({"worlds": {"w": {"default": {"base": {"roll": 0}}}}}, "default", "keys must be"),
        ({"worlds": {"w": {"default": {"base": {"x": "1"}}}}}, "default", "finite number"),
        ({"worlds": {"w": {"default": {"base": {"x": float("nan")}}}}}, "default", "finite"),
        ({"worlds": {"w": {"default": {"joints": {"arm_l_joint9": 0}}}}}, "default", "joint9"),
        ({"worlds": {"w": {"default": {"joints": {"gripper_l_joint2": 0}}}}}, "default", "mimic"),
        # A bad preset fails even when another one is requested: the whole world is validated.
        ({"worlds": {"w": {"default": {}, "x": {"base": {"z": "a"}}}}}, "default", "worlds.w.x"),
    ],
)
def test_malformed_is_rejected(data: dict, preset: str, message: str) -> None:
    with pytest.raises(spawn.SpawnError, match=message):
        spawn.parse(data, "w", preset)


def test_resolve_known_and_unknown_worlds(pkg_src: Path, tmp_path: Path) -> None:
    path = pkg_src / "config" / "isaac" / "spawn.yaml"
    assert spawn.world_key("test_arena") == "test_arena"
    assert spawn.world_key("/some/dir/test_arena.usda") == "test_arena"
    assert spawn.world_key("https://host/Envs/warehouse.usd") == "warehouse"
    assert spawn.resolve(path, "test_arena", "table").x == pytest.approx(3.1)
    # A world spawn.yaml does not know starts at the origin, and only with the default preset.
    assert spawn.resolve(path, "warehouse") == spawn.Spawn()
    with pytest.raises(spawn.SpawnError, match="no presets"):
        spawn.resolve(path, "warehouse", "table")
    with pytest.raises(spawn.SpawnError, match="no entry"):
        spawn.resolve(path, "warehouse", shipped=True)
