"""nav_params: overrides land where they belong, sim time cannot be turned off, maps and poses."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from ffw_isaac_navigation import nav_params as np

P = np.PARAMS_KEY


def test_param_blocks_name_nested_nodes() -> None:
    doc = {"a": {P: {"x": 1}}, "costmap": {"costmap": {P: {"y": 2}}}, "junk": 3}
    assert dict(np.param_blocks(doc)) == {"a": {"x": 1}, "costmap/costmap": {"y": 2}}


def test_check_sim_time() -> None:
    np.check_sim_time({"a": {P: {"use_sim_time": True}}}, "ok")
    for bad in (
        {"a": {P: {}}},
        {"a": {P: {"use_sim_time": False}}},
        {"a": {P: {"use_sim_time": "true"}}},
    ):
        with pytest.raises(np.NavParamsError, match="use_sim_time"):
            np.check_sim_time(bad, "bad")
    with pytest.raises(np.NavParamsError, match="no 'ros__parameters'"):
        np.check_sim_time({"a": 1}, "empty")


@pytest.mark.parametrize(
    ("text", "message"),
    [("{", "not valid JSON"), ("[1]", "JSON object of objects"), ('{"a": 1}', "object of objects")],
)
def test_parse_overrides_rejects(text: str, message: str) -> None:
    with pytest.raises(np.NavParamsError, match=message):
        np.parse_overrides(text)


def test_parse_overrides_empty() -> None:
    assert np.parse_overrides("") == {}
    assert np.parse_overrides("  ") == {}


def test_overrides_go_to_their_file_and_unknown_fail(docs: dict) -> None:
    overrides = {"amcl": {P: {"max_beams": 30}}, "controller_server": {P: {"x": 1}}}
    split = np.split_overrides(overrides, docs)
    assert split["localization"] == {"amcl": overrides["amcl"]}
    assert split["nav2"] == {"controller_server": overrides["controller_server"]}
    assert split["slam"] == {}
    with pytest.raises(np.NavParamsError, match="unknown nodes"):
        np.split_overrides({"amlc": {}}, docs)


def test_prepare_applies_computed_then_overrides(pkg_src: Path, tmp_path: Path) -> None:
    computed = {"localization": np.initial_pose_params(1.0, 2.0, 0.5)}
    text = '{"amcl": {"ros__parameters": {"initial_pose": {"x": 9.0}}}, "slam_toolbox": {}}'
    files = np.prepare(pkg_src, ["localization"], text, tmp_path, computed=computed)
    assert set(files) == {"localization"}
    amcl = yaml.safe_load(files["localization"].read_text())["amcl"][P]
    assert amcl["initial_pose"] == {"x": 9.0, "y": 2.0, "z": 0.0, "yaw": 0.5}
    assert amcl["robot_model_type"] == "nav2_amcl::OmniMotionModel"  # the rest untouched


def test_prepare_refuses_wall_time(pkg_src: Path, tmp_path: Path) -> None:
    text = '{"controller_server": {"ros__parameters": {"use_sim_time": false}}}'
    with pytest.raises(np.NavParamsError, match="controller_server"):
        np.prepare(pkg_src, ["nav2"], text, tmp_path)
    with pytest.raises(np.NavParamsError, match="unknown parameter files"):
        np.prepare(pkg_src, ["nav3"], "", tmp_path)


def test_initial_pose_rejects_non_finite() -> None:
    with pytest.raises(np.NavParamsError, match="not finite"):
        np.initial_pose_params(float("nan"), 0.0, 0.0)


def test_resolve_map(pkg_src: Path, tmp_path: Path) -> None:
    assert np.resolve_map(pkg_src, "test_arena", "") == pkg_src / "maps" / "test_arena.yaml"
    with pytest.raises(np.NavParamsError, match="no committed map for world 'empty'"):
        np.resolve_map(pkg_src, "empty", "")
    other = tmp_path / "m.yaml"
    other.write_text("image: m.pgm\n")
    assert np.resolve_map(pkg_src, "empty", str(other)) == other
    with pytest.raises(np.NavParamsError, match="not an existing"):
        np.resolve_map(pkg_src, "empty", str(tmp_path / "missing.yaml"))


def test_world_origin() -> None:
    assert np.world_origin([-5.0, -6.0, 0.0], -3.0, 0.5, 0.0) == [-8.0, -5.5, 0.0]
    with pytest.raises(np.NavParamsError, match="yaw"):
        np.world_origin([0.0, 0.0, 0.0], 0.0, 0.0, 0.3)
    with pytest.raises(np.NavParamsError, match=r"\[x, y, yaw\]"):
        np.world_origin([0.0, 0.0], 0.0, 0.0, 0.0)
