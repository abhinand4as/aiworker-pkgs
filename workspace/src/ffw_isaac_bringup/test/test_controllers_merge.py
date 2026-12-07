"""controllers.merge(): overlay wins, everything else is upstream's, output is valid ROS params."""

from __future__ import annotations

from pathlib import Path

import pytest
import rclpy
import yaml

from ffw_isaac_bringup import controllers, robot_spec as spec


def _leaves(d: dict, prefix: tuple = ()) -> dict[tuple, object]:
    out: dict[tuple, object] = {}
    for key, value in d.items():
        if isinstance(value, dict):
            out.update(_leaves(value, (*prefix, key)))
        else:
            out[(*prefix, key)] = value
    return out


def test_repeated_top_level_keys_are_merged(tmp_path: Path) -> None:
    path = tmp_path / "dup.yaml"
    path.write_text(
        "/**:\n  a:\n    ros__parameters: {x: 1}\n/**:\n  b:\n    ros__parameters: {y: 2}\n"
        "/**:\n  a:\n    ros__parameters: {z: 3}\n"
    )
    assert controllers.load(path) == {
        "/**": {"a": {"ros__parameters": {"x": 1, "z": 3}}, "b": {"ros__parameters": {"y": 2}}}
    }


def test_upstream_sections_all_survive_loading() -> None:
    """Plain yaml.safe_load keeps only upstream's last `/**:` block; ours must keep all."""
    loaded = controllers.load(controllers.upstream_path())
    assert set(loaded["/**"]) >= {spec.CONTROLLER_MANAGER, *spec.MOTION_CONTROLLERS}


def test_deep_merge_does_not_mutate_inputs() -> None:
    base = {"a": {"b": 1, "c": [1]}}
    overlay = {"a": {"b": 2}}
    out = controllers.deep_merge(base, overlay)
    assert out == {"a": {"b": 2, "c": [1]}}
    assert base == {"a": {"b": 1, "c": [1]}}
    out["a"]["c"].append(2)
    assert base["a"]["c"] == [1]


def test_overlay_wins_and_upstream_is_otherwise_untouched(merged: dict, overlay_path: Path) -> None:
    upstream = _leaves(controllers.load(controllers.upstream_path()))
    overlay = _leaves(controllers.load(overlay_path))
    result = _leaves(merged)
    for key, value in overlay.items():
        assert result[key] == value, key
    for key, value in upstream.items():
        if key not in overlay:
            assert result[key] == value, key
    assert set(result) == set(upstream) | set(overlay)


def test_with_use_sim_time() -> None:
    params = {"/**": {spec.CONTROLLER_MANAGER: {"ros__parameters": {"update_rate": 100}}}}
    out = controllers.with_use_sim_time(params, False)
    assert controllers.controller_manager_params(out) == {"update_rate": 100, "use_sim_time": False}


def test_write_round_trips(merged: dict, tmp_path: Path) -> None:
    path = controllers.write(merged, tmp_path / "run")
    assert path == tmp_path / "run" / controllers.FILENAME
    assert yaml.safe_load(path.read_text()) == merged


def _params_seen_by(node_name: str, params_file: Path) -> dict:
    """Parameters a node named `node_name` receives from `--params-file`, parsed by rcl itself.

    rclpy's parameter_dict_from_yaml_file does not understand upstream's `/**: <node>:` nesting;
    rcl_yaml_param_parser does, and it is what ros2_control_node and controllers use.
    """
    context = rclpy.Context()
    rclpy.init(args=["--ros-args", "--params-file", str(params_file)], context=context)
    try:
        node = rclpy.create_node(
            node_name,
            context=context,
            automatically_declare_parameters_from_overrides=True,
        )
        values = {name: p.value for name, p in node.get_parameters_by_prefix("").items()}
        node.destroy_node()
        return values
    finally:
        rclpy.shutdown(context=context)


@pytest.mark.parametrize("node", [spec.CONTROLLER_MANAGER, *spec.MOTION_CONTROLLERS])
def test_output_loads_as_ros_params(merged: dict, tmp_path: Path, node: str) -> None:
    params = _params_seen_by(node, controllers.write(merged, tmp_path))
    if node == spec.CONTROLLER_MANAGER:
        assert params["use_sim_time"] is True
        assert params["update_rate"] == 100
        assert (
            params[f"{spec.SWERVE_CONTROLLER}.type"]
            == "ffw_swerve_drive_controller/SwerveDriveController"
        )
    elif node == spec.SWERVE_CONTROLLER:
        assert params["wheel_radius"] == pytest.approx(0.0865)
        assert list(params["steering_joint_names"]) == list(spec.STEER_JOINTS)
    else:
        assert list(params["joints"]) == list(spec.CONTROLLER_JOINTS[node][0])


def test_default_run_dir_is_unique() -> None:
    a, b = controllers.default_run_dir(), controllers.default_run_dir()
    assert a != b
    assert a.parent.name == "aiw"
