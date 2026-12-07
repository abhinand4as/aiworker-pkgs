"""Upstream controller YAML and upstream URDF still agree with each other and with robot_spec.

These fail after an upstream bump that renames a joint, moves a swerve module, changes the wheel
or adds a controller. Fix our side or stop and report; never relax them silently.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET

import pytest

from ffw_isaac_bringup import controllers, description, robot_spec as spec

ORIGIN_TOL_M = 1e-4


@pytest.fixture(scope="module")
def urdf(upstream_urdf: str) -> ET.Element:
    return ET.fromstring(description.for_rsp(upstream_urdf))


@pytest.fixture(scope="module")
def urdf_interfaces(urdf: ET.Element) -> dict[str, tuple[str, ...]]:
    """Joint -> command interfaces, over upstream's actuated ros2_control systems."""
    out: dict[str, tuple[str, ...]] = {}
    for rc in urdf.findall("ros2_control"):
        if rc.get("name") not in spec.SYSTEM_JOINTS:
            continue
        for joint in rc.findall("joint"):
            out[joint.get("name")] = tuple(
                c.get("name") for c in joint.findall("command_interface")
            )
    return out


def _joint(urdf: ET.Element, name: str) -> ET.Element:
    joint = urdf.find(f"joint[@name='{name}']")
    assert joint is not None, f"joint {name} not in URDF"
    return joint


def test_spawn_list_matches_spec() -> None:
    stages = controllers.spawn_list()
    assert stages[0] == (spec.JOINT_STATE_BROADCASTER,)
    assert tuple(c for stage in stages for c in stage) == spec.SPAWNED_CONTROLLERS
    assert not set(spec.NEVER_SPAWNED) & set(spec.SPAWNED_CONTROLLERS)


def test_upstream_declares_exactly_the_known_controllers(merged: dict) -> None:
    declared = set(controllers.controller_types(merged))
    assert declared == set(spec.SPAWNED_CONTROLLERS) | set(spec.NEVER_SPAWNED), (
        "upstream added or removed a controller; decide whether we spawn it"
    )
    assert (
        controllers.controller_types(merged)[spec.SWERVE_CONTROLLER]
        == "ffw_swerve_drive_controller/SwerveDriveController"
    )


@pytest.mark.parametrize("controller", sorted(spec.CONTROLLER_JOINTS))
def test_trajectory_controller_joints(
    merged: dict, urdf_interfaces: dict[str, tuple[str, ...]], controller: str
) -> None:
    params = controllers.controller_params(merged, controller)
    joints, command = spec.CONTROLLER_JOINTS[controller]
    assert tuple(params["joints"]) == joints
    assert params["command_interfaces"] == [command]
    for joint in joints:
        assert command in urdf_interfaces.get(joint, ()), (
            f"{controller} commands {joint}/{command}, which upstream ros2_control does not offer"
        )


def _claims(merged: dict) -> dict[str, list[str]]:
    claims: dict[str, list[str]] = {}
    for controller in spec.CONTROLLER_JOINTS:
        for joint in controllers.controller_params(merged, controller)["joints"]:
            claims.setdefault(joint, []).append(controller)
    swerve = controllers.controller_params(merged, spec.SWERVE_CONTROLLER)
    for joint in swerve["steering_joint_names"] + swerve["wheel_joint_names"]:
        claims.setdefault(joint, []).append(spec.SWERVE_CONTROLLER)
    return claims


def test_one_controller_per_joint_and_every_joint_commanded(merged: dict, urdf: ET.Element) -> None:
    claims = _claims(merged)
    shared = {j: c for j, c in claims.items() if len(c) > 1}
    assert not shared, f"joints claimed by several spawned controllers: {shared}"
    assert set(claims) == set(spec.CONTROLLABLE_JOINTS)
    for joint in claims:
        _joint(urdf, joint)
    mimic_followers = {m.follower for m in spec.MIMIC_JOINTS}
    assert not mimic_followers & set(claims), "mimic followers must not be commanded"


def test_swerve_joints_and_interfaces(
    merged: dict, urdf_interfaces: dict[str, tuple[str, ...]]
) -> None:
    swerve = controllers.controller_params(merged, spec.SWERVE_CONTROLLER)
    assert tuple(swerve["steering_joint_names"]) == spec.STEER_JOINTS
    assert tuple(swerve["wheel_joint_names"]) == spec.WHEEL_JOINTS
    for joint in spec.STEER_JOINTS:
        assert urdf_interfaces[joint] == ("position",)
    for joint in spec.WHEEL_JOINTS:
        assert urdf_interfaces[joint] == ("velocity",)


def test_swerve_module_offsets_match_steering_origins(merged: dict, urdf: ET.Element) -> None:
    swerve = controllers.controller_params(merged, spec.SWERVE_CONTROLLER)
    for i, joint in enumerate(spec.STEER_JOINTS):
        origin = _joint(urdf, joint).find("origin")
        assert origin.get("rpy", "0 0 0").split() == ["0", "0", "0"]
        assert _joint(urdf, joint).find("parent").get("link") == spec.BASE_LINK
        x, y, _z = (float(v) for v in origin.get("xyz").split())
        assert swerve["module_x_offsets"][i] == pytest.approx(x, abs=ORIGIN_TOL_M), joint
        assert swerve["module_y_offsets"][i] == pytest.approx(y, abs=ORIGIN_TOL_M), joint


def test_swerve_wheel_radius_matches_collision(merged: dict, urdf: ET.Element) -> None:
    radius = controllers.controller_params(merged, spec.SWERVE_CONTROLLER)["wheel_radius"]
    assert radius == pytest.approx(0.0865)
    for joint in spec.WHEEL_JOINTS:
        child = _joint(urdf, joint).find("child").get("link")
        link = urdf.find(f"link[@name='{child}']")
        cylinders = link.findall("collision/geometry/cylinder")
        assert len(cylinders) == 1, f"{child}: expected one collision cylinder"
        assert float(cylinders[0].get("radius")) == pytest.approx(radius), child


def test_swerve_frames(merged: dict) -> None:
    swerve = controllers.controller_params(merged, spec.SWERVE_CONTROLLER)
    assert swerve["base_frame_id"] == spec.BASE_LINK
    assert swerve["odom_frame_id"] == "odom"
    assert swerve["enable_odom_tf"] is True


def test_merged_manager_runs_on_sim_time(merged: dict) -> None:
    cm = controllers.controller_manager_params(merged)
    assert cm["use_sim_time"] is True
    assert cm["update_rate"] == 100
