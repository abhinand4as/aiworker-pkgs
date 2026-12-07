"""Drive gains select command interfaces in Isaac's Controller Manager (architecture 11).

Stiffness > 0 gives `position`, stiffness 0 with damping gives `velocity`. If a gain edit flips a
joint's class, its controller fails to claim the interface at runtime; this catches it first, for
every joint, against both the merged controller YAML and upstream's ros2_control declaration.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from ffw_isaac_bringup import controllers, description, gains, robot_spec as spec


@pytest.fixture(scope="module")
def table(pkg_src: Path) -> dict[str, gains.JointGains]:
    # resolve() raises unless every movable joint matches exactly one group.
    return gains.resolve(gains.load(pkg_src / "config" / "isaac" / "drive_gains.yaml"))


@pytest.fixture(scope="module")
def urdf(upstream_urdf: str) -> ET.Element:
    return ET.fromstring(description.for_rsp(upstream_urdf))


def test_every_movable_urdf_joint_is_covered(table: dict, urdf: ET.Element) -> None:
    movable = {j.get("name") for j in urdf.findall("joint") if j.get("type") != "fixed"}
    assert set(table) == movable == set(spec.ALL_MOVABLE_JOINTS)


@pytest.mark.parametrize("controller", sorted(spec.CONTROLLER_JOINTS))
def test_trajectory_controller_interfaces(table: dict, merged: dict, controller: str) -> None:
    params = controllers.controller_params(merged, controller)
    (command,) = params["command_interfaces"]
    for joint in params["joints"]:
        assert table[joint].interface == command, (
            f"{controller} commands {joint}/{command}, but drive_gains.yaml group "
            f"'{table[joint].group}' makes it {table[joint].interface}"
        )


def test_swerve_interfaces(table: dict, merged: dict) -> None:
    swerve = controllers.controller_params(merged, spec.SWERVE_CONTROLLER)
    for joint in swerve["steering_joint_names"]:
        assert table[joint].interface == "position", joint
    for joint in swerve["wheel_joint_names"]:
        assert table[joint].interface == "velocity", joint


def test_matches_upstream_ros2_control(table: dict, urdf: ET.Element) -> None:
    """Isaac must offer each joint the command interface the real robot's hardware offers."""
    for rc in urdf.findall("ros2_control"):
        if rc.get("name") not in spec.SYSTEM_JOINTS:
            continue
        for joint in rc.findall("joint"):
            (command,) = (c.get("name") for c in joint.findall("command_interface"))
            assert table[joint.get("name")].interface == command, joint.get("name")


def test_mimic_followers_are_followers_and_nothing_else_is(table: dict) -> None:
    followers = {m.follower for m in spec.MIMIC_JOINTS}
    assert {j for j, g in table.items() if g.follower} == followers
    assert all(table[j].interface is None for j in followers)
    assert all(table[j].interface is not None for j in spec.CONTROLLABLE_JOINTS)


def test_linear_joints_are_the_prismatic_ones(urdf: ET.Element) -> None:
    prismatic = {j.get("name") for j in urdf.findall("joint") if j.get("type") == "prismatic"}
    assert prismatic == set(spec.LINEAR_JOINTS)
