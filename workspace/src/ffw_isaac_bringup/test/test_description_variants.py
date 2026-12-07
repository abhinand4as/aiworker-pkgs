"""Each URDF variant is what its consumer needs, and upstream still matches robot_spec."""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET

import pytest

from ffw_isaac_bringup import description, robot_spec as spec

BUILDERS = {
    "rsp": description.for_rsp,
    "import": description.for_import,
    "mock": description.for_mock,
}


@pytest.fixture(scope="module")
def variants(upstream_urdf: str) -> dict[str, str]:
    return {name: build(upstream_urdf) for name, build in BUILDERS.items()}


def _root(urdf: str) -> ET.Element:
    return ET.fromstring(urdf)


def test_spec_counts() -> None:
    assert len(spec.FOLLOWER_JOINTS) == 22
    assert len(spec.BASE_JOINTS) == 3
    assert len(spec.MIMIC_JOINTS) == 6
    assert len(set(spec.ALL_MOVABLE_JOINTS)) == len(spec.ALL_MOVABLE_JOINTS) == 31


@pytest.mark.parametrize("name", BUILDERS)
def test_variant_validates(variants: dict[str, str], name: str) -> None:
    description.validate(variants[name], name)


def test_raw_render_is_not_a_variant(upstream_urdf: str) -> None:
    with pytest.raises(description.DescriptionError, match="<gazebo> present"):
        description.validate(upstream_urdf, "rsp")


def test_rsp_keeps_upstream_ros2_control(variants: dict[str, str]) -> None:
    systems = {rc.get("name") for rc in _root(variants["rsp"]).findall("ros2_control")}
    assert {spec.FOLLOWER_SYSTEM, spec.BASE_SYSTEM, spec.SENSOR_SYSTEM} <= systems


def test_import_meshes_resolve_to_files(variants: dict[str, str]) -> None:
    root = _root(variants["import"])
    assert not root.findall("ros2_control")
    meshes = {m.get("filename") for m in root.iter("mesh")}
    assert meshes, "expected mesh geometry in the SG2 URDF"
    for path in meshes:
        assert os.path.isabs(path), path
        assert os.path.isfile(path), f"mesh not found: {path}"


def test_import_resolver_is_injectable(upstream_urdf: str) -> None:
    urdf = description.for_import(upstream_urdf, resolve_package=lambda pkg: f"/fake/{pkg}/")
    assert "/fake/ffw_description/meshes/" in urdf
    assert "package://" not in urdf


def test_mock_hardware(variants: dict[str, str]) -> None:
    systems = {rc.get("name"): rc for rc in _root(variants["mock"]).findall("ros2_control")}
    assert set(systems) == {spec.FOLLOWER_SYSTEM, spec.BASE_SYSTEM}
    for rc in systems.values():
        assert rc.findtext("hardware/plugin").strip() == description.MOCK_PLUGIN
        assert not rc.findall("gpio")
        assert "is_async" not in rc.attrib


def test_rsp_and_mock_share_geometry(variants: dict[str, str]) -> None:
    """Mock mode feeds for_mock() to RSP, so it must describe the same robot as for_rsp()."""

    def kinematics(urdf: str) -> list[bytes]:
        root = _root(urdf)
        return [ET.tostring(el) for el in root if el.tag in ("link", "joint")]

    assert kinematics(variants["rsp"]) == kinematics(variants["mock"])


def test_validate_reports_renamed_joint(variants: dict[str, str]) -> None:
    broken = variants["rsp"].replace('name="lift_joint"', 'name="lift_joint_renamed"')
    with pytest.raises(description.DescriptionError) as err:
        description.validate(broken, "rsp")
    assert "lift_joint" in str(err.value)
    assert "lift_joint_renamed" in str(err.value)


def test_validate_reports_wrong_command_interface(variants: dict[str, str]) -> None:
    root = _root(variants["mock"])
    for rc in root.findall("ros2_control"):
        for joint in rc.findall("joint"):
            if joint.get("name") == "left_wheel_drive":
                joint.find("command_interface").set("name", "effort")
    with pytest.raises(description.DescriptionError, match="left_wheel_drive: command interfaces"):
        description.validate(ET.tostring(root, encoding="unicode"), "mock")


def test_validate_rejects_unknown_variant(variants: dict[str, str]) -> None:
    with pytest.raises(ValueError, match="unknown variant"):
        description.validate(variants["rsp"], "gazebo")
