"""The URDF pruning installed into isaacsim.ros2.control keeps fixed-mounted grippers attached.

Isaac 6.2.0's own pruning cut `gripper_{l,r}_joint` (fixed, arm_*_link7 -> gripper base) and
controller_manager then refused a URDF with three roots. These tests pin the fix on a minimal
tree and on the real SG2 description, and check the contract both versions share: when pruning
would lose a controlled joint, the URDF is left alone.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET

from ffw_isaac_bringup import description, robot_spec as spec, urdf_tree


def _urdf(joints: list[tuple[str, str, str, str]], extra_links: tuple[str, ...] = ()) -> ET.Element:
    """joints: (name, type, parent, child)."""
    links = {link for _, _, p, c in joints for link in (p, c)} | set(extra_links)
    root = ET.Element("robot", {"name": "r"})
    for link in sorted(links):
        ET.SubElement(root, "link", {"name": link})
    for name, kind, parent, child in joints:
        j = ET.SubElement(root, "joint", {"name": name, "type": kind})
        ET.SubElement(j, "parent", {"link": parent})
        ET.SubElement(j, "child", {"link": child})
    return root


def _roots(root: ET.Element) -> list[str]:
    children = {j.find("child").get("link") for j in root.findall("joint")}
    return [link.get("name") for link in root.findall("link") if link.get("name") not in children]


ARM_WITH_GRIPPER = [
    ("arm_joint", "revolute", "base", "arm"),
    ("gripper_mount", "fixed", "arm", "gripper_base"),
    ("finger_joint", "revolute", "gripper_base", "finger"),
]


def test_fixed_mounted_gripper_stays_attached() -> None:
    root = _urdf(ARM_WITH_GRIPPER)
    assert urdf_tree.control_roots(root, ["arm_joint", "finger_joint"]) == ["base"]
    urdf_tree.prune_to_control_tree(root, ["arm_joint", "finger_joint"])
    assert _roots(root) == ["base"]
    assert {j.get("name") for j in root.findall("joint")} == {
        "arm_joint",
        "gripper_mount",
        "finger_joint",
    }


def test_disconnected_component_is_dropped() -> None:
    """What the pruning is for: a stray world component from the USD export goes."""
    root = _urdf([*ARM_WITH_GRIPPER, ("stray", "fixed", "world", "marker")])
    urdf_tree.prune_to_control_tree(root, ["arm_joint", "finger_joint"])
    assert _roots(root) == ["base"]
    assert "marker" not in {link.get("name") for link in root.findall("link")}


def test_unreachable_controlled_joint_leaves_urdf_untouched() -> None:
    root = _urdf([("a", "revolute", "base", "x"), ("b", "revolute", "other", "y")])
    before = ET.tostring(root)
    urdf_tree.prune_to_control_tree(root, ["a", "b"])
    # Two genuine roots: neither seed reaches the other, so both trees are kept as they were.
    assert ET.tostring(root) == before


def test_no_controlled_joints_is_a_no_op() -> None:
    root = _urdf(ARM_WITH_GRIPPER)
    before = ET.tostring(root)
    urdf_tree.prune_to_control_tree(root, [])
    assert ET.tostring(root) == before


def test_sg2_keeps_one_root_and_both_gripper_mounts(upstream_urdf: str) -> None:
    root = ET.fromstring(description.for_rsp(upstream_urdf))
    controlled = list(spec.ALL_MOVABLE_JOINTS)  # Isaac lists every revolute/prismatic joint
    urdf_tree.prune_to_control_tree(root, controlled)
    names = {j.get("name") for j in root.findall("joint")}
    assert _roots(root) == [spec.BASE_LINK]
    assert {"gripper_l_joint", "gripper_r_joint"} <= names
    assert set(controlled) <= names
