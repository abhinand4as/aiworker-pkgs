"""Keep only the URDF tree that holds the controlled joints, without cutting fixed-mounted parts.

isaacsim.ros2.control 0.1.6 synthesises a URDF from the USD stage and prunes it to "the tree
rooted at the ros2_control joint chain" (`urdf_synth._prune_to_control_tree`) before handing it to
controller_manager. Its pruning seeds a search with the parent link of every controlled joint
that is not itself the child of a controlled joint. On the SG2 that includes
`gripper_{l,r}_rh_p12_rn_base`, the parent of `gripper_{l,r}_joint1`, which hangs off `arm_*_link7`
by the fixed joint `gripper_{l,r}_joint`. The search later reaches that link from base_link, finds
it already marked, skips the fixed joint, and the pruning then deletes it. The URDF ends up with
three roots and controller_manager refuses it ("Two root links found"). Measured on Isaac Sim
6.2.0 with the SG2; any robot whose gripper is mounted by a fixed joint hits it.

`prune_to_control_tree` here is the same function with one change: seeds reachable from another
seed are dropped before the search. isaac/control.py installs it in place of Isaac's for exactly
the extension version it was written against. Pure Python, so it is unit-tested without Isaac.
"""

from __future__ import annotations

from collections import deque
from xml.etree import ElementTree as ET


def _parent_child(joint: ET.Element) -> tuple[str | None, str | None]:
    parent = joint.find("parent")
    child = joint.find("child")
    return (
        parent.get("link") if parent is not None else None,
        child.get("link") if child is not None else None,
    )


def _reach(starts: list[str], out_edges: dict[str, list[ET.Element]]) -> tuple[set[str], set[str]]:
    """Links and joint names reachable from `starts` along parent -> child edges."""
    links = set(starts)
    joint_names: set[str] = set()
    queue = deque(starts)
    while queue:
        link = queue.popleft()
        for joint in out_edges.get(link, []):
            _, child = _parent_child(joint)
            if child is None or child in links:
                continue
            links.add(child)
            if joint.get("name"):
                joint_names.add(joint.get("name"))
            queue.append(child)
    return links, joint_names


def control_roots(root: ET.Element, control_joint_names: list[str]) -> list[str]:
    """Links the controlled joints hang from that are not below another such link."""
    joints = root.findall("joint")
    by_name = {j.get("name"): j for j in joints if j.get("name")}
    edges = [_parent_child(by_name[n]) for n in control_joint_names if n in by_name]
    edges = [(p, c) for p, c in edges if p and c]
    if not edges:
        return []
    children = {c for _, c in edges}
    seeds: list[str] = []
    for p, _ in edges:
        if p not in children and p not in seeds:
            seeds.append(p)
    if not seeds:
        seeds = [edges[0][0]]
    out_edges: dict[str, list[ET.Element]] = {}
    for joint in joints:
        p, c = _parent_child(joint)
        if p and c:
            out_edges.setdefault(p, []).append(joint)
    # The fix: a seed below another seed is not a root of the control tree.
    return [s for s in seeds if not any(s in _reach([o], out_edges)[0] for o in seeds if o != s)]


def prune_to_control_tree(root: ET.Element, control_joint_names: list[str]) -> None:
    """Drop links and joints outside the tree(s) holding the controlled joints, in place.

    Same contract as Isaac's `_prune_to_control_tree`: if some controlled joint would be lost,
    leave the URDF untouched.
    """
    roots = control_roots(root, control_joint_names)
    if not roots:
        return
    joints = list(root.findall("joint"))
    out_edges: dict[str, list[ET.Element]] = {}
    for joint in joints:
        p, c = _parent_child(joint)
        if p and c:
            out_edges.setdefault(p, []).append(joint)
    links, joint_names = _reach(roots, out_edges)
    present = {j.get("name") for j in joints}
    if any(n in present and n not in joint_names for n in control_joint_names):
        return
    for joint in joints:
        if joint.get("name") not in joint_names:
            root.remove(joint)
    for link in list(root.findall("link")):
        if link.get("name") not in links:
            root.remove(link)
