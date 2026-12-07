"""Upstream SG2 URDF, adapted per consumer at launch time (architecture 6.2).

We never copy or edit upstream's xacro. We render it with `use_sim:=true` and transform the XML,
so geometry, inertia and joint limits always come from the pinned ai_worker commit:

- `for_rsp`    robot_state_publisher, RViz, MoveIt: drop <gazebo> and <transmission>.
- `for_import` Isaac's URDF importer: also drop <ros2_control>; package:// and file:// URIs
               made plain absolute paths.
- `for_mock`   ros2_control_node with mock_components (tier-2 tests, quick checks without Isaac).

`validate` checks a variant against `robot_spec`, so upstream drift fails loudly here rather than
as a robot that silently misses a joint. Pure `xml.etree`: Isaac's Python imports this module, so
ROS-only imports (xacro, ament_index_python) happen inside the functions that need them.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Callable

from . import robot_spec as spec

VARIANTS = ("rsp", "import", "mock")
MOCK_PLUGIN = "mock_components/GenericSystem"
_PACKAGE_URI = "package://"
_FILE_URI = "file://"


class DescriptionError(ValueError):
    """A rendered or transformed URDF does not match robot_spec."""


def render_xacro(model: str = spec.MODEL, use_sim: bool = True, **mappings: str) -> str:
    """Render upstream's SG2 follower xacro to a URDF string."""
    import os

    import xacro
    from ament_index_python.packages import get_package_share_directory

    path = os.path.join(
        get_package_share_directory(spec.XACRO_PACKAGE),
        "urdf",
        model,
        "ffw_sg2_follower.urdf.xacro",
    )
    args = {"model": model, "use_sim": "true" if use_sim else "false", **mappings}
    return xacro.process_file(path, mappings=args).toprettyxml(indent="  ")


def _parse(urdf: str) -> ET.Element:
    return ET.fromstring(urdf.encode() if isinstance(urdf, str) else urdf)


def _dump(root: ET.Element) -> str:
    ET.indent(root, space="  ")
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


def _drop(root: ET.Element, *tags: str) -> None:
    for tag in tags:
        for el in root.findall(tag):
            root.remove(el)


def for_rsp(urdf: str) -> str:
    """URDF for robot_state_publisher and MoveIt: simulator plugins and transmissions removed.

    <ros2_control> stays: it documents the interfaces and costs RSP nothing. Its <hardware> still
    names gz_ros2_control, which nothing in this repo loads from /robot_description in Isaac mode.
    """
    root = _parse(urdf)
    _drop(root, "gazebo", "transmission")
    return _dump(root)


def _default_resolver(package: str) -> str:
    from ament_index_python.packages import get_package_share_directory

    return get_package_share_directory(package)


def for_import(urdf: str, resolve_package: Callable[[str], str] | None = None) -> str:
    """URDF for Isaac's importer: no ROS control or Gazebo content, mesh paths absolute.

    Isaac 6.1+ resolves package:// itself, but only from the Isaac process's environment; resolving
    here makes the import depend on nothing but this string.
    """
    resolve = resolve_package or _default_resolver
    root = _parse(for_rsp(urdf))
    _drop(root, "ros2_control")
    for el in root.iter():
        for key, value in el.attrib.items():
            if value.startswith(_PACKAGE_URI):
                package, _, rest = value[len(_PACKAGE_URI) :].partition("/")
                el.set(key, f"{resolve(package).rstrip('/')}/{rest}")
            elif value.startswith(_FILE_URI):
                # Upstream's ZED include already writes file:// URIs; one form for the importer.
                el.set(key, value[len(_FILE_URI) :])
    return _dump(root)


def for_mock(urdf: str) -> str:
    """URDF for ros2_control_node with mock hardware.

    The body and base systems keep their joints and interfaces but get
    mock_components/GenericSystem, which mirrors each command into the state of the same name.
    That is enough for the swerve controller: its odometry reads steering position and wheel
    velocity states, not wheel position. Dropped: Dynamixel <gpio> blocks (no mock meaning), the
    sensor system (IMU/LED registers of the real board) and is_async (tests want read/update/write
    in lock step).
    """
    root = _parse(for_rsp(urdf))
    for rc in root.findall("ros2_control"):
        name = rc.get("name")
        if name not in spec.SYSTEM_JOINTS:
            root.remove(rc)
            continue
        rc.attrib.pop("is_async", None)
        for el in rc.findall("gpio") + rc.findall("hardware"):
            rc.remove(el)
        hardware = ET.Element("hardware")
        ET.SubElement(hardware, "plugin").text = MOCK_PLUGIN
        rc.insert(0, hardware)
    return _dump(root)


def _interfaces(joint: ET.Element, kind: str) -> tuple[str, ...]:
    return tuple(i.get("name", "") for i in joint.findall(f"{kind}_interface"))


def _diff(what: str, have: set[str], want: set[str]) -> list[str]:
    problems = []
    if want - have:
        problems.append(f"{what}: missing {sorted(want - have)}")
    if have - want:
        problems.append(f"{what}: unexpected {sorted(have - want)}")
    return problems


def _check_ros2_control(root: ET.Element, variant: str) -> list[str]:
    problems: list[str] = []
    systems = {rc.get("name"): rc for rc in root.findall("ros2_control")}
    wanted = set(spec.SYSTEM_JOINTS)
    if variant == "mock":
        problems += _diff("ros2_control systems", set(systems), wanted)
    else:
        problems += _diff("ros2_control systems", set(systems) & wanted, wanted)

    for name, joints in spec.SYSTEM_JOINTS.items():
        rc = systems.get(name)
        if rc is None:
            continue
        found = {j.get("name"): j for j in rc.findall("joint")}
        problems += _diff(f"{name} joints", set(found), set(joints))
        commands, states = spec.SYSTEM_INTERFACES[name]
        for jname, joint in found.items():
            if _interfaces(joint, "command") != commands:
                problems.append(
                    f"{name}/{jname}: command interfaces {_interfaces(joint, 'command')}, "
                    f"expected {commands}"
                )
            if set(_interfaces(joint, "state")) != set(states):
                problems.append(
                    f"{name}/{jname}: state interfaces {_interfaces(joint, 'state')}, "
                    f"expected {states}"
                )
        if variant == "mock":
            plugin = rc.findtext("hardware/plugin", default="").strip()
            if plugin != MOCK_PLUGIN:
                problems.append(f"{name}: hardware plugin '{plugin}', expected {MOCK_PLUGIN}")
            if rc.findall("gpio"):
                problems.append(f"{name}: <gpio> blocks left in the mock variant")
    return problems


def validate(urdf: str, variant: str) -> None:
    """Raise DescriptionError listing every way `urdf` differs from robot_spec for `variant`."""
    if variant not in VARIANTS:
        raise ValueError(f"unknown variant '{variant}', expected one of {VARIANTS}")
    root = _parse(urdf)
    problems: list[str] = []

    movable = {j.get("name"): j for j in root.findall("joint") if j.get("type") != "fixed"}
    problems += _diff("movable joints", set(movable), set(spec.ALL_MOVABLE_JOINTS))
    for m in spec.MIMIC_JOINTS:
        mimic = movable[m.follower].find("mimic") if m.follower in movable else None
        if mimic is None:
            problems.append(f"{m.follower}: no <mimic>")
            continue
        if mimic.get("joint") != m.leader or float(mimic.get("multiplier", "1")) != m.multiplier:
            problems.append(
                f"{m.follower}: mimics {mimic.get('joint')} x{mimic.get('multiplier', '1')}, "
                f"expected {m.leader} x{m.multiplier}"
            )
    links = {link.get("name") for link in root.findall("link")}
    problems += _diff("required links", links & set(spec.REQUIRED_LINKS), set(spec.REQUIRED_LINKS))

    for tag in ("gazebo", "transmission"):
        if root.findall(tag):
            problems.append(f"<{tag}> present")

    if variant == "import":
        if root.findall("ros2_control"):
            problems.append("<ros2_control> present")
        unresolved = sorted(
            {
                v
                for el in root.iter()
                for v in el.attrib.values()
                if v.startswith((_PACKAGE_URI, _FILE_URI))
            }
        )
        if unresolved:
            problems.append(f"{len(unresolved)} URIs not made plain paths, e.g. {unresolved[0]}")
    else:
        problems += _check_ros2_control(root, variant)

    if problems:
        raise DescriptionError(
            f"{variant} variant does not match robot_spec:\n  " + "\n  ".join(problems)
        )
