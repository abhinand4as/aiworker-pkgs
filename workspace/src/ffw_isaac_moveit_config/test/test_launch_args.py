"""Every launch file loads, its declared arguments are the ones the README documents, and the
MoveIt parameters they build are the ones this package means to run with.

use_sim_time (CLAUDE.md rule 3): move_group and RViz default to /clock; only moveit_sim's
`hardware:=mock` switches them to wall time, as ffw_isaac_bringup does for the mock robot.
"""

from __future__ import annotations

import importlib.util
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument

from ffw_isaac_moveit_config import launching

LAUNCH_HEADING = re.compile(r"^#+\s+`(?P<file>[\w.]+\.launch\.py)`\s*$")
ARG_ROW = re.compile(r"^\|\s*`(?P<name>\w+)`\s*\|\s*`(?P<default>[^`]*)`\s*\|")


def _launch_files(pkg_src: Path) -> list[Path]:
    return sorted((pkg_src / "launch").glob("*.launch.py"))


def _readme_args(readme: Path) -> dict[str, dict[str, str]]:
    """`### `x.launch.py`` heading -> {arg: default} from the table under it."""
    tables: dict[str, dict[str, str]] = {}
    current = None
    for line in readme.read_text().splitlines():
        heading = LAUNCH_HEADING.match(line)
        if heading:
            current = tables.setdefault(heading["file"], {})
        elif line.startswith("#"):
            current = None
        elif current is not None and (row := ARG_ROW.match(line)):
            current[row["name"]] = row["default"]
    return tables


def _declared(path: Path) -> dict[str, str]:
    spec = importlib.util.spec_from_file_location(path.stem.replace(".", "_"), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ld = module.generate_launch_description()
    assert isinstance(ld, LaunchDescription)
    out = {}
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            out[entity.name] = "".join(s.text for s in entity.default_value or [])
    return out


def test_every_launch_file_is_documented(pkg_src: Path) -> None:
    documented = set(_readme_args(pkg_src / "README.md"))
    files = {p.name for p in _launch_files(pkg_src)}
    assert files == {"move_group.launch.py", "moveit_rviz.launch.py", "moveit_sim.launch.py"}
    assert files == documented


def test_declared_args_match_readme(pkg_src: Path) -> None:
    documented = _readme_args(pkg_src / "README.md")
    mismatches = {}
    for path in _launch_files(pkg_src):
        declared = _declared(path)
        if declared != documented.get(path.name):
            mismatches[path.name] = {"declared": declared, "README": documented.get(path.name)}
    assert not mismatches, mismatches


def test_sim_time_is_the_default(pkg_src: Path) -> None:
    for name in ("move_group.launch.py", "moveit_rviz.launch.py"):
        assert _declared(pkg_src / "launch" / name)["use_sim_time"] == "true", name
    assert _declared(pkg_src / "launch" / "moveit_sim.launch.py")["hardware"] == "isaac"


# The parameters MoveItConfigsBuilder produces -----------------------------------------------


@pytest.fixture(scope="module")
def cfg(tmp_path_factory):
    """What the launch files build. MoveItConfigsBuilder reads the installed share; with
    `dev.sh build` (--symlink-install) its config/ files are links to this source tree."""
    urdf_path = launching.write_urdf(tmp_path_factory.mktemp("moveit"))
    return launching.configs(urdf_path)


def test_robot_description_is_the_rsp_variant(cfg, urdf: str) -> None:
    ours = ET.fromstring(cfg.robot_description["robot_description"])
    rsp = ET.fromstring(urdf)
    assert {j.get("name") for j in ours.findall("joint")} == {
        j.get("name") for j in rsp.findall("joint")
    }
    assert not ours.findall("gazebo") and not ours.findall("transmission")


def test_semantic_description_is_ours(cfg, sem) -> None:
    # The builder passes the SRDF through xacro, which reformats it: compare content.
    from ffw_isaac_moveit_config import srdf

    assert srdf.parse(cfg.robot_description_semantic["robot_description_semantic"]) == sem


def test_moveit_never_publishes_robot_description(cfg) -> None:
    # robot_state_publisher owns /robot_description (CLAUDE.md rule 2).
    assert cfg.planning_scene_monitor["publish_robot_description"] is False


def test_moveit_does_not_manage_controllers(cfg) -> None:
    # ffw_isaac_bringup spawns and owns them.
    assert cfg.trajectory_execution["moveit_manage_controllers"] is False


def test_pipelines(cfg) -> None:
    pipelines = cfg.planning_pipelines
    assert pipelines["planning_pipelines"] == list(launching.PIPELINES)
    assert pipelines["default_planning_pipeline"] == launching.DEFAULT_PIPELINE
    assert pipelines["ompl"]["planning_plugins"] == ["ompl_interface/OMPLPlanner"]
    assert "planner_configs" in pipelines["ompl"]  # builder defaults, as upstream relies on
    assert pipelines["chomp"]["planning_plugins"] == ["chomp_interface/CHOMPPlanner"]


def test_no_3d_sensors(cfg) -> None:
    assert not cfg.sensors_3d
