"""Every launch file loads, and its declared arguments are the ones the README documents."""

from __future__ import annotations

import importlib.util
import re
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument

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
    assert files, "no launch files found"
    assert files == documented


def test_declared_args_match_readme(pkg_src: Path) -> None:
    documented = _readme_args(pkg_src / "README.md")
    mismatches = {}
    for path in _launch_files(pkg_src):
        declared = _declared(path)
        if declared != documented.get(path.name):
            mismatches[path.name] = {"declared": declared, "README": documented.get(path.name)}
    assert not mismatches, mismatches
