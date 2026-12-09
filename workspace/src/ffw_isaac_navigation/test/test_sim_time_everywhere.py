"""Every node this package starts runs on Isaac's /clock (architecture 3.1, CLAUDE.md rule 3).

Two layers, both checked: every node block in config/*.yaml sets use_sim_time: true (nav_params
also re-checks after overrides), and every launch file sets the global use_sim_time parameter
before it starts anything, which covers nodes configured inline (lifecycle managers, RViz,
wait_for_robot).
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch.actions import OpaqueFunction
from launch_ros.actions import SetParameter

from ffw_isaac_navigation import nav_params


def test_every_config_node_uses_sim_time(docs: dict) -> None:
    for name, doc in docs.items():
        nav_params.check_sim_time(doc, nav_params.CONFIG_FILES[name])


def test_no_config_file_escapes_the_check(pkg_src: Path) -> None:
    on_disk = {p.name for p in (pkg_src / "config").glob("*.yaml")}
    assert on_disk == set(nav_params.CONFIG_FILES.values())


def _entities(path: Path) -> list:
    spec = importlib.util.spec_from_file_location(path.stem.replace(".", "_"), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description().entities


def _is_sim_time(entity) -> bool:
    if not isinstance(entity, SetParameter):
        return False
    name = "".join(s.text for s in entity.name)
    return name == "use_sim_time" and entity.value is True


def test_every_launch_file_sets_sim_time_first(pkg_src: Path) -> None:
    files = sorted((pkg_src / "launch").glob("*.launch.py"))
    assert files
    for path in files:
        entities = _entities(path)
        first_work = next(i for i, e in enumerate(entities) if isinstance(e, OpaqueFunction))
        assert any(_is_sim_time(e) for e in entities[:first_work]), (
            f"{path.name}: SetParameter(use_sim_time=True) must come before its OpaqueFunction"
        )
