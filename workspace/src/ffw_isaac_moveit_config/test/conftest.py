"""Test the source tree, not whatever was last installed.

CMake passes FFW_ISAAC_MOVEIT_CONFIG_SRC and FFW_ISAAC_BRINGUP_SRC; a bare `pytest test/` falls back
to this file's parent and its sibling. Upstream comes from the sourced overlay.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

PKG_SRC = Path(os.environ.get("FFW_ISAAC_MOVEIT_CONFIG_SRC", Path(__file__).resolve().parents[1]))
BRINGUP_SRC = Path(os.environ.get("FFW_ISAAC_BRINGUP_SRC", PKG_SRC.parent / "ffw_isaac_bringup"))
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))

from ffw_isaac_moveit_config import srdf  # noqa: E402


@pytest.fixture(scope="session")
def pkg_src() -> Path:
    return PKG_SRC


@pytest.fixture(scope="session")
def bringup_src() -> Path:
    return BRINGUP_SRC


@pytest.fixture(scope="session")
def urdf() -> str:
    """The RSP variant MoveIt plans on (launching.write_urdf renders the same)."""
    from ffw_isaac_bringup import description

    return description.for_rsp(description.render_xacro())


@pytest.fixture(scope="session")
def srdf_text(pkg_src: Path) -> str:
    return (pkg_src / "config" / "ffw_sg2.srdf").read_text(encoding="utf-8")


@pytest.fixture(scope="session")
def sem(srdf_text: str) -> srdf.Srdf:
    return srdf.parse(srdf_text)
