"""Test the source tree, not whatever was last installed.

CMake passes FFW_ISAAC_BRINGUP_SRC; a bare `pytest test/` falls back to this file's parent.
Upstream (ffw_description, ffw_bringup) still comes from the sourced overlay.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

PKG_SRC = Path(os.environ.get("FFW_ISAAC_BRINGUP_SRC", Path(__file__).resolve().parents[1]))
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))

from ffw_isaac_bringup import controllers, description  # noqa: E402


@pytest.fixture(scope="session")
def pkg_src() -> Path:
    return PKG_SRC


@pytest.fixture(scope="session")
def upstream_urdf() -> str:
    """Upstream SG2 follower rendered with use_sim:=true, as every variant starts from it."""
    return description.render_xacro()


@pytest.fixture(scope="session")
def overlay_path(pkg_src: Path) -> Path:
    return pkg_src / "config" / "controllers_isaac.yaml"


@pytest.fixture(scope="session")
def merged(overlay_path: Path) -> dict:
    return controllers.merge(controllers.upstream_path(), overlay_path)
