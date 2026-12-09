"""Test the source tree, not whatever was last installed.

CMake passes FFW_ISAAC_NAVIGATION_SRC; a bare `pytest test/` falls back to this file's parent.
ffw_isaac_bringup and upstream come from the sourced overlay.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

PKG_SRC = Path(os.environ.get("FFW_ISAAC_NAVIGATION_SRC", Path(__file__).resolve().parents[1]))
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))

from ffw_isaac_navigation import nav_params  # noqa: E402


@pytest.fixture(scope="session")
def pkg_src() -> Path:
    return PKG_SRC


@pytest.fixture(scope="session")
def docs(pkg_src: Path) -> dict[str, dict]:
    """config/*.yaml by nav_params.CONFIG_FILES name."""
    return nav_params.load_all(pkg_src)
