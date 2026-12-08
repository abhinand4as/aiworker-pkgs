"""The USD cache key changes exactly when the imported USD would, and the layout is stable.

A key that misses an input serves a stale robot after an upstream bump; a key that includes noise
re-imports on every launch. No Isaac needed: the importer version is read from a fake install.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from ffw_isaac_bringup import robot_spec as spec, usd_cache

ASSET = {"mimic": {"gearing_sign": -1.0}, "base_collider": {"min_clearance_m": 0.03}}


@pytest.fixture
def mesh(tmp_path: Path) -> Path:
    path = tmp_path / "meshes" / "base.stl"
    path.parent.mkdir()
    path.write_bytes(b"solid base\nendsolid\n")
    return path


@pytest.fixture
def urdf(mesh: Path) -> str:
    return (
        '<robot name="r"><link name="base_link"><collision><geometry>'
        f'<mesh filename="{mesh}"/></geometry></collision></link></robot>'
    )


@pytest.fixture
def script(tmp_path: Path) -> Path:
    path = tmp_path / "import_robot.py"
    path.write_text("print('v1')\n")
    return path


@pytest.fixture
def isaac(tmp_path: Path) -> Path:
    root = tmp_path / "isaacsim"
    toml = root / "exts" / usd_cache.IMPORTER_EXTENSION / "config" / "extension.toml"
    toml.parent.mkdir(parents=True)
    toml.write_text('[package]\nversion = "3.11.12"\ncategory = "Simulation"\n')
    (root / "VERSION").write_text("6.2.0-rc.14+release.52805.02189a84.gljazzy\n")
    return root


def _key(urdf: str, script: Path, importer: str = "3.11.12", asset: dict = ASSET) -> str:
    return usd_cache.cache_key(urdf, importer, script, asset)


def test_versions_are_read_from_the_install(isaac: Path) -> None:
    assert usd_cache.importer_version(isaac) == "3.11.12"
    assert usd_cache.isaac_version(isaac).startswith("6.2.0")


def test_missing_install_is_a_clear_error(tmp_path: Path) -> None:
    with pytest.raises(usd_cache.CacheError, match="ISAACSIM_PATH"):
        usd_cache.importer_version(tmp_path)


def test_key_is_stable(urdf: str, script: Path) -> None:
    assert _key(urdf, script) == _key(urdf, script)
    assert len(_key(urdf, script)) == 64


def test_key_changes_with_each_input(urdf: str, script: Path, mesh: Path) -> None:
    base = _key(urdf, script)
    assert _key(urdf.replace('name="r"', 'name="s"'), script) != base
    assert _key(urdf, script, importer="3.11.13") != base
    assert _key(urdf, script, asset={**ASSET, "base_collider": {"min_clearance_m": 0.04}}) != base

    script.write_text("print('v2')\n")
    changed_script = _key(urdf, script)
    assert changed_script != base

    mesh.write_bytes(b"solid base moved\nendsolid\n")
    assert _key(urdf, script) != changed_script, (
        "a mesh edit with the same URDF text must re-import"
    )


def test_key_ignores_asset_key_order(urdf: str, script: Path) -> None:
    reordered = {"base_collider": ASSET["base_collider"], "mimic": ASSET["mimic"]}
    assert _key(urdf, script, asset=reordered) == _key(urdf, script)


def test_unreadable_mesh_fails(urdf: str, script: Path, mesh: Path) -> None:
    mesh.unlink()
    with pytest.raises(usd_cache.CacheError, match=str(mesh)):
        _key(urdf, script)


def test_only_the_asset_section_of_physics_yaml_counts(tmp_path: Path) -> None:
    path = tmp_path / "physics.yaml"
    path.write_text("asset:\n  mimic: {gearing_sign: -1.0}\nscene:\n  physics_hz: 200\n")
    first = usd_cache.physics_asset(path)
    path.write_text("asset:\n  mimic: {gearing_sign: -1.0}\nscene:\n  physics_hz: 120\n")
    assert usd_cache.physics_asset(path) == first == {"mimic": {"gearing_sign": -1.0}}
    path.write_text("scene: {}\n")
    with pytest.raises(usd_cache.CacheError, match="asset"):
        usd_cache.physics_asset(path)


def test_shipped_physics_yaml_has_what_the_import_reads(pkg_src: Path) -> None:
    asset = usd_cache.physics_asset(pkg_src / "config" / "isaac" / "physics.yaml")
    assert asset["mimic"]["gearing_sign"] == -1.0
    assert asset["wheel_collider"]["shape"] in ("cylinder", "sphere")
    assert set(asset) >= {
        "mimic",
        "base_collider",
        "wheel_collider",
        "wheel_material",
        "articulation",
        "ground_check",
    }


def test_shipped_import_script_is_hashable(pkg_src: Path, urdf: str) -> None:
    assert _key(urdf, pkg_src / "isaac" / "import_robot.py")


def test_layout(tmp_path: Path) -> None:
    key = "ab" * 32
    e = usd_cache.entry(key, root=tmp_path)
    assert e.dir == tmp_path / "usd" / spec.MODEL / key[:12]
    assert e.usd.name == "ffw_sg2.usd"
    assert e.urdf.name == "ffw_sg2_rev1_follower.urdf"
    assert e.import_dir == e.dir / "import"


def test_asset_root_from_environment(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.delenv("AIW_ASSET_DIR", raising=False)
    monkeypatch.setenv("AIW_WS", str(tmp_path / "ws"))
    assert usd_cache.asset_root() == tmp_path / "ws" / "assets"
    monkeypatch.setenv("AIW_ASSET_DIR", str(tmp_path / "elsewhere"))
    assert usd_cache.asset_root() == tmp_path / "elsewhere"
    monkeypatch.delenv("AIW_ASSET_DIR")
    monkeypatch.delenv("AIW_WS")
    with pytest.raises(usd_cache.CacheError, match="AIW_ASSET_DIR"):
        usd_cache.asset_root()


def test_entry_is_complete_only_with_manifest(tmp_path: Path) -> None:
    e = usd_cache.entry("cd" * 32, root=tmp_path)
    e.dir.mkdir(parents=True)
    e.usd.write_text("#usda 1.0\n")
    assert usd_cache.lookup(e.key, root=tmp_path) is None, "a crashed import has no manifest"
    usd_cache.write_manifest(e, {"importer": "3.11.12"})
    assert usd_cache.lookup(e.key, root=tmp_path) == e
    assert e.read_manifest() == {"key": e.key, "importer": "3.11.12"}
    assert not list(e.dir.glob("*.tmp"))


def test_current_link_is_relative_and_replaced(tmp_path: Path) -> None:
    entries = []
    for key in ("01" * 32, "02" * 32):
        e = usd_cache.entry(key, root=tmp_path)
        e.dir.mkdir(parents=True)
        e.usd.write_text("#usda 1.0\n")
        usd_cache.write_manifest(e, {})
        entries.append(e)

    assert usd_cache.current(root=tmp_path) is None
    usd_cache.set_current(entries[0])
    usd_cache.set_current(entries[1])
    link = entries[1].dir.parent / usd_cache.CURRENT
    assert link.readlink() == Path(entries[1].dir.name)
    assert usd_cache.current(root=tmp_path) == entries[1]
    assert json.loads(entries[1].manifest.read_text())["key"] == entries[1].key
