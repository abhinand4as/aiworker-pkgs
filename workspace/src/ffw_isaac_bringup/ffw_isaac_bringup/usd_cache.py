"""Where the imported robot USD lives, and when it is stale.

An import is reproducible from four inputs, so their hash names the cache entry:

- the import URDF (`description.for_import()`), plus the bytes of every mesh it references, since
  an upstream mesh can change without the URDF text changing;
- the URDF importer version in the Isaac install;
- `isaac/import_robot.py` itself (it authors the post-import fixes);
- the `asset` section of `config/isaac/physics.yaml` (values the fixes bake in).

Layout under the asset root (`$AIW_ASSET_DIR`, else `$AIW_WS/assets`, i.e. `workspace/assets`):

    usd/ffw_sg2_rev1_follower/<key12>/ffw_sg2.usd        entry point (text USD)
                                      ffw_sg2_rev1_follower.urdf   the import URDF
                                      import/...                   importer output, untouched
                                      import_report.json           what the import fixed and measured
                                      manifest.json                written last: marks the entry complete
    usd/ffw_sg2_rev1_follower/current -> <key12>

This module only computes and reads; `robot_usd` runs the import. Pure Python, importable by
Isaac's interpreter.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

from . import robot_spec as spec

USD_NAME = "ffw_sg2.usd"
URDF_NAME = f"{spec.MODEL}.urdf"
MANIFEST_NAME = "manifest.json"
REPORT_NAME = "import_report.json"  # isaac/import_robot.py writes it as its last step
IMPORT_DIR = "import"
CURRENT = "current"
KEY_LEN = 12
IMPORTER_EXTENSION = "isaacsim.asset.importer.urdf"


class CacheError(RuntimeError):
    """The asset root cannot be found or an Isaac install lacks what the key needs."""


@dataclass(frozen=True)
class Entry:
    """One cached import, complete or not."""

    key: str
    dir: Path

    @property
    def usd(self) -> Path:
        return self.dir / USD_NAME

    @property
    def urdf(self) -> Path:
        return self.dir / URDF_NAME

    @property
    def manifest(self) -> Path:
        return self.dir / MANIFEST_NAME

    @property
    def import_dir(self) -> Path:
        return self.dir / IMPORT_DIR

    def complete(self) -> bool:
        return self.manifest.is_file() and self.usd.is_file()

    def read_manifest(self) -> dict:
        return json.loads(self.manifest.read_text())


def asset_root() -> Path:
    """`$AIW_ASSET_DIR`, else `<workspace>/assets` from `$AIW_WS` (set by scripts/lib/env.sh)."""
    if os.environ.get("AIW_ASSET_DIR"):
        return Path(os.environ["AIW_ASSET_DIR"]).expanduser()
    if os.environ.get("AIW_WS"):
        return Path(os.environ["AIW_WS"]) / "assets"
    raise CacheError("set AIW_ASSET_DIR, or source scripts/lib/env.sh (it sets AIW_WS)")


def model_dir(root: Path | None = None, model: str = spec.MODEL) -> Path:
    return (root or asset_root()) / "usd" / model


def entry(key: str, root: Path | None = None, model: str = spec.MODEL) -> Entry:
    return Entry(key=key, dir=model_dir(root, model) / key[:KEY_LEN])


def importer_version(isaacsim_path: str | Path) -> str:
    """Version of the URDF importer extension in this Isaac install (its extension.toml)."""
    toml = Path(isaacsim_path) / "exts" / IMPORTER_EXTENSION / "config" / "extension.toml"
    try:
        text = toml.read_text()
    except OSError as e:
        raise CacheError(f"cannot read {toml}: is ISAACSIM_PATH an Isaac Sim 6.2 install?") from e
    match = re.search(r'^\s*version\s*=\s*"([^"]+)"', text, re.MULTILINE)
    if not match:
        raise CacheError(f"no version in {toml}")
    return match.group(1)


def isaac_version(isaacsim_path: str | Path) -> str:
    try:
        return (Path(isaacsim_path) / "VERSION").read_text().splitlines()[0].strip()
    except (OSError, IndexError) as e:
        raise CacheError(f"cannot read {isaacsim_path}/VERSION") from e


def referenced_files(urdf: str) -> list[str]:
    """Absolute file paths the URDF references (meshes), sorted and unique."""
    root = ET.fromstring(urdf)
    return sorted(
        {el.get("filename") for el in root.iter() if el.get("filename", "").startswith("/")}
    )


def _sha256_file(path: str) -> str:
    h = hashlib.sha256()
    try:
        with open(path, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
    except OSError as e:
        raise CacheError(f"URDF references {path}, which cannot be read") from e
    return h.hexdigest()


def physics_asset(physics_yaml: str | Path) -> dict:
    """The `asset` section of physics.yaml: the only part of that file the import bakes in."""
    import yaml

    with open(physics_yaml) as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict) or not isinstance(data.get("asset"), dict):
        raise CacheError(f"{physics_yaml}: no 'asset' mapping")
    return data["asset"]


def cache_key(urdf: str, importer: str, import_script: str | Path, physics_asset: dict) -> str:
    """sha256 over every input that changes the imported USD."""
    h = hashlib.sha256()

    def part(label: str, data: str) -> None:
        # Length-prefixed, so moving bytes between parts can never collide.
        encoded = data.encode()
        h.update(f"{label}:{len(encoded)}:".encode())
        h.update(encoded)

    part("urdf", urdf)
    for path in referenced_files(urdf):
        part("file", f"{path}={_sha256_file(path)}")
    part("importer", importer)
    part("import_script", Path(import_script).read_text())
    part("physics_asset", json.dumps(physics_asset, sort_keys=True))
    return h.hexdigest()


def lookup(key: str, root: Path | None = None) -> Entry | None:
    """The complete entry for `key`, or None."""
    e = entry(key, root)
    return e if e.complete() else None


def current(root: Path | None = None, model: str = spec.MODEL) -> Entry | None:
    """The entry `current` points at, if it is complete."""
    link = model_dir(root, model) / CURRENT
    if not link.is_symlink():
        return None
    target = link.resolve()
    manifest = target / MANIFEST_NAME
    if not manifest.is_file():
        return None
    e = Entry(key=json.loads(manifest.read_text()).get("key", target.name), dir=target)
    return e if e.complete() else None


def set_current(e: Entry) -> None:
    """Point `current` at `e`, atomically (relative link, so the asset root can move)."""
    link = e.dir.parent / CURRENT
    tmp = e.dir.parent / f".{CURRENT}.{os.getpid()}"
    if tmp.is_symlink() or tmp.exists():
        tmp.unlink()
    tmp.symlink_to(e.dir.name)
    os.replace(tmp, link)


def write_manifest(e: Entry, data: dict) -> None:
    """Write the manifest last; its presence is what makes the entry complete."""
    tmp = e.manifest.with_suffix(".json.tmp")
    tmp.write_text(json.dumps({"key": e.key, **data}, indent=2, sort_keys=True) + "\n")
    os.replace(tmp, e.manifest)
