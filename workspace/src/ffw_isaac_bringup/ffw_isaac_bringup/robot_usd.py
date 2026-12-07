"""Provides an up-to-date robot USD, importing the SG2 only when the cache has none.

`ros2 run ffw_isaac_bringup import_robot` calls `main()`; sim.launch.py (Phase 4) calls
`resolve()`. On a cache miss this renders the import URDF, runs isaac/import_robot.py under
`$ISAACSIM_PATH/python.sh` with the caller's environment (so Isaac sees the same sourced ROS and
overlay), and writes manifest.json only after that script reported success. Runs on the ROS side;
Isaac is a subprocess.

`resolve(robot_usd=...)` accepts another USD instead, e.g. cyclo_lab's FFW_SG2.usd, to tell an
asset problem from a control problem (plan Phase 3 [DECIDE], answered yes). That path is for
diagnosis only: tests and demos always use the imported USD.
"""

from __future__ import annotations

import argparse
import datetime
import json
import os
import shutil
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

from . import description, robot_spec as spec, usd_cache

PACKAGE = "ffw_isaac_bringup"
DEFAULT_ISAACSIM_PATH = "~/apps/robotics/isaacsim"
LOG_NAME = "import.log"
_PREFIX = "[import_robot]"

Log = Callable[[str], None]


class ImportFailed(RuntimeError):
    """The Isaac import did not produce a report; its log says why."""


def _log(msg: str) -> None:
    print(f"{_PREFIX} {msg}", flush=True)


def share_dir() -> Path:
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory(PACKAGE))


def isaacsim_path() -> Path:
    path = Path(os.environ.get("ISAACSIM_PATH", DEFAULT_ISAACSIM_PATH)).expanduser()
    if not (path / "python.sh").is_file():
        raise ImportFailed(
            f"no Isaac Sim at {path} (set ISAACSIM_PATH or source scripts/lib/env.sh)"
        )
    return path


def ai_worker_commit() -> str:
    """SHA of the ai_worker submodule, for the manifest; 'unknown' outside a repo checkout."""
    root = os.environ.get("AIW_ROOT")
    if not root:
        return "unknown"
    try:
        out = subprocess.run(
            ["git", "-C", f"{root}/workspace/src/ai_worker", "rev-parse", "HEAD"],
            capture_output=True,
            text=True,
            check=True,
        )
    except (OSError, subprocess.CalledProcessError):
        return "unknown"
    return out.stdout.strip()


def _run_isaac(cmd: list[str], log_path: Path, log: Log) -> None:
    """Run the Isaac import, keeping the full output in log_path and echoing our own lines."""
    with (
        open(log_path, "w") as f,
        subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as proc,
    ):
        for line in proc.stdout:
            f.write(line)
            if _PREFIX in line:
                log(line.split(_PREFIX, 1)[1].strip())


def ensure(force: bool = False, log: Log = _log) -> usd_cache.Entry:
    """The cache entry for the current inputs, importing first if it is missing or `force`."""
    share = share_dir()
    script = share / "isaac" / "import_robot.py"
    physics = share / "config" / "isaac" / "physics.yaml"
    drive_gains = share / "config" / "isaac" / "drive_gains.yaml"

    urdf = description.for_import(description.render_xacro())
    description.validate(urdf, "import")
    isaac = isaacsim_path()
    importer = usd_cache.importer_version(isaac)
    asset = usd_cache.physics_asset(physics)
    entry = usd_cache.entry(usd_cache.cache_key(urdf, importer, script, asset))

    if entry.complete() and not force:
        usd_cache.set_current(entry)
        log(f"cache hit {entry.key[: usd_cache.KEY_LEN]}: {entry.usd}")
        return entry

    # An incomplete entry (no manifest) is a crashed import: start it over.
    if entry.dir.exists():
        shutil.rmtree(entry.dir)
    entry.dir.mkdir(parents=True)
    entry.urdf.write_text(urdf)
    log(f"importing into {entry.dir} (URDF importer {importer}); log: {entry.dir / LOG_NAME}")
    cmd = [
        str(isaac / "python.sh"),
        str(script),
        "--urdf",
        str(entry.urdf),
        "--out",
        str(entry.dir),
        "--physics",
        str(physics),
        "--gains",
        str(drive_gains),
    ]
    _run_isaac(cmd, entry.dir / LOG_NAME, log)

    # SimulationApp.close() can end the process with status 0 whatever happened, so success is
    # the report the script writes as its last step, not the exit code.
    report_path = entry.dir / usd_cache.REPORT_NAME
    if not report_path.is_file():
        raise ImportFailed(f"Isaac import failed; see {entry.dir / LOG_NAME}")
    report = json.loads(report_path.read_text())
    usd_cache.write_manifest(
        entry,
        {
            "model": spec.MODEL,
            "created": datetime.datetime.now(datetime.UTC).isoformat(timespec="seconds"),
            "ai_worker": ai_worker_commit(),
            "isaac_version": usd_cache.isaac_version(isaac),
            "importer": importer,
            "usd": usd_cache.USD_NAME,
            "urdf": usd_cache.URDF_NAME,
            "physics_asset": asset,
            **report,
        },
    )
    usd_cache.set_current(entry)
    log(f"done: {entry.usd}")
    return entry


def resolve(robot_usd: str = "", force: bool = False, log: Log = _log) -> Path:
    """USD to load: `robot_usd` if given (diagnosis only), else the cached import."""
    if robot_usd:
        path = Path(robot_usd).expanduser().resolve()
        if not path.is_file():
            raise ImportFailed(f"robot_usd {path} does not exist")
        log(
            f"WARN using {path} instead of the imported SG2: for diagnosis only, not tests or demos"
        )
        return path
    return ensure(force=force, log=log).usd


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="import_robot",
        description="Import the FFW-SG2 URDF into USD for Isaac Sim 6.2.0 (cached by content).",
    )
    parser.add_argument("--force", action="store_true", help="re-import even on a cache hit")
    args = parser.parse_args(argv)
    try:
        ensure(force=args.force)
    except (ImportFailed, usd_cache.CacheError, description.DescriptionError) as e:
        print(f"{_PREFIX} ERROR: {e}", file=sys.stderr)
        return 1
    return 0
