"""Parameter files of the navigation stack: overrides, sim time, maps and the initial pose.

Launch files never hand a committed YAML from config/ straight to a node. They call prepare(),
which applies the values the launch computed (map file, AMCL's initial pose) and then the
`params_overrides` launch argument, refuses anything that would leave a node off sim time, and
writes the result to a per-run directory. So a bad override fails the launch with a message
before any node starts, instead of a node silently running on wall time next to Isaac's /clock.

`params_overrides` is JSON shaped like the YAML files, for example
`{"controller_server": {"ros__parameters": {"FollowPath": {"vx_max": 0.3}}}}`. Its top-level keys
must exist in one of the stack's files; each key is applied to the file that has it.

Maps: a map saved by scripts/save_map is in the world frame (its origin is shifted by the pose the
mapping run started from), so the robot's spawn pose from ffw_isaac_bringup's spawn.yaml is also
AMCL's initial pose in the map frame. world_origin() does that shift.

Pure Python plus PyYAML; no ROS imports, so tier-1 tests and save_map can use it anywhere.
"""

from __future__ import annotations

import copy
import json
import math
import os
from collections.abc import Iterator, Mapping
from pathlib import Path

import yaml

PACKAGE = "ffw_isaac_navigation"
PARAMS_KEY = "ros__parameters"

# The stack's parameter files in config/, by the name launch files use for them.
CONFIG_FILES = {
    "slam": "slam_mapping.yaml",
    "localization": "localization.yaml",
    "nav2": "nav2_params.yaml",
}

MODES = ("mapping", "localization")


class NavParamsError(ValueError):
    """A parameter file, override, map or pose the stack cannot run with."""


def load(path: str | os.PathLike) -> dict:
    with open(path) as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise NavParamsError(f"{path}: expected a mapping at the top level")
    return data


def deep_merge(base: Mapping, overlay: Mapping) -> dict:
    """A new dict: `base` with `overlay` merged in. Mappings merge, anything else replaces."""
    out = copy.deepcopy(dict(base))
    for key, value in overlay.items():
        if isinstance(out.get(key), dict) and isinstance(value, Mapping):
            out[key] = deep_merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def param_blocks(doc: Mapping, prefix: str = "") -> Iterator[tuple[str, dict]]:
    """(node path, ros__parameters) for every node in a ROS parameter file.

    Nested keys name nested nodes, as Nav2's costmaps do (`local_costmap: local_costmap:`), so the
    path of that block is `local_costmap/local_costmap`.
    """
    for key, value in doc.items():
        if not isinstance(value, Mapping):
            continue
        path = f"{prefix}/{key}" if prefix else str(key)
        if PARAMS_KEY in value:
            params = value[PARAMS_KEY]
            yield path, params if isinstance(params, dict) else {}
        else:
            yield from param_blocks(value, path)


def check_sim_time(doc: Mapping, where: str) -> None:
    """Every node in `doc` sets use_sim_time: true (architecture 3.1, CLAUDE.md rule 3)."""
    blocks = list(param_blocks(doc))
    if not blocks:
        raise NavParamsError(f"{where}: no '{PARAMS_KEY}' blocks")
    wrong = [path for path, params in blocks if params.get("use_sim_time") is not True]
    if wrong:
        raise NavParamsError(
            f"{where}: use_sim_time must be true for every node (Isaac owns /clock); not for {wrong}"
        )


def parse_overrides(text: str) -> dict:
    """The `params_overrides` launch argument: empty, or a JSON object of objects."""
    text = (text or "").strip()
    if not text:
        return {}
    try:
        data = json.loads(text)
    except json.JSONDecodeError as e:
        raise NavParamsError(f"params_overrides is not valid JSON: {e}") from e
    if not isinstance(data, dict) or not all(isinstance(v, dict) for v in data.values()):
        raise NavParamsError(
            "params_overrides must be a JSON object of objects shaped like the YAML files, e.g. "
            '{"controller_server": {"ros__parameters": {"FollowPath": {"vx_max": 0.3}}}}'
        )
    return data


def split_overrides(overrides: Mapping, docs: Mapping[str, Mapping]) -> dict[str, dict]:
    """{file name: the overrides whose top-level key that file has}. Unknown keys are errors."""
    out: dict[str, dict] = {name: {} for name in docs}
    unknown = []
    for key, value in overrides.items():
        owners = [name for name, doc in docs.items() if key in doc]
        if not owners:
            unknown.append(key)
        for name in owners:
            out[name][key] = value
    if unknown:
        known = sorted({k for doc in docs.values() for k in doc})
        raise NavParamsError(f"params_overrides: unknown nodes {unknown}; known: {known}")
    return out


def config_dir(share: str | os.PathLike) -> Path:
    return Path(share) / "config"


def load_all(share: str | os.PathLike) -> dict[str, dict]:
    """Every file in CONFIG_FILES, by name."""
    return {name: load(config_dir(share) / f) for name, f in CONFIG_FILES.items()}


def prepare(
    share: str | os.PathLike,
    names: list[str] | tuple[str, ...],
    overrides_text: str,
    out_dir: str | os.PathLike,
    computed: Mapping[str, Mapping] | None = None,
) -> dict[str, Path]:
    """Write the run's parameter files for `names`; return {name: path}.

    `computed`: per file name, values the launch file derived (map path, initial pose), merged
    before the user's overrides so an explicit override still wins. Overrides are validated
    against all of the stack's files, so the same `params_overrides` works for every launch file.
    """
    unknown = set(names) - set(CONFIG_FILES)
    if unknown:
        raise NavParamsError(f"unknown parameter files {sorted(unknown)}")
    docs = load_all(share)
    per_file = split_overrides(parse_overrides(overrides_text), docs)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    written = {}
    for name in names:
        doc = deep_merge(docs[name], (computed or {}).get(name, {}))
        doc = deep_merge(doc, per_file[name])
        check_sim_time(doc, f"{CONFIG_FILES[name]} with overrides")
        path = out / CONFIG_FILES[name]
        path.write_text(yaml.safe_dump(doc, sort_keys=False))
        written[name] = path
    return written


def initial_pose_params(x: float, y: float, yaw: float) -> dict:
    """AMCL parameters that start it at (x, y, yaw) in the map frame (m, rad)."""
    for name, value in (("x", x), ("y", y), ("yaw", yaw)):
        if not math.isfinite(value):
            raise NavParamsError(f"initial pose {name} is not finite: {value}")
    return {
        "amcl": {
            PARAMS_KEY: {
                "set_initial_pose": True,
                "initial_pose": {"x": float(x), "y": float(y), "z": 0.0, "yaw": float(yaw)},
            }
        }
    }


def map_server_params(map_yaml: str | os.PathLike) -> dict:
    return {"map_server": {PARAMS_KEY: {"yaml_filename": str(map_yaml)}}}


def resolve_map(share: str | os.PathLike, world_key: str, map_arg: str) -> Path:
    """`map:=` if given, else the committed maps/<world>.yaml."""
    if map_arg:
        path = Path(map_arg).expanduser().resolve()
        if path.suffix != ".yaml" or not path.is_file():
            raise NavParamsError(f"map:={map_arg} is not an existing .yaml map file")
        return path
    path = Path(share) / "maps" / f"{world_key}.yaml"
    if not path.is_file():
        shipped = sorted(p.stem for p in (Path(share) / "maps").glob("*.yaml"))
        raise NavParamsError(
            f"no committed map for world '{world_key}' (maps/ has {shipped}); "
            "build one with mode:=mapping and scripts/save_map, or pass map:=<file.yaml>"
        )
    return path


def world_origin(origin: list[float], start_x: float, start_y: float, start_yaw: float) -> list:
    """A saved map's origin moved from the mapping run's map frame into the world frame.

    slam_toolbox's map frame is where the robot stood when mapping started (its odometry starts
    there). Nav2 map files ignore the origin's yaw, so only a translation can be expressed: a run
    that started turned cannot be shifted, and is refused.
    """
    if len(origin) != 3:
        raise NavParamsError(f"map origin must be [x, y, yaw], got {origin}")
    if abs(start_yaw) > 1e-6:
        raise NavParamsError(
            f"mapping started at yaw {start_yaw} rad; save_map can only shift a map whose run "
            "started at yaw 0 (Nav2 ignores the origin yaw)"
        )
    if abs(origin[2]) > 1e-6:
        raise NavParamsError(f"map origin yaw {origin[2]} is not 0")
    return [float(origin[0]) + start_x, float(origin[1]) + start_y, 0.0]
