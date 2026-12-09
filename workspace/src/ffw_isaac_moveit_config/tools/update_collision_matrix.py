#!/usr/bin/env python3
"""Regenerate the <disable_collisions> block of config/ffw_sg2.srdf from the current URDF.

What MoveIt Setup Assistant's "Self-Collisions" step does, scripted so it reruns after an upstream
URDF change and its rules are written down:

- Adjacent:        collision links on one rigid body or joined by one movable joint (srdf.py).
- Gripper linkage: all pairs within one gripper; the fingers touch when it closes (upstream rule).
- Default:         in collision at the default state (every joint 0, our `home`).
- Always:          in collision in every one of --samples random states (overlapping meshes).

Deliberately not disabled: pairs Setup Assistant calls "Never in collision". Random sampling cannot
prove a pair never collides, and upstream keeps cross-arm and arm-body checks on for the same
reason ("Cross-arm collision checks remain enabled", ffw_moveit_config sg2 robot.srdf).

Needs the sourced overlay (renders upstream's xacro) and moveit_py. Usage:

    python3 workspace/src/ffw_isaac_moveit_config/tools/update_collision_matrix.py [--check]

moveit_py cannot return contact pairs on Jazzy (collision_detection::Contact is unbound), so each
candidate pair is checked alone through an allowed-collision matrix that allows everything else.
"""

from __future__ import annotations

import argparse
import sys
import tempfile
from pathlib import Path

PKG_SRC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG_SRC))

from ffw_isaac_moveit_config import srdf  # noqa: E402

SRDF_PATH = PKG_SRC / "config" / "ffw_sg2.srdf"
DEFAULT_SAMPLES = 2000


def _scene(urdf_path: Path, srdf_path: Path):
    from moveit.core.planning_scene import PlanningScene
    from moveit.core.robot_model import RobotModel

    return PlanningScene(RobotModel(str(urdf_path), str(srdf_path)))


def _colliding(scene, state, pairs: list[tuple[str, str]], links: list[str]) -> set:
    """The subset of `pairs` in collision in `state`, each checked with everything else allowed."""
    from moveit.core.collision_detection import (
        AllowedCollisionMatrix,
        CollisionRequest,
        CollisionResult,
    )

    acm = AllowedCollisionMatrix(links, True)
    request = CollisionRequest()
    hits = set()
    for a, b in pairs:
        acm.set_entry(a, b, False)
        result = CollisionResult()
        scene.check_self_collision(request, result, state, acm)
        if result.collision:
            hits.add((a, b))
        acm.set_entry(a, b, True)
    return hits


def compute(urdf: str, srdf_text: str, samples: int) -> dict[tuple[str, str], str]:
    import itertools

    disabled = srdf.rule_pairs(urdf)
    links = sorted(srdf.collision_links(urdf))
    candidates = [p for p in itertools.combinations(links, 2) if p not in disabled]

    with tempfile.TemporaryDirectory(prefix="aiw_acm_") as tmp:
        urdf_path = Path(tmp) / "robot.urdf"
        srdf_path = Path(tmp) / "robot.srdf"
        urdf_path.write_text(urdf, encoding="utf-8")
        srdf_path.write_text(srdf.with_disabled(srdf_text, {}), encoding="utf-8")
        scene = _scene(urdf_path, srdf_path)
        state = scene.current_state

        state.set_to_default_values()
        state.update()
        default = _colliding(scene, state, candidates, links)
        disabled.update(dict.fromkeys(default, srdf.DEFAULT))

        always = [p for p in candidates if p not in default]
        for _ in range(samples):
            if not always:
                break
            state.set_to_random_positions()
            state.update()
            always = sorted(_colliding(scene, state, always, links))
        disabled.update(dict.fromkeys(always, srdf.ALWAYS))
    return disabled


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--samples", type=int, default=DEFAULT_SAMPLES)
    parser.add_argument(
        "--check", action="store_true", help="exit 1 if the SRDF differs; write nothing"
    )
    args = parser.parse_args()

    from ffw_isaac_bringup import description

    urdf = description.for_rsp(description.render_xacro())
    text = SRDF_PATH.read_text(encoding="utf-8")
    disabled = compute(urdf, text, args.samples)
    new = srdf.with_disabled(text, disabled)

    counts = {r: sum(1 for v in disabled.values() if v == r) for r in srdf.REASONS}
    print(f"{len(disabled)} disabled pairs: {counts}")
    for p, reason in sorted(disabled.items()):
        if reason in (srdf.DEFAULT, srdf.ALWAYS):
            print(f"  {reason}: {p[0]} - {p[1]}")
    if new == text:
        print(f"{SRDF_PATH.name}: up to date")
        return 0
    if args.check:
        print(f"{SRDF_PATH.name}: out of date; run without --check")
        return 1
    SRDF_PATH.write_text(new, encoding="utf-8")
    print(f"{SRDF_PATH.name}: updated")
    return 0


if __name__ == "__main__":
    sys.exit(main())
