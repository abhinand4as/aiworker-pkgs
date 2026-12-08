"""Both grippers close and open as one: PhysX mimic carries the followers with joint1.

Promoted from the Phase 4 gate (G7) and extended to both sides and both directions. Runs
bringup.launch.py world:=empty headless; for each side, commands gripper_<side>_joint1 to CLOSED
then OPEN through the arm controller and requires each follower (joint2-4) within 0.05 rad of
multiplier x the commanded target within 2 s of the goal finishing.

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim_harness as h  # noqa: E402

from ffw_isaac_bringup import robot_spec as spec  # noqa: E402

RUN_DIR = h.new_run_dir("gripper_mimic")

CLOSED_RAD = 0.8  # inside every follower's URDF limit (joint2/4 stop at 1.0)
OPEN_RAD = 0.0
MOVE_S = 1.0
FOLLOW_S = 2.0  # plan criterion (gate G7)
MAX_ERROR_RAD = 0.05  # plan criterion (gate G7); measured worst 0.0278-0.0358 rad


@pytest.mark.launch_test
def generate_test_description():
    return h.bringup_description(RUN_DIR)


class TestGripperMimic(h.SimTestCase):
    RUN_DIR = RUN_DIR

    def _case(self, side: str) -> None:
        leader = f"gripper_{side}_joint1"
        mimics = [m for m in spec.MIMIC_JOINTS if m.leader == leader]
        lines, ok = [], True
        for target in (CLOSED_RAD, OPEN_RAD):
            result = self.trajectory(f"arm_{side}_controller", {leader: target}, MOVE_S)
            want = {m.follower: m.multiplier * target for m in mimics}
            followed = self.spin_until(
                lambda w=want: max(self.joint_errors(w).values()) < MAX_ERROR_RAD, FOLLOW_S
            )
            errors = self.joint_errors({leader: target, **want})
            ok &= result.error_code == 0 and followed
            lines.append(f"{target} rad: error_code {result.error_code}, errors {h.fmt(errors)}")
        self.results.record(
            f"gripper_{side}",
            ok,
            "; ".join(lines) + f" (followers need < {MAX_ERROR_RAD} within {FOLLOW_S} s)",
        )
        self.assertTrue(ok)

    def test_gripper_l(self) -> None:
        self._case("l")

    def test_gripper_r(self) -> None:
        self._case("r")
