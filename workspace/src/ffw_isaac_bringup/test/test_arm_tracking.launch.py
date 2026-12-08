"""Every JointTrajectoryController reaches its goal, close enough for MoveIt to trust it.

Runs bringup.launch.py world:=empty headless and sends one 3 s FollowJointTrajectory goal to each
of arm_l, arm_r, head and lift. Plan Phase 5 criteria: each goal succeeds; final error, after a
short settle, < 0.02 rad (0.005 m for the lift). Targets are inside the URDF limits and load the
shoulders against gravity, the case that needed stiffer arm drives in the Phase 4 gate (G6).

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim_harness as h  # noqa: E402

RUN_DIR = h.new_run_dir("arm_tracking")

MOVE_S = 3.0
SETTLE_S = 1.0
MAX_ERROR_RAD = 0.02  # plan criterion; measured worst 0.0109-0.0112 rad (arm_*_joint2)
MAX_ERROR_M = 0.005  # plan criterion, lift_joint; measured 0.0028 m (0.0283 at 10000 N/m)

# arm_r mirrors arm_l: joint2 range is [0, pi] on the left and [-pi, 0] on the right.
ARM_L = {
    "arm_l_joint1": 0.3,
    "arm_l_joint2": 0.4,
    "arm_l_joint3": 0.2,
    "arm_l_joint4": -0.6,
    "arm_l_joint5": 0.2,
    "arm_l_joint6": 0.3,
    "arm_l_joint7": 0.2,
}
ARM_R = {
    "arm_r_joint1": 0.3,
    "arm_r_joint2": -0.4,
    "arm_r_joint3": -0.2,
    "arm_r_joint4": -0.6,
    "arm_r_joint5": -0.2,
    "arm_r_joint6": 0.3,
    "arm_r_joint7": -0.2,
}
HEAD = {"head_joint1": 0.3, "head_joint2": 0.2}
LIFT = {"lift_joint": -0.1}  # m; range [-0.5, 0]


@pytest.mark.launch_test
def generate_test_description():
    return h.bringup_description(RUN_DIR)


class TestArmTracking(h.SimTestCase):
    RUN_DIR = RUN_DIR

    def _case(self, controller: str, targets: dict[str, float], limit: float) -> None:
        result = self.trajectory(controller, targets, MOVE_S)
        self.spin_for(SETTLE_S)
        errors = self.joint_errors(targets)
        worst = max(errors, key=errors.get)
        ok = result.error_code == 0 and errors[worst] < limit
        self.results.record(
            controller,
            ok,
            f"error_code {result.error_code} {result.error_string!r}; worst {worst} "
            f"{errors[worst]:.4f} (need < {limit}); all {h.fmt(errors)}",
        )
        self.assertTrue(ok)

    def test_arm_l(self) -> None:
        self._case("arm_l_controller", ARM_L, MAX_ERROR_RAD)

    def test_arm_r(self) -> None:
        self._case("arm_r_controller", ARM_R, MAX_ERROR_RAD)

    def test_head(self) -> None:
        self._case("head_controller", HEAD, MAX_ERROR_RAD)

    def test_lift(self) -> None:
        self._case("lift_controller", LIFT, MAX_ERROR_M)
