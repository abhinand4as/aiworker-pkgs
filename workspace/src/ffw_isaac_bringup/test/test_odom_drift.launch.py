"""/odom stays close to the truth over a closed route, which is what Nav2 and AMCL rely on.

Runs bringup.launch.py world:=empty headless and drives a 2 x 2 m square holonomically (no
rotation: +x, +y, -x, -y) at 0.3 m/s, open loop on time. The route need not close exactly; what is
checked is how far swerve_drive_controller's /odom has drifted from ground truth at the end, both
measured from where the route started. Plan Phase 5 criterion: < 5 % of the path length.

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim_harness as h  # noqa: E402

RUN_DIR = h.new_run_dir("odom_drift")

SIDE_M = 2.0
SPEED_MPS = 0.3
LEGS = ((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0))
# Plan criterion, of the path length. Measured over five runs (2026-12-08): 1.09, 1.17, 1.34,
# 1.63 and 4.05 %. The outlier was a 0.2 rad yaw kick mid-leg, with wheel-speed spikes
# (-5.5 rad/s against a steady -3.5) moving both the body and /odom; see docs/guides/isaac-sim.md
# "Known limitations" before touching this number.
MAX_DRIFT_FRACTION = 0.05


@pytest.mark.launch_test
def generate_test_description():
    return h.bringup_description(RUN_DIR)


class TestOdomDrift(h.SimTestCase):
    RUN_DIR = RUN_DIR

    def test_square(self) -> None:
        gt0, odom0 = self.gt_pose(), self.odom_pose()
        for ux, uy in LEGS:
            self.drive(ux * SPEED_MPS, uy * SPEED_MPS, 0.0, SIDE_M / SPEED_MPS, settle=1.0)
        gt = self.gt_pose().delta_in(gt0)
        odom = self.odom_pose().delta_in(odom0)
        error = math.hypot(odom[0] - gt[0], odom[1] - gt[1])
        yaw_error = abs(h.wrap(odom[2] - gt[2]))
        path = SIDE_M * len(LEGS)
        ok = error < MAX_DRIFT_FRACTION * path
        self.results.record(
            "square",
            ok,
            f"ground truth end ({gt[0]:.3f}, {gt[1]:.3f}, {gt[2]:.3f}); /odom end "
            f"({odom[0]:.3f}, {odom[1]:.3f}, {odom[2]:.3f}); position error {error:.3f} m = "
            f"{100 * error / path:.2f} % of {path} m (need < {100 * MAX_DRIFT_FRACTION:.0f} %); "
            f"yaw error {yaw_error:.3f} rad",
        )
        self.assertTrue(ok)
