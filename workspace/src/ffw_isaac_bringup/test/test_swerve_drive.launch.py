"""The swerve base goes where /cmd_vel says: forward, sideways and in rotation, from rest.

Runs bringup.launch.py world:=empty headless. Each case starts at rest, holds one /cmd_vel for
DRIVE_S of sim time, stops, and compares the ground-truth displacement (in the robot's heading at
the start of the case) with command x DRIVE_S. Plan Phase 5 criteria: within 15 % on the
commanded axis; cross-axis drift < 0.10 m and < 0.10 rad.

Before each case the modules are pre-aligned by a PREALIGN_S pulse of the same command, then the
robot comes to rest and the case is measured from there. Without it, a case's result depends on
the one before: swerve_drive_controller holds the wheels until the steering is within
`steering_alignment_start_angle_error_threshold`, and when a module's wheel direction flips it
runs a decelerate -> steer -> accelerate sequence first (its ReversalPhase). Measured: sideways
after rotation 0.851 m, from aligned modules 1.003 m. That is upstream behaviour, identical on
the real robot, so the test excludes it rather than tuning it away.

On the URDF's flat wheel cylinders rotation in place turned 11-12 % short (scrub); the importer
now collides the wheels as spheres (physics.yaml wheel_collider), which removed it.

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim_harness as h  # noqa: E402

RUN_DIR = h.new_run_dir("swerve_drive")

DRIVE_S = 5.0
SETTLE_S = 1.5  # zero /cmd_vel after the command, so the case ends at rest
# The controller holds the steering where it is when /cmd_vel goes to zero, so the pulse must
# outlast a full wheel reversal; at 0.5 s sideways-after-rotation still measured 0.868 m.
PREALIGN_S = 1.5
# Plan criterion. Measured on sphere wheels (2026-12-08, two runs): forward 1.496 m (0.2 %),
# sideways 1.000 m (0.0 %), rotation 2.498 rad (0.1 %). On cylinders rotation was 2.202-2.217 rad
# (11-12 %), so a rotation result near the limit means the wheel colliders regressed.
MAX_RELATIVE_ERROR = 0.15
MAX_DRIFT_M = 0.10  # plan criterion; measured <= 0.001 m (0.011 m on cylinders)
MAX_DRIFT_RAD = 0.10  # plan criterion; measured <= 0.001 rad


@pytest.mark.launch_test
def generate_test_description():
    return h.bringup_description(RUN_DIR)


class TestSwerveDrive(h.SimTestCase):
    RUN_DIR = RUN_DIR

    def _case(self, name: str, vx: float, vy: float, wz: float) -> None:
        self.drive(vx, vy, wz, PREALIGN_S, settle=SETTLE_S)
        start = self.gt_pose()
        self.drive(vx, vy, wz, DRIVE_S, settle=SETTLE_S)
        fwd, left, dyaw = self.gt_pose().delta_in(start)
        if wz:
            want, got = wz * DRIVE_S, dyaw
            drift = {"translation_m": math.hypot(fwd, left)}
            ok_drift = drift["translation_m"] < MAX_DRIFT_M
        else:
            want, got = (vx or vy) * DRIVE_S, (fwd if vx else left)
            drift = {("left_m" if vx else "forward_m"): (left if vx else fwd), "yaw_rad": dyaw}
            ok_drift = abs(list(drift.values())[0]) < MAX_DRIFT_M and abs(dyaw) < MAX_DRIFT_RAD
        rel = abs(got - want) / abs(want)
        ok = rel <= MAX_RELATIVE_ERROR and ok_drift
        self.results.record(
            name,
            ok,
            f"cmd ({vx}, {vy}, {wz}) for {DRIVE_S} s: got {got:.3f} want {want:.3f} "
            f"({100 * rel:.1f} % off, need <= {100 * MAX_RELATIVE_ERROR:.0f} %); "
            f"drift {h.fmt(drift, 3)} (need < {MAX_DRIFT_M} m / {MAX_DRIFT_RAD} rad)",
        )
        self.assertTrue(ok)

    def test_forward(self) -> None:
        self._case("forward", 0.3, 0.0, 0.0)

    def test_rotation(self) -> None:
        self._case("rotation", 0.0, 0.0, 0.5)

    def test_sideways(self) -> None:
        self._case("sideways", 0.0, 0.2, 0.0)
