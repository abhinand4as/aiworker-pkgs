"""Nav2 moves the SG2 sideways: a goal 1 m to its left, same heading, is reached without turning.

Runs nav_sim.launch.py mode:=localization nav:=true in test_arena from the `default` spawn
(facing +x). The goal is 1 m along +y with the start yaw. A holonomic stack (MPPI Omni,
SmacPlanner2D, AMCL omni model) should strafe; a differential-drive setup would turn, drive and
turn back. Checks: the goal succeeds, the heading never strays more than MAX_YAW_CHANGE_RAD from
the start (ground truth, sampled while driving), and the robot ends within the goal tolerances.

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest
from action_msgs.msg import GoalStatus

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nav_harness as nh  # noqa: E402

h = nh.h
RUN_DIR = h.new_run_dir("holonomic_goal")

LEFT_M = 1.0  # plan criterion
GOAL_TIMEOUT_S = 60.0  # sim s
MAX_YAW_CHANGE_RAD = 0.2  # plan criterion; measured 0.001 rad
POSITION_TOLERANCE_M = 0.25  # as test_navigate_to_pose; measured 0.17-0.20 m: Nav2 stops
# once inside the goal checker's xy_goal_tolerance (0.2 m, upstream)


@pytest.mark.launch_test
def generate_test_description():
    return nh.nav_sim_description(RUN_DIR, mode="localization", nav="true")


class TestHolonomicGoal(nh.NavTestCase):
    RUN_DIR = RUN_DIR
    LIFECYCLE_MANAGERS = ("localization", "navigation")

    def test_sideways_goal(self) -> None:
        start = self.world_pose()
        x = start.x - math.sin(start.yaw) * LEFT_M
        y = start.y + math.cos(start.yaw) * LEFT_M
        status, took, poses = self.navigate(x, y, start.yaw, GOAL_TIMEOUT_S)
        self.spin_for(1.0)
        end = self.world_pose()
        max_yaw = max((abs(h.wrap(p.yaw - start.yaw)) for p in poses), default=math.inf)
        forward, left, _ = end.delta_in(start)
        err_xy = math.hypot(end.x - x, end.y - y)
        ok = (
            status == GoalStatus.STATUS_SUCCEEDED
            and max_yaw < MAX_YAW_CHANGE_RAD
            and err_xy < POSITION_TOLERANCE_M
        )
        self.results.record(
            "holonomic_goal",
            ok,
            f"{nh.status_name(status)} in {took:.1f} s sim; moved {left:.3f} m left, "
            f"{forward:.3f} m forward; max heading change {max_yaw:.3f} rad over {len(poses)} "
            f"samples (limit {MAX_YAW_CHANGE_RAD}); final error {err_xy:.3f} m",
        )
        self.assertTrue(ok)
