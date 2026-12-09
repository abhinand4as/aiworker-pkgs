"""Nav2 drives the SG2 through the doorway on the committed map, localized by AMCL.

Runs nav_sim.launch.py mode:=localization nav:=true in test_arena from the `default` spawn, on
maps/test_arena.yaml (world frame, so the spawn pose is AMCL's initial pose). One NavigateToPose
goal in the east room, past the doorway: it must succeed within GOAL_TIMEOUT_S of sim time and
the robot must end within POSITION_TOLERANCE_M / YAW_TOLERANCE_RAD of the goal by ground truth.
AMCL's own estimate at the end is reported alongside (evidence for the docs).

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nav_harness as nh  # noqa: E402

h = nh.h
RUN_DIR = h.new_run_dir("navigate_to_pose")

# East room, past the doorway (x = 1.0, y 1.9..3.1), clear of the table and the drum
# (tools/build_test_arena.py). World frame = map frame.
GOAL = (2.8, 0.5, 0.0)
GOAL_TIMEOUT_S = 120.0  # sim s (plan criterion); measured 32.5 s
POSITION_TOLERANCE_M = 0.25  # plan criterion; measured 0.058 m
YAW_TOLERANCE_RAD = 0.25  # plan criterion; measured 0.006 rad


@pytest.mark.launch_test
def generate_test_description():
    return nh.nav_sim_description(RUN_DIR, mode="localization", nav="true")


class TestNavigateToPose(nh.NavTestCase):
    RUN_DIR = RUN_DIR
    LIFECYCLE_MANAGERS = ("localization", "navigation")

    @classmethod
    def setUpClass(cls) -> None:
        super().setUpClass()
        cls.amcl: PoseWithCovarianceStamped | None = None
        cls.node.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", lambda m: setattr(cls, "amcl", m), 10
        )

    def test_goal_past_the_doorway(self) -> None:
        x, y, yaw = GOAL
        start = self.world_pose()
        status, took, poses = self.navigate(x, y, yaw, GOAL_TIMEOUT_S)
        self.spin_for(1.0)
        end = self.world_pose()
        err_xy = math.hypot(end.x - x, end.y - y)
        err_yaw = abs(h.wrap(end.yaw - yaw))
        through_door = any(p.x > 1.0 for p in poses)
        amcl = ""
        if self.amcl is not None:
            p = self.amcl.pose.pose
            amcl_err = math.hypot(p.position.x - end.x, p.position.y - end.y)
            amcl = f"; AMCL estimate {amcl_err:.3f} m from ground truth"
        ok = (
            status == GoalStatus.STATUS_SUCCEEDED
            and took <= GOAL_TIMEOUT_S
            and through_door
            and err_xy < POSITION_TOLERANCE_M
            and err_yaw < YAW_TOLERANCE_RAD
        )
        self.results.record(
            "navigate_to_pose",
            ok,
            f"from ({start.x:.2f}, {start.y:.2f}) to {GOAL}: {nh.status_name(status)} in "
            f"{took:.1f} s sim (limit {GOAL_TIMEOUT_S}); final error {err_xy:.3f} m, "
            f"{err_yaw:.3f} rad (limits {POSITION_TOLERANCE_M}, {YAW_TOLERANCE_RAD}) by ground "
            f"truth{amcl}; path {nh.trace(poses)}",
        )
        self.assertTrue(ok)
