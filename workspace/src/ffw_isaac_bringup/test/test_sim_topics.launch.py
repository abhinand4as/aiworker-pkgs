"""The simulated robot's ROS surface is sound: clock, joint states, TF, and a base that stays put.

Runs bringup.launch.py world:=empty headless. Checks (plan Phase 5): /clock monotonic;
/joint_states at >= 50 Hz of sim time with every movable joint, mimic followers included; TF
odom -> base_link and base_link -> end_effector_l_link resolvable; base height (ground truth)
steady within 1 cm over 10 s while idle. The clock check also reports the real-time factor.

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import pytest
import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim_harness as h  # noqa: E402

from ffw_isaac_bringup import robot_spec as spec  # noqa: E402

RUN_DIR = h.new_run_dir("sim_topics")

CLOCK_WINDOW_S = 3.0
JOINT_STATES_WINDOW_S = 2.0
# Plan criterion. joint_state_broadcaster publishes on every Controller Manager update (100 Hz).
JOINT_STATES_MIN_HZ = 50.0  # measured 100.0 Hz (2026-12-08, two runs)
BASE_Z_WINDOW_S = 10.0
BASE_Z_MAX_SPAN_M = 0.01  # plan criterion; measured span 0.0000 m (0.0006-0.0008 on cylinders)


@pytest.mark.launch_test
def generate_test_description():
    return h.bringup_description(RUN_DIR)


class TestSimTopics(h.SimTestCase):
    RUN_DIR = RUN_DIR

    def test_clock_monotonic(self) -> None:
        type(self).clock_msgs = []
        type(self).record_clock = True
        wall = time.monotonic()
        self.spin_for(CLOCK_WINDOW_S)
        wall = time.monotonic() - wall
        type(self).record_clock = False
        t = self.clock_msgs
        backwards = sum(1 for a, b in zip(t, t[1:], strict=False) if b < a)
        advanced = t[-1] - t[0] if len(t) > 1 else 0.0
        ok = len(t) > 1 and backwards == 0 and advanced > 0.9 * CLOCK_WINDOW_S
        self.results.record(
            "clock",
            ok,
            f"{len(t)} messages over {advanced:.3f} s sim; steps backwards: {backwards}; "
            f"real-time factor {advanced / wall:.2f} (sim s per wall s, for the docs)",
        )
        self.assertTrue(ok)

    def test_joint_states_rate_and_names(self) -> None:
        type(self).joint_msgs = []
        type(self).record_joint_msgs = True
        self.spin_for(JOINT_STATES_WINDOW_S)
        type(self).record_joint_msgs = False
        msgs = self.joint_msgs
        stamps = sorted({m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in msgs})
        span = stamps[-1] - stamps[0] if len(stamps) > 1 else 0.0
        rate = (len(stamps) - 1) / span if span > 0 else 0.0
        missing = sorted({j for m in msgs for j in spec.ALL_MOVABLE_JOINTS if j not in set(m.name)})
        ok = rate >= JOINT_STATES_MIN_HZ and not missing and bool(msgs)
        self.results.record(
            "joint_states",
            ok,
            f"{rate:.1f} Hz sim ({len(stamps)} stamps over {span:.3f} s; need >= "
            f"{JOINT_STATES_MIN_HZ}); joints missing from some message: {missing or 'none'}",
        )
        self.assertTrue(ok)

    def test_tf_resolvable(self) -> None:
        pairs = (("odom", spec.BASE_LINK), (spec.BASE_LINK, spec.END_EFFECTOR_LINKS[0]))
        found = {}
        for parent, child in pairs:
            found[f"{parent}->{child}"] = self.spin_until(
                lambda p=parent, c=child: self.tf.can_transform(p, c, rclpy.time.Time()),
                sim_timeout=5.0,
            )
        ok = all(found.values())
        self.results.record("tf", ok, str(found))
        self.assertTrue(ok)

    def test_base_height_stable(self) -> None:
        zs: list[float] = []
        self.spin_for(BASE_Z_WINDOW_S, lambda: zs.append(self.gt_pose().z))
        span = max(zs) - min(zs)
        ok = span < BASE_Z_MAX_SPAN_M
        self.results.record(
            "base_height",
            ok,
            f"ground-truth z in [{min(zs):.5f}, {max(zs):.5f}] m over {BASE_Z_WINDOW_S} s: "
            f"span {span:.5f} m (need < {BASE_Z_MAX_SPAN_M})",
        )
        self.assertTrue(ok)
