"""The lidar pipeline gives SLAM a usable /scan, and the IMU reads gravity (plan Phase 6).

Runs bringup.launch.py world:=test_arena headless, robot at the `default` spawn: open floor, the
inner wall 3.9 m ahead (tools/build_test_arena.py). Checks:
- /scan_left, /scan_right: 10 +/- 1 Hz of sim time, 721 beams over [-135, +135] deg in their
  lidar frames (Isaac's full turn cropped by laser_filters, ADR-0002);
- /scan: >= 9 Hz in base_link;
- the arena walls in /scan at the ranges the generator implies, +/- 0.05 m: ahead (the plan's
  "wall facing spawn"), behind, left and right;
- no /scan point within 0.25 m of the SG2 footprint: the lidars must not see the robot;
- /imu: ~200 Hz in imu_link, +9.81 m/s^2 on z at rest;
- driving 1 m forward shortens the range ahead by what ground truth says the base moved, so
  scans and odometry agree while moving (what SLAM needs). Runs last: unittest orders methods
  by name, and the checks above assume the robot still stands at the spawn.
The lidar check also reports the real-time factor in the arena, for the docs.

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import importlib.util
import math
import os
import statistics
import sys
import time
from pathlib import Path

import pytest
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim_harness as h  # noqa: E402

from ffw_isaac_bringup import robot_spec as spec  # noqa: E402

RUN_DIR = h.new_run_dir("scan_pipeline")
PKG_SRC = Path(os.environ.get("FFW_ISAAC_BRINGUP_SRC", Path(__file__).resolve().parents[1]))

WINDOW_S = 3.0  # sim seconds of messages per rate check
LIDAR_HZ = (9.0, 11.0)  # plan criterion 10 +/- 1; measured 10.00 Hz both (2026-12-08, two runs)
MERGED_MIN_HZ = 9.0  # plan criterion; measured 10.00 Hz
CROPPED_BEAMS = 721  # 270 deg at 0.375 deg, both ends (sensors_spec.LidarProfile.cropped_beams)
WALL_TOLERANCE_M = 0.05  # plan criterion; worst measured error 0.003 m (behind, 2.997 of 3.0)
SELF_CLEARANCE_M = 0.25  # plan criterion; measured 2.571 m (the nearest wall, no self-returns)
DRIVE_VX = 0.3  # m/s
DRIVE_S = 3.5  # sim s: ~1 m at DRIVE_VX
DRIVE_TOLERANCE_M = 0.05  # |range change - ground-truth travel|; measured 0.001 (1.043 m drive)
IMU_MIN_HZ = 180.0  # one message per 200 Hz physics step; measured 200.0 Hz sim
GRAVITY = 9.81
GRAVITY_TOLERANCE = 0.1  # measured mean z 9.8100-9.8101 at rest


def _arena():
    path = PKG_SRC / "tools" / "build_test_arena.py"
    module_spec = importlib.util.spec_from_file_location("build_test_arena", path)
    module = importlib.util.module_from_spec(module_spec)
    sys.modules[module_spec.name] = module  # dataclasses resolve annotations through sys.modules
    module_spec.loader.exec_module(module)
    return module


def _expected_walls() -> dict[str, tuple[float, float]]:
    """{name: (angle in base_link rad, range m)} from the default spawn (yaw 0)."""
    a = _arena()
    x, y, yaw = a.DEFAULT_SPAWN
    assert yaw == 0.0
    return {
        "ahead": (0.0, a.INNER_WALL_X - a.WALL_THICKNESS / 2 - x),
        "left": (math.pi / 2, a.Y_MAX - y),
        "behind": (math.pi, x - a.X_MIN),
        "right": (-math.pi / 2, y - a.Y_MIN),
    }


def _stamp(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _rate(msgs: list) -> float:
    stamps = sorted({_stamp(m) for m in msgs})
    span = stamps[-1] - stamps[0] if len(stamps) > 1 else 0.0
    return (len(stamps) - 1) / span if span > 0 else 0.0


def _range_at(msg: LaserScan, angle: float) -> float:
    """Median of the three beams nearest `angle` (wraps), ignoring invalid ones."""
    n = len(msg.ranges)
    i = round((math.atan2(math.sin(angle), math.cos(angle)) - msg.angle_min) / msg.angle_increment)
    near = [msg.ranges[(i + k) % n] for k in (-1, 0, 1)]
    valid = [r for r in near if msg.range_min <= r <= msg.range_max]
    return statistics.median(valid) if valid else math.nan


def _distance_to_footprint(px: float, py: float) -> float:
    xs = [p[0] for p in _arena().FOOTPRINT]
    ys = [p[1] for p in _arena().FOOTPRINT]
    dx = max(min(xs) - px, 0.0, px - max(xs))
    dy = max(min(ys) - py, 0.0, py - max(ys))
    return math.hypot(dx, dy)


@pytest.mark.launch_test
def generate_test_description():
    return h.bringup_description(RUN_DIR, world="test_arena")


class TestScanPipeline(h.SimTestCase):
    RUN_DIR = RUN_DIR
    TOPICS = ("/scan_left", "/scan_right", "/scan")

    @classmethod
    def setUpClass(cls) -> None:
        super().setUpClass()
        cls.scans: dict[str, list[LaserScan]] = {t: [] for t in cls.TOPICS}
        cls.imu_msgs: list[Imu] = []
        cls.recording = False
        for topic in cls.TOPICS:
            cls.node.create_subscription(
                LaserScan, topic, lambda m, t=topic: cls._on_scan(t, m), qos_profile_sensor_data
            )
        cls.node.create_subscription(Imu, "/imu", cls._on_imu, qos_profile_sensor_data)

    @classmethod
    def _on_scan(cls, topic: str, msg: LaserScan) -> None:
        if cls.recording:
            cls.scans[topic].append(msg)

    @classmethod
    def _on_imu(cls, msg: Imu) -> None:
        if cls.recording:
            cls.imu_msgs.append(msg)

    def _record(self) -> float:
        """Messages for WINDOW_S sim seconds; returns the real-time factor over the window."""
        type(self).scans = {t: [] for t in self.TOPICS}
        type(self).imu_msgs = []
        type(self).recording = True
        wall = time.monotonic()
        self.spin_for(WINDOW_S)
        wall = time.monotonic() - wall
        type(self).recording = False
        return WINDOW_S / wall

    def _ahead(self) -> float:
        """Range straight ahead in /scan, median over the last 5 scans of a fresh window."""
        self._record()
        merged = self.scans["/scan"][-5:]
        self.assertTrue(merged, "no /scan")
        return statistics.median(_range_at(m, 0.0) for m in merged)

    def test_lidar_topics(self) -> None:
        rtf = self._record()
        ok = True
        evidence = [f"real-time factor {rtf:.2f} in test_arena (for the docs)"]
        for topic, link in zip(self.TOPICS[:2], spec.LIDAR_LINKS, strict=True):
            msgs = self.scans[topic]
            rate = _rate(msgs)
            last = msgs[-1] if msgs else None
            beams = len(last.ranges) if last else 0
            span = (
                (round(math.degrees(last.angle_min), 3), round(math.degrees(last.angle_max), 3))
                if last
                else None
            )
            frames = sorted({m.header.frame_id for m in msgs})
            good = (
                LIDAR_HZ[0] <= rate <= LIDAR_HZ[1]
                and beams == CROPPED_BEAMS
                and span == (-135.0, 135.0)
                and frames == [link]
            )
            ok &= good
            evidence.append(f"{topic}: {rate:.2f} Hz, {beams} beams, {span} deg, frames {frames}")
        merged = self.scans["/scan"]
        rate = _rate(merged)
        frames = sorted({m.header.frame_id for m in merged})
        ok &= rate >= MERGED_MIN_HZ and frames == [spec.BASE_LINK]
        evidence.append(f"/scan: {rate:.2f} Hz, frames {frames}")
        self.results.record("lidar_topics", ok, "; ".join(evidence))
        self.assertTrue(ok)

    def test_walls_at_expected_range(self) -> None:
        self._record()
        merged = self.scans["/scan"][-10:]
        self.assertTrue(merged, "no /scan")
        errors = {}
        for name, (angle, expected) in _expected_walls().items():
            measured = statistics.median(_range_at(m, angle) for m in merged)
            errors[name] = (round(expected, 3), round(measured, 3))
        ok = all(abs(m - e) <= WALL_TOLERANCE_M for e, m in errors.values())
        self.results.record(
            "walls",
            ok,
            f"(expected, measured) m over {len(merged)} scans: {errors}; "
            f"tolerance {WALL_TOLERANCE_M}",
        )
        self.assertTrue(ok)

    def test_no_self_returns(self) -> None:
        self._record()
        nearest = math.inf
        for m in self.scans["/scan"]:
            for k, r in enumerate(m.ranges):
                if m.range_min <= r <= m.range_max:
                    a = m.angle_min + k * m.angle_increment
                    nearest = min(nearest, _distance_to_footprint(r * math.cos(a), r * math.sin(a)))
        ok = nearest > SELF_CLEARANCE_M
        self.results.record(
            "self_returns",
            ok,
            f"nearest /scan point {nearest:.3f} m from the footprint over "
            f"{len(self.scans['/scan'])} scans (need > {SELF_CLEARANCE_M})",
        )
        self.assertTrue(ok)

    def test_imu_at_rest(self) -> None:
        self._record()
        msgs = self.imu_msgs
        self.assertTrue(msgs, "no /imu")
        rate = _rate(msgs)
        az = statistics.mean(m.linear_acceleration.z for m in msgs)
        gyro = max(
            math.hypot(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
            for m in msgs
        )
        frames = sorted({m.header.frame_id for m in msgs})
        ok = (
            rate >= IMU_MIN_HZ
            and abs(az - GRAVITY) <= GRAVITY_TOLERANCE
            and frames == [spec.IMU_LINK]
        )
        self.results.record(
            "imu",
            ok,
            f"{rate:.1f} Hz sim, mean accel z {az:.4f} m/s^2, max |gyro| {gyro:.5f} rad/s, "
            f"frames {frames}",
        )
        self.assertTrue(ok)

    def test_walls_follow_motion(self) -> None:
        before_range, before_gt = self._ahead(), self.gt_pose()
        self.drive(DRIVE_VX, 0.0, 0.0, DRIVE_S)
        after_range, after_gt = self._ahead(), self.gt_pose()
        travelled = after_gt.delta_in(before_gt)[0]
        shortened = before_range - after_range
        ok = travelled > 0.5 and abs(shortened - travelled) <= DRIVE_TOLERANCE_M
        self.results.record(
            "walls_follow_motion",
            ok,
            f"ground truth moved {travelled:.3f} m forward; range ahead {before_range:.3f} -> "
            f"{after_range:.3f} m ({shortened:.3f} m shorter); tolerance {DRIVE_TOLERANCE_M}",
        )
        self.assertTrue(ok)
