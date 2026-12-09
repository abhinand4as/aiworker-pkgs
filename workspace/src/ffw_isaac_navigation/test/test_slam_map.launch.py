"""slam_toolbox maps test_arena from a scripted drive, and save_map writes it in the world frame.

Runs nav_sim.launch.py mode:=mapping (no Nav2) in test_arena from the `default` spawn. The test
drives the robot itself on ground-truth feedback (no other /cmd_vel writer runs): across the west
room, through the doorway, into the east room, turning once in each room. Then:
- /map has more than MIN_KNOWN_M2 of known cells (free or occupied);
- the doorway is free in the map: no occupied cell across it and most of it observed free;
- the map is right: occupied cells lie on the arena's solids (tools/build_test_arena.py, moved
  into the map frame by the spawn pose) within SURFACE_TOLERANCE_M;
- scripts/save_map writes <name>.{pgm,yaml} with the origin moved by the spawn pose.

maps/test_arena.{pgm,yaml} was produced by this suite's save_map output (see maps/README.md).

Needs Isaac Sim 6.2.0 and a GPU: label `simulator`, run with ./scripts/dev.sh test-sim.
"""

from __future__ import annotations

import math
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nav_harness as nh  # noqa: E402

h = nh.h
RUN_DIR = h.new_run_dir("slam_map")

# Waypoints in the world frame (x m, y m, yaw rad), from the default spawn (-3, 0, 0). The doorway
# is x = 1.0, y 1.9..3.1 (tools/build_test_arena.py); y 2.5 is its centre line.
ROUTE = (
    (-3.0, 0.0, math.pi / 2),  # look around the west room
    (-3.0, 0.0, math.pi),
    (-3.0, 0.0, -math.pi / 2),
    (-3.0, 0.0, 0.0),
    (-0.4, 0.0, 0.0),
    (-0.4, 2.5, 0.0),  # line up with the doorway
    (2.4, 2.5, 0.0),  # through it
    (2.4, -0.5, 0.0),
    (2.4, -0.5, math.pi / 2),  # look around the east room
    (2.4, -0.5, math.pi),
    (2.4, -0.5, -math.pi / 2),
    (2.4, -0.5, 0.0),
)
MAP_SETTLE_S = 6.0  # sim s: > slam_mapping.yaml map_update_interval (2 s), twice over
MIN_KNOWN_M2 = 90.0  # arena interior 120 m^2; measured 113.7-114.7 (3 runs, 2026-12-09)
SURFACE_TOLERANCE_M = 0.10  # two cells
MIN_ON_SURFACE = 0.95  # fraction of occupied cells near a solid; measured 0.963-0.970
MIN_DOORWAY_FREE = 0.8  # fraction of doorway cells observed free; measured 1.00
LIDAR_PLANE_M = 0.34432  # lidar_{l,r}_joint z: only solids crossing it appear in /scan


@pytest.mark.launch_test
def generate_test_description():
    return nh.nav_sim_description(RUN_DIR, mode="mapping", nav="false")


def _cells(grid: OccupancyGrid):
    """(x, y, value) in the map frame for every cell."""
    info = grid.info
    ox, oy, res = info.origin.position.x, info.origin.position.y, info.resolution
    for j in range(info.height):
        for i in range(info.width):
            yield ox + (i + 0.5) * res, oy + (j + 0.5) * res, grid.data[j * info.width + i]


def _distance_to(solid, x: float, y: float) -> float:
    if hasattr(solid, "radius"):
        cx, cy, _ = solid.center
        return max(0.0, math.hypot(x - cx, y - cy) - solid.radius)
    x0, x1, y0, y1 = solid.xy_bounds()
    return math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1))


def _in_lidar_plane(solid) -> bool:
    z = solid.center[2]
    half = solid.height / 2 if hasattr(solid, "radius") else solid.size[2] / 2
    return z - half <= LIDAR_PLANE_M <= z + half


class TestSlamMap(nh.NavTestCase):
    RUN_DIR = RUN_DIR
    LIFECYCLE_MANAGERS = ("slam",)

    @classmethod
    def setUpClass(cls) -> None:
        super().setUpClass()
        cls.grid: OccupancyGrid | None = None
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        cls.node.create_subscription(OccupancyGrid, "/map", cls._on_map, qos)

    @classmethod
    def _on_map(cls, msg: OccupancyGrid) -> None:
        cls.grid = msg

    def test_map_of_the_arena(self) -> None:
        reached = []
        sim_start, wall_start = self.now(), time.monotonic()
        for x, y, yaw in ROUTE:
            p = self.drive_to(x, y, yaw)
            reached.append(round(math.hypot(p.x - x, p.y - y), 3))
        route_s, route_wall = self.now() - sim_start, time.monotonic() - wall_start
        self.spin_for(MAP_SETTLE_S)
        grid = self.grid
        self.assertIsNotNone(grid, "no /map")
        res = grid.info.resolution
        cells = list(_cells(grid))
        known = [c for c in cells if c[2] >= 0]
        occupied = [c for c in cells if c[2] >= 65]
        known_m2 = len(known) * res * res

        # Map frame = the spawn pose (slam_toolbox starts where odometry starts).
        a, spawn = nh.arena(), self.SPAWN
        assert spawn.yaw == 0.0

        def to_map(x: float, y: float) -> tuple[float, float]:
            return x - spawn.x, y - spawn.y

        solids = [s for s in a.static_solids() if _in_lidar_plane(s)]
        on_surface = 0
        worst = 0.0
        for x, y, _ in occupied:
            d = min(_distance_to(s, x + spawn.x, y + spawn.y) for s in solids)
            worst = max(worst, d)
            on_surface += d <= SURFACE_TOLERANCE_M
        on_surface_fraction = on_surface / len(occupied) if occupied else 0.0

        # Doorway: the cells inside the wall's thickness, across the opening's width, margin 0.1 m.
        dx0, dy0 = to_map(a.INNER_WALL_X - a.WALL_THICKNESS / 2, a.DOORWAY_Y[0] + 0.1)
        dx1, dy1 = to_map(a.INNER_WALL_X + a.WALL_THICKNESS / 2, a.DOORWAY_Y[1] - 0.1)
        doorway = [c for c in cells if dx0 <= c[0] <= dx1 and dy0 <= c[1] <= dy1]
        door_free = sum(c[2] == 0 for c in doorway) / len(doorway) if doorway else 0.0
        door_occupied = sum(c[2] >= 65 for c in doorway)

        ok = (
            known_m2 > MIN_KNOWN_M2
            and on_surface_fraction >= MIN_ON_SURFACE
            and door_free >= MIN_DOORWAY_FREE
            and door_occupied == 0
        )
        self.results.record(
            "slam_map",
            ok,
            f"route reached within {max(reached)} m in {route_s:.0f} s sim (RTF "
            f"{route_s / route_wall:.2f}); map {grid.info.width}x{grid.info.height} at "
            f"{res} m; known {known_m2:.1f} m^2 (need > {MIN_KNOWN_M2}); {len(occupied)} occupied "
            f"cells, {on_surface_fraction:.3f} within {SURFACE_TOLERANCE_M} m of a solid (need >= "
            f"{MIN_ON_SURFACE}), worst {worst:.3f} m; doorway {len(doorway)} cells, "
            f"{door_free:.2f} free (need >= {MIN_DOORWAY_FREE}), {door_occupied} occupied",
        )
        self.assertTrue(ok)

    def test_save_map_moves_origin(self) -> None:
        # unittest runs methods by name: test_map_of_the_arena has mapped the arena by now.
        name = "test_arena"
        result = subprocess.run(
            ["ros2", "run", nh.PACKAGE, "save_map", "--world", nh.WORLD, "--out-dir", str(RUN_DIR)],
            capture_output=True,
            text=True,
            timeout=60,
            env=os.environ,
        )
        meta_path = RUN_DIR / f"{name}.yaml"
        ok = result.returncode == 0 and meta_path.is_file() and (RUN_DIR / f"{name}.pgm").is_file()
        evidence = f"exit {result.returncode}: {result.stdout.strip()[-300:]} {result.stderr.strip()[-300:]}"
        if ok:
            meta = yaml.safe_load(meta_path.read_text())
            grid = self.grid
            expected = [
                grid.info.origin.position.x + self.SPAWN.x,
                grid.info.origin.position.y + self.SPAWN.y,
            ]
            # map_saver_cli writes the origin rounded to 1 mm.
            ok = all(abs(m - e) < 1.5e-3 for m, e in zip(meta["origin"][:2], expected, strict=True))
            evidence = (
                f"origin {meta['origin']} (map frame + spawn = {expected}); image {meta['image']}"
            )
        self.results.record("save_map", ok, evidence)
        self.assertTrue(ok)
