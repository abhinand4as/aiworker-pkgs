#!/usr/bin/env python3
"""Generates worlds/test_arena.usda: the world SLAM, Nav2 and MoveIt are tested in (plan Phase 6).

Run from anywhere: `python3 tools/build_test_arena.py` rewrites the file, `--check` exits 1 if the
committed file differs from what this script produces (test_worlds runs that check in CI).

Writes USDA text directly rather than through pxr: the system Python has no pxr, and plain text
lets CI regenerate and compare the file without Isaac. Isaac Sim 6.2.0 opens the result (checked
with its pxr when the generator changed: `$ISAACSIM_PATH/python.sh` + Usd.Stage.Open).

The geometry below is also data for tests: test_worlds checks spawn clearances and the doorway,
and test_scan_pipeline takes the range it expects to the wall ahead of the default spawn from
here. Frame: x east, y north, z up, metres; the ground's top face is z = 0.

Layout (top view, not to scale):

    y=5  +-------------------------------+------------------+
         |  crate                        |                  |
         |                               D  table           |
         |                               D  (objects)       |
         |        S ->                   |                  |
         |                               |                  |
         |  cabinet        pillar        |   drum           |
    y=-5 +-------------------------------+------------------+
        x=-6                           x=1.0              x=6

S: default spawn, facing the inner wall. D: 1.2 m doorway. The `table` spawn preset stands the
robot 0.6 m from the table's near edge, facing it.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from pathlib import Path

# Runs as a plain script (and is loaded by path in tests): make the package importable.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ffw_isaac_bringup import robot_spec  # noqa: E402

OUTPUT = Path(__file__).resolve().parents[1] / "worlds" / "test_arena.usda"

# Interior of the outer walls.
X_MIN, X_MAX = -6.0, 6.0
Y_MIN, Y_MAX = -5.0, 5.0
WALL_HEIGHT = 2.5
WALL_THICKNESS = 0.2

# Inner wall: runs north-south at x = INNER_WALL_X, with one doorway.
INNER_WALL_X = 1.0
DOORWAY_Y = (1.9, 3.1)  # 1.2 m wide (plan Phase 6)

# Table: near edge faces west (towards the doorway). Top surface at TABLE_HEIGHT.
TABLE_CENTER = (4.0, 2.5)
TABLE_SIZE = (0.6, 1.2)  # x depth, y width
TABLE_HEIGHT = 0.75
TABLE_TOP_THICKNESS = 0.04
TABLE_LEG = 0.05  # square legs
TABLE_LEG_INSET = 0.03

# Spawn presets (config/isaac/spawn.yaml must agree; test_worlds checks it).
DEFAULT_SPAWN = (-3.0, 0.0, 0.0)  # x, y, yaw
TABLE_STANDOFF = 0.6  # base_link origin to the table's near edge
TABLE_SPAWN = (TABLE_CENTER[0] - TABLE_SIZE[0] / 2 - TABLE_STANDOFF, TABLE_CENTER[1], 0.0)

# SG2 footprint in base_link, the one Nav2 uses (robot_spec.BASE_FOOTPRINT).
FOOTPRINT = robot_spec.BASE_FOOTPRINT


@dataclass(frozen=True)
class Box:
    name: str
    center: tuple[float, float, float]
    size: tuple[float, float, float]
    color: tuple[float, float, float]
    mass_kg: float = 0.0  # > 0: a dynamic rigid body (graspable object), else static

    def xy_bounds(self) -> tuple[float, float, float, float]:
        (cx, cy, _), (sx, sy, _) = self.center, self.size
        return cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2


@dataclass(frozen=True)
class Cylinder:
    name: str
    center: tuple[float, float, float]
    radius: float
    height: float
    color: tuple[float, float, float]
    mass_kg: float = 0.0

    def xy_bounds(self) -> tuple[float, float, float, float]:
        cx, cy, _ = self.center
        r = self.radius
        return cx - r, cx + r, cy - r, cy + r


WALL_COLOR = (0.75, 0.73, 0.70)
OBSTACLE_COLOR = (0.35, 0.45, 0.60)
TABLE_COLOR = (0.55, 0.40, 0.25)


def walls() -> list[Box]:
    t, h = WALL_THICKNESS, WALL_HEIGHT
    zc = h / 2
    width_x = X_MAX - X_MIN + 2 * t
    out = [
        Box("wall_north", (0.0, Y_MAX + t / 2, zc), (width_x, t, h), WALL_COLOR),
        Box("wall_south", (0.0, Y_MIN - t / 2, zc), (width_x, t, h), WALL_COLOR),
        Box("wall_east", (X_MAX + t / 2, 0.0, zc), (t, Y_MAX - Y_MIN, h), WALL_COLOR),
        Box("wall_west", (X_MIN - t / 2, 0.0, zc), (t, Y_MAX - Y_MIN, h), WALL_COLOR),
    ]
    lo, hi = DOORWAY_Y
    out.append(
        Box(
            "inner_wall_south", (INNER_WALL_X, (Y_MIN + lo) / 2, zc), (t, lo - Y_MIN, h), WALL_COLOR
        )
    )
    out.append(
        Box(
            "inner_wall_north", (INNER_WALL_X, (hi + Y_MAX) / 2, zc), (t, Y_MAX - hi, h), WALL_COLOR
        )
    )
    return out


def obstacles() -> list[Box | Cylinder]:
    """Four static obstacles, all taller than the lidar plane (0.344 m) so /scan sees them."""
    return [
        Box("crate", (-4.5, 3.2, 0.5), (0.8, 0.6, 1.0), OBSTACLE_COLOR),
        Box("cabinet", (-5.4, -3.0, 0.7), (0.5, 1.2, 1.4), OBSTACLE_COLOR),
        Cylinder("pillar", (-1.0, -2.5, WALL_HEIGHT / 2), 0.2, WALL_HEIGHT, OBSTACLE_COLOR),
        Cylinder("drum", (3.5, -2.5, 0.45), 0.3, 0.9, OBSTACLE_COLOR),
    ]


def table() -> list[Box]:
    (cx, cy), (sx, sy) = TABLE_CENTER, TABLE_SIZE
    top_z = TABLE_HEIGHT - TABLE_TOP_THICKNESS / 2
    parts = [Box("top", (cx, cy, top_z), (sx, sy, TABLE_TOP_THICKNESS), TABLE_COLOR)]
    leg_h = TABLE_HEIGHT - TABLE_TOP_THICKNESS
    dx = sx / 2 - TABLE_LEG_INSET - TABLE_LEG / 2
    dy = sy / 2 - TABLE_LEG_INSET - TABLE_LEG / 2
    for i, (sxn, syn) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        parts.append(
            Box(
                f"leg_{i}",
                (cx + sxn * dx, cy + syn * dy, leg_h / 2),
                (TABLE_LEG, TABLE_LEG, leg_h),
                TABLE_COLOR,
            )
        )
    return parts


def objects() -> list[Box | Cylinder]:
    """Graspable primitives on the table, 15 cm in from its near edge (plan Phase 6)."""
    x = TABLE_CENTER[0] - TABLE_SIZE[0] / 2 + 0.15
    y = TABLE_CENTER[1]
    z = TABLE_HEIGHT + 0.001  # 1 mm drop onto the table, so nothing starts interpenetrating
    return [
        Box("cube_5cm", (x, y - 0.2, z + 0.025), (0.05, 0.05, 0.05), (0.85, 0.20, 0.20), 0.10),
        Cylinder("cylinder_6cm", (x, y, z + 0.03), 0.03, 0.06, (0.20, 0.70, 0.30), 0.12),
        Box("box_4x4x10cm", (x, y + 0.2, z + 0.05), (0.04, 0.04, 0.10), (0.20, 0.35, 0.85), 0.12),
    ]


def static_solids() -> list[Box | Cylinder]:
    """Everything the robot can collide with at floor level (for clearance checks)."""
    return [*walls(), *obstacles(), *table()]


# USDA text ------------------------------------------------------------------------------------


def _f(v: float) -> str:
    text = f"{v:.6f}".rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def _v(values: tuple[float, ...]) -> str:
    return "(" + ", ".join(_f(v) for v in values) + ")"


def _schemas(dynamic: bool) -> str:
    names = ["PhysicsCollisionAPI"]
    if dynamic:
        names += ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "MaterialBindingAPI"]
    return ", ".join(f'"{n}"' for n in names)


def _dynamic_body(mass: float) -> list[str]:
    return [
        f"        float physics:mass = {_f(mass)}",
        "        rel material:binding:physics = </World/PhysicsMaterials/object>",
    ]


def _box(b: Box, indent: str) -> list[str]:
    lines = [
        f'def Cube "{b.name}" (',
        f"    prepend apiSchemas = [{_schemas(b.mass_kg > 0)}]",
        ")",
        "{",
        "    double size = 1",
        "    float3[] extent = [(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)]",
        f"    color3f[] primvars:displayColor = [{_v(b.color)}]",
    ]
    if b.mass_kg > 0:
        lines += [line[4:] for line in _dynamic_body(b.mass_kg)]
    lines += [
        f"    double3 xformOp:translate = {_v(b.center)}",
        f"    float3 xformOp:scale = {_v(b.size)}",
        '    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]',
        "}",
    ]
    return [indent + line for line in lines]


def _cylinder(c: Cylinder, indent: str) -> list[str]:
    r, h = c.radius, c.height
    lines = [
        f'def Cylinder "{c.name}" (',
        f"    prepend apiSchemas = [{_schemas(c.mass_kg > 0)}]",
        ")",
        "{",
        '    uniform token axis = "Z"',
        f"    double radius = {_f(r)}",
        f"    double height = {_f(h)}",
        f"    float3[] extent = [{_v((-r, -r, -h / 2))}, {_v((r, r, h / 2))}]",
        f"    color3f[] primvars:displayColor = [{_v(c.color)}]",
    ]
    if c.mass_kg > 0:
        lines += [line[4:] for line in _dynamic_body(c.mass_kg)]
    lines += [
        f"    double3 xformOp:translate = {_v(c.center)}",
        '    uniform token[] xformOpOrder = ["xformOp:translate"]',
        "}",
    ]
    return [indent + line for line in lines]


def _shape(s: Box | Cylinder, indent: str) -> list[str]:
    return _box(s, indent) if isinstance(s, Box) else _cylinder(s, indent)


def _scope(name: str, shapes: list[Box | Cylinder]) -> list[str]:
    out = [f'    def Xform "{name}"', "    {"]
    for i, s in enumerate(shapes):
        if i:
            out.append("")
        out += _shape(s, "        ")
    return out + ["    }"]


def build() -> str:
    lines = [
        "#usda 1.0",
        "(",
        '    """Test arena for mapping, navigation and manipulation (plan Phase 6).',
        "",
        "    GENERATED by tools/build_test_arena.py; edit that script, not this file.",
        f"    Interior {_f(X_MAX - X_MIN)} x {_f(Y_MAX - Y_MIN)} m, {_f(WALL_HEIGHT)} m walls, an "
        f"inner wall at x = {_f(INNER_WALL_X)} m",
        f"    with a {_f(DOORWAY_Y[1] - DOORWAY_Y[0])} m doorway, four obstacles, and a "
        f"{_f(TABLE_HEIGHT)} m table carrying three graspable",
        "    primitives. No physics scene here: isaac/sim_app.py authors it from",
        "    config/isaac/physics.yaml and binds the ground material to /World/Ground.",
        "    Z up, metres, kilograms.",
        '    """',
        '    defaultPrim = "World"',
        "    kilogramsPerUnit = 1",
        "    metersPerUnit = 1",
        '    upAxis = "Z"',
        ")",
        "",
        'def Xform "World"',
        "{",
        "    # 100 m x 100 m slab whose top face is z = 0 (as worlds/empty.usda).",
        '    def Cube "Ground" (',
        '        prepend apiSchemas = ["PhysicsCollisionAPI"]',
        "    )",
        "    {",
        "        double size = 1",
        "        float3[] extent = [(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)]",
        "        color3f[] primvars:displayColor = [(0.45, 0.45, 0.45)]",
        "        double3 xformOp:translate = (0, 0, -0.5)",
        "        float3 xformOp:scale = (100, 100, 1)",
        '        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]',
        "    }",
        "",
        '    def Scope "PhysicsMaterials"',
        "    {",
        "        # Graspable objects; the ground material is authored by sim_app.py.",
        '        def Material "object" (',
        '            prepend apiSchemas = ["PhysicsMaterialAPI"]',
        "        )",
        "        {",
        "            float physics:staticFriction = 1",
        "            float physics:dynamicFriction = 0.8",
        "            float physics:restitution = 0",
        "        }",
        "    }",
        "",
        *_scope("Walls", walls()),
        "",
        *_scope("Obstacles", obstacles()),
        "",
        *_scope("Table", table()),
        "",
        *_scope("Objects", objects()),
        "",
        '    def DistantLight "Sun"',
        "    {",
        "        float inputs:angle = 1",
        "        float inputs:intensity = 3000",
        "        float3 xformOp:rotateXYZ = (45, 0, 30)",
        '        uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]',
        "    }",
        "",
        '    def DomeLight "Sky"',
        "    {",
        "        float inputs:intensity = 500",
        "    }",
        "}",
    ]
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--out", type=Path, default=OUTPUT)
    p.add_argument("--check", action="store_true", help="exit 1 if --out is not up to date")
    args = p.parse_args(argv)
    text = build()
    if args.check:
        current = args.out.read_text() if args.out.is_file() else ""
        if current != text:
            print(f"{args.out} is stale: run tools/build_test_arena.py", file=sys.stderr)
            return 1
        return 0
    args.out.write_text(text)
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
