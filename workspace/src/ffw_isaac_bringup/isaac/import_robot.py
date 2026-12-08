"""Imports the SG2 import URDF into USD and applies the fixes PhysX needs (architecture 7.1.1).

Run by `ros2 run ffw_isaac_bringup import_robot` (ffw_isaac_bringup/robot_usd.py), which renders
the URDF, owns the cache and writes manifest.json; this script only needs Isaac:

    $ISAACSIM_PATH/python.sh import_robot.py --urdf <file.urdf> --out <entry dir> [--force]

Output in --out: import/ (importer output, never edited), ffw_sg2.usd (a text layer that
references import/, selects its "physx" physics variant and holds every fix as an override, so a
diff of that one file shows all we changed), the URDF, and import_report.json (written only on
success).

Fixes, each checked after authoring:
  1. PhysxMimicJointAPI (rotX) on gripper_{l,r}_joint{2,3,4}, gearing = -multiplier. The importer
     authors NewtonMimicAPI only (left in place; PhysX ignores it).
  2. Base collider: if base_link's collider comes within physics.yaml min_clearance_m of the
     ground, or touches it in the drop test, its collision-only instance is deactivated and a box
     over the same footprint with its floor at min_clearance_m replaces it.
  3. Wheel colliders: with physics.yaml wheel_collider.shape "sphere", each wheel's collision
     cylinder is deactivated and a sphere of the same radius on the axle replaces it, so the
     tread meets flat ground at one point instead of along a 5 cm line that scrubs when the base
     turns in place. Then the wheel friction material on the three wheel colliders.
  4. PhysxArticulationAPI on base_link (the importer authors none since 3.10): solver iterations,
     self-collision, sleep threshold.
  5. isaac:sourceUrdf on this layer's customLayerData -> the URDF next to the USD. The Controller
     Manager reads that key from the *stage's* root layer only, so it takes effect when this file
     is opened as the stage; the sim app (Phase 4) passes urdfPath explicitly instead.
Then the drop test: robot on a ground plane, held by drive_gains.yaml, simulated for
ground_check.settle_s; it must stand on three wheels, keep base_link off the ground, and move the
gripper followers with their leader.

Exploration notes (URDF Importer 3.11.12, verified on Isaac Sim 6.2.0):
  - Module: `isaacsim.asset.importer.urdf` from the extension's pip_prebundle (the plan expected
    the isaacsim-asset wheel; only the asset transformer moved there). Enable the extension first.
  - Output: <usd_path>/<urdf file stem>/<stem>.usda plus payloads/ (base, geometries, instances,
    materials, robot, Physics/{physics,physx,mujoco}.usda). An existing output folder gets a
    numbered sibling rather than being overwritten, so --out/import must start empty.
  - Prims: defaultPrim = URDF <robot name> (ffw_sg2_follower); links nested by kinematic tree under
    Geometry/ (base_link/arm_base_link/arm_l_link1/...), joints flat under Physics/. Every URDF
    joint and link name is kept; with merge_fixed_joints=False the sensor and end-effector links
    stay rigid bodies on fixed joints.
  - Articulation root: base_link (PhysicsArticulationRootAPI + NewtonArticulationRootAPI,
    newton:selfCollisionEnabled = 0); no PhysxArticulationAPI.
  - Drives: every movable joint, mimic followers included, gets PhysicsDriveAPI with stiffness 0,
    damping 0, maxForce from the URDF effort; limits in degrees for revolute joints.
  - Mimic: NewtonMimicAPI only (newton:mimicJoint, mimicCoef0 = offset, mimicCoef1 = multiplier).
  - Collisions: URDF meshes become instanced convex hulls (physics:approximation = convexHull),
    URDF boxes and cylinders become Cube/Cylinder prims; all purpose "guide". base_link's hull is
    the whole base assembly, so its floor is the mesh's lowest vertex (~5 mm up).
  - isaac:sourceUrdf: not written by the importer.
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
import time
import traceback
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

GROUND_PATH = "/World/Ground"
ROBOT_PATH = "/World/Robot"
MIMIC_TEST_TARGET_RAD = 0.5  # gripper leader target in the drop test (limits 0..1.1 rad)
MIMIC_TOLERANCE_RAD = 0.05
BASE_HEIGHT_TOLERANCE_M = 0.01  # settled base_link z vs 0: wheels neither sink nor bounce


def parse_args(argv: list[str] | None) -> argparse.Namespace:
    config = HERE.parent / "config" / "isaac"
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--urdf", required=True, help="import URDF (description.for_import())")
    p.add_argument("--out", required=True, help="cache entry directory to write into")
    p.add_argument("--physics", default=str(config / "physics.yaml"))
    p.add_argument("--gains", default=str(config / "drive_gains.yaml"))
    p.add_argument("--force", action="store_true", help="replace an existing import in --out")
    return p.parse_args(argv)


def prepare_out(out: Path, force: bool) -> None:
    from ffw_isaac_bringup import usd_cache

    stale = [out / usd_cache.IMPORT_DIR, out / usd_cache.USD_NAME, out / usd_cache.REPORT_NAME]
    if any(p.exists() for p in stale) and not force:
        raise SystemExit(f"{out} already holds an import; pass --force to replace it")
    for p in stale:
        if p.is_dir():
            shutil.rmtree(p)
        elif p.exists():
            p.unlink()
    out.mkdir(parents=True, exist_ok=True)


class Robot:
    """Joint and link prims of one SG2 on a composed stage."""

    def __init__(self, root) -> None:
        import isaac_api as api
        from pxr import Usd, UsdPhysics

        self.root = root
        geometry = root.GetChild(api.GEOMETRY_SCOPE)
        physics = root.GetChild(api.PHYSICS_SCOPE)
        if not geometry or not physics:
            raise RuntimeError(f"{root.GetPath()}: no {api.GEOMETRY_SCOPE}/{api.PHYSICS_SCOPE}")
        self.links = {}  # rigid bodies
        self.frames = {}  # every prim under Geometry by name, for frames that carry no mass
        for p in Usd.PrimRange(geometry):
            self.frames.setdefault(p.GetName(), p)
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                if p.GetName() in self.links:
                    raise RuntimeError(f"two rigid bodies named {p.GetName()}")
                self.links[p.GetName()] = p
        self.joints = {p.GetName(): p for p in physics.GetChildren() if p.IsA(UsdPhysics.Joint)}

    def colliders(self, link):
        """Collision prims owned by `link`'s body (not by bodies nested under it)."""
        from pxr import Usd, UsdPhysics

        out = []
        it = iter(Usd.PrimRange(link, Usd.TraverseInstanceProxies()))
        for p in it:
            if p != link and p.HasAPI(UsdPhysics.RigidBodyAPI):
                it.PruneChildren()
                continue
            if p.HasAPI(UsdPhysics.CollisionAPI):
                out.append(p)
        return out


def check_names(robot: Robot) -> dict:
    from ffw_isaac_bringup import robot_spec as spec

    # URDF links without <inertial> (imu_link, zed_camera_link, ...) import as plain Xforms, not
    # rigid bodies; sensors only need the frame, so either counts.
    missing_joints = sorted(set(spec.ALL_MOVABLE_JOINTS) - set(robot.joints))
    missing_links = sorted(set(spec.REQUIRED_LINKS) - set(robot.frames))
    if missing_joints or missing_links:
        raise RuntimeError(f"import lost joints {missing_joints} or links {missing_links}")
    return {
        "joints": len(robot.joints),
        "rigid_bodies": len(robot.links),
        "frames": {name: str(robot.frames[name].GetPath()) for name in spec.REQUIRED_LINKS},
    }


def import_urdf(urdf: Path, dest: Path) -> Path:
    import isaac_api as api
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    config = URDFImporterConfig(
        urdf_path=str(urdf),
        usd_path=str(dest),
        merge_fixed_joints=False,  # sensor and end-effector frames must stay prims
        fix_base=False,  # mobile base
        collision_from_visuals=False,  # the URDF has collision geometry
        allow_self_collision=False,
        robot_type=api.ROBOT_TYPE,
    )
    out = Path(URDFImporter(config).import_urdf())
    expected = dest / urdf.stem / f"{urdf.stem}.usda"
    if out != expected:
        raise RuntimeError(f"importer wrote {out}, expected {expected} (was --out/import empty?)")
    return out


def author_wrapper(path: Path, imported: Path):
    """ffw_sg2.usd: references the import, selects PhysX, and is the edit target for every fix."""
    import isaac_api as api
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics

    root_name = Sdf.Layer.FindOrOpen(str(imported)).defaultPrim
    layer = Sdf.Layer.CreateNew(str(path), args={"format": "usda"})
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = stage.DefinePrim(f"/{root_name}", "Xform")
    root.GetReferences().AddReference("./" + imported.relative_to(path.parent).as_posix())
    variants = root.GetVariantSets().GetVariantSet(api.PHYSICS_VARIANT_SET)
    if api.PHYSICS_VARIANT not in variants.GetVariantNames():
        raise RuntimeError(f"import has no '{api.PHYSICS_VARIANT}' physics variant")
    variants.SetVariantSelection(api.PHYSICS_VARIANT)
    stage.SetDefaultPrim(root)
    return stage


def fix_mimic(robot: Robot, cfg: dict) -> list[dict]:
    from pxr import PhysxSchema, UsdPhysics

    from ffw_isaac_bringup import robot_spec as spec

    done = []
    for m in spec.MIMIC_JOINTS:
        follower, leader = robot.joints[m.follower], robot.joints[m.leader]
        for p in (follower, leader):
            axis = UsdPhysics.RevoluteJoint(p).GetAxisAttr().Get()
            if axis != "X":
                raise RuntimeError(f"{p.GetName()}: axis {axis}, rotX mimic assumes X")
        gearing = cfg["gearing_sign"] * m.multiplier
        api = PhysxSchema.PhysxMimicJointAPI.Apply(follower, "rotX")
        api.CreateReferenceJointRel().SetTargets([leader.GetPath()])
        api.CreateReferenceJointAxisAttr("rotX")
        api.CreateGearingAttr(gearing)
        api.CreateOffsetAttr(0.0)
        api.CreateNaturalFrequencyAttr(cfg["natural_frequency"])
        api.CreateDampingRatioAttr(cfg["damping_ratio"])

        instances = [s for s in follower.GetAppliedSchemas() if s.startswith("PhysxMimicJointAPI")]
        targets = api.GetReferenceJointRel().GetTargets()
        if instances != ["PhysxMimicJointAPI:rotX"] or targets != [leader.GetPath()]:
            raise RuntimeError(f"{m.follower}: mimic schemas {instances}, references {targets}")
        done.append({"follower": m.follower, "leader": m.leader, "gearing": gearing})
    return done


def wheel_links(urdf: str) -> list[str]:
    from ffw_isaac_bringup import robot_spec as spec

    root = ET.fromstring(urdf)
    return [root.find(f"joint[@name='{j}']/child").get("link") for j in spec.WHEEL_JOINTS]


def fix_wheel_collider(robot: Robot, links: list[str], cfg: dict) -> dict:
    """Swap each wheel's collision cylinder for a sphere of the same radius (see physics.yaml)."""
    from pxr import Gf, UsdGeom, UsdPhysics

    shape = cfg["shape"]
    if shape == "cylinder":
        return {"shape": shape, "replaced": []}
    if shape != "sphere":
        raise RuntimeError(f"wheel_collider.shape {shape!r}: expected 'cylinder' or 'sphere'")
    replaced = []
    for name in links:
        link = robot.links[name]
        colliders = robot.colliders(link)
        if len(colliders) != 1 or not colliders[0].IsA(UsdGeom.Cylinder):
            raise RuntimeError(f"{name}: expected one collision cylinder, got {colliders}")
        cylinder = colliders[0]
        if cylinder.IsInstanceProxy():
            raise RuntimeError(f"{cylinder.GetPath()} is an instance proxy and cannot be replaced")
        # The sphere sits at the link origin, so the cylinder must be centred on the axle there.
        offset = UsdGeom.Xformable(cylinder).GetLocalTransformation().ExtractTranslation()
        if not Gf.IsClose(offset, Gf.Vec3d(0.0), 1e-9):
            raise RuntimeError(f"{cylinder.GetPath()} is offset {offset} from the wheel axle")
        radius = UsdGeom.Cylinder(cylinder).GetRadiusAttr().Get()
        cylinder.SetActive(False)
        sphere = UsdGeom.Sphere.Define(
            robot.root.GetStage(), link.GetPath().AppendChild("aiw_wheel_collider")
        )
        sphere.CreateRadiusAttr(radius)
        sphere.CreateExtentAttr([Gf.Vec3f(-radius), Gf.Vec3f(radius)])
        sphere.CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(sphere.GetPrim())
        if robot.colliders(link) != [sphere.GetPrim()]:
            raise RuntimeError(f"{name}: colliders after replacement {robot.colliders(link)}")
        replaced.append(
            {
                "disabled": str(cylinder.GetPath()),
                "sphere": str(sphere.GetPath()),
                "radius_m": radius,
            }
        )
    return {"shape": shape, "replaced": replaced}


def fix_wheel_material(robot: Robot, links: list[str], cfg: dict) -> dict:
    from pxr import UsdGeom, UsdPhysics, UsdShade

    stage = robot.root.GetStage()
    scope = UsdGeom.Scope.Define(stage, robot.root.GetPath().AppendChild("PhysicsMaterials"))
    path = scope.GetPath().AppendChild("wheel")
    material = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr(cfg["static_friction"])
    api.CreateDynamicFrictionAttr(cfg["dynamic_friction"])
    api.CreateRestitutionAttr(cfg["restitution"])
    bound = []
    for name in links:
        colliders = robot.colliders(robot.links[name])
        if len(colliders) != 1 or colliders[0].IsInstanceProxy():
            raise RuntimeError(f"{name}: expected one editable collider, got {colliders}")
        UsdShade.MaterialBindingAPI.Apply(colliders[0]).Bind(
            material, UsdShade.Tokens.weakerThanDescendants, "physics"
        )
        bound.append(str(colliders[0].GetPath()))
    return {"material": str(path), "colliders": bound, **cfg}


def fix_articulation(robot: Robot, cfg: dict) -> dict:
    from pxr import PhysxSchema, Usd, UsdPhysics

    from ffw_isaac_bringup import robot_spec as spec

    base = robot.links[spec.BASE_LINK]
    roots = [p for p in Usd.PrimRange(robot.root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if roots != [base]:
        raise RuntimeError(
            f"articulation roots {[str(p.GetPath()) for p in roots]}, want base_link"
        )
    api = PhysxSchema.PhysxArticulationAPI.Apply(base)
    api.CreateEnabledSelfCollisionsAttr(cfg["self_collision"])
    api.CreateSolverPositionIterationCountAttr(cfg["solver_position_iterations"])
    api.CreateSolverVelocityIterationCountAttr(cfg["solver_velocity_iterations"])
    # physxArticulation:sleepThreshold, verified on Isaac Sim 6.2.0 (PhysxSchema).
    api.CreateSleepThresholdAttr(cfg["sleep_threshold"])
    newton = base.GetAttribute("newton:selfCollisionEnabled")
    if newton:
        newton.Set(cfg["self_collision"])
    return {"root": str(base.GetPath()), **cfg}


def fix_source_urdf(stage, urdf: Path) -> dict:
    import isaac_api as api

    layer = stage.GetRootLayer()
    data = dict(layer.customLayerData)
    data[api.SOURCE_URDF_KEY] = str(urdf)
    layer.customLayerData = data
    return {api.SOURCE_URDF_KEY: str(urdf)}


def base_collider_bounds(robot: Robot):
    """base_link's colliders and their bounds in the robot frame (base at origin, zero pose)."""
    from pxr import Gf, Usd, UsdGeom

    from ffw_isaac_bringup import robot_spec as spec

    base = robot.links[spec.BASE_LINK]
    if not Gf.IsClose(
        UsdGeom.Xformable(base).ComputeLocalToWorldTransform(0.0), Gf.Matrix4d(1.0), 1e-9
    ):
        raise RuntimeError(
            "base_link is not at the robot origin; bounds would be in the wrong frame"
        )
    colliders = robot.colliders(base)
    purposes = [
        UsdGeom.Tokens.default_,
        UsdGeom.Tokens.render,
        UsdGeom.Tokens.proxy,
        UsdGeom.Tokens.guide,
    ]
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), purposes, useExtentsHint=False)
    bounds = Gf.Range3d()
    for c in colliders:
        bounds.UnionWith(cache.ComputeWorldBound(c).ComputeAlignedRange())
    return colliders, bounds


def replace_base_collider(robot: Robot, colliders, bounds, clearance: float) -> dict:
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from ffw_isaac_bringup import robot_spec as spec

    base = robot.links[spec.BASE_LINK]
    disabled = []
    for c in colliders:
        target = c
        while target.IsInstanceProxy():  # proxies are read-only; the instance root is not
            target = target.GetParent()
        for p in Usd.PrimRange(target, Usd.TraverseInstanceProxies()):
            if (
                p.IsA(UsdGeom.Gprim)
                and UsdGeom.Imageable(p).ComputePurpose() != UsdGeom.Tokens.guide
            ):
                raise RuntimeError(f"{target.GetPath()} also holds visual geometry {p.GetPath()}")
        target.SetActive(False)
        disabled.append(str(target.GetPath()))

    lo, hi = bounds.GetMin(), bounds.GetMax()
    if hi[2] <= clearance + 0.01:
        raise RuntimeError(f"base collider top {hi[2]:.3f} m is below the clearance {clearance} m")
    box = UsdGeom.Cube.Define(
        robot.root.GetStage(), base.GetPath().AppendChild("aiw_base_collider")
    )
    box.CreateSizeAttr(1.0)
    box.CreatePurposeAttr(UsdGeom.Tokens.guide)
    size = Gf.Vec3d(hi[0] - lo[0], hi[1] - lo[1], hi[2] - clearance)
    center = Gf.Vec3d((hi[0] + lo[0]) / 2, (hi[1] + lo[1]) / 2, (hi[2] + clearance) / 2)
    box.AddTranslateOp().Set(center)
    box.AddScaleOp().Set(size)
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    return {
        "disabled": disabled,
        "box": str(box.GetPath()),
        "box_min_m": [round(lo[0], 4), round(lo[1], 4), clearance],
        "box_max_m": [round(hi[0], 4), round(hi[1], 4), round(hi[2], 4)],
    }


def ground_check(usd: Path, wheels: list[str], joint_gains: dict, cfg: dict) -> dict:
    """Simulate the robot on a ground plane in a throwaway stage; return what touched and where.

    The drives hold the pose with drive_gains.yaml (the gains the sim will use), and each gripper
    leader is sent to MIMIC_TEST_TARGET_RAD so the followers' coupling and sign are exercised.
    """
    import omni.physics.tensors as tensors
    import omni.physx
    import omni.usd
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdPhysics

    from ffw_isaac_bringup import robot_spec as spec

    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr(9.81)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(cfg["physics_hz"])
    ground = UsdGeom.Cube.Define(stage, GROUND_PATH)
    ground.CreateSizeAttr(1.0)
    ground.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.5))
    ground.AddScaleOp().Set(Gf.Vec3d(20.0, 20.0, 1.0))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

    prim = stage.DefinePrim(ROBOT_PATH, "Xform")
    prim.GetReferences().AddReference(str(usd))
    robot = Robot(prim)
    leaders = {m.leader for m in spec.MIMIC_JOINTS}
    for name, g in joint_gains.items():
        values = g.usd()
        if values is None:
            continue
        drive = UsdPhysics.DriveAPI.Get(robot.joints[name], "linear" if g.linear else "angular")
        drive.GetStiffnessAttr().Set(values.stiffness)
        drive.GetDampingAttr().Set(values.damping)
        if values.max_force is not None:
            drive.GetMaxForceAttr().Set(values.max_force)
        if name in leaders:
            drive.GetTargetPositionAttr().Set(math.degrees(MIMIC_TEST_TARGET_RAD))
    base = robot.links[spec.BASE_LINK]
    for link in (base, *(robot.links[w] for w in wheels)):
        PhysxSchema.PhysxContactReportAPI.Apply(link).CreateThresholdAttr(0.0)

    physx = omni.physx.get_physx_interface()
    sim = omni.physx.get_physx_simulation_interface()
    physx.start_simulation()
    dt = 1.0 / cfg["physics_hz"]
    steps = round(cfg["settle_s"] * cfg["physics_hz"])
    closest: dict[tuple[str, str], float] = {}  # (body, collider) -> min separation, last quarter
    for i in range(steps):
        physx.update_simulation(dt, i * dt)
        headers, data = sim.get_contact_report()[:2]
        if i < steps * 3 // 4:
            continue
        for h in headers:
            colliders = (
                str(PhysicsSchemaTools.intToSdfPath(h.collider0)),
                str(PhysicsSchemaTools.intToSdfPath(h.collider1)),
            )
            if GROUND_PATH not in colliders:
                continue
            k = 1 if colliders[0] == GROUND_PATH else 0
            body = str(PhysicsSchemaTools.intToSdfPath(h.actor1 if k else h.actor0))
            seps = [data[h.contact_data_offset + j].separation for j in range(h.num_contact_data)]
            if seps:
                key = (body.rsplit("/", 1)[-1], colliders[k].removeprefix(ROBOT_PATH))
                closest[key] = min(closest.get(key, math.inf), min(seps))

    view = tensors.create_simulation_view("numpy", ctx.get_stage_id())
    art = view.create_articulation_view(str(base.GetPath()))
    root_z = float(art.get_root_transforms()[0][2])
    dofs = dict(
        zip(art.shared_metatype.dof_names, art.get_dof_positions()[0].tolist(), strict=True)
    )
    physx.reset_simulation()

    touching = {k: v for k, v in closest.items() if v < cfg["contact_separation_m"]}
    mimic = {
        m.follower: round(dofs[m.follower] - m.multiplier * dofs[m.leader], 4)
        for m in spec.MIMIC_JOINTS
    }
    return {
        "base_contacts": sorted(c for (b, c) in touching if b == spec.BASE_LINK),
        "wheels_touching": sorted({b for (b, _c) in touching if b in wheels}),
        "closest_separation_m": {f"{b}:{c}": round(v, 5) for (b, c), v in sorted(closest.items())},
        "base_z_m": round(root_z, 5),
        "gripper_leaders_rad": {j: round(dofs[j], 4) for j in sorted(leaders)},
        "mimic_error_rad": mimic,
    }


def check_ground_result(result: dict, wheels: list[str]) -> list[str]:
    problems = []
    if result["base_contacts"]:
        problems.append(f"base_link touches the ground: {result['base_contacts']}")
    if result["wheels_touching"] != sorted(wheels):
        problems.append(
            f"wheels on the ground {result['wheels_touching']}, expected {sorted(wheels)}"
        )
    if abs(result["base_z_m"]) > BASE_HEIGHT_TOLERANCE_M:
        problems.append(f"base_link settled at z = {result['base_z_m']} m, expected ~0")
    for joint, q in result["gripper_leaders_rad"].items():
        if abs(q - MIMIC_TEST_TARGET_RAD) > MIMIC_TOLERANCE_RAD:
            problems.append(f"{joint} at {q} rad, target {MIMIC_TEST_TARGET_RAD}")
    for joint, err in result["mimic_error_rad"].items():
        if abs(err) > MIMIC_TOLERANCE_RAD:
            problems.append(f"{joint} off its leader by {err} rad")
    return problems


def run(args: argparse.Namespace, out: Path) -> dict:
    import isaac_api as api
    import yaml

    from ffw_isaac_bringup import gains, usd_cache

    api.enable_extensions(api.IMPORT_EXTENSIONS)
    api.check_robot_type(api.ROBOT_TYPE)
    with open(args.physics) as f:
        physics = yaml.safe_load(f)["asset"]
    joint_gains = gains.resolve(gains.load(args.gains))

    urdf = out / usd_cache.URDF_NAME
    if Path(args.urdf).resolve() != urdf:
        shutil.copyfile(args.urdf, urdf)
    wheels = wheel_links(urdf.read_text())

    t0 = time.monotonic()
    imported = import_urdf(urdf, out / usd_cache.IMPORT_DIR)
    t_import = time.monotonic() - t0
    usd = out / usd_cache.USD_NAME
    stage = author_wrapper(usd, imported)
    robot = Robot(stage.GetDefaultPrim())
    report: dict = {
        "importer": api.extension_version(api.EXT_URDF_IMPORTER),
        "imported": imported.relative_to(out).as_posix(),
        "import_s": round(t_import, 1),
        "prims": check_names(robot),
        "fixes": {},
    }
    fixes = report["fixes"]
    fixes["mimic"] = fix_mimic(robot, physics["mimic"])
    fixes["wheel_collider"] = fix_wheel_collider(robot, wheels, physics["wheel_collider"])
    fixes["wheel_material"] = fix_wheel_material(robot, wheels, physics["wheel_material"])
    fixes["articulation"] = fix_articulation(robot, physics["articulation"])
    fixes["source_urdf"] = fix_source_urdf(stage, urdf)
    stage.GetRootLayer().Save()

    clearance = physics["base_collider"]["min_clearance_m"]
    colliders, bounds = base_collider_bounds(robot)
    floor = bounds.GetMin()[2]
    before = ground_check(usd, wheels, joint_gains, physics["ground_check"])
    fixes["base_collider"] = {
        "colliders": [str(c.GetPath()) for c in colliders],
        "floor_m": round(floor, 4),
        "min_clearance_m": clearance,
        "drop_test_before": before,
        "replaced": None,
    }
    if floor < clearance or before["base_contacts"]:
        fixes["base_collider"]["replaced"] = replace_base_collider(
            robot, colliders, bounds, clearance
        )
        stage.GetRootLayer().Save()
    print(
        f"[import_robot] base collider floor {floor:.4f} m; replaced: "
        f"{fixes['base_collider']['replaced'] is not None}",
        flush=True,
    )

    after = ground_check(usd, wheels, joint_gains, physics["ground_check"])
    report["drop_test"] = after
    problems = check_ground_result(after, wheels)
    if problems:
        raise RuntimeError(
            "drop test failed:\n  " + "\n  ".join(problems) + f"\n{json.dumps(after, indent=2)}"
        )
    return report


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    out = Path(args.out).resolve()
    prepare_out(out, args.force)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    ok = False
    try:
        from ffw_isaac_bringup import usd_cache

        report = run(args, out)
        (out / usd_cache.REPORT_NAME).write_text(
            json.dumps(report, indent=2, sort_keys=True) + "\n"
        )
        print(f"[import_robot] IMPORT OK {out}", flush=True)
        ok = True
    except Exception:
        traceback.print_exc()
        print("[import_robot] IMPORT FAILED", flush=True)
    finally:
        # close() may end the process itself; robot_usd.py trusts import_report.json, not the code.
        app.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
