"""Isaac Sim 6.2.0 names this package depends on, in one place.

Extension ids, importer settings and USD schema tokens move between Isaac releases; everything
under isaac/ takes them from here so a release bump is a one-file review. Each name was read from
the installed 6.2.0 (6.2.0-rc.14, the official 6.2.0 download), as noted per entry. Phase 4 adds
the ROS 2 bridge and Controller Manager names, and node_types.py the OmniGraph node ids.

Runs only under $ISAACSIM_PATH/python.sh, after SimulationApp has started.
"""

from __future__ import annotations

# URDF Importer 3.11.12. verified on Isaac Sim 6.2.0: the Python module comes from the
# extension's pip_prebundle (`isaacsim.asset.importer.urdf`, exporting URDFImporter and
# URDFImporterConfig), not a separate wheel; the extension must be enabled before import.
EXT_URDF_IMPORTER = "isaacsim.asset.importer.urdf"
# Enabled by Isaac's own standalone_examples/api/isaacsim.asset.importer.urdf/urdf_import.py
# before importing. verified on Isaac Sim 6.2.0.
EXT_ROBOT_SCHEMA = "isaacsim.robot.schema"
EXT_SCENE_OPTIMIZER = "omni.scene.optimizer.core"
IMPORT_EXTENSIONS = (EXT_SCENE_OPTIMIZER, EXT_ROBOT_SCHEMA, EXT_URDF_IMPORTER)

# Robot-schema token for the SG2. Must be one of
# usd.schema.isaac.robot_schema.get_allowed_tokens(Attributes.ROBOT_TYPE); checked at import.
ROBOT_TYPE = "Mobile Manipulators"

# The importer's output carries physics in a variant set with no default selection, so a stage
# that references it without selecting "physx" simulates nothing. verified on Isaac Sim 6.2.0
# (variants: mujoco, none, physics, physx; "physx" sublayers "physics" and adds PhysxJointAPI).
PHYSICS_VARIANT_SET = "Physics"
PHYSICS_VARIANT = "physx"

# Importer output layout. verified on Isaac Sim 6.2.0: <usd_path>/<urdf stem>/<urdf stem>.usda,
# defaultPrim named after the URDF <robot name>; link prims nested by kinematic tree under
# <root>/Geometry, joint prims flat under <root>/Physics; colliders on meshes are instanced
# (instance proxies), primitives (box, cylinder) are not.
GEOMETRY_SCOPE = "Geometry"
PHYSICS_SCOPE = "Physics"

# Read by isaacsim.ros2.control's Ros2ControlManager.setup() from the *stage's* root layer
# customLayerData when no urdfPath is given, as a sensor/hardware overlay only (the kinematic URDF
# is synthesised from USD). The importer does not write it. verified on Isaac Sim 6.2.0
# (isaacsim/ros2/control/ros2_control_manager.py).
SOURCE_URDF_KEY = "isaac:sourceUrdf"

# ROS 2 extensions the sim app needs, in enable order. verified on Isaac Sim 6.2.0:
# isaacsim.ros2.core 1.11.2 (rcl context; keeps a sourced system Jazzy), isaacsim.ros2.bridge
# 5.1.4 (ROS2PublishClock), isaacsim.ros2.nodes 1.22.9 (registers the ROS2ControlManager node),
# isaacsim.ros2.control 0.1.6 (in-process controller_manager + IsaacSimSystem hardware plugin).
EXT_ROS2_CORE = "isaacsim.ros2.core"
EXT_ROS2_BRIDGE = "isaacsim.ros2.bridge"
EXT_ROS2_NODES = "isaacsim.ros2.nodes"
EXT_ROS2_CONTROL = "isaacsim.ros2.control"
SIM_EXTENSIONS = (EXT_ROS2_CORE, EXT_ROS2_BRIDGE, EXT_ROS2_NODES, EXT_ROS2_CONTROL)

# Sensor extensions (Phase 6), enabled after SIM_EXTENSIONS. verified on Isaac Sim 6.2.0:
# isaacsim.sensors.rtx 15.17.5 (RTX lidar model, OmniLidar schema), isaacsim.sensors.experimental.rtx
# 2.0.1 (the `Lidar` authoring class), isaacsim.sensors.experimental.physics 4.0.0 (`IMU`),
# isaacsim.sensors.physics.nodes 1.6.2 (IsaacReadIMU node). The LaserScan writer the lidar helper
# attaches is registered by isaacsim.ros2.nodes.
EXT_SENSORS_RTX = "isaacsim.sensors.rtx"
EXT_SENSORS_RTX_AUTHORING = "isaacsim.sensors.experimental.rtx"
EXT_SENSORS_PHYSICS_AUTHORING = "isaacsim.sensors.experimental.physics"
EXT_SENSORS_PHYSICS_NODES = "isaacsim.sensors.physics.nodes"
SENSOR_EXTENSIONS = (
    EXT_SENSORS_RTX,
    EXT_SENSORS_RTX_AUTHORING,
    EXT_SENSORS_PHYSICS_AUTHORING,
    EXT_SENSORS_PHYSICS_NODES,
)

# 6.2 known issue: camera gizmos can block RTX sensor rendering; the release notes' workaround.
CAMERA_GIZMO_SETTING = "--/persistent/app/viewport/Viewport0/scene/cameras/visible=false"


def enable_extensions(ext_ids: tuple[str, ...]) -> None:
    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    for ext_id in ext_ids:
        if not manager.set_extension_enabled_immediate(ext_id, True):
            raise RuntimeError(f"could not enable Isaac extension {ext_id}")


def extension_version(ext_id: str) -> str:
    """e.g. 'isaacsim.asset.importer.urdf-3.11.12' -> '3.11.12'."""
    import omni.kit.app

    full = omni.kit.app.get_app().get_extension_manager().get_enabled_extension_id(ext_id)
    if not full:
        raise RuntimeError(f"Isaac extension {ext_id} is not enabled")
    return full.rsplit("-", 1)[-1]


def load_ros2_control_backend() -> None:
    """Load isaacsim.ros2.control's C++ backend now rather than on the first Play.

    Loading it is what prepends Isaac's bundled prefixes to AMENT_PREFIX_PATH (below), so it must
    happen before prefer_sourced_ros(). `bindings._isaacsim_ros2_control.is_ready()` loads it, as
    Isaac's ros2_control_smoke_test.py relies on. verified on Isaac Sim 6.2.0.
    """
    from isaacsim.ros2.control.bindings import _isaacsim_ros2_control as backend

    if not backend.is_ready():
        raise RuntimeError(
            "isaacsim.ros2.control backend did not load: is system Jazzy sourced (ROS_DISTRO)?"
        )


# Prefixes isaacsim.ros2.control prepends (with setenv, at backend load) to AMENT_PREFIX_PATH
# and LD_LIBRARY_PATH. verified on Isaac Sim 6.2.0 (0.1.6): <ext>/jazzy for its IsaacSimSystem
# plugin and isaacsim.ros2.core's <ext>/jazzy, which also registers its own builds of
# joint_state_broadcaster, joint_trajectory_controller and the URDF parser plugins.
BUNDLED_ROS_EXTENSIONS = (EXT_ROS2_CONTROL, EXT_ROS2_CORE)


def prefer_sourced_ros() -> list[str]:
    """Move Isaac's bundled ROS prefixes behind the sourced ones; return the moved entries.

    With Isaac's order, pluginlib loads the bundled joint_state_broadcaster and JTC next to the
    system controller_manager, and the bundled sdformat URDF plugin, whose libtinyxml2.so.9 is
    not on the loader path (glibc reads LD_LIBRARY_PATH once, at start), so the manager fails to
    parse the URDF. Behind the sourced prefixes, Isaac's prefix still provides what only it has
    (the IsaacSimSystem plugin) and every controller is the system or overlay build that mock
    tests and the real robot run. Measured on Isaac Sim 6.2.0 (plan Phase 4 spike).
    """
    import ctypes

    libc = ctypes.CDLL(None)
    libc.getenv.restype = ctypes.c_char_p
    libc.setenv.argtypes = (ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int)
    moved: list[str] = []
    for key in ("AMENT_PREFIX_PATH", "LD_LIBRARY_PATH"):
        raw = libc.getenv(key.encode())
        entries = (raw or b"").decode().split(":")
        bundled = [e for e in entries if any(f"/{x}/" in e + "/" for x in BUNDLED_ROS_EXTENSIONS)]
        if not bundled:
            continue
        value = ":".join([e for e in entries if e not in bundled] + bundled)
        if libc.setenv(key.encode(), value.encode(), 1) != 0:
            raise RuntimeError(f"setenv {key} failed")
        import os

        os.environ[key] = value
        moved += bundled
    return moved


URL_SCHEMES = ("http://", "https://", "omniverse://")


def open_world(path: str):
    """Open a world USD as the stage. isaacsim.core.experimental.utils.stage.open_stage returns
    (ok, stage). verified on Isaac Sim 6.2.0.

    A URL (an asset-server environment, worlds/README.md) becomes the only sublayer of a new local
    stage instead: opened directly, the remote file is the root layer, and the robot reference
    authored on it composed to an empty prim ("no Geometry/Physics"; measured on Isaac Sim 6.2.0
    with Environments/Grid/default_environment.usd). The sublayer keeps the world's own prim paths
    and its up axis and units are copied, since stage metadata comes from the root layer only.
    """
    import isaacsim.core.experimental.utils.stage as stage_utils

    if path.startswith(URL_SCHEMES):
        from pxr import Sdf, UsdGeom

        layer = Sdf.Layer.FindOrOpen(path)
        if layer is None:
            raise RuntimeError(f"could not open world {path}")
        stage = stage_utils.create_new_stage()
        stage.GetRootLayer().subLayerPaths.append(path)
        root = layer.pseudoRoot
        UsdGeom.SetStageUpAxis(stage, root.GetInfo("upAxis") if root.HasInfo("upAxis") else "Z")
        if root.HasInfo("metersPerUnit"):
            UsdGeom.SetStageMetersPerUnit(stage, root.GetInfo("metersPerUnit"))
        return stage
    ok, stage = stage_utils.open_stage(path)
    if not ok or stage is None:
        raise RuntimeError(f"could not open world {path}")
    return stage


# End time code authored on worlds that have no time range. At 60 codes per second (the stage
# default) 1e9 codes is ~190 days, so the timeline never reaches the end and loops.
END_TIME_CODE = 1.0e9


def ensure_time_code_range() -> tuple[float, float] | None:
    """Make the timeline run ~forever; return the stage's old (start, end) if it changed it.

    With start == end (our text worlds author neither) the timeline loops over one frame, and
    accumulating RTX lidars publish nothing: isaacsim.core.throttling warns "no usable time-code
    range ... prevents time-accumulating sensors ... from producing output"; measured on Isaac
    Sim 6.2.0: /scan_left had a publisher and no messages until a range was authored. A finite
    range loops at its end, so it is extended too (a new stage, used for URL worlds, has
    0..1e6 codes: 4.6 h at 60 codes/s). stage_utils.get/set_stage_time_code verified on 6.2.0.
    """
    import isaacsim.core.experimental.utils.stage as stage_utils

    start, end, _ = stage_utils.get_stage_time_code()
    if end - start >= END_TIME_CODE:
        return None
    stage_utils.set_stage_time_code(start_time_code=start, end_time_code=start + END_TIME_CODE)
    return start, end


def add_reference(stage, usd_path: str, prim_path: str):
    prim = stage.DefinePrim(prim_path, "Xform")
    prim.GetReferences().AddReference(usd_path)
    return prim


def author_physics_scene(stage, path: str, hz: float, gravity_mps2: list[float]) -> None:
    """A UsdPhysics scene with PhysX step rate; SimulationManager picks it up afterwards."""
    from pxr import Gf, PhysxSchema, UsdPhysics

    g = Gf.Vec3f(*gravity_mps2)
    scene = UsdPhysics.Scene.Define(stage, path)
    scene.CreateGravityDirectionAttr(g.GetNormalized() if g.GetLength() > 0 else Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(g.GetLength())
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(int(round(hz)))


def setup_simulation(hz: float, device: str) -> None:
    """SimulationManager.setup_simulation(dt, device), as Isaac's ros2_control examples do.
    verified on Isaac Sim 6.2.0."""
    from isaacsim.core.simulation_manager import SimulationManager

    SimulationManager.setup_simulation(dt=1.0 / hz, device=device)


def bind_physics_material(stage, collider_path: str, material_path: str, cfg: dict) -> None:
    """Rigid-body material on a collider, bound with the physics purpose."""
    from pxr import UsdPhysics, UsdShade

    material = UsdShade.Material.Define(stage, material_path)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr(cfg["static_friction"])
    api.CreateDynamicFrictionAttr(cfg["dynamic_friction"])
    api.CreateRestitutionAttr(cfg["restitution"])
    collider = stage.GetPrimAtPath(collider_path)
    if not collider or not collider.HasAPI(UsdPhysics.CollisionAPI):
        raise RuntimeError(f"world has no collider at {collider_path}")
    UsdShade.MaterialBindingAPI.Apply(collider).Bind(
        material, UsdShade.Tokens.weakerThanDescendants, "physics"
    )


def set_root_pose(prim, x: float, y: float, z: float, yaw_rad: float) -> None:
    import math

    from pxr import Gf, UsdGeom

    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
    xf.AddRotateZOp().Set(math.degrees(yaw_rad))


def set_drive(joint, linear: bool, drive) -> None:
    """Write gains.UsdDrive values (already in USD units) onto the joint's existing DriveAPI."""
    from pxr import UsdPhysics

    token = "linear" if linear else "angular"
    if not joint.HasAPI(UsdPhysics.DriveAPI, token):
        raise RuntimeError(f"{joint.GetPath()} has no {token} DriveAPI")
    api = UsdPhysics.DriveAPI.Get(joint, token)
    api.GetStiffnessAttr().Set(drive.stiffness)
    api.GetDampingAttr().Set(drive.damping)
    if drive.max_force is not None:
        api.GetMaxForceAttr().Set(drive.max_force)
    if drive.max_velocity is not None:
        from pxr import PhysxSchema

        PhysxSchema.PhysxJointAPI.Apply(joint).CreateMaxJointVelocityAttr(drive.max_velocity)


def set_joint_position(joint, linear: bool, value: float) -> None:
    """Initial joint position (rad or m) as PhysX joint state plus a matching drive target, so
    a position drive does not pull the joint back to 0 before a controller takes over."""
    import math

    from pxr import PhysxSchema, UsdPhysics

    token = "linear" if linear else "angular"
    usd_value = value if linear else math.degrees(value)
    PhysxSchema.JointStateAPI.Apply(joint, token).CreatePositionAttr(usd_value)
    if joint.HasAPI(UsdPhysics.DriveAPI, token):
        UsdPhysics.DriveAPI.Get(joint, token).GetTargetPositionAttr().Set(usd_value)


def play() -> None:
    import isaacsim.core.experimental.utils.app as app_utils

    app_utils.play()


def stop() -> None:
    import isaacsim.core.experimental.utils.app as app_utils

    app_utils.stop()


def check_robot_type(robot_type: str) -> None:
    from usd.schema.isaac.robot_schema import Attributes, get_allowed_tokens

    allowed = list(get_allowed_tokens(Attributes.ROBOT_TYPE))
    if robot_type not in allowed:
        raise RuntimeError(f"robot type '{robot_type}' not in this Isaac's tokens {allowed}")
