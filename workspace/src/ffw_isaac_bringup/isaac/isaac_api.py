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


def check_robot_type(robot_type: str) -> None:
    from usd.schema.isaac.robot_schema import Attributes, get_allowed_tokens

    allowed = list(get_allowed_tokens(Attributes.ROBOT_TYPE))
    if robot_type not in allowed:
        raise RuntimeError(f"robot type '{robot_type}' not in this Isaac's tokens {allowed}")
