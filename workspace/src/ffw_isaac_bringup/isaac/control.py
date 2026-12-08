"""Hosts the SG2's ros2_control Controller Manager inside Isaac Sim (architecture 7.1.5).

The manager runs read/update/write from the physics post-step, so controllers see exactly the
time the simulation does. Controllers are loaded and activated from ROS by spawners, as on the
real robot; nothing here starts one.

What the installed isaacsim.ros2.control 0.1.6 does with each input (read from its Python sources
and its OmniGraph node definition; verified on Isaac Sim 6.2.0):

- The kinematic URDF is synthesised from the USD stage on the first tick after Play. Every joint
  with a DriveAPI exports position, velocity and effort command interfaces; the one a controller
  claims is selected at activation and IsaacSimSystem applies the authored gains for that mode.
  Joints that the USD -> URDF exporter sees as mimic followers (PhysxMimicJointAPI) export state
  interfaces only. So drive_gains.yaml must suit each joint's controller, but it does not decide
  which interfaces exist.
- `urdfPath` only splices <sensor>/<param> elements into a <ros2_control> block of the same name.
  Our import URDF has none, so it stays empty; the fallback reads isaac:sourceUrdf from the
  stage's root layer, which is the world here, so nothing is read.
- `publishRobotDescription` defaults to true: we set it false (invariant 6, RSP owns it).
- A setup failure is latched until Stop/Play; in this repo that means restarting the launch.
"""

from __future__ import annotations

import node_types as nt
from graphs import GRAPHS_ROOT

CONTROL_GRAPH = f"{GRAPHS_ROOT}/ros2_control"
MANAGER_NODE = f"{CONTROL_GRAPH}/manager"

# The extension version whose URDF pruning drops fixed-mounted grippers (ffw_isaac_bringup/
# urdf_tree.py). The fix is installed only for this version, so a corrected release is never
# overridden; another version gets a warning and Isaac's own function.
PRUNE_BUG_VERSION = "0.1.6"


def install_urdf_prune_fix(extension_version: str) -> bool:
    """Replace isaacsim.ros2.control's `urdf_synth._prune_to_control_tree` with urdf_tree's.

    build_full_urdf looks the function up as a module global at call time, so swapping the module
    attribute before the first Play is enough. verified on Isaac Sim 6.2.0
    (isaacsim/ros2/control/urdf_synth.py, extension 0.1.6).
    """
    from isaacsim.ros2.control import urdf_synth

    from ffw_isaac_bringup import urdf_tree

    if extension_version != PRUNE_BUG_VERSION:
        print(
            f"[sim_app] WARN isaacsim.ros2.control {extension_version} is not "
            f"{PRUNE_BUG_VERSION}: not patching its URDF pruning; check that grippers stay "
            "attached in the synthesised URDF",
            flush=True,
        )
        return False
    if not hasattr(urdf_synth, "_prune_to_control_tree"):
        raise RuntimeError("isaacsim.ros2.control urdf_synth has no _prune_to_control_tree")
    urdf_synth._prune_to_control_tree = urdf_tree.prune_to_control_tree
    return True


def build_control_graph(target_prim: str, controllers_yaml: str) -> str:
    """OnPlaybackTick -> ROS2ControlManager for the one articulation under `target_prim`."""
    import omni.graph.core as og
    import usdrt.Sdf

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": CONTROL_GRAPH, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("tick", nt.ON_PLAYBACK_TICK),
                ("manager", nt.ROS2_CONTROL_MANAGER),
            ],
            keys.CONNECT: [("tick.outputs:tick", "manager.inputs:execIn")],
            keys.SET_VALUES: [
                ("manager.inputs:targetPrim", [usdrt.Sdf.Path(target_prim)]),
                ("manager.inputs:controllerConfig", controllers_yaml),
                ("manager.inputs:urdfPath", ""),
                ("manager.inputs:namespace", ""),
                ("manager.inputs:publishRobotDescription", False),
                ("manager.inputs:useSimTime", True),
            ],
        },
    )
    return MANAGER_NODE


def manager_configured() -> bool:
    """True once the node's setup succeeded (its `state:configured`, per its .ogn)."""
    import omni.graph.core as og

    attr = og.Controller.attribute(f"{MANAGER_NODE}.state:configured")
    return bool(og.Controller.get(attr))
