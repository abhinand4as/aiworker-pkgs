"""OmniGraph node type ids, in one place and checked against Isaac's registry at start-up.

Isaac moves nodes between extensions across releases, and a type id is not always where its .ogn
file lives: `ROS2PublishClock` ships in `isaacsim.ros2.nodes` but registers as
`isaacsim.ros2.bridge.ROS2PublishClock`. Every id below was read from `og.get_registered_nodes()`
on the installed 6.2.0 (6.2.0-rc.14) with isaacsim.ros2.{core,bridge,nodes,control} enabled.
verified on Isaac Sim 6.2.0.

RUN_ONE_SIMULATION_FRAME (Phase 6) was read from Isaac's own lidar graph builder
(isaacsim.ros2.nodes impl/graph_api.py) and is checked by the same registry lookup. CAMERA_HELPER
is listed for the camera backlog item; nothing builds it yet.

Runs only under $ISAACSIM_PATH/python.sh, after the extensions are enabled.
"""

from __future__ import annotations

import difflib

ON_PLAYBACK_TICK = "omni.graph.action.OnPlaybackTick"
ON_PHYSICS_STEP = "isaacsim.core.nodes.OnPhysicsStep"
READ_SIMULATION_TIME = "isaacsim.core.nodes.IsaacReadSimulationTime"
PUBLISH_CLOCK = "isaacsim.ros2.bridge.ROS2PublishClock"
ROS2_CONTROL_MANAGER = "isaacsim.ros2.control.ROS2ControlManager"
READ_IMU = "isaacsim.sensors.physics.IsaacReadIMU"
PUBLISH_IMU = "isaacsim.ros2.bridge.ROS2PublishImu"
COMPUTE_ODOMETRY = "isaacsim.core.nodes.IsaacComputeOdometry"
PUBLISH_ODOMETRY = "isaacsim.ros2.bridge.ROS2PublishOdometry"
CREATE_RENDER_PRODUCT = "isaacsim.core.nodes.IsaacCreateRenderProduct"
# Lets the render product be created once, on the first played frame, not on every tick.
RUN_ONE_SIMULATION_FRAME = "isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame"
RTX_LIDAR_HELPER = "isaacsim.ros2.bridge.ROS2RtxLidarHelper"
CAMERA_HELPER = "isaacsim.ros2.bridge.ROS2CameraHelper"

ALL = (
    ON_PLAYBACK_TICK,
    ON_PHYSICS_STEP,
    READ_SIMULATION_TIME,
    PUBLISH_CLOCK,
    ROS2_CONTROL_MANAGER,
    READ_IMU,
    PUBLISH_IMU,
    COMPUTE_ODOMETRY,
    PUBLISH_ODOMETRY,
    CREATE_RENDER_PRODUCT,
    RUN_ONE_SIMULATION_FRAME,
    RTX_LIDAR_HELPER,
    CAMERA_HELPER,
)


def missing(required: tuple[str, ...], registered: set[str]) -> dict[str, list[str]]:
    """Ids not in `registered`, each with its closest registered names (pure; unit-testable)."""
    return {
        node_id: difflib.get_close_matches(node_id, registered, n=3, cutoff=0.6)
        for node_id in required
        if node_id not in registered
    }


def verify(required: tuple[str, ...] = ALL) -> None:
    """Raise if any id is not registered, naming near matches so a rename is a quick fix."""
    import omni.graph.core as og

    gone = missing(required, set(og.get_registered_nodes()))
    if gone:
        lines = [f"{node_id} (near: {near or 'none'})" for node_id, near in gone.items()]
        raise RuntimeError(
            "OmniGraph node types not registered in this Isaac (update node_types.py):\n  "
            + "\n  ".join(lines)
        )
