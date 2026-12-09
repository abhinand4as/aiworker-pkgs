"""The SG2's simulated sensors: two RTX 2D lidars and an IMU, authored on the robot's link prims.

Called by sim_app.py after the robot is referenced and before Play (architecture 7.1.2 step 4).
What each sensor is comes from config/isaac/sensors.yaml through ffw_isaac_bringup.sensors_spec,
which also computes the lidar's OmniLidar attributes; this module only puts prims and graphs on
the stage. The prims go on the stage's root layer, over the referenced robot USD, so the cached
asset never changes.

Lidars (architecture 7.1.3): one OmniLidar per lidar link, at the link origin with no rotation,
so LaserScan frame_id = the URDF link and robot_state_publisher's TF places the scan. Each gets
the graph Isaac's own ROS 2 menu builds (isaacsim.ros2.nodes impl/graph_api.py
create_ros2_rtx_lidar_graph): OnPlaybackTick -> RunOneSimulationFrame -> IsaacCreateRenderProduct
-> ROS2RtxLidarHelper (type laser_scan). The helper reads the scan geometry from the prim.
verified on Isaac Sim 6.2.0. Each lidar scans a full turn onto its `isaac_topic`;
robot.launch.py crops it to 270 deg on the public topic (docs/decisions/0002-lidar-fov-crop.md).

The IMU prim's graph lives in graphs.py (`imu`), with the other per-physics-step graphs.

Deliberately not here: cameras (plan backlog 1), TF (robot_state_publisher owns it, invariant 5).
"""

from __future__ import annotations

import node_types as nt
from graphs import GRAPHS_ROOT

# Child prim names under the link prims; prefixed so they never collide with importer prims.
LIDAR_PRIM_NAME = "aiw_lidar"
IMU_PRIM_NAME = "aiw_imu"


def lidar_graph_path(name: str) -> str:
    return f"{GRAPHS_ROOT}/{name}"


def _set_attributes(prim, attributes: dict[str, object]) -> None:
    """Write each attribute the OmniLidar schema already declares; refuse unknown names."""
    for name, value in attributes.items():
        attr = prim.GetAttribute(name)
        if not attr.IsValid():
            raise RuntimeError(f"{prim.GetPath()} has no attribute {name} (schema changed?)")
        if not attr.Set(value):
            raise RuntimeError(f"could not set {prim.GetPath()}.{name} = {value!r}")


def create_lidar(link_prim, lidar) -> str:
    """OmniLidar under `link_prim` with sensors_spec's profile; returns its path.

    `Lidar(path)` from isaacsim.sensors.experimental.rtx defines the prim and applies
    OmniSensorGenericLidarCoreAPI, as Isaac's test_rtx_sensor.py does. verified on Isaac Sim 6.2.0.
    """
    from isaacsim.sensors.experimental.rtx import Lidar

    from ffw_isaac_bringup import sensors_spec

    path = f"{link_prim.GetPath()}/{LIDAR_PRIM_NAME}"
    # No transform arguments: `orientations` is world-frame, and a new child prim already sits at
    # its parent's origin with the parent's rotation, which is the URDF sensor frame.
    authoring = Lidar(path)
    prim = authoring.prims[0]
    _set_attributes(prim, sensors_spec.omni_lidar_attributes(lidar.profile))
    return path


def build_lidar_graph(lidar, lidar_prim_path: str) -> str:
    """Render product + LaserScan publisher for one lidar, ticked per rendered frame.

    The helper stamps scans with simulation time and publishes once per full scan: the prim's
    omni:sensor:tickRate (10 Hz) sets the rate, and frameSkipCount stays 0 as the 6.2 helper asks.
    """
    import omni.graph.core as og
    import usdrt.Sdf

    path = lidar_graph_path(lidar.name)
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": path, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("tick", nt.ON_PLAYBACK_TICK),
                ("run_once", nt.RUN_ONE_SIMULATION_FRAME),
                ("render_product", nt.CREATE_RENDER_PRODUCT),
                ("publish", nt.RTX_LIDAR_HELPER),
            ],
            keys.SET_VALUES: [
                ("render_product.inputs:cameraPrim", [usdrt.Sdf.Path(lidar_prim_path)]),
                ("publish.inputs:type", "laser_scan"),
                ("publish.inputs:topicName", lidar.isaac_topic),  # full turn; ROS crops to 270 deg
                ("publish.inputs:frameId", lidar.link),
            ],
            keys.CONNECT: [
                ("tick.outputs:tick", "run_once.inputs:execIn"),
                ("run_once.outputs:step", "render_product.inputs:execIn"),
                ("render_product.outputs:execOut", "publish.inputs:execIn"),
                ("render_product.outputs:renderProductPath", "publish.inputs:renderProductPath"),
            ],
        },
    )
    return path


def create_imu(frame_prim) -> str:
    """IsaacImuSensor under `frame_prim` (imu_link); returns its path.

    imu_link has no mass, so the importer made it a plain Xform under base_link; the sensor
    measures the rigid body above it at this prim's pose. `IMU.create` from
    isaacsim.sensors.experimental.physics, as Isaac's standalone imu_sensor.py example. Filter
    widths stay 1: no smoothing, as Gazebo's IMU. verified on Isaac Sim 6.2.0.
    """
    from isaacsim.sensors.experimental.physics import IMU

    path = f"{frame_prim.GetPath()}/{IMU_PRIM_NAME}"
    IMU.create(path)  # at imu_link's origin and rotation, as create_lidar
    return path


def build(robot, sensors) -> dict[str, str]:
    """Every sensor prim and lidar graph; returns {sensor name: prim path} for the log.

    `robot` is import_robot.Robot (links: rigid bodies, frames: every prim by name), `sensors`
    a sensors_spec.Sensors already checked against the URDF by the launch file.
    """
    out = {}
    for lidar in sensors.lidars:
        link = robot.links.get(lidar.link) or robot.frames.get(lidar.link)
        if link is None:
            raise RuntimeError(f"robot USD has no prim for {lidar.link}")
        out[lidar.name] = create_lidar(link, lidar)
        build_lidar_graph(lidar, out[lidar.name])
    frame = robot.frames.get(sensors.imu.link)
    if frame is None:
        raise RuntimeError(f"robot USD has no prim for {sensors.imu.link}")
    out["imu"] = create_imu(frame)
    return out
