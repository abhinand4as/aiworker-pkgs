"""OmniGraphs the sim app builds in Python, so each graph is reviewable in a diff (architecture 7.1.4).

`clock` (Phase 4), `gt_odom` (Phase 5) and `imu` (Phase 6), all on every physics step. The lidar
graphs tick per rendered frame and live with their prims in sensors.py. No graph here publishes
TF (invariant 5): odom -> base_link belongs to swerve_drive_controller.
"""

from __future__ import annotations

import node_types as nt

GRAPHS_ROOT = "/World/Graphs"
CLOCK_GRAPH = f"{GRAPHS_ROOT}/clock"
GT_ODOM_GRAPH = f"{GRAPHS_ROOT}/gt_odom"
IMU_GRAPH = f"{GRAPHS_ROOT}/imu"

# Ground truth for tests and RViz (architecture 8.1). Not a TF source and never an input to the
# robot's own stack.
GT_ODOM_TOPIC = "/isaac/ground_truth/odom"
# IsaacComputeOdometry reports the pose relative to where the chassis was when physics started,
# in that starting frame (Isaac's test_compute_odometry.py, "position relative to start";
# verified on Isaac Sim 6.2.0). That is the spawn pose, which is also where swerve_drive_controller
# starts `odom`, so labelling the frame `odom` lets RViz overlay ground truth on /odom directly.
GT_ODOM_FRAME = "odom"
GT_CHILD_FRAME = "base_link"


# Graphs ticked by OnPhysicsStep must compute on demand: in a default graph Isaac logs "Physics
# OnSimulationStep node detected in a non on-demand Graph" and the node never fires. As Isaac's
# test_physics_step.py. verified on Isaac Sim 6.2.0.
def _physics_step_graph(path: str) -> dict:
    import omni.graph.core as og

    return {
        "graph_path": path,
        "evaluator_name": "execution",
        "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
    }


def build_clock() -> str:
    """/clock from simulation time on every physics step; Isaac is its only publisher.

    Per physics step, not per app frame: the in-process Controller Manager stamps /joint_states,
    /odom and TF with its ROS clock, which only moves when /clock arrives. Ticked per frame
    (~60 Hz at 200 Hz physics) those stamps were quantised to 15-20 ms and repeated across the
    manager's 100 Hz updates (measured: 300 /joint_states messages, 180 distinct stamps, in 3 s).
    """
    import omni.graph.core as og

    keys = og.Controller.Keys
    og.Controller.edit(
        _physics_step_graph(CLOCK_GRAPH),
        {
            keys.CREATE_NODES: [
                ("step", nt.ON_PHYSICS_STEP),
                ("sim_time", nt.READ_SIMULATION_TIME),
                ("publish", nt.PUBLISH_CLOCK),
            ],
            keys.CONNECT: [
                ("step.outputs:step", "publish.inputs:execIn"),
                ("sim_time.outputs:simulationTime", "publish.inputs:timeStamp"),
            ],
        },
    )
    return CLOCK_GRAPH


def build_gt_odom(chassis_prim: str) -> str:
    """Ground-truth odometry of `chassis_prim` (the articulation root) on every physics step.

    Twist must be in `base_link`, as nav_msgs expects: the node's body-frame `linearVelocity` goes
    in and is published as given (publishRawVelocities true). Feeding `globalLinearVelocity` with
    publishRawVelocities false, as Isaac's test_ros2_odometry.py does, published the world-frame
    velocity: (-0.157, -0.113) m/s for 0.2 m/s sideways at yaw 2.1 rad. Measured on Isaac Sim
    6.2.0.
    """
    import omni.graph.core as og
    import usdrt.Sdf

    keys = og.Controller.Keys
    og.Controller.edit(
        _physics_step_graph(GT_ODOM_GRAPH),
        {
            keys.CREATE_NODES: [
                ("step", nt.ON_PHYSICS_STEP),
                ("sim_time", nt.READ_SIMULATION_TIME),
                ("compute", nt.COMPUTE_ODOMETRY),
                ("publish", nt.PUBLISH_ODOMETRY),
            ],
            keys.SET_VALUES: [
                ("compute.inputs:chassisPrim", [usdrt.Sdf.Path(chassis_prim)]),
                ("publish.inputs:topicName", GT_ODOM_TOPIC),
                ("publish.inputs:odomFrameId", GT_ODOM_FRAME),
                ("publish.inputs:chassisFrameId", GT_CHILD_FRAME),
                ("publish.inputs:publishRawVelocities", True),
            ],
            keys.CONNECT: [
                ("step.outputs:step", "compute.inputs:execIn"),
                ("compute.outputs:execOut", "publish.inputs:execIn"),
                ("compute.outputs:position", "publish.inputs:position"),
                ("compute.outputs:orientation", "publish.inputs:orientation"),
                ("compute.outputs:linearVelocity", "publish.inputs:linearVelocity"),
                ("compute.outputs:angularVelocity", "publish.inputs:angularVelocity"),
                ("sim_time.outputs:simulationTime", "publish.inputs:timeStamp"),
            ],
        },
    )
    return GT_ODOM_GRAPH


def build_imu(imu_prim: str, topic: str, frame_id: str) -> str:
    """sensor_msgs/Imu from the IsaacImuSensor at `imu_prim` on every physics step (200 Hz).

    Linear acceleration includes gravity (readGravity true), as a real IMU and Gazebo's report
    it: +9.81 m/s^2 on z at rest. Stamped with simulation time, like /clock. Wiring as Isaac's
    test_imu_sensor_ogn.py (IsaacReadIMU) plus ROS2PublishImu's inputs; verified on Isaac Sim
    6.2.0.
    """
    import omni.graph.core as og
    import usdrt.Sdf

    keys = og.Controller.Keys
    og.Controller.edit(
        _physics_step_graph(IMU_GRAPH),
        {
            keys.CREATE_NODES: [
                ("step", nt.ON_PHYSICS_STEP),
                ("sim_time", nt.READ_SIMULATION_TIME),
                ("read", nt.READ_IMU),
                ("publish", nt.PUBLISH_IMU),
            ],
            keys.SET_VALUES: [
                ("read.inputs:imuPrim", [usdrt.Sdf.Path(imu_prim)]),
                ("read.inputs:readGravity", True),
                ("publish.inputs:topicName", topic),
                ("publish.inputs:frameId", frame_id),
            ],
            keys.CONNECT: [
                ("step.outputs:step", "read.inputs:execIn"),
                ("read.outputs:execOut", "publish.inputs:execIn"),
                ("read.outputs:orientation", "publish.inputs:orientation"),
                ("read.outputs:linAcc", "publish.inputs:linearAcceleration"),
                ("read.outputs:angVel", "publish.inputs:angularVelocity"),
                ("sim_time.outputs:simulationTime", "publish.inputs:timeStamp"),
            ],
        },
    )
    return IMU_GRAPH
