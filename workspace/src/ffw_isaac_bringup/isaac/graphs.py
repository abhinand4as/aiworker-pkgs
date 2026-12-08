"""OmniGraphs the sim app builds in Python, so each graph is reviewable in a diff (architecture 7.1.4).

Phase 4 builds only `clock`. IMU and ground-truth odometry come in Phases 5-6. No graph here
publishes TF (invariant 5): odom -> base_link belongs to swerve_drive_controller.
"""

from __future__ import annotations

import node_types as nt

GRAPHS_ROOT = "/World/Graphs"
CLOCK_GRAPH = f"{GRAPHS_ROOT}/clock"


def build_clock() -> str:
    """/clock from simulation time on every playback tick; Isaac is its only publisher."""
    import omni.graph.core as og

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": CLOCK_GRAPH, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("tick", nt.ON_PLAYBACK_TICK),
                ("sim_time", nt.READ_SIMULATION_TIME),
                ("publish", nt.PUBLISH_CLOCK),
            ],
            keys.CONNECT: [
                ("tick.outputs:tick", "publish.inputs:execIn"),
                ("sim_time.outputs:simulationTime", "publish.inputs:timeStamp"),
            ],
        },
    )
    return CLOCK_GRAPH
