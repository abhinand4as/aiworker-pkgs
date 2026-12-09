"""The SG2 in Isaac Sim 6.2.0: world, robot, /clock and the in-process Controller Manager.

Started by launch/sim.launch.py as `$ISAACSIM_PATH/python.sh sim_app.py ...` from a shell with
system Jazzy and our overlay sourced (architecture 5), so the Controller Manager loads
ffw_swerve_drive_controller from the overlay. Sequence (architecture 7.1.2): SimulationApp ->
extensions and node-type check -> world + physics scene -> robot reference, spawn pose, drive
gains -> sensors (two RTX 2D lidars, IMU) -> clock, gt_odom, imu and ros2_control graphs -> Play
-> step until SIGINT/SIGTERM.

What it deliberately does not do: command joints (only controllers do, invariant 2), publish TF
or /robot_description, or start controllers (spawners do, from ROS).

`--status-file` receives a JSON line set every STATUS_PERIOD_S of sim time: sim time, whether the
manager is configured and which controller libraries the process has mapped (gate G1 evidence).
Ground truth goes out on ROS instead (`gt_odom` graph, /isaac/ground_truth/odom).

Never press Stop in the UI: it tears the Controller Manager down. Restart the launch instead.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

ROBOT_PRIM = "/World/ffw_sg2"
PHYSICS_SCENE = "/World/PhysicsScene"
GROUND_COLLIDER = "/World/Ground"
GROUND_MATERIAL = "/World/PhysicsMaterials/ground"
STATUS_PERIOD_S = 0.1  # sim seconds between status-file writes
LIBRARIES_PERIOD_S = 2.0  # sim seconds between /proc/self/maps scans
# Mapped libraries reported in the status file: the ones that tell which build of each
# controller and of the manager the process loaded (system, overlay or Isaac's bundled copy).
LIB_MARKERS = ("controller", "broadcaster", "hardware_interface", "isaacsim.ros2.control")
PR_SET_PDEATHSIG = 1  # linux/prctl.h

PREFIX = "[sim_app]"


def log(msg: str) -> None:
    print(f"{PREFIX} {msg}", flush=True)


def parse_args(argv: list[str] | None) -> argparse.Namespace:
    config = HERE.parent / "config" / "isaac"
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--world", required=True, help="world USD file")
    p.add_argument("--robot-usd", required=True, help="robot USD (robot_usd.resolve())")
    p.add_argument("--controllers", required=True, help="merged controller YAML for this run")
    p.add_argument("--headless", action="store_true")
    p.add_argument("--cameras", action="store_true", help="accepted; cameras are plan backlog 1")
    p.add_argument("--spawn", required=True, help="JSON: spawn.Spawn fields (validated by launch)")
    p.add_argument(
        "--config-dir",
        default=str(config),
        help="holds physics.yaml, drive_gains.yaml, sensors.yaml",
    )
    p.add_argument("--status-file", default="", help="JSON status, rewritten as the sim runs")
    return p.parse_args(argv)


def die_with_parent() -> None:
    """python.sh runs this script as a child of bash without exec, so a signal from launch reaches
    only bash. Ask the kernel to SIGTERM us when bash goes, so Isaac never outlives its launch."""
    import ctypes

    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(PR_SET_PDEATHSIG, signal.SIGTERM, 0, 0, 0) != 0:
        log("WARN prctl(PR_SET_PDEATHSIG) failed; Isaac may outlive its launch")
    if os.getppid() == 1:
        raise SystemExit("parent already gone")


def mapped_libraries() -> list[str]:
    with open("/proc/self/maps") as f:
        paths = {line.split()[-1] for line in f if line.rstrip().endswith(".so") or ".so." in line}
    return sorted(p for p in paths if p.startswith("/") and any(m in p for m in LIB_MARKERS))


class Status:
    def __init__(self, path: str) -> None:
        self._path = Path(path) if path else None
        self._next = 0.0
        self.data: dict = {"ready": False, "configured": False}

    def write(self, sim_time: float, force: bool = False, **fields) -> None:
        self.data.update(fields, sim_time=round(sim_time, 4))
        if self._path is None or (not force and sim_time < self._next):
            return
        self._next = sim_time + STATUS_PERIOD_S
        tmp = self._path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.data, sort_keys=True))
        tmp.replace(self._path)


def setup_world(args: argparse.Namespace, physics: dict) -> None:
    import isaac_api as api

    scene = physics["scene"]
    stage = api.open_world(args.world)
    old_range = api.ensure_time_code_range()
    if old_range is not None:
        log(
            f"timeline range {old_range} extended to {api.END_TIME_CODE:g} codes: a looping "
            "timeline stops RTX lidars"
        )
    api.author_physics_scene(stage, PHYSICS_SCENE, scene["physics_hz"], scene["gravity_mps2"])
    if stage.GetPrimAtPath(GROUND_COLLIDER):
        api.bind_physics_material(stage, GROUND_COLLIDER, GROUND_MATERIAL, scene["ground_material"])
    else:  # a world from elsewhere (worlds/README.md): its floor keeps its own material
        log(f"world has no {GROUND_COLLIDER}: physics.yaml ground_material not applied")
    api.setup_simulation(scene["physics_hz"], scene["device"])


def setup_robot(args: argparse.Namespace, config: Path):
    import isaac_api as api
    import omni.usd
    from import_robot import Robot

    from ffw_isaac_bringup import gains

    stage = omni.usd.get_context().get_stage()
    prim = api.add_reference(stage, str(Path(args.robot_usd).resolve()), ROBOT_PRIM)
    spawn = json.loads(args.spawn)
    api.set_root_pose(prim, spawn["x"], spawn["y"], spawn["z"], spawn["yaw"])
    robot = Robot(prim)

    table = gains.resolve(gains.load(config / "drive_gains.yaml"))
    missing = sorted(set(table) - set(robot.joints))
    if missing:
        raise RuntimeError(f"robot USD lacks joints {missing}")
    for name, g in table.items():
        drive = g.usd()
        if drive is not None:  # followers keep the importer's drive; PhysX mimic couples them
            api.set_drive(robot.joints[name], g.linear, drive)
    for name, value in spawn["joints"].items():
        api.set_joint_position(robot.joints[name], table[name].linear, value)
    log(f"robot {args.robot_usd} at {ROBOT_PRIM}; gains for {len(table)} joints")
    return robot


def setup_sensors(robot, config: Path) -> None:
    import graphs
    import sensors

    from ffw_isaac_bringup import sensors_spec

    spec = sensors_spec.load(config / "sensors.yaml")
    prims = sensors.build(robot, spec)
    graphs.build_imu(prims["imu"], spec.imu.topic, spec.imu.link)
    for lidar in spec.lidars:
        log(f"{lidar.name}: {prims[lidar.name]} -> {lidar.isaac_topic} ({lidar.link})")
    log(f"imu: {prims['imu']} -> {spec.imu.topic} ({spec.imu.link})")


def run(args: argparse.Namespace, app, stop: dict) -> int:
    import control
    import graphs
    import isaac_api as api
    import node_types
    import yaml
    from isaacsim.core.simulation_manager import SimulationManager

    from ffw_isaac_bringup import robot_spec as spec

    config = Path(args.config_dir)
    physics = yaml.safe_load((config / "physics.yaml").read_text())
    status = Status(args.status_file)

    extensions = (*api.SIM_EXTENSIONS, *api.SENSOR_EXTENSIONS)
    api.enable_extensions(extensions)
    app.update()
    node_types.verify()
    for ext in extensions:
        log(f"extension {ext} {api.extension_version(ext)}")
    api.load_ros2_control_backend()
    for entry in api.prefer_sourced_ros():
        log(f"moved Isaac's bundled ROS prefix behind the sourced ones: {entry}")
    if control.install_urdf_prune_fix(api.extension_version(api.EXT_ROS2_CONTROL)):
        log("patched isaacsim.ros2.control URDF pruning (fixed-mounted grippers; urdf_tree.py)")

    setup_world(args, physics)
    robot = setup_robot(args, config)
    setup_sensors(robot, config)
    if args.cameras:
        log("cameras:=true: cameras are not simulated yet (plan backlog 1); continuing without")
    graphs.build_clock()
    graphs.build_gt_odom(str(robot.links[spec.BASE_LINK].GetPath()))
    control.build_control_graph(ROBOT_PRIM, str(Path(args.controllers).resolve()))
    app.update()
    log("never press Stop in the Isaac UI: it destroys the Controller Manager; restart the launch")
    api.play()

    ready = False
    next_libraries = 0.0
    while app.is_running() and not stop["signal"]:
        app.update()
        t = SimulationManager.get_simulation_time()
        if not ready and control.manager_configured():
            ready = True
            log(f"SIM READY (sim time {t:.2f} s): controller manager configured")
            status.write(t, force=True, ready=True, configured=True)
        if not ready:
            continue
        if t >= next_libraries:  # controllers load later, from the spawners
            status.data["libraries"] = mapped_libraries()
            next_libraries = t + LIBRARIES_PERIOD_S
        status.write(t)
    log(f"stopping ({'signal ' + stop['signal'] if stop['signal'] else 'app closed'})")
    status.write(SimulationManager.get_simulation_time(), force=True, ready=False)
    api.stop()
    app.update()
    return 0


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    die_with_parent()
    for key in ("AMENT_PREFIX_PATH", "LD_LIBRARY_PATH", "RMW_IMPLEMENTATION", "ROS_DISTRO"):
        log(f"{key}={os.environ.get(key, '<unset>')}")  # gate G1 evidence

    import isaac_api as api
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": args.headless, "extra_args": [api.CAMERA_GIZMO_SETTING]})
    stop = {"signal": ""}

    def on_signal(signum, _frame) -> None:
        stop["signal"] = signal.Signals(signum).name

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    code = 1
    started = time.monotonic()
    try:
        code = run(args, app, stop)
    except Exception:
        traceback.print_exc()
        log(f"SIM FAILED after {time.monotonic() - started:.0f} s")
    finally:
        app.close(exit_code=code)
    return code


if __name__ == "__main__":
    sys.exit(main())
