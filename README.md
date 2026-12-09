# aiworker-pkgs

ROS 2 Jazzy packages that run the ROBOTIS AI Worker **FFW-SG2** (swerve base, lift, two 7-DoF arms
with grippers, 2-DoF head) in **Isaac Sim 6.2.0**, with SLAM mapping, Nav2 navigation and MoveIt 2
manipulation from RViz.

ROBOTIS's [`ai_worker`](https://github.com/ROBOTIS-GIT/ai_worker) packages are consumed unmodified
as a git submodule. Everything Isaac-specific lives in this repository's own `ffw_isaac_*`
packages, and the robot runs the same `ros2_control` controllers and YAML as the real one.

> **Status: Phase 6 (sensors and the test arena).** `ai_worker` `6e9f531` (ffw 2.3.6). The SG2
> stands in Isaac Sim 6.2.0 with all six upstream controllers, `ffw_swerve_drive_controller`
> included, running in Isaac's in-process Controller Manager
> ([ADR-0001](docs/decisions/0001-control-backend.md)). `/cmd_vel` drives the base, the arms
> follow trajectories, and two 2D lidars feed `/scan` in a generated test arena. Nav2 and MoveIt
> come next; see the [implementation plan](docs/implementation-plan.md).

## Requirements

| | |
|---|---|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy at `/opt/ros/jazzy` |
| Isaac Sim | **6.2.0 only**, at `$ISAACSIM_PATH` (default `~/apps/robotics/isaacsim`) |
| GPU | NVIDIA RTX, for the simulator only |

## Quick start

```bash
git clone --recurse-submodules <repo-url> aiworker-pkgs && cd aiworker-pkgs
./scripts/setup.sh          # apt packages, ruff, rosdep, submodule, pinned deps
./scripts/dev.sh build
source scripts/lib/env.sh   # Jazzy + overlay + ISAACSIM_PATH + Fast DDS; run Isaac from here
./scripts/dev.sh doctor
ros2 launch ffw_isaac_bringup bringup.launch.py teleop:=true   # Isaac Sim (test arena) + RViz
ros2 launch ffw_isaac_bringup bringup.launch.py hardware:=mock teleop:=true  # no simulator
```

## Packages

| Package | Purpose | Status |
|---|---|---|
| [`ffw_isaac_bringup`](workspace/src/ffw_isaac_bringup/README.md) | Description variants, controller YAML merge, robot USD, Isaac app, launch | Isaac app with controllers, lidars, IMU and the test arena (Phase 6); robot USD; mock hardware |
| `ffw_isaac_navigation` | slam_toolbox, AMCL, Nav2 (MPPI Omni) | planned (Phase 7) |
| `ffw_isaac_moveit_config` | MoveIt 2 configuration and launch | planned (Phase 8) |

## Development

```bash
./scripts/dev.sh build | test | test-sim | lint | format | clean | doctor
```

CI builds, runs the tests that need no simulator and lints. Simulator suites run locally.
See [`scripts/README.md`](scripts/README.md).

## Documentation

- [Getting started](docs/guides/getting-started.md)
- [Decisions (ADRs)](docs/decisions/README.md)
- [Moving to a new ai_worker commit](docs/guides/upstream-sync.md)
- [Architecture](docs/architecture.md)
- [Implementation plan](docs/implementation-plan.md)
- [Decisions (ADRs)](docs/decisions/README.md)

## License

Apache-2.0, as `ai_worker`. See [LICENSE](LICENSE).
