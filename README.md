# aiworker-pkgs

ROS 2 Jazzy packages that run the ROBOTIS AI Worker **FFW-SG2** (swerve base, lift, two 7-DoF arms
with grippers, 2-DoF head) in **Isaac Sim 6.2.0**, with SLAM mapping, Nav2 navigation and MoveIt 2
manipulation from RViz.

ROBOTIS's [`ai_worker`](https://github.com/ROBOTIS-GIT/ai_worker) packages are consumed unmodified
as a git submodule. Everything Isaac-specific lives in this repository's own `ffw_isaac_*`
packages, and the robot runs the same `ros2_control` controllers and YAML as the real one.

> **Status: Phase 3 (robot USD).** `ai_worker` `6e9f531` (ffw 2.3.6) builds in the workspace,
> `ffw_isaac_bringup` runs the SG2's upstream controllers against `mock_components`
> (`robot.launch.py hardware:=mock`), and `ros2 run ffw_isaac_bringup import_robot` imports the SG2
> into a cached USD for Isaac Sim 6.2.0. The Isaac app itself comes in Phase 4. See the
> [implementation plan](docs/implementation-plan.md) for what comes next.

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
ros2 launch ffw_isaac_bringup robot.launch.py hardware:=mock teleop:=true   # no simulator
ros2 run ffw_isaac_bringup import_robot     # URDF -> USD for Isaac Sim (cached)
```

## Packages

| Package | Purpose | Status |
|---|---|---|
| [`ffw_isaac_bringup`](workspace/src/ffw_isaac_bringup/README.md) | Description variants, controller YAML merge, robot USD, Isaac app, launch | mock hardware (Phase 2) and robot USD (Phase 3) work; Isaac app in Phase 4-6 |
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
- [Moving to a new ai_worker commit](docs/guides/upstream-sync.md)
- [Architecture](docs/architecture.md)
- [Implementation plan](docs/implementation-plan.md)
- [Decisions (ADRs)](docs/decisions/README.md)

## License

Apache-2.0, as `ai_worker`. See [LICENSE](LICENSE).
