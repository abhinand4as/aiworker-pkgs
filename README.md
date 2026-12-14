# aiworker-pkgs

ROS 2 Jazzy packages that run the ROBOTIS AI Worker **FFW-SG2** (swerve base, lift, two 7-DoF arms
with grippers, 2-DoF head) in **Isaac Sim 6.2.0**, with SLAM mapping, Nav2 navigation and MoveIt 2
manipulation from RViz.

ROBOTIS's [`ai_worker`](https://github.com/ROBOTIS-GIT/ai_worker) packages are consumed unmodified
as a git submodule. Everything Isaac-specific lives in this repository's own `ffw_isaac_*`
packages, and the simulated robot runs the same `ros2_control` controllers, with the same YAML, as
the real one.

> **v0.1.0**, tested with `ai_worker` `6e9f531` (ffw 2.3.6) on Isaac Sim 6.2.0. See
> [CHANGELOG.md](CHANGELOG.md).

## What works

- **The SG2 stands in Isaac Sim** with all six upstream controllers (`joint_state_broadcaster`,
  both arm and the head and lift `JointTrajectoryController`s, `ffw_swerve_drive_controller`)
  running in Isaac's in-process Controller Manager, stepped by physics at 200 Hz
  ([ADR-0001](docs/decisions/0001-control-backend.md)). The robot USD is imported from upstream's
  URDF and cached; mimic grippers, wheel friction and drive gains are applied on import.
- **The swerve base drives holonomically.** 5 s commands land within 0.3 % of the commanded
  distance or angle, and `/odom` drifts 0.5-0.9 % from ground truth over a 2 x 2 m square.
- **Two 2D lidars** (cropped to upstream's 270 deg, [ADR-0002](docs/decisions/0002-lidar-fov-crop.md))
  are merged into `/scan`, plus an IMU on `/imu`, in a generated two-room test arena.
- **Mapping and navigation.** slam_toolbox maps the arena (114 of 120 m^2); AMCL localizes on the
  committed map and Nav2 (MPPI, omni motion model) drives through a 1.2 m doorway to within 6 cm of
  a goal, and strafes when that is shorter.
- **Manipulation.** MoveIt 2 plans arm, gripper, head and lift motions from RViz (OMPL, Pilz,
  CHOMP) and Isaac executes them on the same trajectory controllers, to within 0.013 rad.
- **Both together.** One stack, one RViz: drive to the table with Nav2, then plan the arms.
- **Without a GPU**, the same controllers run against `mock_components` (`hardware:=mock`), which
  is what CI tests.

Every number above comes from a simulator test suite; the guides list them all.

## Architecture

![Isaac Sim hosts physics, sensors and the Controller Manager; ROS 2 processes run robot_state_publisher, the scan merger, SLAM or AMCL, Nav2, move_group and RViz](docs/media/architecture.svg)

Isaac Sim owns physics, `/clock` and the sensors, and hosts the upstream controllers in-process.
Everything outside the Isaac box is the graph the real robot runs. Design and invariants:
[architecture.md](docs/architecture.md).

## Packages

| Package | Purpose |
|---|---|
| [`ffw_isaac_bringup`](workspace/src/ffw_isaac_bringup/README.md) | Description variants, controller YAML merge, URDF -> USD import, the Isaac app (controllers, lidars, IMU, worlds), bring-up launch, mock hardware |
| [`ffw_isaac_navigation`](workspace/src/ffw_isaac_navigation/README.md) | slam_toolbox mapping, AMCL on committed maps, Nav2 with MPPI Omni |
| [`ffw_isaac_moveit_config`](workspace/src/ffw_isaac_moveit_config/README.md) | MoveIt 2 configuration (SRDF from upstream's, named states, OMPL / Pilz / CHOMP) and launch |
| `ai_worker` (submodule) | ROBOTIS upstream, read-only: description, controllers and their YAML |

## Requirements

| | |
|---|---|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy, from apt, at `/opt/ros/jazzy` |
| Isaac Sim | **6.2.0 exactly**, at `$ISAACSIM_PATH` (default `~/apps/robotics/isaacsim`); other versions are refused |
| GPU | NVIDIA RTX, for the simulator only. Developed on an RTX 5070 Ti Laptop GPU (12 GB) at a real-time factor of about 0.97 |
| Access | `sudo`, for apt and `rosdep install` |

## Quick start

```bash
git clone --recurse-submodules https://github.com/abhinand4as/aiworker-pkgs.git && cd aiworker-pkgs
./scripts/setup.sh          # apt packages, ruff, rosdep, submodule, pinned deps
./scripts/dev.sh build
source scripts/lib/env.sh   # Jazzy + overlay + ISAACSIM_PATH + Fast DDS; start Isaac from here
./scripts/dev.sh doctor
ros2 launch ffw_isaac_bringup bringup.launch.py teleop:=true   # Isaac Sim (test arena) + RViz
```

Then the demos, each a single command from the repository root:

| Demo | Command | What to do |
|---|---|---|
| Mapping | `./scripts/demos/mapping.sh` | drive with the teleop window; `ros2 run ffw_isaac_navigation save_map` |
| Navigation | `./scripts/demos/navigation.sh` | "Nav2 Goal" in RViz |
| MoveIt | `./scripts/demos/moveit.sh` | pick a group and a goal state, Plan & Execute |
| Navigation + MoveIt | `./scripts/demos/nav-and-moveit.sh` | Nav2 Goal to the table, then plan the arms |
| No simulator | `ros2 launch ffw_isaac_bringup bringup.launch.py hardware:=mock teleop:=true` | the same controllers on mock hardware |

[Getting started](docs/guides/getting-started.md) walks through every step from a clean machine.

## Known limitations

- **Isaac Sim 6.2.0 only.** Two workarounds for `isaacsim.ros2.control` 0.1.6 (library prefix
  order, URDF pruning) live in `ffw_isaac_bringup/isaac/` ([ADR-0001](docs/decisions/0001-control-backend.md)).
- **Never press Stop in the Isaac UI**: it destroys the Controller Manager. Restart the launch.
- **Isaac must start from a shell that sourced `scripts/lib/env.sh`**, so its Controller Manager
  loads `ffw_swerve_drive_controller` from the overlay.
- **Cameras are off.** The head and wrist cameras are not simulated yet.
- **MoveIt sees no world geometry.** There is no octomap, so plans do not avoid the table or walls.
  Self-collision is checked by MoveIt but off in Isaac.
- **The arms hold against gravity with a spring.** Position drives have no integral term; a loaded
  shoulder rests about 0.012 rad below its target.
- **The wheels collide as spheres**, not the URDF's flat cylinders, which scrubbed when turning in
  place ([isaac-sim.md](docs/guides/isaac-sim.md#measured-behaviour)).
- **Each lidar renders a full turn** and `laser_filters` crops it to 270 deg: Isaac 6.2.0
  publishes nothing from a partial rotary window ([ADR-0002](docs/decisions/0002-lidar-fov-crop.md)).
- **Simulator tests run locally only.** CI builds, lints and runs the tests that need no GPU.

## Development

```bash
./scripts/dev.sh build | test | test-sim | lint | format | clean | doctor
```

Working rules for contributors (human or Claude Code): [CLAUDE.md](CLAUDE.md). Scripts:
[`scripts/README.md`](scripts/README.md).

## Documentation

- [Getting started](docs/guides/getting-started.md)
- [Running the SG2 in Isaac Sim](docs/guides/isaac-sim.md)
- [Mapping and navigation](docs/guides/mapping-and-navigation.md)
- [Manipulation with MoveIt](docs/guides/moveit.md)
- [Decisions (ADRs)](docs/decisions/README.md)
- [Moving to a new ai_worker commit](docs/guides/upstream-sync.md)
- [Architecture](docs/architecture.md)
- [Implementation plan](docs/implementation-plan.md)

## License

Apache-2.0, as `ai_worker`. See [LICENSE](LICENSE).
