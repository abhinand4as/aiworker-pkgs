# aiworker-pkgs

[![CI](https://github.com/abhinand4as/aiworker-pkgs/actions/workflows/ci.yml/badge.svg)](https://github.com/abhinand4as/aiworker-pkgs/actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 2: Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E.svg?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Isaac Sim: 6.2.0](https://img.shields.io/badge/Isaac%20Sim-6.2.0-76B900.svg?logo=nvidia)](https://docs.isaacsim.omniverse.nvidia.com/)
[![Ubuntu: 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420.svg?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/24.04/)
[![Release](https://img.shields.io/github/v/release/abhinand4as/aiworker-pkgs.svg)](https://github.com/abhinand4as/aiworker-pkgs/releases)

ROS 2 Jazzy packages that run the ROBOTIS AI Worker **FFW-SG2** (swerve base, lift, two 7-DoF arms with grippers, 2-DoF head) in **Isaac Sim 6.2.0**, with SLAM mapping, Nav2 navigation and MoveIt 2 manipulation from RViz.

ROBOTIS's [`ai_worker`](https://github.com/ROBOTIS-GIT/ai_worker) packages are used unmodified, as a git submodule. Everything Isaac-specific lives in this repository's own `ffw_isaac_*` packages. The simulated robot runs the same `ros2_control` controllers, with the same YAML, as the real one.

> **v0.1.0**, tested with `ai_worker` `6e9f531` (ffw 2.3.6) on Isaac Sim 6.2.0. See [CHANGELOG.md](CHANGELOG.md).

## What it does

- **The SG2 stands in Isaac Sim.** All six upstream controllers run in Isaac's in-process Controller Manager, stepped by physics at 200 Hz ([ADR-0001](docs/decisions/0001-control-backend.md)): `joint_state_broadcaster`, the arm, head and lift `JointTrajectoryController`s, and `ffw_swerve_drive_controller`. The robot USD is imported from upstream's URDF and cached; mimic grippers, wheel friction and drive gains are applied on import.
- **The swerve base drives holonomically.** 5 s commands land within 0.3 % of the commanded distance or angle, and `/odom` drifts 0.5-0.9 % from ground truth over a 2 x 2 m square.
- **Sensors.** Two 2D lidars, cropped to upstream's 270° ([ADR-0002](docs/decisions/0002-lidar-fov-crop.md)), are merged into `/scan`, plus an IMU on `/imu`.
- **Mapping and navigation.** slam_toolbox maps the two-room test arena (114 of 120 m²) and AMCL localizes on the saved map. Nav2 (MPPI, omni motion model) drives through a 1.2 m doorway to within 5 cm of a goal. On the way the SG2 faces its direction of travel; for goals beside it, it strafes.
- **Manipulation.** MoveIt 2 plans arm, gripper, head and lift motions from RViz (OMPL, Pilz, CHOMP), and Isaac executes them on the same trajectory controllers to within 0.013 rad.
- **Both together.** One stack, one RViz: drive to the table with Nav2, then plan the arms.
- **Without a GPU.** The same controllers run against `mock_components` (`hardware:=mock`), which is what CI tests.

Every number above comes from a simulator test suite; the guides list them all.

## Test worlds

| World | What it is | How to get it |
| --- | --- | --- |
| `test_arena` | two rooms joined by a 1.2 m doorway, a table; generated, with a saved map | built in: `world:=test_arena` (the default) |
| [`nav_rooms`](docs/guides/nav-rooms.md) | 24 x 16 m building: 8 rooms, a corridor, 10 doors of 1.0-2.4 m, 44 SimReady obstacles; Nav2 map and a 9-goal check script | [download](https://drive.google.com/file/d/1rsZCdJbv6rXz5I-XugUCZgv0hxuDUT2x/view?usp=sharing) (3 MB), then [Navigation testing in nav_rooms](docs/guides/nav-rooms.md) |

![nav_rooms: eight rooms off one corridor, furnished with SimReady props](docs/media/nav_rooms_overview.jpg)

*nav_rooms in Isaac Sim 6.2.0. Nav2 reaches all 9 goals, with final errors of 0.004-0.095 m.*

## Architecture

![Isaac Sim hosts physics, sensors and the Controller Manager; ROS 2 processes run robot_state_publisher, the scan merger, SLAM or AMCL, Nav2, move_group and RViz](docs/media/architecture.svg)

Isaac Sim owns physics, `/clock` and the sensors, and hosts the upstream controllers in-process. Everything outside the Isaac box is the graph the real robot runs. Design rules:

- **One owner per signal.** Only Isaac publishes `/clock`. Only controllers command joints. `/joint_states` comes only from `joint_state_broadcaster`. There is one `/cmd_vel` writer.
- **Upstream stays untouched.** It's adapted at launch time: description variants, and a controller YAML merged with our overlay.

Full design and invariants: [architecture.md](docs/architecture.md).

## Packages

| Package | What it does |
| --- | --- |
| [`ffw_isaac_bringup`](workspace/src/ffw_isaac_bringup/README.md) | Description variants, controller YAML merge, URDF -> USD import, the Isaac app (controllers, lidars, IMU, worlds), bring-up launch, mock hardware |
| [`ffw_isaac_navigation`](workspace/src/ffw_isaac_navigation/README.md) | slam_toolbox mapping, AMCL on saved maps, Nav2 with MPPI Omni and heading critics |
| [`ffw_isaac_moveit_config`](workspace/src/ffw_isaac_moveit_config/README.md) | MoveIt 2 configuration (SRDF from upstream's, named states, OMPL / Pilz / CHOMP) and launch |
| [`ai_worker`](https://github.com/ROBOTIS-GIT/ai_worker) (submodule) | ROBOTIS upstream, read-only: description, controllers and their YAML |

## Quick start

**Requirements:**

| | |
| --- | --- |
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy, from apt, at `/opt/ros/jazzy` |
| Isaac Sim | **6.2.0 exactly**, at `$ISAACSIM_PATH` (default `~/apps/robotics/isaacsim`); other versions are refused |
| GPU | NVIDIA RTX, for the simulator only. Developed on an RTX 5070 Ti Laptop GPU (12 GB), at a real-time factor of about 0.97 |
| Access | `sudo`, for apt and `rosdep install` |

```bash
git clone --recurse-submodules https://github.com/abhinand4as/aiworker-pkgs.git && cd aiworker-pkgs
./scripts/setup.sh          # apt packages, ruff, rosdep, submodule, pinned deps
./scripts/dev.sh build
source scripts/lib/env.sh   # Jazzy + overlay + ISAACSIM_PATH + Fast DDS; start Isaac from here
./scripts/dev.sh doctor
ros2 launch ffw_isaac_bringup bringup.launch.py teleop:=true   # Isaac Sim (test arena) + RViz
```

- **Always start Isaac from a shell that sourced `scripts/lib/env.sh`.** Its Controller Manager loads `ffw_swerve_drive_controller` from the overlay.
- **Never press Stop in the Isaac UI.** It destroys the Controller Manager. Restart the launch instead.

Then pick a demo; each is a single command from the repository root:

| Demo | Command | What to do |
| --- | --- | --- |
| Mapping | `./scripts/demos/mapping.sh` | drive with the teleop window; `ros2 run ffw_isaac_navigation save_map` |
| Navigation | `./scripts/demos/navigation.sh` | "Nav2 Goal" in RViz |
| Navigation in nav_rooms | see [the guide](docs/guides/nav-rooms.md#2-launch-the-world-with-nav2) | "Nav2 Goal" in RViz, or `tools/nav_check.py` for all 9 rooms |
| MoveIt | `./scripts/demos/moveit.sh` | pick a group and a goal state, Plan & Execute |
| Navigation + MoveIt | `./scripts/demos/nav-and-moveit.sh` | Nav2 Goal to the table, then plan the arms |
| No simulator | `ros2 launch ffw_isaac_bringup bringup.launch.py hardware:=mock teleop:=true` | the same controllers on mock hardware |

| Guide | What it covers |
| --- | --- |
| [Getting started](docs/guides/getting-started.md) | every step from a clean machine |
| [Running the SG2 in Isaac Sim](docs/guides/isaac-sim.md) | the Isaac app, robot import, worlds, measured behaviour |
| [Mapping and navigation](docs/guides/mapping-and-navigation.md) | slam_toolbox, AMCL, Nav2 tuning and measurements |
| [Navigation testing in nav_rooms](docs/guides/nav-rooms.md) | download, launch and check the 8-room test world |
| [Manipulation with MoveIt](docs/guides/moveit.md) | planning groups, planners, execution in Isaac |
| [Moving to a new ai_worker commit](docs/guides/upstream-sync.md) | bumping the submodule and the contract tests |
| [Decisions (ADRs)](docs/decisions/README.md) | why the control backend and lidar crop are as they are |

## Development

```bash
./scripts/dev.sh build      # colcon build --symlink-install (our packages + upstream deps)
./scripts/dev.sh test       # all tests except label "simulator"
./scripts/dev.sh test-sim   # simulator suites; needs Isaac Sim 6.2.0 + GPU
./scripts/dev.sh lint       # ruff + clang-format
./scripts/dev.sh format
./scripts/dev.sh clean
./scripts/dev.sh doctor     # environment sanity check
```

| Setting | Value |
| --- | --- |
| ROS distro | Jazzy |
| Middleware | `rmw_fastrtps_cpp` (set by `scripts/lib/env.sh`) |
| Simulator | Isaac Sim 6.2.0 at `$ISAACSIM_PATH`; Isaac code runs only through `$ISAACSIM_PATH/python.sh` |
| Sim time | every node runs with `use_sim_time: true` (tests enforce it) |
| Python style | ruff, line length 100 (`ruff.toml`) |
| Commits | Conventional Commits with package scope, e.g. `feat(ffw_isaac_bringup): ...` |

Working rules for contributors (human or Claude Code): [CLAUDE.md](CLAUDE.md). Scripts: [`scripts/README.md`](scripts/README.md).

## Tests

```bash
./scripts/dev.sh test                          # tier 1 (contracts) + tier 2 (mock hardware)
./scripts/dev.sh test-sim ffw_isaac_navigation # tier 3 (simulator), one package at a time
```

There are three tiers:

- **Tier 1** (pure Python) checks contracts against upstream, such as frames, topics, footprint and velocity limits, so an upstream rename fails fast instead of as a timeout in the simulator.
- **Tier 2** (`mock` label) runs `ros2_control_node` with mock components.
- **Tier 3** (`simulator` label) runs Isaac Sim and checks physics, sensors, SLAM, Nav2 and MoveIt against ground truth.

[CI](.github/workflows/ci.yml) builds, lints and runs tiers 1 and 2 on every pull request. Tier 3 needs an RTX GPU, so it runs locally only, and the pull-request template asks for its results.

## Known limitations

- **Isaac Sim 6.2.0 only.** Two workarounds for `isaacsim.ros2.control` 0.1.6 (library prefix order, URDF pruning) live in `ffw_isaac_bringup/isaac/` ([ADR-0001](docs/decisions/0001-control-backend.md)).
- **Cameras are off.** The head and wrist cameras aren't simulated yet.
- **MoveIt sees no world geometry.** There is no octomap, so plans don't avoid the table or walls. MoveIt checks self-collision, but Isaac doesn't.
- **The arms hold against gravity with a spring.** Position drives have no integral term, so a loaded shoulder rests about 0.012 rad below its target.
- **The wheels collide as spheres**, not the URDF's flat cylinders, which scrubbed when turning in place ([isaac-sim.md](docs/guides/isaac-sim.md#measured-behaviour)).
- **Each lidar renders a full turn**, and `laser_filters` crops it to 270°: Isaac 6.2.0 publishes nothing from a partial rotary window ([ADR-0002](docs/decisions/0002-lidar-fov-crop.md)).
- **Simulator tests run locally only.** CI builds, lints and runs the tests that need no GPU.

## Repository layout

```text
aiworker-pkgs/
├── workspace/
│   ├── src/
│   │   ├── ffw_isaac_bringup/        Isaac app, robot import, worlds, bring-up launch, mock hardware
│   │   ├── ffw_isaac_navigation/     SLAM, AMCL, Nav2 config and launch, saved maps
│   │   ├── ffw_isaac_moveit_config/  MoveIt 2 config and launch
│   │   ├── ai_worker/                ROBOTIS upstream (git submodule, read-only)
│   │   └── deps/                     pinned upstream dependencies (vcs import, not committed)
│   ├── deps.repos                    the pinned dependency list
│   └── assets/                       cached robot USD (generated, not committed)
├── scripts/
│   ├── setup.sh                      one-time machine setup
│   ├── dev.sh                        build, test, lint, doctor
│   ├── sync-upstream.sh              move to a new ai_worker commit
│   ├── lib/env.sh                    the environment every command needs
│   └── demos/                        one-command demos
├── docs/
│   ├── architecture.md               design and invariants
│   ├── guides/                       how-to guides (table above)
│   ├── decisions/                    ADRs
│   └── media/                        diagrams and images
├── .github/                          CI workflow, CI image, issue and PR templates
├── CLAUDE.md                         working rules for contributors
└── CHANGELOG.md
```

## License

Apache-2.0, like `ai_worker`. See [LICENSE](LICENSE).

The [nav_rooms](docs/guides/nav-rooms.md) download contains no NVIDIA SimReady content: it loads the props from NVIDIA's Isaac Sim content server, under NVIDIA's terms.
