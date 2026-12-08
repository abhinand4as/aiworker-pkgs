# CLAUDE.md

Working rules for Claude Code in this repository. Design: `docs/architecture.md`.
Work order: `docs/implementation-plan.md` (one phase per branch/PR). Decisions: `docs/decisions/`.

## What this repo is

ROS 2 Jazzy packages that run the ROBOTIS AI Worker FFW-SG2 in **Isaac Sim 6.2.0**, with mapping,
Nav2 navigation and MoveIt 2. ROBOTIS's `ai_worker` is a git submodule at
`workspace/src/ai_worker` (branch `jazzy`); our packages are `ffw_isaac_bringup`,
`ffw_isaac_navigation`, `ffw_isaac_moveit_config` under `workspace/src/`.

Control runs in Isaac's in-process Controller Manager (`isaacsim.ros2.control`) with upstream's
controller YAML merged with our overlay (ADR-0001, accepted). Two Isaac 6.2.0 workarounds live in
`isaac/` (prefix order, URDF pruning); see the ADR before touching them.

## Environment

- Host install, no container. Ubuntu 24.04, ROS 2 Jazzy at `/opt/ros/jazzy`.
- Isaac Sim **6.2.0 only** at `$ISAACSIM_PATH` (default `~/apps/robotics/isaacsim`). Do not add
  code paths for other Isaac versions.
- Always `source scripts/lib/env.sh` first: it sources `/opt/ros/jazzy` **and** the workspace
  overlay, sets `ISAACSIM_PATH` and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`. Isaac must start from
  such a shell so its Controller Manager can load `ffw_swerve_drive_controller` from the overlay.
- Run Isaac code only through `$ISAACSIM_PATH/python.sh`.
- Never press Stop in the Isaac UI during a run: it destroys the Controller Manager. Restart the
  launch instead.

## Commands

```bash
source scripts/lib/env.sh
./scripts/dev.sh build            # colcon build --symlink-install (our packages + deps)
./scripts/dev.sh test             # all tests except label "simulator"
./scripts/dev.sh test-sim [pkg]   # simulator suites; needs Isaac 6.2.0 + GPU
./scripts/dev.sh lint             # ruff + clang-format (+ clang-tidy label)
./scripts/dev.sh format
./scripts/dev.sh doctor           # environment sanity check
ros2 run ffw_isaac_bringup import_robot          # URDF -> USD (cached)
ros2 launch ffw_isaac_bringup bringup.launch.py  # sim + controllers + rviz
ros2 launch ffw_isaac_bringup robot.launch.py hardware:=mock   # no simulator
```

## Hard rules

1. Never edit `workspace/src/ai_worker` or `workspace/src/deps`. Adapt upstream at launch time
   (`ffw_isaac_bringup/description.py`, `controllers.py` merge + `config/controllers_isaac.yaml`).
2. Ownership invariants (architecture 3.1): only Isaac publishes `/clock`; only controllers command
   joints (Isaac scripts never set joint targets); `/joint_states` only from
   `joint_state_broadcaster`; `/robot_description` only from robot_state_publisher
   (`publishRobotDescription: false`); Isaac graphs publish no TF; one controller per joint; one
   `/cmd_vel` writer.
3. Every ROS node here uses `use_sim_time: true`. Tests enforce it.
4. Drive gains in `config/isaac/drive_gains.yaml` must suit each joint's controller interface
   (stiffness > 0 for position; stiffness 0 + damping > 0 for velocity). Isaac offers all three
   command interfaces on every driven joint and none on mimic followers (ADR-0001). Keep
   `test_gains_interfaces` passing. YAML is per radian; USD angular drives are per degree;
   convert only in `gains.py`.
5. Isaac API calls live only in `ffw_isaac_bringup/isaac/`; extension and OmniGraph node ids only
   in `isaac_api.py` / `node_types.py`. Verify every Isaac name on the installed 6.2.0 (Node
   Library, `og` registry, `standalone_examples/`) and note "verified on Isaac Sim 6.2.0". Do not
   trust memory for Isaac APIs.
6. Tunable numbers go in YAML under `config/`, with units.
7. Do not raise a test timeout or threshold to make a flaky test pass without finding the cause;
   a changed threshold carries the measured value in a comment.
8. Ask before anything marked [DECIDE] in the plan, before adding a dependency not in the
   architecture, and before changing a public topic name or launch argument.

## Style

- Python: ruff (`ruff.toml`), line length 100, double quotes, type hints on public functions.
  Module docstrings say why the module exists. Comments explain reasons, not mechanics.
- Launch files: compute in `OpaqueFunction`, validate inputs, fail early with a clear message.
- C++ (none planned): root `.clang-format`/`.clang-tidy`, C++20, `aiw_target_defaults()`.
- Commits: Conventional Commits with package scope, e.g.
  `feat(ffw_isaac_bringup): host the controller manager in Isaac`,
  `build(ai_worker): move to 6e9f531`.
- Update the package `README.md` in the same change as launch args, topics or behaviour.

## Tests

- Tier 1 (pure Python, contract tests) and tier 2 (`mock` label, `ros2_control_node` + mock
  components) run in CI. Tier 3 (`simulator` label, `RESOURCE_LOCK isaac_sim`) runs locally only.
- Contract tests catch upstream drift; when one fails after an upstream bump, fix our side or stop
  and report. Never weaken a contract silently.
