# Changelog

All notable changes to this repository. Format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); versions follow
[Semantic Versioning](https://semver.org/). Each release records the `ai_worker` commit and the
Isaac Sim version it was tested against.

## [Unreleased]

Upstream: `ai_worker` `6e9f531` (`jazzy`, ffw 2.3.6). Dependencies pinned in
`workspace/deps.repos`: `dynamixel_hardware_interface` `1172ab0`, `robotis_hand` `7730b76`,
`robotis_interfaces` `f1943be`, `cyclo_control` `878eff0`.

### Added

- `ffw_isaac_bringup` (Phase 2): `robot_spec`, `description` (`for_rsp`, `for_import`,
  `for_mock`, `validate`), `controllers` (merge of upstream controller YAML with
  `config/controllers_isaac.yaml`, merging upstream's repeated `/**:` keys as ROS does),
  `robot.launch.py` (`hardware:=isaac|mock`, `rviz`, `teleop`), `rviz.launch.py`,
  `wait_for_sim.py`; tier-1 contract tests and tier-2 `mock` tests (all controllers active;
  swerve `/cmd_vel` -> `/odom`).
- `ai_worker` as a submodule at `workspace/src/ai_worker` (branch `jazzy`), and
  `workspace/deps.repos` with every upstream dependency pinned to a SHA.
- `scripts/sync-upstream.sh`: moves the submodule, re-pins `deps.repos`, prints the changelog
  excerpts that matter, then imports, builds and tests.
- `dev.sh build` always builds the upstream packages we consume; `dev.sh doctor` checks the
  `deps/` checkouts against their pins.
- Guides: `docs/guides/getting-started.md`, `docs/guides/upstream-sync.md`.

- Repository scaffold: lint configuration (ruff, clang-format, clang-tidy), shared CMake
  (`workspace/cmake/aiw_common.cmake`), `scripts/setup.sh`, `scripts/dev.sh`,
  `scripts/lib/env.sh`, CI on `ros:jazzy`, PR and issue templates, VS Code settings.
- Architecture, implementation plan, `CLAUDE.md`, ADR template.

### Fixed

- `dev.sh doctor` misread `git submodule status` (leading space stripped), reporting an in-sync
  submodule as differing.
- `setup.sh` imported `deps.repos` with `--skip-existing`, so existing checkouts ignored new pins.
