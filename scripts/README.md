# scripts

Host-side scripts, run from anywhere in the repository.

| Script | What it does |
|---|---|
| `setup.sh` | Idempotent host setup: apt packages, ruff (pipx, pinned), rosdep, the `ai_worker` submodule, `vcs import` of `workspace/deps.repos`, `rosdep install`. `--ci` for the CI container (also builds the CI image, `.github/ci/Dockerfile`), `--skip-apt` without sudo. |
| `dev.sh` | `build [pkg...]`, `test [pkg...]` (all but label `simulator`), `test-sim [pkg...]`, `lint`, `format`, `clean`, `doctor`. Sources `lib/env.sh` itself. |
| `sync-upstream.sh` | Move `ai_worker` to a ref (default: tip of `jazzy`), re-pin `workspace/deps.repos`, print changelog excerpts, then import, build and test. `--no-build` for a quick look. See [docs/guides/upstream-sync.md](../docs/guides/upstream-sync.md). |
| `lib/env.sh` | Source it in every terminal: `/opt/ros/jazzy` + the workspace overlay, `ISAACSIM_PATH`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`; reports the Isaac version. bash and zsh. |
| `lib/deps.sh` | The apt package list, the pinned ruff version and the supported Isaac version, shared by `setup.sh` and `dev.sh doctor`. |
| `demos/mapping.sh` | Isaac (test arena) + slam_toolbox + RViz + teleop; then `ros2 run ffw_isaac_navigation save_map`. Extra arguments go to `nav_sim.launch.py`. |
| `demos/navigation.sh` | Isaac (test arena) + AMCL on the committed map + Nav2 + RViz; goals from RViz. |
| `demos/moveit.sh` | Isaac (test arena, robot at the table) + move_group + RViz MotionPlanning. Extra arguments go to `moveit_sim.launch.py` (`hardware:=mock`: no simulator). |
| `demos/nav-and-moveit.sh` | One stack: Isaac (test arena) + AMCL + Nav2 + move_group + one RViz with the Nav2 panel and MotionPlanning (`demos/nav_and_moveit.launch.py`, `demos/nav_and_moveit.rviz`). Drive to the table, then plan the arms; the script's header lists the steps. |

Each demo is one `ros2 launch` process, so Ctrl-C stops all of it. The combined demo's launch file
lives here rather than in a package: navigation and MoveIt do not depend on each other, and a
package that owns combined runs arrives with the first application (architecture 4).

## Why Isaac must start from a sourced shell

Isaac Sim 6.2 uses its bundled ROS 2 Jazzy libraries when started without ROS sourced. The
in-process Controller Manager has to load `ffw_swerve_drive_controller` from our overlay, which is
built against `/opt/ros/jazzy`, so Isaac is always started after `source scripts/lib/env.sh`.
