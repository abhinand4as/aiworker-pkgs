# Running the SG2 in Isaac Sim

How the simulated FFW-SG2 is started, what it publishes, how well it drives and tracks, and what
to check when something is off. Isaac Sim **6.2.0 only**. Design background:
[architecture 7.1](../architecture.md#71-ffw_isaac_bringup); first-time setup:
[getting-started.md](getting-started.md).

## Environment: why the shell matters

```bash
source scripts/lib/env.sh      # /opt/ros/jazzy + workspace overlay + ISAACSIM_PATH + Fast DDS
./scripts/dev.sh doctor        # should end with 0 fail
```

Isaac runs ROS 2 inside its own process: the Controller Manager (`isaacsim.ros2.control`) and the
ROS bridge load system Jazzy libraries, and pluginlib finds controllers through
`AMENT_PREFIX_PATH`. `ffw_swerve_drive_controller` exists only in our overlay, so Isaac must start
from a shell where both `/opt/ros/jazzy` and the overlay are sourced. `sim.launch.py` passes its
environment on to Isaac, and `sim_app.py` prints `AMENT_PREFIX_PATH` at start. From an unsourced
shell the manager comes up without the swerve plugin and the spawner fails.

Isaac also prepends its bundled ROS builds to that path when the Controller Manager backend
loads; `sim_app.py` moves them back behind the sourced ones ([ADR-0001](../decisions/0001-control-backend.md)).

## Robot USD

```bash
ros2 run ffw_isaac_bringup import_robot          # ~20 s on a miss, instant on a hit
ros2 run ffw_isaac_bringup import_robot --force  # re-import anyway
```

The USD is cached by content under `workspace/assets/usd/ffw_sg2_rev1_follower/` and rebuilt
automatically by the launch when the URDF, meshes, importer, `import_robot.py` or
`physics.yaml`'s `asset` section change. Drive gains are not in the USD: the sim app applies
`config/isaac/drive_gains.yaml` before Play, so tuning them never re-imports. Details:
[`ffw_isaac_bringup` README, "Robot USD"](../../workspace/src/ffw_isaac_bringup/README.md#robot-usd).

## Starting it

```bash
ros2 launch ffw_isaac_bringup bringup.launch.py                        # test_arena, Isaac UI + RViz
ros2 launch ffw_isaac_bringup bringup.launch.py teleop:=true headless:=true
ros2 launch ffw_isaac_bringup bringup.launch.py spawn:=table            # facing the table
ros2 launch ffw_isaac_bringup bringup.launch.py world:=empty            # ground plane only
```

`SIM READY` in the log means the Controller Manager is configured; the spawners then activate the
six controllers (about 35 s from launch with a cached USD). `ros2 control list_controllers` shows
them all `active`.

**Never press Stop in the Isaac UI.** Stop destroys the in-process Controller Manager, and Play
does not bring it back. Stop the launch with Ctrl-C and start it again.

## Worlds

| World | Content | Spawn presets (`config/isaac/spawn.yaml`, `spawn:=`) |
|---|---|---|
| `test_arena` (default) | 12 x 10 m, walls, an inner wall with a 1.2 m doorway, four obstacles, a 0.75 m table with three graspable objects | `default` (-3, 0) facing the inner wall; `table` 0.6 m from the table |
| `empty` | ground plane and lights | `default`: origin |

`world:=<path or URL>` loads any other USD, including environments from NVIDIA's 6.2 asset
server; the robot starts at the origin unless `spawn_x/y/yaw` say otherwise. Details, the arena
layout and its generator: [`worlds/README.md`](../../workspace/src/ffw_isaac_bringup/worlds/README.md).

## What Isaac publishes

| Topic | Rate (sim time) | Notes |
|---|---|---|
| `/clock` | 200 Hz, every physics step | the only time source; every node runs with `use_sim_time: true` |
| `/joint_states`, `/odom`, TF `odom -> base_link` | 100 Hz | from the controllers inside Isaac (`update_rate` 100) |
| `/isaac/ground_truth/odom` | 200 Hz | the base's true pose and twist; for tests and RViz only, never TF |
| `/isaac/scan_left_full`, `/isaac/scan_right_full` | 10 Hz | RTX lidars, full turn (960 beams); cropped in ROS to `/scan_left`, `/scan_right` (721 beams, +/-135 deg), merged into `/scan` ([ADR-0002](../decisions/0002-lidar-fov-crop.md)) |
| `/imu` | 200 Hz | `imu_link`; linear acceleration includes gravity |

Ground truth is the pose relative to where the robot spawned, which is also where
`swerve_drive_controller` starts `/odom`, so both carry frame `odom` and compare directly. In
RViz (`config/rviz/bringup.rviz`) ground truth is the green arrow trail and `/odom` the red one:
they should overlap while driving. `/scan` is drawn in amber: with fixed frame `odom` it should
outline the arena and stay put while the robot drives (it moves only as far as `/odom` drifts).

Sensors are defined in `config/isaac/sensors.yaml`. Isaac 6.2.0 publishes nothing from a rotary
lidar whose valid window is narrower than 360 deg, so each lidar scans a full turn and a
`laser_filters` chain crops it to upstream's 270 deg ([ADR-0002](../decisions/0002-lidar-fov-crop.md)).
Two RTX behaviours to know: a scan with no return at all is not published, and a beam with no
return reads -1 (the crop filter turns it into +inf).

`/clock` ticks on physics steps, not app frames. On app frames (~60 Hz) the controllers' stamps
were quantised to 15-20 ms and repeated (300 `/joint_states` messages, 180 distinct stamps in
3 s), which would show up as TF jitter in Nav2.

## Measured behaviour

Dev machine: RTX 5070 Ti Laptop GPU, Isaac Sim 6.2.0-rc.14, headless, physics 200 Hz CPU,
`world:=empty` unless the row says `test_arena`. Numbers come from the tier-3 suites (`./scripts/dev.sh test-sim ffw_isaac_bringup`),
which print each value and write it to `<run_dir>/results.json`.

| What | Measured | Criterion (test) |
|---|---|---|
| Real-time factor, idle | 0.99 (`empty`) and 0.97-0.98 (`test_arena`) with the two lidars rendering; 1.23-1.31 in `empty` before them (Phase 5) | — (`test_sim_topics`, `test_scan_pipeline` report it) |
| `/joint_states` | 100 Hz, all 31 movable joints | >= 50 Hz (`test_sim_topics`) |
| Base height while idle | 0.0000 m span over 10 s | < 0.01 m |
| `vx` 0.3 m/s for 5 s | 1.496 m (want 1.5) | within 15 %, drift < 0.10 m / 0.10 rad (`test_swerve_drive`) |
| `vy` 0.2 m/s for 5 s | 1.000 m (want 1.0) | same |
| `wz` 0.5 rad/s for 5 s | 2.498 rad (want 2.5) | same |
| 2 x 2 m square at 0.3 m/s, `/odom` vs truth | 0.50-0.88 % over six runs | < 5 % of 8 m (`test_odom_drift`) |
| Arm JTC goal, worst joint | 0.0109-0.0112 rad (`arm_*_joint2`, gravity-loaded shoulder) | < 0.02 rad (`test_arm_tracking`) |
| Lift JTC goal | 0.0028 m | < 0.005 m |
| Gripper mimic followers | 0.0278-0.0358 rad worst | within 0.05 rad in 2 s (`test_gripper_mimic`) |
| `/scan_left`, `/scan_right` (`test_arena`) | 10.00 Hz, 721 beams, +/-135.0 deg | 10 +/- 1 Hz (`test_scan_pipeline`) |
| `/scan` | 10.00 Hz, `base_link` | >= 9 Hz |
| Arena walls from the default spawn (ahead/behind/left/right) | 3.898-3.901 / 2.997-2.999 / 5.000-5.001 / 4.999-5.000 m (want 3.9 / 3.0 / 5.0 / 5.0) | +/- 0.05 m |
| Nearest `/scan` point to the footprint | 2.570 m (the nearest wall: no self-returns) | > 0.25 m |
| Range ahead after a 1 m drive vs ground truth | 1.042 m shorter for 1.043 m travelled | +/- 0.05 m |
| `/imu` at rest | 200.0 Hz, z 9.810 m/s^2, gyro < 0.0031 rad/s | >= 180 Hz, 9.81 +/- 0.1 |

Known limitations:

- **The wheels collide as spheres.** The URDF's wheels are flat 5 cm cylinders; with the axle
  pointing at the turning centre their inner and outer tread edges need ground speeds ~9 % apart,
  so they scrubbed and the base turned ~11 % short in place (2.20 of 2.5 rad), with occasional
  wheel-speed spikes that put 4 % of drift into `/odom` over the square. Wheel damping and
  friction did not change it. The importer now replaces each cylinder with a sphere of the same
  radius (`physics.yaml` `wheel_collider`; `shape: cylinder` restores the URDF shape for
  comparison). On flat ground the contact is the same point under the axle; against an obstacle
  at wheel height the sphere reaches 6 cm further sideways than the tread.
- **The robot never sleeps.** At rest on spheres PhysX would put the articulation to sleep
  within 0.6 s; `physics.yaml` `articulation.sleep_threshold: 0` keeps it awake for the
  controllers.
- **The swerve controller waits for its modules.** Before the wheels turn, every module's
  steering must be within `steering_alignment_start_angle_error_threshold` (0.01 rad) of its
  target, and a module whose wheel direction flips first decelerates, steers and re-accelerates.
  A command that re-orients the modules starts 0.25-0.75 s late. That is upstream's controller,
  the same on the real robot.
- **The arms hold against gravity with a spring.** Position drives have no integral term, so a
  loaded joint rests slightly below its target (load / stiffness). Arm DY-80 stiffness was raised
  to 1500 N·m/rad (Phase 4), the lift to 100000 N/m (Phase 5) and the DY-70 elbow/forearm joints
  to 1500 N·m/rad (Phase 8: the forearm held horizontal at MoveIt's `ready` sagged 0.027 rad) to
  keep that within the JTC tolerances above.

## Tuning

Change only YAML, each change with a comment saying what it fixed and the measured effect:

| File | What lives there |
|---|---|
| `config/isaac/drive_gains.yaml` | joint drive stiffness/damping/limits, per radian (per metre for the lift) |
| `config/isaac/physics.yaml` | `asset`: baked into the USD (mimic, base collider, wheel collider and material, solver, sleep); `scene`: physics rate, gravity, ground material |
| `config/controllers_isaac.yaml` | overrides of upstream's controller YAML (merged at launch) |

A position-commanded joint needs stiffness > 0; a velocity-commanded one stiffness 0 and damping
> 0 (`test_gains_interfaces`). After a change, run the suite it affects:

```bash
./scripts/dev.sh build ffw_isaac_bringup
./scripts/dev.sh test-sim ffw_isaac_bringup          # all tier-3 suites, about 6.5 min
cd workspace && colcon test --packages-select ffw_isaac_bringup --ctest-args -R test_swerve_drive
```

Each suite starts its own Isaac; never run two at once (they share the ROS graph). Check with
`pgrep -fa sim_app.py` that no simulator is left over before measuring anything.

## Troubleshooting

| Symptom | First checks |
|---|---|
| No `/clock` in ROS | Isaac started from a terminal with `scripts/lib/env.sh` sourced? same `ROS_DOMAIN_ID`? `SIM READY` in the log? |
| `/controller_manager` missing | `ROS2ControlManager` setup error is latched: read the Isaac log, fix YAML/USD, restart the launch (not Stop/Play) |
| `swerve_drive_controller` fails to load | overlay sourced in the launching shell? (`sim_app.py` prints `AMENT_PREFIX_PATH`); [ADR-0001](../decisions/0001-control-backend.md) |
| A controller rejects its interfaces | wrong drive class in `drive_gains.yaml` (position needs stiffness > 0; velocity needs stiffness 0) |
| Robot sinks or jitters | solver iterations, base collider (`physics.yaml` `asset`), gain units (YAML per radian, USD per degree; only `gains.py` converts) |
| Base drifts or spins | steering gains, wheel friction, the swerve controller's alignment thresholds; compare `/odom` with `/isaac/ground_truth/odom` in RViz |
| Base starts late after a direction change | expected: module alignment and wheel reversal (above) |
| Arm rests below its target | gravity sag: raise that group's stiffness (and damping by the square root of the ratio) |
| Only one gripper finger moves | `PhysxMimicJointAPI` missing on followers: `import_robot --force` |
| No `/isaac/ground_truth/odom` | Isaac log: "OnSimulationStep node detected in a non on-demand Graph" means a physics-step graph lost its on-demand pipeline (`isaac/graphs.py`) |
| Odd numbers in a measurement | a second simulator still running: `pgrep -fa sim_app.py`, then kill it |
| Everything stopped after pressing Stop | expected: the Controller Manager is torn down; restart the launch |
| No `/isaac/scan_*_full` | the timeline must have a range (`sim_app.py` logs when it authors one); a world with nothing within 20 m of the lidar plane (0.344 m) publishes no scan at all; headless still renders, but check `nvidia-smi` |
| `/isaac/scan_*_full` but no `/scan_left` | `ros-jazzy-laser-filters` installed? the `lidar_*_fov_crop` nodes in the launch log |
| `/scan` in RViz or a script shows nothing | `/scan` is best-effort (sensor-data QoS); subscribe best-effort |
| `/scan` shows the robot itself | the crop bounds (`sensors.yaml` `fov_deg`): each lidar's rear ~67 deg looks into the body |
| Nav2 TF timeouts (Phase 7) | a node without `use_sim_time: true` |
