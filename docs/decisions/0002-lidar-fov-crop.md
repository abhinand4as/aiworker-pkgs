# 0002. 270 deg lidars: simulate a full turn, crop in ROS

- Status: accepted
- Date: 2026-12-08
- Phase: 6

## Context

The SG2 has two 2D lidars (LakiBeam1). Upstream's Gazebo model gives each one 270 deg centred on
its link's +x, 720 samples, 0.05-20 m, 10 Hz, 0.01 m gaussian noise, publishing `/scan_left` and
`/scan_right` in `lidar_{l,r}_link`; `dual_laser_merger` turns them into `/scan` in `base_link`.
The plan (Phase 6, risk R8) asked for a 270 deg RTX lidar profile in Isaac Sim 6.2.0, time-boxed,
with "stock profile + angular crop in ROS" as the fallback.

Isaac 6.2.0's `ROS2RtxLidarHelper` reads a rotary lidar's valid azimuth window
(`omni:sensor:Core:validStartAzimuthDeg` / `validEndAzimuthDeg`) and would publish exactly the
270 deg sector. In practice no partial window publishes anything on this install. Probes on
2026-12-08 (Isaac Sim 6.2.0-rc.14, `isaacsim.sensors.rtx` 15.17.5, `omni.sensors.nv.lidar` 3.4.0,
RTX 5070 Ti Laptop), each lidar 0.344 m above the floor in `test_arena`, surrounded by walls, with
the same graph the sim app uses (`OnPlaybackTick` -> `RunOneSimulationFrame` ->
`IsaacCreateRenderProduct` -> `ROS2RtxLidarHelper`):

| Profile | Valid window | Published |
|---|---|---|
| bare `OmniLidar` (schema defaults, 128 channels) | 0-360 | yes, ~10 Hz |
| ours: 1 emitter, 0.375 deg, 10 Hz | 0-360 | yes, 10 Hz |
| ours | 45-315 (CCW, offset 180) | nothing, as `laser_scan` or `point_cloud` |
| ours | 44.9999-315.0001 (NVIDIA's endpoint epsilons), offsets 180 / 90 / 0 | nothing |
| ours | 46-314 | nothing |
| NVIDIA's `SICK_TiM781.usda` rotary profile, attributes copied verbatim | 44.9999-315.0001 | nothing |
| NVIDIA's `SICK_TiM781_SolidState.usda` (811 explicit rays) | — | nothing |

The log shows the same warnings with and without output ("Multi-tick is enabled but motion BVH
is not active"), so nothing in it explains the difference. Spending more time inside the
renderer was out of the plan's time-box.

Two other facts came out of the same work and shape the result:

- RTX encodes "no return" as -1 (3-4 single-beam dropouts per cropped scan in `test_arena`, and
  the rear ~67 deg of each full turn, which looks into the robot body).
- A scan with no return at all is not published (one horizontal beam in a world with nothing
  within 20 m: `worlds/empty.usda`, or NVIDIA's Grid environment).

## Options

1. **Keep debugging the 270 deg profile** (renderer settings, motion BVH, other scan types).
   Would match the plan's first choice and save two ROS nodes. Open-ended; even NVIDIA's shipped
   profiles fail, so the cause is probably in this Isaac release.
2. **Full turn in Isaac, crop with `laser_filters`** (the plan's fallback). Each lidar scans 360
   deg on an Isaac-only topic; a `scan_to_scan_filter_chain` per lidar keeps [-135, +135] deg
   and publishes the public topic. Standard, configurable, one apt package
   (`ros-jazzy-laser-filters`). Costs a node per lidar and ~1/3 more rays rendered.
3. **Full turn, crop in our own node.** Same effect without the dependency, but custom code for
   something a standard package does.

## Decision

Option 2. Isaac publishes `/isaac/scan_left_full` and `/isaac/scan_right_full` (960 beams,
0.375 deg, 10 Hz). `robot.launch.py` runs one `laser_filters` chain per lidar:

1. `LaserScanAngularBoundsFilter` keeps [-135, +135] deg. Its bounds are padded by half a beam,
   because 2.0.10 drops a beam that sits exactly on a bound (unpadded: 719 beams, +/-134.625 deg).
2. `LaserScanRangeFilter` with the message's range limits replaces out-of-range values (RTX's -1)
   with +inf, REP 117's "nothing within range", as Gazebo reports it.

`/scan_left` and `/scan_right` then carry 721 beams over [-135, +135] deg in their lidar frames,
the same span and frames as upstream's Gazebo sensors (Gazebo: 720 samples at 0.3755 deg; rotary
ticks must divide a full turn, so 0.375 deg). Numbers live in `config/isaac/sensors.yaml`;
`ffw_isaac_bringup/sensors_spec.py` computes both the Isaac profile and the filter chain.

## Consequences

- Public topics are unchanged from the architecture: `/scan_left`, `/scan_right`, `/scan`. The
  full-turn topics are Isaac-internal (`/isaac/...`, like the ground truth) and read only by the
  filters.
- New apt dependency `ros-jazzy-laser-filters` (`scripts/lib/deps.sh`, `package.xml`,
  architecture section 5). `hardware:=mock` starts no filters: there are no scans without Isaac.
- `test_scan_pipeline` checks the cropped scans (rate, beams, span, frames), the walls of
  `test_arena` at their expected ranges, no self-returns, and that scans track motion;
  `test_sensors_spec` pins the profile and filter arithmetic.
- A world with nothing within 20 m of the lidar plane gets no scans at all (above); every
  shipped world with walls is unaffected. Documented in `worlds/README.md` and the Isaac guide.
- Revisit when an Isaac release publishes a partial rotary window: then set the window in
  `sensors_spec.omni_lidar_attributes`, drop the angular filter, and keep the range filter.
