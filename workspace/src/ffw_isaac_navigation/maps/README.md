# Maps

One occupancy map per committed world, named after it (`<world>.{pgm,yaml}`), used by
`mode:=localization` when `map:=` is not given.

**Maps here are in the world frame.** slam_toolbox's map frame is wherever the robot stood when
mapping started; `scripts/save_map` moves the saved origin by that start pose (the spawn pose from
`ffw_isaac_bringup`'s `config/isaac/spawn.yaml`, or `--spawn-x/--spawn-y`). So map coordinates
are Isaac world coordinates, and any spawn pose is directly AMCL's initial pose. Nav2 map files
cannot rotate, so mapping must start at yaw 0 (`save_map` refuses otherwise).

| Map | Built |
|---|---|
| `test_arena` | 2026-12-09 by `test_slam_map`'s scripted drive from the `default` spawn (-3, 0, 0) through both rooms, saved by `save_map`: 241 x 202 cells at 0.05 m, origin (-6.048, -5.067); 113.7 m^2 known, 96 % of occupied cells within 0.1 m of an arena solid, doorway fully free |

Rebuild a map after changing its world (`tools/build_test_arena.py`):

```bash
ros2 launch ffw_isaac_navigation nav_sim.launch.py mode:=mapping teleop:=true
ros2 run ffw_isaac_navigation save_map          # writes here (symlink install)
```

or run `test_slam_map` and copy `test_arena.{pgm,yaml}` from its run directory.
