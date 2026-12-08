# Worlds

`world:=` on `bringup.launch.py` / `sim.launch.py` takes a name from this directory, a USD file
path, or a URL. The default is `test_arena`.

| World | Content | Spawn presets (`config/isaac/spawn.yaml`, `spawn:=`) |
|---|---|---|
| `test_arena` | 12 x 10 m interior, 2.5 m walls; inner wall at x = 1 m with a 1.2 m doorway; four obstacles (crate, cabinet, pillar, drum); a 0.75 m table with a 5 cm cube, a 6 cm cylinder and a 4 x 4 x 10 cm box (dynamic, 0.10-0.12 kg) | `default`: (-3, 0), facing the inner wall 3.9 m ahead. `table`: (3.1, 2.5), base_link 0.6 m from the table's near edge, facing it |
| `empty` | ground plane and lights | `default`: origin |

Both are text USD, Z up, metres. Neither has a physics scene: `isaac/sim_app.py` authors it from
`config/isaac/physics.yaml` and binds the ground material to `/World/Ground`.

## `test_arena` is generated

`test_arena.usda` is written by [`tools/build_test_arena.py`](../tools/build_test_arena.py); edit
the script, not the file, then:

```bash
python3 workspace/src/ffw_isaac_bringup/tools/build_test_arena.py           # rewrite
python3 workspace/src/ffw_isaac_bringup/tools/build_test_arena.py --check   # what CI checks
```

`test_worlds` (tier 1) fails when the file is stale, when `spawn.yaml` disagrees with the
generator's spawn points, or when a spawn footprint comes within 1 m (`default`) or 0.3 m
(`table`) of anything. Every obstacle reaches above the lidar plane (0.344 m), so `/scan` sees
it; the table top does not (only its legs show in `/scan`). `test_scan_pipeline` takes the
expected wall ranges from the generator.

Layout, top view (x east, y north):

```text
 y=5  +-------------------------------+------------------+
      |  crate                        |                  |
      |                               D  table           |
      |                               D  (objects)       |
      |        S ->                   |                  |
      |                               |                  |
      |  cabinet        pillar        |   drum           |
 y=-5 +-------------------------------+------------------+
     x=-6                           x=1.0              x=6
```

`S`: `default` spawn. `D`: the doorway, in line with the table, so the robot can drive from the
west room through the door to the `table` spawn.

## Environments from NVIDIA's asset server

Any USD on the Isaac Sim 6.2 asset root can be used as a world, e.g. an environment under
`Isaac/Environments/` (browse them in the Isaac UI's asset browser):

```bash
ros2 launch ffw_isaac_bringup bringup.launch.py \
  world:=https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.2/Isaac/Environments/Grid/default_environment.usd \
  spawn_x:=0.0 spawn_y:=0.0 spawn_yaw:=0.0
```

- The asset root is what Isaac's `isaacsim.storage.native.get_assets_root_path()` returns on
  6.2.0 (shown above). The first launch downloads the environment; later ones use Isaac's cache.
- The sim app opens a URL as the only sublayer of a new local stage, so the robot, sensors and
  graphs are authored locally; the world's prim paths, up axis and units are kept.
- Worlds without a spawn.yaml entry start the robot at the origin with all joints at 0; move it
  with `spawn_x/y/yaw` (`spawn:=` other than `default` is refused). Check that the origin is free
  floor at z = 0 first.
- Worlds without `/World/Ground` keep their own floor material; `physics.yaml`'s
  `ground_material` is not applied (the log says so).
- RTX publishes no scan with zero returns: in a world with nothing within 20 m of the lidar plane
  (NVIDIA's Grid environment, or `empty`), `/scan_left`, `/scan_right` and `/scan` stay silent.
- Verified on Isaac Sim 6.2.0 with `Isaac/Environments/Grid/default_environment.usd`: robot
  standing, six controllers active, `/imu` 200 Hz. These worlds are for demos and exploration;
  no test uses them.
