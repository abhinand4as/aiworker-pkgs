# Navigation testing in nav_rooms

`nav_rooms` is a larger test world than the built-in `test_arena`. It's a closed building of 24 x 16 m with no roof:

- 8 rooms and a corridor
- 10 doors, 1.0 to 2.4 m wide
- 44 SimReady obstacles (sofas, cabinets, lockers, crates, drums, bins, barriers)

It comes with a Nav2 map and a script that drives the SG2 to a goal in every room. It isn't part of this repository: you download it separately (3 MB).

![nav_rooms: eight rooms off one corridor, furnished with SimReady props](../media/nav_rooms_overview.jpg)

| | |
| --- | --- |
| Download | [nav_rooms_v1.1.0.zip](https://drive.google.com/file/d/1rsZCdJbv6rXz5I-XugUCZgv0hxuDUT2x/view?usp=sharing) (Google Drive, 3.0 MB) |
| SHA-256 | `7cae670cb66db7cf06b1737ac7dddf362ff7ff194d144075bce22ea2d5745601` |
| Needs | this repository built (see [Getting started](getting-started.md)), Isaac Sim 6.2.0, and internet access the first time the world loads |
| Tested | aiworker-pkgs `main` (Nav2 with heading critics), Isaac Sim 6.2.0, 2026-12-21: 9/9 goals reached |

## Contents

- [1. Download and unpack](#1-download-and-unpack)
- [2. Launch the world with Nav2](#2-launch-the-world-with-nav2)
- [3. Send goals](#3-send-goals)
- [4. Build your own map (optional)](#4-build-your-own-map-optional)
- [5. Work offline (optional)](#5-work-offline-optional)
- [The layout](#the-layout)
- [Troubleshooting](#troubleshooting)

## 1. Download and unpack

Download the zip from the link above, or from a shell:

```bash
mkdir -p ~/isaac_assets && cd ~/isaac_assets
curl -L -o nav_rooms_v1.1.0.zip \
  "https://drive.google.com/uc?export=download&id=1rsZCdJbv6rXz5I-XugUCZgv0hxuDUT2x"
echo "7cae670cb66db7cf06b1737ac7dddf362ff7ff194d144075bce22ea2d5745601  nav_rooms_v1.1.0.zip" | sha256sum -c
unzip nav_rooms_v1.1.0.zip          # -> ~/isaac_assets/nav_rooms/
```

`sha256sum -c` must print `OK`. Any folder works; the rest of this guide uses `~/isaac_assets/nav_rooms`.

You get:

| Path | What it is |
| --- | --- |
| `simready_usd/nav_rooms.usda` | the world; pass it as `world:=` |
| `maps/nav_rooms.yaml` | Nav2 map in the world frame (0.05 m cells); pass it as `map:=` |
| `tools/nav_check.py` | drives to all 9 goals and reports the result |
| `docs/floor_plan.png` | rooms, door widths, spawn and goals |
| `README.md` | full description, SimReady validation, how to change the layout |

The obstacles aren't in the zip. `nav_rooms.usda` references NVIDIA's SimReady props on the Isaac Sim 6.2 content server, and Isaac downloads them on first load. For a copy that works offline, see [step 5](#5-work-offline-optional).

## 2. Launch the world with Nav2

From the repository root:

```bash
source scripts/lib/env.sh
E=~/isaac_assets/nav_rooms
ros2 launch ffw_isaac_navigation nav_sim.launch.py mode:=localization nav:=true \
  world:=$E/simready_usd/nav_rooms.usda map:=$E/maps/nav_rooms.yaml \
  spawn_x:=-8.0 spawn_y:=-4.6 spawn_yaw:=1.5708
```

This spawns the SG2 in the lobby (R5), facing the corridor. AMCL starts at the same pose, because the map is in the world frame.

**Wait until it's ready.** The first launch takes longer while Isaac downloads the props, about 12 s per prop type; later launches use Isaac's cache. Until Nav2 is active, RViz repeats `controller_server service not available` and `Message Filter dropping message`. That's normal. The stack is ready when this line has appeared twice (localization, then navigation):

```text
[lifecycle_manager_...]: Managed nodes are active
```

The robot then appears on the map in RViz.

**Other spawn poses.** Any free pose works. Pass the same `spawn_x`/`spawn_y`/`spawn_yaw` (yaw in rad) and AMCL follows them. The corridor's west end is `spawn_x:=-10.0 spawn_y:=-1.0 spawn_yaw:=0.0`.

## 3. Send goals

**From RViz.** Click **Nav2 Goal**, click a point on the map and drag to set the heading. On the way the SG2 faces its direction of travel; within about 1.5 m of the goal it may strafe.

**All rooms in one run.** In a second shell (sourced the same way), with the stack from step 2 running:

```bash
python3 ~/isaac_assets/nav_rooms/tools/nav_check.py
```

It sends the 9 goals in the order below and prints one line per goal, ending with `SUCCEEDED 9/9`. The run takes about 8 minutes of sim time. Each line gives the final error against Isaac's ground truth (`gt_error_m`) and AMCL's error (`amcl_vs_gt_m`). The results also go to `docs/nav_results.json` in the nav_rooms folder.

| Goal | Room | x, y (m) | Reached through |
| --- | --- | --- | --- |
| G_R1 | R1 Office | -8.0, 4.5 | D_R1 (1.0 m) |
| G_R2 | R2 Meeting room | -2.4, 6.2 | D_R2 (1.2 m) or D_R1_R2 (1.0 m) |
| G_R3 | R3 Storage | 1.1, 4.0 | D_R3 (1.1 m) |
| G_R4 | R4 Ward | 6.0, 6.0 | D_R4 (1.6 m) |
| G_R6 | R6 Exam room | -1.5, -6.0 | D_R6 (1.3 m) |
| G_R7 | R7 Break room | 2.6, -4.0 | D_R7 (1.4 m) or D_R7_R8 (1.15 m) |
| G_R8 | R8 Workshop | 9.6, -4.0 | D_R8 (1.8 m) |
| G_C1 | C1 Corridor | 10.5, -1.0 | none |
| G_R5 | R5 Lobby | -8.0, -4.6 | D_R5 (2.4 m) |

Measured on 2026-12-21: 9/9 succeeded, with final errors of 0.004-0.095 m, AMCL within 0.10 m of ground truth, and no recovery behaviours.

## 4. Build your own map (optional)

To test SLAM in this world, map it yourself instead of loading `maps/nav_rooms.yaml`. `save_map` only accepts a run that started at yaw 0, so spawn in the corridor facing east:

```bash
ros2 launch ffw_isaac_navigation nav_sim.launch.py mode:=mapping teleop:=true \
  world:=$E/simready_usd/nav_rooms.usda spawn_x:=-10.0 spawn_y:=-1.0 spawn_yaw:=0.0
```

Drive through every room with the teleop window. Then, from a second sourced shell:

```bash
ros2 run ffw_isaac_navigation save_map --name nav_rooms_slam \
  --spawn-x -10.0 --spawn-y -1.0 --spawn-yaw 0.0 --out-dir $E/maps
```

The saved map is in the world frame, like the supplied one, so you can pass it to step 2 as `map:=$E/maps/nav_rooms_slam.yaml`.

## 5. Work offline (optional)

Download the props once (1.5 GB) and rebuild the world with local references:

```bash
cd ~/isaac_assets/nav_rooms
python3 tools/fetch_props.py                                     # -> simready_usd/props/
$ISAACSIM_PATH/python.sh tools/build_nav_rooms.py --props local  # references ./props/... instead of URLs
```

Both builds place every prop identically; only the reference paths differ. The local build also passes SimReady rule AA.001, which requires every reference to be a relative path inside the package. The props are NVIDIA SimReady content under NVIDIA's licence (each package has its `LICENSE.txt`), so check that licence before you share a local copy.

## The layout

![nav_rooms floor plan: rooms, door widths, spawn and the nine goals](../media/nav_rooms_floor_plan.png)

Black is what the map sees between 0.1 and 2.0 m above the floor. Every obstacle shows at least 70 % of its outline at the SG2's lidar height (0.344 m), so AMCL and the costmaps see what the robot can hit. There are no tables or chairs with open legs.

To move rooms, doors, props or goals, edit `tools/layout.yaml` in the nav_rooms folder and rebuild. Its `README.md` lists the commands and the checks they run.

## Troubleshooting

| Symptom | Cause and fix |
| --- | --- |
| Rooms load without furniture, and Isaac logs errors resolving `https://omniverse-content-production...` paths | No internet on first load, so the props can't be downloaded. Connect once, or use [step 5](#5-work-offline-optional). The map still shows the obstacles, so Nav2 plans around props that aren't there. |
| `Managed nodes are active` never appears twice, or a test fails with "controllers not active" | Stale Fast DDS shared memory from an Isaac run that was killed. Stop the launch, then run `source /opt/ros/jazzy/setup.bash && fastdds shm clean` and relaunch. |
| The robot appears offset from the map in RViz | The spawn arguments differ from where AMCL started. Pass the same `spawn_x`/`spawn_y`/`spawn_yaw` you launched with, or use RViz **2D Pose Estimate**. |
| `nav_check.py` waits forever | It needs the stack from step 2 running, and a shell that sourced `scripts/lib/env.sh`. |
| `sha256sum -c` fails | The download is incomplete or isn't the zip (Google Drive sometimes serves a web page). Download it again from the browser link. |
