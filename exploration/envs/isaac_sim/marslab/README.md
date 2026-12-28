# SKiD-SLAM# on MarsLab

Multi-rover exploration (CUTE-Planner, GSAT traversability, SKiD-SLAM map fusion) on
[MarsLab](https://github.com/kimhoyun-robotair/MarsLab): NVIDIA Isaac Sim 5.1, Mars scenes, the NASA rovers, ROS 2 Jazzy.

This folder holds only what is specific to MarsLab (the MarsLab submodule, configs, launch files, scripts); the rest is
shared (overview, options and the shared nodes: [`exploration/README.md`](../../../README.md)). The containers mount
the repository root at `/ws`; this folder is `/ws/exploration/envs/isaac_sim/marslab`.

## Quick start

### 1. Requirements

- Linux with an RTX GPU, Docker and the NVIDIA container runtime (tested on 4x RTX 3090 and an RTX A6000).
- The `nvcr.io/nvidia/isaac-sim:5.1.0` image.
- Python 3 with PyYAML on the host (`sharp/fleet/config.py` reads the run and robot configs: `sudo apt install python3-yaml`).
- 0.7-1.9 GB per MarsLab scene (downloaded by `setup.sh`).
- For the GUI only: ROS 2 Jazzy RViz with `ros-jazzy-grid-map-rviz-plugin` on the host, or an X server for RViz in
  the Jazzy container.

### 2. Set up (once)

```bash
git clone --recursive -b skid-slam-sharp git@github.com:sparolab/SKiD-SLAM.git
cd SKiD-SLAM/exploration/envs/isaac_sim/marslab
ACCEPT_EULA=Y scripts/setup.sh                                  # read the Isaac Sim licence before setting ACCEPT_EULA
GSAT=1 ACCEPT_EULA=Y scripts/setup.sh                           # also the GSAT PyTorch venv (travel: gsat)
SCENES="main_crater mars_base" ACCEPT_EULA=Y scripts/setup.sh   # other scenes (default: jezero_plain main_crater)
```

`setup.sh` initialises the submodules, applies the MarsLab patches (`config/marslab/*.patch`), downloads the
scenes, starts two containers (`isaac_ct` = Isaac Sim, `jazzy_ct` = ROS 2 Jazzy) and builds the workspaces:
`cute_ws` (CUTE-Planner), `skid_ws` (SKiD-SLAM + SOLiD's FAST-LIO, Mars gravity),
and `gsat_ws`. It can be re-run after pulling. `APT_MIRROR=kr.archive.ubuntu.com` changes the
apt mirror. After moving the repository, delete the workspaces' `build/`, `install/`, `log/` and `gsat_venv/` and
run it again (the builds keep absolute paths).

### 3. Config

Every script reads its options from `config/run.yaml`; a run can override them with another file (`CONFIG=`, same
keys) or with environment variables (upper case). Every robot is a file in `config/robots/`.

```bash
scripts/run.sh                                  # config/run.yaml as it is
CONFIG=my_run.yaml scripts/run.sh               # a file with the keys to change, e.g. "fleet: 3" and "skid: 1"
FLEET=3 ROBOT=curiosity scripts/run.sh          # environment variables win over both
```

| Option | Values (default first) | |
|---|---|---|
| `scene` | `main_crater`, `jezero_plain`, `grand_canyon`, `mars_base` | MarsLab scene and its settings (`config/scenes/<scene>/`) |
| `robot` | `perseverance`, `curiosity`, `spirit`, `opportunity`, `h1`, `h1_mid360`, ... | `config/robots/<robot>.yaml` (see Robots; `h1`: a walking humanoid) |
| `fleet` | `1`, `2`, `3` | rovers `rover`, `rover2`, `rover3`; placement per scene in `config/scenes/<scene>/fleet_<n>.yaml` |
| `fleet_robots` | empty; e.g. `perseverance,h1,h1` | a robot per member, `rover` first; sets `fleet` and `robot` |
| `planner` | `cute` | CUTE-Planner |
| `travel` | `heuristic`, `gsat` | CUTE's traversability map (GSAT: `config/gsat/marslab_<scene>.pth`) |
| `odometry` | `fastlio`, `solid`, `gt` | FAST-LIO; FAST-LIO with SOLiD's loop closures; ground truth |
| `skid` | `0`, `1` | SKiD-SLAM map fusion over the rovers (`fleet` 2-3) |
| `lidar_source` | `raw`, `buffer`, `both` | the rovers' scans: the renderer's raw output, with point times (`isaac/raw_lidar.py`); MarsLab's publisher; raw plus MarsLab's on `lidar/points_buffer`. H1's scans always come from the raw output |
| `start` | empty; e.g. `0,0,0;1,-11,30;13,-7,-15` | starts as `x,y,yaw_deg` from the scene's start, one per robot, separated by `;` |
| `skid_odom` | `solid/odometry`, `fastlio/odometry` | the pose the map fusion reads: with SOLiD's loop closures within a robot, or without |
| `dds_large_shm` | `1`, `0` | `1`: Fast DDS shared memory that holds a whole lidar cloud (`config/fastdds_large_shm.xml`); raw scans need it |
| `rocks` | `0`, `1` | every rover registers rocks on its map while it explores (`rock_map` topic, `runs/rocks_<tag>_<rover>.json`; see Rocks) |
| `mission` | `explore`, `rocks` | `rocks`: robot 1 explores and registers rocks, the others look at their unseen sides (section 10) |
| `mission_s` | `0` | `mission: rocks`: its length [s] from the rover's first metre (0: open end) |
| `rover_route` | empty; a file | `mission: rocks`: robot 1 drives this recorded route (`config/scenes/main_crater/routes/`) instead of exploring |
| `alloc_method` | `outline`, `distance`, `nearest`, `none` | `mission: rocks`: how the others choose view points, for comparisons (compared in MARE only so far) |
| `sim_s` | `300` | exploration time of `explore.sh` (sim seconds) |
| `ros_domain_id`, `isaac_ct`, `jazzy_ct` | `73`, `marslab-isaac`, `marslab-jazzy` | ROS 2 domain and containers (give each user their own) |

`explore.sh` writes the options it ran with, and the robot file, to `runs/explore_<tag>_config.yaml`.

### 4. Run the simulator

Run every script from this folder, from the same host account (the stack uses its numeric user ID for Fast DDS
shared memory).

```bash
scripts/run.sh            # MarsLab headless with fleet x robot in scene; returns when the rovers are ready
scripts/stop.sh           # stop everything (MarsLab and any stack)
```

`LIVESTREAM=1` streams the viewport over WebRTC. Log: `runs/marslab.log`.

`CAPTURE=1 scripts/run.sh` (a fleet with a humanoid) lets `scripts/capture.sh` take path-traced pictures of the whole fleet:
`VIEW="AZIMUTH DISTANCE HEIGHT [FOV] [WxH]" scripts/capture.sh NAME` -> `runs/NAME.png`. The scene's sun is low; a daytime
picture needs `sun_elevation_deg` raised in the scene's config.

### 5. Odometry check

```bash
scripts/odometry.sh my_tag mixed     # FAST-LIO + SOLiD on rover (ROVER=rover2 ...) and a fixed drive vs ground truth
```

The fixed drive (`../../../sharp/fleet/tools/odom_check.py`, `mixed`: straight, arcs, a turn; `outback`: out and back) prints
the position RMSE, end error and yaw error of `fastlio/odometry` and `solid/odometry`; CSV in `runs/odom_<tag>_*.csv`.

### 6. Exploration

```bash
scripts/explore.sh my_tag 300        # a stack per rover, PCI's initialization motion, 300 sim s of exploration
TRAVEL=gsat scripts/explore.sh my_tag
scripts/rviz.sh                      # RViz of the stack (fleet 1)
```

`explore.sh` starts one planner stack per rover (`launch/cute_marslab.launch.py`;
no namespace with fleet 1, else `<rover>_explore`), triggers the initialization and automatic planning, records every
rover for `sim_s` (`../../../sharp/fleet/tools/explore_check.py`) and stops the stacks; MarsLab keeps running. It prints per
rover:

```
rover SUMMARY 300 sim s: travel 75.8 m, farthest 47.6 m, odom err RMSE 0.42 m (max 0.9), max tilt 9.7 deg
rover: 'not clear' 0, nodes died during the run: 0
```

Logs: `runs/explore_<tag>_<rover>.log` (stack), `.csv` (`t, gt_x, gt_y, gt_z, odom_err, travel`).

### 7. Several rovers with map fusion (SKiD-SLAM)

```bash
FLEET=3 scripts/run.sh
FLEET=3 SKID=1 scripts/explore.sh my_tag 600
```

`skid: 1` starts `../../../sharp/fleet/launch/skid_fleet.launch.py` next to the stacks (one SKiD-SLAM instance per rover on its
FAST-LIO + SOLiD; `rover` is `robot0` and anchors the fused map; settings `config/skid/marslab.yaml`) and records every
rover's ground truth (`/<rover>/GT_Trajectory`). At the end `explore.sh` prints the fused keyframes against ground
truth per robot ("not fused" for a robot that never shared a place with the others). Loops and robot-to-robot
transforms: `runs/explore_<tag>_skid.log`; keyframes and ground truth: `runs/skid_<tag>/`. Robots merge once they
have seen the same place (see SKiD-SLAM below).

### 8. Robots

| Robot | MarsLab profile | Lidar (added by SKiD-SLAM# where missing) | Size-dependent settings |
|---|---|---|---|
| `perseverance` | `perseverance` | OS1-128 on the mast, (0.45, 0.25, 2.2) | the base settings under `config/`; the follower turns in place 0.6 m beside the path and backs up after 8 s without progress |
| `curiosity` | `curiosity` | OS1-128 added at Perseverance's mast position | Perseverance's (same size); the self-filter box reaches the arm turret, 1.8 m ahead of the lidar |
| `spirit`, `opportunity` | `spirit`, `opportunity` (MER) | OS1-128 added on the Pancam mast, (0.3, 0, 1.5) | collision box 0.35-0.95 m above the ground, footprint 1.6 x 1.3 m, speeds; the self-filter box covers the solar wings (+-1.13 m) |
| `h1` | none (`isaac/humanoid.py`) | the rovers' OS1 pattern above the head, 1.75 m up | own limits: slope 15 deg, 0.3 m/s, 0.5 rad/s, 0.7 m footprint |
| `h1_mid360` | as `h1` | Livox Mid-360 field of view, 360 x 59 deg (-7 to +52), 10 Hz, 40 m, 16000 points on 64 x 256 rays (a real one has no fixed rings). Sees no level ground nearer than 14 m: for odometry only | as `h1` |
| `h1_mid360_inv` | as `h1` | the same upside down (-52 to +7 deg): sees level ground from 1.4 m on, for exploring | as `h1` |

A robot file has four parts: `model` (MarsLab profile and `profile_overrides`: lidar and IMU, written with the
scene into `thirdparty/MarsLab/configs/skidsharp_run*.yaml` by `run.sh`), `nodes` (parameters of the adapter and the
shared nodes), `eval` (ground-truth topic, lever arm) and `config` (overrides of the component settings, keyed by
their path under `config/`, e.g. `fastlio/fast_lio_marslab.yaml`). A new robot is a new file; `base: <robot>` in it starts from another file and overrides only what differs. The stock Curiosity
and MER profiles have no 3D lidar and an 8 Hz noiseless IMU; their lidar mounts are SKiD-SLAM#'s choice.

### 9. Humanoid (Unitree H1)

```bash
ROBOT=h1 scripts/run.sh                                   # H1 instead of the rover, on the same topics
ROBOT=h1 scripts/odometry.sh my_tag mixed                 # FAST-LIO against ground truth
ROBOT=h1 scripts/explore.sh my_tag 300
FLEET_ROBOTS=perseverance,h1,h1 scripts/run.sh            # one rover (rover) and two H1 (rover2, rover3)
FLEET_ROBOTS=perseverance,h1,h1 SKID=1 scripts/explore.sh my_tag 300
```

`tools/walk_check.py` (in the jazzy container, as `odometry.sh` starts its tool) drives a fixed plan and reports falls
and how well `cmd_vel` is followed.

- H1 walks with NVIDIA's pretrained Isaac Lab policy `Isaac-Velocity-Rough-H1-v0`. `setup.sh` downloads it to
  `../../../sharp/humanoid/policies/h1_rough.pt` and checks its SHA-256; without it `run.sh` stops with a message. The robot model comes from
  Isaac Sim's asset server at the first start (network needed).
- The policy reads its base velocity and the ground height around the feet from the simulator, not from the sensors.
  FAST-LIO, the maps and the planner use only the lidar and the IMU.
- Topics are a rover's (`cmd_vel`, `lidar/points`, `imu`, `imu_noisy`, `GT_Trajectory`, `joint_states`), without cameras
  and wheel odometry. `cmd_vel` is forward speed and yaw rate; reverse is ignored. The body frame, ground truth and
  FAST-LIO are the IMU on `torso_link`. The lidar cloud has a per-point `time`.
- With a humanoid in the fleet `run.sh` starts `isaac/fleet_main.py` instead of MarsLab's `main.py`: physics at 200 Hz (the
  policy's rate), everything else at 50 Hz (MarsLab alone: all at 60 Hz). The rovers' IMU then runs at 100 Hz.
- `../../../sharp/humanoid/finetune/` trains the policy further (`../../../sharp/humanoid/h1_finetune.sh`: Isaac Lab v2.3.2, own container) and compares two
  policies' falls on the same starts in Isaac Sim (`eval_falls.py`) and in MuJoCo with MARE's settings (`mj_falls.py`).
- `../../../sharp/humanoid/finetune/mj_stand.py` counts falls of a robot that stands on a slope after a short walk (MuJoCo).
- FAST-LIO takes the mean of its first 2 s of gyro samples as bias (`mapping.imu_init_time`). Start it while the robot
  stands: swaying averages out, turning does not.
- Lidar patterns compared on the same fixed drive (FAST-LIO position RMSE, three starts): OS1 0.055 / 0.047 / 0.137 m;
  Mid-360 pattern 0.069 / 0.064 / 0.072 m, upside down 0.059 / 0.063 / 0.061 m. With the same field of view on 32 rings x
  512 columns it was 0.243 / 0.137 / 0.731 m, so that variant was dropped.
- There is no energy model, and stepping over kerbs or rocks is not tested.

### 10. Rover explores, humanoids look at the rocks

```bash
export START="0,0,0;10,-6,0;0,-15,15"                    # the H1s near the rover
FLEET_ROBOTS=perseverance,h1,h1 scripts/run.sh
FLEET_ROBOTS=perseverance,h1,h1 MISSION=rocks scripts/explore.sh my_tag 600
```

With `mission: rocks` robot 1 explores and registers rocks. The others have no exploration planner: once their maps are fused with
the rover's, they share out view points 3 m outside the rocks that show sides nobody has seen (auction between the robots,
`../../../sharp/fleet/nodes/rock_alloc.py`) and walk there (`goto.py`). It switches `rocks` and `skid` on. Every bid, claim,
refusal and the unseen outline over time: `runs/alloc_<tag>_<rover>.jsonl`; all robots' keyframes, optimised together
(`team_graph.py`): `runs/team_graph_<tag>.jsonl`. It needs map fusion with
`mapfusion.publish_held_loops` for the team graph, else it uses the fusion's own transforms.

`MISSION_S=300` tells the H1s when the mission ends: view points they can reach and look at before come first. When there is none they
walk to the best other one, because they see sides from up to 12 m on their way; standing left more unseen in an offline comparison.

State: two runs of 300 sim s in Main Crater, one each (rover and two `h1`, OS1 pattern), against six conditions set before the first:
maps fused, a view point reached, its sides seen by the H1's own lidar, no fall, no contact with a rock, no program dead.

| | First run | Second run |
|---|---|---|
| Conditions met | 5 of 6: a corner of the rover's 2.8 x 2.4 m outline reached a few centimetres over a rock | 6 of 6; the rover passed one rock with 1 cm to spare |
| H1s placed on the rover's map | after 78 and 92 s, within 0.11 m | after 93 s, within 0.10 m |
| Sides seen at the view points reached (of 13) | 11, 12 and 13; at a fourth the H1's lidar found no rock | 11 and 12 |
| Outline of the rocks unseen by the rover / by all three | 36.6 / 8.3 m of 131 m | 17.5 / 7.3 m of 89 m |

Between them the rover's follower changed (tighter arcs, braking at the end of a path). Both runs used a walking policy and two map
fusion fixes that are not part of this repository yet, the second one also two fixes in CUTE-Planner's maps. With `h1_mid360_inv` the
maps were not fused in the one run tried.

### 11. Troubleshooting

- **"Starting position is not clear" repeated, rover never moves**: the CUTE collision box intersects the
  terrain; the box in `config/cute_ros2/gbplanner_config.yaml` (or the robot's override) must be the chassis box
  (Perseverance: `size: [3.3, 1.9, 1.3]`, `max_ground_height: 1.2`).
- **An exploration stalls**: `explore.sh` saves the planner's maps, path and commands at every stall
  (`runs/explore_<tag>_<rover>_stall<k>.npz`); `python3 tools/stall_show.py FILE ROBOT` shows what blocks the start box.
  About 1 in 1300 of MarsLab's scans has half of its points turned by 180 deg, which puts the rover itself into the map;
  `tools/lidar_flip_test.py` counts such scans.
- **A rover never moves and its planner waits for odometry**: FAST-LIO did not start (rare);
  `tools/skid/topic_rates.py` shows the per-rover rates; run `explore.sh` again.
- **Scans get lost, or FAST-LIO drifts from the start with `dds_large_shm: 0`**: a cloud with point times is larger than
  Fast DDS's default shared-memory segment (0.5 MB) and goes out in UDP fragments; about a third of the scans was lost.
  Keep `dds_large_shm: 1`, for the simulator and the stack.
- **Robots pass the same places but are never fused**: `explore_<tag>_skid.log` should show `verified` loops soon after they
  meet. The map fusion's front end warns when scans wait for a pose of their own stamp or are dropped for a missing one
  (`scans without a pose of their own stamp`): then the odometry named by `skid_odom` is missing or late.
- **Nodes start but nothing happens, without a message, after an earlier stack was killed**: a killed process can leave a
  Fast DDS port in `/dev/shm` locked, and every node that reaches this port hangs. `fastdds shm clean` does not always
  remove it. Stop all your ROS nodes and delete your own `/dev/shm/*fastrtps_port*` files.
- **GSAT node fails at import**: `GSAT=1 scripts/setup.sh` builds the venv; the model needs GSAT_Traversability
  on branch `ros2` (with `point_feature`).
- **Stale nodes from an earlier run**: `scripts/stop.sh`; `run.sh` and `explore.sh` also clean them first.

## Layout

| Path | What |
|---|---|
| `scripts/` | `setup.sh`, `run.sh`, `odometry.sh`, `explore.sh`, `stop.sh`, `rviz.sh`, `capture.sh`, `env.sh` (reads the config), `make_marslab_configs.py`, `make_run_config.py`, `gsat_drop_start_lag.py` |
| `nodes/` | MarsLab adapter, GSAT travel map, route driver (rclpy); `lidar_rt.py` and `imu_reliable.py` for FAST-LIO input |
| `../../../sharp/fleet/` | shared with MARE: `config.py` (run and robot config), `nodes/` (elevation map, follower, travel_fill), `launch/skid_fleet.launch.py`, `tools/` (explore_check, odom_check, gt_record, eval_fused) |
| `isaac/` | the humanoid (`humanoid.py`), lidar from the raw output (`raw_lidar.py`), and the simulator programs (`fleet_main.py` with a humanoid, `rover_main.py` for `lidar_source` raw or both), run by Isaac Sim's Python |
| `launch/` | `cute_marslab`, `gsat_collect`, `odom_marslab` launch files; `scene.py` (per-scene settings), `marslab_odometry.py` |
| `config/` | `run.yaml` (run options), `robots/<robot>.yaml`, `scenes/<scene>/`; per component: `cute_ros2/`, `fastlio/`, `skid/`, `gsat/`, `rviz/`; `marslab/*.patch` (MarsLab changes) |
| `thirdparty/` | MarsLab (pinned submodule) |
| `../../../thirdparty/` | CUTE-Planner, GSAT_Traversability (`ros2`); SOLiD in the repository root's `thirdparty/` |
| `tools/` | `skid/` (SKiD-SLAM route runs and offline evaluation), `odometry/` (offline odometry replay), `video/` (KROC videos, see its README), `closed_loop_metrics.py` |
| `runs/` | logs and results (not tracked) |

```
MarsLab (Isaac Sim, ROS 2)            ROS 2 Jazzy container
 /rover/GT_Trajectory  ──► nodes/marslab_adapter.py ─► /gt_odom, TF world→Body_Chassis(→lidar_link)
 /rover/lidar/points   ──►                          ─► /input_pointcloud (rover body removed)
                             ../../../sharp/fleet/nodes/elevation_map.py ─► /elevation_map ─┐
                             gbplanner_node + pci_general_ros_node ◄───┘ ─► /gbp/trajectory
 /rover/cmd_vel        ◄── ../../../sharp/fleet/nodes/follower.py ◄──────────────────────────────┘
```



## Scenes

Everything that differs between MarsLab scenes lives in `config/scenes/<scene>/`, with only the keys that
differ, merged over the component's own settings by `launch/scene.py` (launch argument `scene:=`):

| File | Over | |
|---|---|---|
| `marslab.yaml`, `fleet_<n>.yaml` | MarsLab `configs/config.yaml` | scene, rover layout for `FLEET=n` (`scripts/make_marslab_configs.py` writes `configs/config_headless_<scene>[_fleet<n>].yaml`) |
| `fast_lio.yaml`, `solid.yaml` | `config/fastlio/` | odometry |
| `cute.yaml`, `height_mapping.yaml` | `config/cute_ros2/` | planners |
| `skid.yaml` | `config/skid/marslab.yaml` | SKiD-SLAM |
| `routes.yaml` | | fixed routes (GSAT collection) |

The base settings are the ones tuned on Main Crater. Jezero Plain has a two-rover layout; Grand Canyon and Mars
Base only the scene so far (`SCENES="grand_canyon mars_base" scripts/setup.sh` downloads them).

The LiDAR display uses `/input_pointcloud_world`: the adapter waits for odometry at the cloud's timestamp
and transforms the cloud into `world` before publishing it. This avoids PointCloud2 display errors while
FAST-LIO is still processing the newest scan. The planner receives the original `/input_pointcloud`.

The layout in `config/rviz/marslab.rviz` also displays CUTE's `/travel_map` as a 2.5D surface:
`elevation` sets the height and `traversability` sets the color (green = cost 0, red = cost 1;
lower is better). The local map is 20 x 20 m at 0.2 m resolution. Missing elevation cells remain
gaps, including the LiDAR blind spot beneath the rover. The color scale is continuous; the planner's
sampling cutoff is configured separately (`cute_sample_max_cost: 0.4`). Toggle **Elevation** to inspect
height colors instead, or select the saved **Top-down traversability** view. The view follows the rover.

```bash
scripts/run.sh && scripts/explore.sh my_tag 600 & scripts/rviz.sh
```

`scripts/rviz.sh` uses host Jazzy when installed, or RViz in `$JAZZY_CT` over X11/XWayland with the
current desktop user's Xauthority cookie. The container needs host networking, `ros-jazzy-rviz2` and
`ros-jazzy-grid-map-rviz-plugin`. Set `ISAAC_CT`, `JAZZY_CT` and `ROS_DOMAIN_ID` consistently for
`run.sh`, `rviz.sh` and `stop.sh` when using containers or a ROS domain other than the defaults.

## Changes needed to make it work

1. **LiDAR vertical FOV.** The stock 3D LiDAR sits 2.2 m up with ±22.5 deg, so ground is first seen 5.3 m from the rover. The patch widens this to ±45 deg, so ground is seen from 2.2 m.
2. **World origin.** `nodes/marslab_adapter.py` moves the world origin to the rover's start pose. Jezero ground is at z ≈ 17 m, but the GBPlanner configs assume ground near z = 0.
3. **Ground mode needs `/elevation_map`.** `../../../sharp/fleet/nodes/elevation_map.py` keeps the mean LiDAR z per 0.5 m cell (the minimum underestimates ground on slopes and puts the collision box into the terrain).
   - Cells under the rover are filled with the rover's own ground height, since the LiDAR never sees them.
   - Gaps between LiDAR rings are filled from at least 2 measured neighbours.
4. **Final heading.** With the stock 220 deg LiDAR (rear 140 deg blind) GBPlanner often picked a nearby viewpoint with a new heading; the patch now makes the LiDAR 360 deg. `../../../sharp/fleet/nodes/follower.py` turns in place to the path's final yaw; otherwise the rover keeps re-planning the same short path.
5. **Unknown voxels in the collision box.** Ground mode checks a 3.0 x 2.8 x 0.6 m box 0.4-1.0 m above the
   ground along every edge, and upstream rejects the edge if any of its ~180 voxels is unobserved. From 2.2 m
   up, the LiDAR leaves that band only about half observed even in view, so almost every edge was rejected
   and the graph stayed at 1-20 vertices. `map_manager` now has `box_unknown_ratio_max` (default 0 = upstream
   behaviour); the MarsLab config sets 0.2, so a box passes with at most 20 % unknown voxels and no occupied one.

## Findings from the first closed-loop runs

Measured with an earlier GBPlanner port that is no longer in this folder; the nodes and settings are the ones used now.

### Startup reliability (fresh MarsLab start each trial)

Three bugs made the early closed-loop runs (ROS 1 and ROS 2 alike) range from 0.3 m to 44 m:

- `stop.sh` matched `/ws/exploration/envs/isaac_sim/marslab/nodes/`, but launch starts the nodes as `/ws/exploration/envs/isaac_sim/marslab/launch/../nodes/...`, so every run left
  its follower alive. Up to 11 followers published `/rover/cmd_vel` at once. The patterns now name the node
  files, the launch file normalises the path, and `run.sh` cleans up orphaned nodes before starting the stack.
- `../../../sharp/fleet/nodes/elevation_map.py` waited for each cloud's transform inside the callback. On the single-threaded
  executor that starved the TF listener, so in some runs every cloud was dropped and the elevation map stayed
  empty (97 % of samples failed ground projection). The listener now has its own thread and clouds wait in a queue.
- The unknown-voxel rejection above.

Fresh starts after the fixes (GT odometry, 150 sim s unless noted):

| Config | Farthest from start | First local graph |
|---|---|---|
| Elevation fix only (upstream unknown-voxel rule) | 16.3 / 14.5 / 5.4 m | 7-22 vertices, 76-91 % of edges rejected as unknown |
| Elevation fix + `box_unknown_ratio_max: 0.2` (default now) | 18.4 / 21.2 / 26.3 m | 400 vertices (cap), 0 % unknown rejections |
| Same, 250 sim s (6 runs) | 49.3 / 22.0 / 3.8 / 45.9 / 41.9 / 54.7 m | 400 vertices |

Open issue: in 2 of these 6 runs `/rover/GT_Trajectory` itself jittered by sub-metre steps between messages
(summed travel 43 km and 217 m against 1 Hz path lengths of a few metres and 48 m). MarsLab publishes the
articulation's physics pose unchanged, so the rover body itself shakes in the simulation; in the 43 km run the
rover stayed within 3.8 m and the elevation node lost transforms. Not diagnosed yet.
`tools/closed_loop_metrics.py` records jumps over 1 m (`jumps` in its JSON) instead of adding them to the travel.

### Follower and MarsLab steering

MarsLab brakes, re-aligns the wheels and only then drives whenever the requested steering geometry (the w/v ratio)
changes (`main_loop._coordinate_steering`). The original pure-pursuit law (`w = 1.2 e`, `v = V cos e`) changes it
every 0.1 s, so the rover kept stopping and starting. `../../../sharp/fleet/nodes/follower.py` now steers with three arcs only
(straight or `+-w_arc` at constant `v`, switched with hysteresis, turn in place above `turn_in_place_rad`;
`discrete_steer:=false` restores the old law). The arcs cut path bends by more than PCI's 1.75-2 m waypoint
progression distance, which left PCI waiting on a passed waypoint (2 of 6 runs stopped at ~22 m), so
`path_progression_dist_thr(_min)` is 3 m.

| Follower (GT odometry, 250 sim s, fresh start) | Farthest from start | Travel |
|---|---|---|
| Original law (6 runs above) | 3.8-54.7 m | - |
| Discrete arcs, PCI progression 1.75-2 m (6 runs) | 86-89 m in 4 runs, 22 m in 2 (PCI stall) | 88-95 m / 24-27 m |
| Discrete arcs, PCI progression 3 m (4 runs) | 103.2 / 87.8 / 91.4 / 102.9 m | 109 / 90 / 99 / 107 m |

## CUTE-Planner

`../../../thirdparty/CUTE-Planner` is [sparolab/CUTE-Planner](https://github.com/sparolab/CUTE-Planner): CUTE's changes re-applied on gbplanner3 behind `cute_enable`, plus its height mapping and heuristic
traversability (`/travel_map`) ported to ROS 2. `setup.sh` builds it in
a separate workspace `cute_ws`. `config/cute_ros2/` is the MarsLab GBPlanner config with `cute_enable: true` and
the Perseverance footprint. `TRAVEL=heuristic` uses the current MarsLab-tuned thresholds and detrending in
`config/cute_ros2/heuristic_travel.yaml`; it does not restore the upstream lunar parameter values.

Before starting automatic CUTE exploration, `run.sh` calls `pci_initialization_trigger` and waits for
PCI's `initMotion()` to finish. This is the same initialization service as the ROS 1 UI's **Initialization**
button. The configured motion targets a 2.7 m advance (`init_motion.x_forward` in `config/cute_ros2/pci_config.yaml`)
to observe the ground around the starting footprint. In `run_mode: kReal`, setting `init_motion_enable`
alone does not execute this motion; the explicit service call is required.

The CUTE collision box encloses the chassis mesh from `m2020_lidar.urdf` symmetrically around the
body frame (3.3 x 1.9 x 1.3 m, centred about 1.2 m above ground); traversability checks cover
the 3.0 x 2.8 m wheel footprint.

Validation on 2026-11-23 (Main Crater, one rover, heuristic travel map, FAST-LIO + SOLiD):
initialization was followed by three exploration trajectories, with 10.21 m of ground-truth travel
recorded. Thirty sampled LiDAR point transforms agreed with an independent, timestamp-matched TF
lookup within 0.0000073 m, and RViz displayed the point cloud, traversability map and path without
the LiDAR transform error. 

A later 19.92 s simulation-time tracking sample compared `/odom` with interpolated `/gt_odom` at
the same timestamps, without fitting an extra alignment: horizontal localization RMSE was 4.27 cm
(maximum 6.89 cm), and mean yaw error was 0.12 degrees. The recorded straight path segment had
14.85 cm lateral tracking RMSE (maximum 26.97 cm), excluding approach before the path's start.
Two steering changes took 1.9 and 3.2 simulation seconds to reach measured wheel alignment.
These observations identify remaining follower/steering limitations; they are not a controller fix
or a whole-mission bound on tracking error.

The follower still uses a 2.5 m lookahead and straight or fixed-radius 8 m arcs. PCI's
`path_progression_dist_thr` and `_min` both remain 3.0 m: this is the intermediate waypoint
acceptance distance, not a tracking-accuracy target. The last waypoint uses `path_end_dist_thr`.
PCI measures XYZ distance, while the ground follower uses XY and the CUTE path is at chassis-centre
height (about 1.2 m above ground). Correct the height convention and follower behavior before
tightening the acceptance distances; otherwise PCI can wait indefinitely for a waypoint.

First MarsLab trials (GT odometry, fresh start, 250 sim s): farthest from start 25.4 / 39.0 / 26.3 m
(GBPlanner over five runs: 32-49 m). Not equivalence-tested against the ROS 1 CUTE original: the base moved
from gbplanner2 to gbplanner3, so only the CUTE functions themselves can be compared.

Several rovers: `rover:=` / `ns:=` as for GBPlanner (`FLEET=2|3 PLANNER=cute`). `../../../sharp/fleet/nodes/travel_fill.py` marks the
never-seen cells under the rover traversable; without it a rover that had not moved yet found no feasible path.

GSAT as the travel map (`travel:=gsat`): `nodes/gsat_travel.py` runs GSAT's model on every scan (CPU, `GSAT=1
scripts/setup.sh` makes the PyTorch venv; checkpoint `gsat_checkpoint:=`, default the shipped `config/gsat/marslab_main_crater.pth` (70 KB), or a newly trained `runs/gsat/marslab_<scene>.pth`)
and writes GSAT's anomaly distance as CUTE's cost (0.4 at GSAT's radius), kept per world cell; cells GSAT has
not seen keep the heuristic's value. Model: GSAT trained on our Main Crater collection (2036 train / 721 val
scans, 23 epochs): traversed cells 99 % traversable, other seen cells 90 %, the rest mostly rocks and bumps.

Ground-tangent input (`config/gsat/gsat_travel.yaml`: `input: tangent_slope`, `slope_limit_deg: 25`): each scan's
ground is fitted as a plane plus sine / cosine waves (24 and 12 m periods, `../../../sharp/fleet/nodes/ground_tangent.py`, least squares
on the 10th-percentile height of 1 m cells, rocks down-weighted); points get their height above that surface
(along its normal) and the surface slope as a 4th channel (GSAT's `point_feature`, 8 pillar inputs), and the model
is retrained on the same data. GSAT learns rocks but not slope (the rovers drove slopes), so cells steeper than
`slope_limit_deg` are blocked. Against ground-truth rocks on the recorded scans: AUROC 0.935 -> 0.954 (rocks on
slopes 0.907 -> 0.947), rock cells blocked 64 -> 79 % with 0.59 -> 0.26 % of other cells. `input: raw` keeps the
original model.

Main Crater, three rovers (600 sim s, FAST-LIO + SOLiD, SKiD-SLAM): with the heuristic travel map two of three
rovers stopped within 15 m (footprints fully below cost 0.4 were 1.6-17 % of their local maps); with GSAT
`rover` and `rover2` kept exploring (sampling graphs of about 190 vertices instead of 1-175). `rover3` (start
(0, 30)) stays put with both: GSAT sees only 8 % of its map from a standing start, and the heuristic, which
fills the rest, rates that ground rough (median cost 0.43). GBPlanner explores 190 m from the same start.

## LiDAR odometry

`odometry:=fastlio|solid|gt` (launch, default fastlio) / `ODOMETRY=` (run.sh). The adapter publishes what the robot uses, `/odom` and
TF world->Body_Chassis, from ground truth or from the estimator (its pose relative to the start, placed in the world
frame with the known start pose); `/gt_odom` stays ground truth for evaluation. Elevation map, planner and follower
use `/odom`.

First closed-loop trials (GBPlanner, 250 sim s, Jezero Plain, stock 30 Hz IMU, Earth-gravity FAST-LIO build):

| Odometry | Farthest from start | Position error at the end |
|---|---|---|
| GT | 53.1 m | 0 |
| sparo-fast-lio | diverges within 20 s (position error > 17 m) | - |

Two fixes for FAST-LIO:
- Gravity. MarsLab's IMU reports Mars gravity (3.72 m/s^2). FAST-LIO hard-codes 9.81 in the code and in its
  gravity manifold and rescales the accelerations to it (2.6x too large). sparo-fast-lio now has a compile-time
  option; `setup.sh` builds it with `-DFASTLIO_GRAVITY_E4=37200`.
- IMU rate. At 30 Hz FAST-LIO skipped LiDAR windows without IMU samples (304 in one run).
  `config/marslab/perseverance_imu60.patch` raises the IMU to the 60 Hz physics rate.

Offline check after both fixes (`tools/odometry/replay.sh`): Main Crater, straight-line route driver
(`route:=floor`, waypoints 0-4), 184 sim s, 66 m, IMU 60 Hz, LiDAR 30 Hz, bag replayed at 3x.

| Odometry | Position error, RMSE / max | End: position / yaw error | Drift at the end |
|---|---|---|---|
| sparo-fast-lio (Mars gravity, 60 Hz IMU) | 0.20 / 0.37 m | 0.24 m / 0.3 deg | 0.4 % |
| sparo-fast-lio (Mars gravity, 30 Hz IMU, same route) | 1.18 / 1.50 m | 1.41 m / 1.4 deg | 2.1 % |

FAST-LIO now tracks the rover; the 60 Hz IMU cuts its error about 5x, but at 30 Hz it does not diverge either.

### SOLiD's FAST-LIO SLAM (`odometry: fastlio` / `solid`)

`odometry:=fastlio` now runs [SOLiD](https://github.com/sparolab/SOLiD)'s FAST-LIO SLAM, taken from
`../../../../thirdparty/SOLiD` and built in `skid_ws`: FAST-LIO (ROS 2 branch of hku-mars/FAST_LIO) +
`solid_node`, which closes the rover's own loops (SOLiD + GICP + iSAM2). The rover drives on `solid_node`'s
loop-closed pose (`solid/odometry`). sparo-fast-lio is no longer used. Upstream FAST-LIO needs three things on
MarsLab, all applied by `setup.sh` or the launch file:
- gravity 3.72 m/s^2 (code and gravity manifold), as above: `setup.sh` builds it with `GRAVITY=3.72` (`../../../sharp/fleet/build_fastlio.sh` applies `../../../sharp/fleet/fast_lio_gravity.patch`);
- C++17 for Jazzy (FAST-LIO builds as C++14): SKiD-SLAM's `scripts/build_fastlio.sh`, which `setup.sh` runs;
- `nodes/imu_reliable.py`: FAST-LIO subscribes to the IMU as reliable and MarsLab publishes it best effort, so no
  IMU message arrived until this relay republishes it.

Offline on the same Main Crater bag (`tools/odometry/replay.sh`, 66 m, 60 Hz IMU): FAST-LIO RMSE 0.12 m (max
0.19 m, 0.2 % drift at the end); `solid_node` gives the same (no revisit on this route).

`odometry:=fastlio` with the 60 Hz IMU is the default (`ODOMETRY=gt` for ground truth). Closed loop on
Jezero Plain (GBPlanner, 250 sim s, 2 runs) the rover still explored 94 m from the start, but the estimate jumped
12-13 m within the first 12 s while the rover stood still and ended 129 m off. Likely cause: Jezero Plain has no
rocks, so the scans show only flat ground and cannot correct horizontal position or yaw; a small gravity-direction
error from initialising while the chassis settles (about 4 deg gives 0.26 m/s^2 on Mars) integrates freely. Not
tested further. Options: use Main Crater, fuse MarsLab's wheel odometry, or initialise only after the rover settles.

## Rocks

`ROCKS=1 scripts/explore.sh my_tag` runs `../../../sharp/fleet/nodes/rock_map.py` in every stack: it groups lidar points that stand out
of the ground within 12 m, keeps the steep ones (bumps and crests are smooth), and registers a rock after two views at least 1 m of
travel apart, with position, height, width and number of views. It reads what the planner reads and changes nothing for it.

Main Crater, one Perseverance, four runs of 150 sim s, against the scene's rocks (0.3 m or higher, within 12 m of the path): 43 of 43
found, none false or double, position within 0.06-1.25 m, about 4 % of a CPU core. The scans were replayed through the present
version; two of the four runs were used to set it, the steepness limit was set on all four. A fifth run, new to this version: 12 of 12, none false. The width is rough: 0.6 to
2.4 times the true one (median 0.8-0.95), because the far side is not seen and ground in front is sometimes counted in. In a fleet, other robots near a rover are registered too: give their odometry in the rover's frame as `mate_topics`.

## GSAT traversability

`../../../thirdparty/GSAT_Traversability` (branch `ros2`): LiDAR self-supervised traversability (ICRA 2026); its data
collector (`gsat_ros`) is ported to ROS 2 and built in `gsat_ws`; the training code is unchanged.

Collection: `ros2 launch launch/gsat_collect.launch.py scene:=main_crater route:=floor|sw_rim` on a running MarsLab
(adapter included; `route:=none` collects next to an exploration launch instead). Nodes:

- `nodes/gsat_cloud.py`: adapter cloud (lidar_link) -> Body_Chassis frame, cropped to 15 m, `/gsat/points`. GSAT pairs
  each scan with the odometry pose and projects the future path into it, so both must be in the same frame; the
  ground is then at z ~ 0, inside GSAT's +-2 m range. The MarsLab LiDAR (360 deg since the patch) captures a frame at 30 Hz.
- `nodes/route_drive.py`: drives a waypoint route (`config/scenes/<scene>/routes.yaml`) on GT at a steady 0.6 m/s, turns
  in place and drives straight (see the steering note above), and backs out of rocks (stall or turn timeout).
  The main_crater routes were planned with A* around the scene's 15.7k rock instances (`/World/Rocks/Instancer`,
  3 m margin) and slope < 22 deg.
- `nodes/cmd_ramp.py`: GSAT labels a sample by the robot's velocity against the command. Perseverance accelerates at
  ~0.11 m/s^2 and stands ~2 s re-aligning the wheels before moving, so the label compares against the command
  passed through that dead time and ramp (`/gsat/cmd_expected`); stops, turns and reversing are published as 0,
  which the collector skips. The label scale is set for the rover's speed (`eta 300, v_th 0.02`: ~1 below 0.1 m/s
  error, ~0 at 0.3 m/s).
- `scripts/gsat_drop_start_lag.py`: drops the first 6 s after each drive start from data collected before the dead
  time was modelled (those rows had label ~0 at every turn spot, independent of terrain).

| main_crater route | Raw / kept samples | Label mean (kept) |
|---|---|---|
| floor: crater-floor ridges, slope 5-12 deg, 157 m x 2 | 2149 / 1629 | 0.99 |
| sw_rim: south-west inner rim, 0.6 -> 12.7 m, slope up to ~18 deg, 257 m | 1849 / 1349 | 0.99 |

The routes avoid rocks, so the data holds driven (traversable) footprints only; GSAT treats the rest as anomalies.
Preprocessed with footprint 3.0 x 2.8 m, filter_range 2.5 m, 50 future poses. Next: train a Perseverance model and
feed its BEV traversability into CUTE's `/travel_map`.

## Multiple rovers in one world

MarsLab spawns one rover. `config/marslab/multi_rover.patch` (applied by `setup.sh`) adds `extra_rovers` to the
MarsLab config: each entry is another copy of the selected rover profile with its own prim
(`/World/Rover_<ns>`), ROS graph, rclpy node, and topics under `/<ns>/`, spawned at an offset from the primary
rover. All rovers share one physics step, one `/clock`, and the atmosphere; the primary keeps `/rover/...`, so
single-rover setups are unchanged. Only the primary broadcasts the wheel-odometry TF (frame names are not
namespaced).

```yaml
extra_rovers:
  - {namespace: rover2, xy: [5.0, -30.0], yaw_deg: 180.0}   # m from the primary's spawn
```

`FLEET=2` on Main Crater (`config/scenes/main_crater/fleet_2.yaml`): two Perseverance rovers 30 m apart and
facing away (at 8 m side by side, `rover2`'s FAST-LIO locked onto `rover` driving in front of it; see SKiD-SLAM).

Changes inside MarsLab: the loop's per-rover command and publish steps are split out (`_apply_rover_command`,
`_publish_rover_step`) and run for every rover around a single `world.step`; assembly, post-reset, and the loop
context build one set of handles per rover. Each rover node gets its own executor: alternating
`rclpy.spin_once(node)` on the shared global executor delivered only the first 10 `cmd_vel` messages of the
second node.

Check (Jezero Plain, 0.5 m/s for 25 sim s): `rover2` alone 10.47 m while `rover` stayed put, then `rover`
10.49 m; same as a single rover (10.49 m). Both rovers publish LiDAR, IMU (60 Hz), camera, and GT. With two
rovers the simulation runs at about 0.23x real time.

### One exploration stack per rover

`FLEET=2 scripts/run.sh` starts both rovers; `FLEET=2 scripts/explore.sh` one stack per rover
(`launch/cute_marslab.launch.py rover:=<rover> ns:=<rover>_explore`). A stack lives in its namespace with
its own TF tree (`/<ns>/tf`), drives `/<rover>/cmd_vel`, and reads `/<rover>/lidar/points`, `/<rover>/imu`, and
`/<rover>/GT_Trajectory`; each robot's `world` frame is its own start pose, and the stacks share nothing.
Without `ns` the topics stay as before (`/odom`, `/input_pointcloud`, ...). Parameter files use `/**/<node>:`
keys so they also match namespaced nodes; GBPlanner/PCI's absolute topics (`/robot_status`, `/gbplanner_path`,
`/pci_general/path_following`) are remapped into the namespace. RViz is not opened with `FLEET=2`.

First run (Jezero Plain, FAST-LIO, 250 sim s, no node died):

| Rover | Travel | Farthest from start |
|---|---|---|
| `rover` | 154.9 m | 126.8 m |
| `rover2` | 87.6 m | 74.7 m |

The two rovers head in different directions (`rover` south-east, `rover2` north-east). FAST-LIO's drift on the
rock-free plain (see LiDAR odometry) applies to each robot; maps are not shared or merged yet.

## SKiD-SLAM: merging the rovers' maps

SKiD-SLAM (the repository root, branch `skid-slam-sharp`) is SKiD-SLAM v1 with its FAST-LIO front end
(`frontend:=fastlio`): per robot SOLiD's FAST-LIO SLAM (FAST-LIO + `solid_node`), and `skid_slam_fastlioKeyframes`
hands the keyframes to v1's map fusion (SOLiD descriptors, KISS-Matcher + small_gicp, PCM), which is unchanged.
`setup.sh` builds it in `skid_ws`. On MarsLab the exploration stacks already run FAST-LIO + `solid_node`
(`odometry: fastlio` or `solid`), so SKiD-SLAM reads theirs (`/<ns>/solid/odometry`, `/<ns>/cloud_registered_body`) and
FAST-LIO runs once per rover.

```bash
FLEET=2 scripts/run.sh
FLEET=2 SKID=1 scripts/explore.sh my_tag 600   # two rovers exploring + SKiD-SLAM (../../../sharp/fleet/launch/skid_fleet.launch.py)
```

`../../../sharp/fleet/launch/skid_fleet.launch.py` starts SKiD-SLAM alone next to running stacks (as `tools/skid/route_run.sh` does).

Robot names: `rover`, `rover2`, ... are `robot0`, `robot1`, ... in SKiD-SLAM; map fusion anchors the global map on
robot number 0 (with `rover1`/`rover2` it never published a transform). Settings: `config/skid/marslab.yaml`. Keyframe poses (FAST-LIO, optimized, and in the global map
once fused) are written to `runs/skid_<tag>/` on shutdown.

Runs (250 sim s, two rovers 8 m apart side by side):
- Jezero Plain, sparo-fast-lio front end: the chain runs, but FAST-LIO diverged on the rock-free plain, so no
  inter-robot transform.
- Main Crater, SOLiD's FAST-LIO SLAM: `rover` tracks within about 2 m over 93 m. `rover2`'s estimate follows
  `rover`'s path instead of its own (49 m off at the end): at the start `rover` drives away right in front of
  `rover2`, and `rover2`'s FAST-LIO registers against the moving rover. Map fusion verified 83 loops between the
  rovers, but only 3 were mutually consistent (PCM), and no transform was published. The rovers see each other
  (they are physical objects in the scene).
- Main Crater, rovers 30 m apart facing away (`rover2` at (5, -30), yaw 180 deg): both FAST-LIO + SOLiD estimates
  end within about 1.2 m of ground truth. Map fusion still published nothing: it anchors on robot number 0 and
  the robots were named `rover1`/`rover2`.
- Same, robots named `robot0`/`robot1`: map fusion merged the maps (11 of 68 verified inter-robot loops
  consistent). `rover2`'s keyframes in the fused frame (`rover`'s start) are within RMSE 1.41 m (max 2.08 m) of
  ground truth; its start is placed at (3.0, -29.6) m, 177 deg against the true (5.0, -30.0) m, 180 deg.

Three rovers on fixed, overlapping routes (`tools/skid/route_run.sh`: `FLEET=3`, `nodes/route_drive.py` on
ground truth, `launch/odom_marslab.launch.py` per rover, 360 deg LiDAR). Map fusion was wrong by 70-200 m in
three-rover exploration runs; the causes and fixes (SKiD-SLAM `main`, settings in `config/skid/marslab.yaml`):
- Loop check. The fitness score passed every wrong pair and KISS-Matcher called a third of them valid; its final
  inlier count separates them (true pairs median 69, wrong pairs 0, 95th percentile 2), so loops need 30
  (`min_kiss_inliers`). With places that do not overlap, SOLiD still returns a top candidate at similarity 0.99+.
- Map fusion broadcast an identity robot-to-robot transform when PCM held a single loop for a pair; with three
  robots this pulled `robot1`'s transform from 179 deg to 110 deg (fixed upstream).
- Registration on centred submaps of 11 keyframes; up to 5 SOLiD candidates per keyframe.
- Random map-fusion crashes: PCM writes its consistency graph to a file and reads it back; a file left by an
  earlier root run could not be overwritten, the stale graph's vertex ids indexed past the loop queues (heap
  overflow). Only the last of a keyframe's candidates decided whether PCM ran, so a verified loop followed by a
  rejected candidate was dropped (fixed upstream).
- Descriptor: SOLiD on the raw scan barely ranks places on Mars terrain (inter-robot recall@5 within 10 m on
  Main Crater / Main Crater / Mars Base keyframes 0.59 / 0.64 / 0.21; five random candidates 0.50 / 0.41 / 0.39).
  `fastlio.descriptor_mode: surface_height` builds it on the height above a ground surface fitted to each scan
  (SOLiD fov 0.3-20, 32 height bins, one point per cell): 0.79 / 0.75 / 0.89. SOLiD only picks the candidates
  (`loop_threshold` 0.4); with an 80 m footprint scans 20-30 m apart look alike, and KISS-Matcher's inliers and
  PCM decide.

Result (`r5`, about 700 sim s, 88 / 91 / 130 keyframes): fused keyframes vs ground truth RMSE 0.42 / 0.68 /
0.67 m (`rover` / `rover2` / `rover3`), the same as each rover's own FAST-LIO after a best rigid fit (0.41 / 0.68
/ 0.69 m); the estimated starts are within 0.2 m and 0.5 deg. Evaluate with `tools/skid/eval_fused.py`.

## Current limitations

- Odometry defaults to FAST-LIO (SOLiD's FAST-LIO SLAM, 60 Hz IMU; `odometry: solid` uses solid_node's loop-closed pose). It tracks within 0.2 % on Main Crater (offline), but drifts on the rock-free Jezero Plain (see LiDAR odometry). A rover that drives through another rover's view can derail that rover's FAST-LIO (see SKiD-SLAM).
- MarsLab renders with ray tracing at about 0.25-0.4× real time on an RTX A6000 (one rover).
- Only Perseverance and H1 are tested.
- CUTE's heuristic travel thresholds are its lunar values; on Main Crater they stop rovers on rough ground (see CUTE-Planner).
- In one three-rover run one rover's FAST-LIO never started (its planner waited for odometry for 600 s); `tools/skid/topic_rates.py` checks every rover right after the start.
- Three rovers run at 0.08-0.19x real time (planners and SKiD-SLAM share the CPU with MarsLab).
- Grand Canyon and Mars Base have no rover layouts or tuned settings yet.

## Available in MarsLab

- **Rovers:**
  - Perseverance: 3D LiDAR (Ouster OS1-128 profile, 220 deg horizontal; 360 deg with our patch), 2D LiDAR, RGB/depth.
  - Curiosity (16 cameras), Opportunity and Spirit (8 cameras each): no LiDAR in the stock profiles.
- **Sensors:** RGB, depth, camera point cloud, 2D/3D LiDAR, IMU (raw/noisy), wheel odometry, ground truth.
- **Scenes:** prebuilt USDZ, downloaded separately.

  | Scene | Size |
  |---|---|
  | Jezero Plain | 0.87 GB |
  | Main Crater | 0.66 GB |
  | Grand Canyon | 0.98 GB |
  | Mars Base | 1.9 GB |

- **Environment settings:** gravity, sun position and intensity, dust optical depth, fog, sky dome.
