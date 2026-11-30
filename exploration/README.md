# SKiD-SLAM++: Multi-Robot Exploration

Multi-rover autonomous exploration on top of SKiD-SLAM: each rover runs **FAST-LIO + SOLiD** (odometry with its
own loop closures), **CUTE-Planner** (graph-based exploration with a traversability map: heuristic or **GSAT**), and
**SKiD-SLAM** merges the rovers' maps. The same stack runs in three planetary simulators.

| Simulator | Folder | Robots | Status (2026-11-30) |
|---|---|---|---|
| [MarsLab](https://github.com/kimhoyun-robotair/MarsLab) (Isaac Sim 5.1) | [`envs/isaac_sim/marslab`](envs/isaac_sim/marslab/README.md) | Perseverance, 1-3 | exploration + GSAT + map fusion |
| [MARE](https://github.com/raulcastar/MARE-Lunar-Simulator) (Unreal Engine 5.7) | [`envs/unreal/mare`](envs/unreal/mare/README.md) | Leo_Raph, 1-3 | exploration; map fusion being tuned |
| [benchmark_lunar](https://github.com/er1c-cartman/benchmark_lunar) (Gazebo Classic 11) | [`envs/gazebo/benchmark_lunar`](envs/gazebo/benchmark_lunar/README.md) | AgileX Scout v2, 1-3 | exploration; map fusion being tuned |

Everything runs in Docker; ROS 2 Jazzy for the SKiD-SLAM++ side. The SKiD-SLAM core (`../ros2`, `../core`) and its
dependencies (`../thirdparty/{SOLiD,KISS-Matcher,small_gicp}`) are the repository's own; this folder holds the rest.

## Layout

```
exploration/
├── envs/
│   ├── common/                     simulator-independent parts, used by every environment
│   │   ├── nodes/                  planner_adapter, elevation_map, travel_fill, follower, cmd_limit
│   │   ├── launch/skid_fleet.launch.py   SKiD-SLAM map fusion over a fleet (MARE, benchmark_lunar)
│   │   └── tools/eval_fused.py     fused keyframes vs ground truth
│   ├── isaac_sim/marslab/          MarsLab: scripts/, launch/, config/, nodes/, tools/, ros2/ (GBPlanner port), thirdparty/MarsLab
│   ├── unreal/mare/                MARE:    scripts/, launch/, config/, unreal/, tools/, thirdparty/{MARE,GNC,terrain}
│   └── gazebo/benchmark_lunar/     Gazebo:  scripts/, launch/, config/, urdf/, docker/, tools/, thirdparty/benchmark_lunar
└── thirdparty/
    ├── CUTE_planner/               exploration planner (branch ros2_gbplanner3, private)
    ├── GSAT_Traversability/        learned traversability (branch ros2)
    └── sparo-kiss-icp/             KISS-ICP odometry (MarsLab ODOMETRY=kiss)
```

Every environment folder has the same parts:

| Path | What |
|---|---|
| `scripts/setup.sh` | one-time: submodules, images, containers, build of the workspaces |
| `scripts/run.sh` | start the simulator (and, on MarsLab, the stacks) |
| `scripts/explore.sh` | (MARE, Gazebo) CUTE + FAST-LIO stack per rover, initialization, timed exploration with metrics |
| `scripts/odometry.sh` | (MARE, Gazebo) FAST-LIO + SOLiD on a fixed drive against ground truth |
| `scripts/stop.sh` | stop everything |
| `scripts/env.sh` | the environment's settings: containers, ROS domain, RMW, paths |
| `launch/` | the stack per rover: odometry, CUTE (planner + maps + follower), SKiD-SLAM |
| `config/` | per environment: `fastlio/` (FAST-LIO, SOLiD), `cute_ros2/` (GBPlanner/CUTE, PCI, height map, heuristic travel), `skid/` (map fusion), `gsat/` (MarsLab) |
| `tools/` | checks and metrics (`explore_check.py`, `odom_check.py`, ...) |
| `runs/` | logs and results (not tracked) |
| `*_ws/` | colcon build workspaces (not tracked; rebuild after moving the repository) |

## Install

```bash
git clone --recursive -b skid-slam-pp git@github.com:sparolab/SKiD-SLAM.git
cd SKiD-SLAM/exploration/envs/<simulator>/<env>
scripts/setup.sh            # once; see the environment's README for requirements
```

| | MarsLab | MARE | benchmark_lunar |
|---|---|---|---|
| GPU | RTX (ray tracing) | NVIDIA (Vulkan) | none (lidar on Mesa) |
| Images | `nvcr.io/nvidia/isaac-sim:5.1.0` | `ghcr.io/epicgames/unreal-engine:dev-slim-5.7.4` (Epic account linked to GitHub) | built (`docker/Dockerfile`) |
| Disk | Isaac Sim image + 0.7-1.9 GB per scene | ~90 GB | ~6 GB |
| Setup | `ACCEPT_EULA=Y scripts/setup.sh` (`GSAT=1`: GSAT venv, `SCENES="..."`) | `scripts/setup.sh` (first shader compile ~20 min, `SMOKE=0` skips) | `scripts/setup.sh` |
| Containers | `marslab-isaac`, `marslab-jazzy` | Unreal + GNC containers, `mare-jazzy` | `gz-humble`, `gz-jazzy` |

## Run

### MarsLab (`envs/isaac_sim/marslab`)

`run.sh` starts the simulator **and** every rover's stack, initializes the planners and starts exploring.

```bash
scripts/run.sh                                         # 1 rover, CUTE, heuristic travel map, Main Crater, RViz
TRAVEL=gsat scripts/run.sh                             # GSAT travel map
FLEET=3 SKID=1 TRAVEL=gsat scripts/run.sh              # 3 rovers + SKiD-SLAM map fusion
FLEET=3 SKID=1 TRAVEL=gsat tools/trial.sh my_trial 150 # same, 150 sim s with metrics, then stops (runs/trials/my_trial/)
scripts/rviz.sh                                        # (re)open RViz
scripts/stop.sh                                        # stop; SKiD-SLAM keyframes in runs/skid/
```

| Variable | Values (default first) | |
|---|---|---|
| `SCENE` | `main_crater`, `jezero_plain`, `grand_canyon`, `mars_base` | scene and per-scene settings (`config/scenes/<scene>/`) |
| `FLEET` | `1`, `2`, `3` | rovers (stacks in `<rover>_explore`) |
| `PLANNER` | `cute`, `gbplanner` | CUTE-Planner, or the earlier GBPlanner port (`ros2/`, for comparisons) |
| `TRAVEL` | `heuristic`, `gsat` | CUTE's traversability map |
| `ODOMETRY` | `fastlio`, `gt`, `kiss` | FAST-LIO + SOLiD, ground truth, KISS-ICP |
| `SKID` | `0`, `1` | map fusion (`FLEET` 2-3) |
| `ISAAC_CT`, `JAZZY_CT`, `ROS_DOMAIN_ID` | `marslab-isaac`, `marslab-jazzy`, `73` | |

Logs: `runs/marslab.log`, `runs/<planner>_<rover>.log`, `runs/skid.log`. `run.sh --no-rviz` skips RViz.

### MARE (`envs/unreal/mare`)

The simulator and the stacks start separately: `run.sh` (Unreal headless + GNC), then `explore.sh`.

```bash
scripts/run.sh                                  # Unreal headless on Lunar_Terrain_Raph + GNC; Play starts by itself
FLEET=3 scripts/run.sh                          # 3 rovers (2..3 spawned next to the level's rover)
scripts/check.sh                                # topic rates and a 20 s drive
scripts/odometry.sh my_tag mixed                # FAST-LIO + SOLiD on a fixed drive vs ground truth
scripts/explore.sh my_tag 300                   # CUTE + FAST-LIO per rover, 300 sim s (same FLEET as run.sh)
FLEET=3 SKID=1 scripts/explore.sh my_tag 300    # + SKiD-SLAM map fusion (runs/skid_my_tag/)
scripts/rviz_capture.sh my_video 30             # RViz of every stack, recorded headless -> runs/my_video.mp4
scripts/stop.sh
```

| Variable | Default | |
|---|---|---|
| `LEVEL` | `/Game/Lunar_Terrain_Raph` | also `/Game/Lunar_Terrain_Yutu`, `/Game/Lunar_Terrain_Raph_MuJoCo` |
| `FLEET`, `FLEET_SPACING` | `1`, `10` | rovers (rover 1 has no namespace, rover k is `/rover<k>`) and their spacing [m] |
| `GUI` | `0` | `1`: Unreal editor window (press Play) |
| `LIDAR` | `360 60 1024 128 10 100 keep` | lidar: HFOV, VFOV [deg], columns, channels, Hz, range [m], camera follow; `stock`: the Blueprint's 320 x 240 at 1 Hz |
| `GNC_EXTRA` | | more GNC services, e.g. `mission_control_dashboard` |
| `ODOMETRY` | `fastlio` | `explore.sh`: `fastlio`, `solid` (with SOLiD's loop correction), `gt` |
| `SKID` | `0` | `explore.sh`: map fusion (`FLEET` > 1) |
| `JAZZY_CT` | `mare-jazzy` | SKiD-SLAM++ container (rmw_zenoh) |

Logs: `runs/unreal.log`, `runs/explore_<tag>[_rover<k>].log` and `.csv`, `runs/explore_<tag>_skid.log`.

### benchmark_lunar (`envs/gazebo/benchmark_lunar`)

Same flow as MARE. With several rovers the physics is slowed down (real-time factor ~0.27 for 3) so that every
software-rendered lidar still gets 4-5 scans per sim second; everything runs on sim time.

```bash
scripts/run.sh                                  # lunar world + rover1, headless
FLEET=3 scripts/run.sh                          # 3 rovers, FLEET_SPACING m apart
scripts/odometry.sh my_tag mixed                # FAST-LIO + SOLiD on a fixed drive vs ground truth (ROVER=rover2 ...)
scripts/explore.sh my_tag 300                   # CUTE + FAST-LIO per rover, 300 sim s
FLEET=3 SKID=1 scripts/explore.sh my_tag 300    # + SKiD-SLAM map fusion (runs/skid_my_tag/)
scripts/stop.sh
```

| Variable | Default | |
|---|---|---|
| `FLEET`, `FLEET_SPACING` | `1`, `10` | rovers (`/rover<k>`) and their spacing [m] |
| `ODOMETRY` | `fastlio` | `explore.sh`: `fastlio`, `solid`, `gt` |
| `SKID` | `0` | `explore.sh`: map fusion (`FLEET` > 1) |
| `GZ_CT`, `JAZZY_CT`, `ROS_DOMAIN_ID` | `gz-humble`, `gz-jazzy`, `81` | Cyclone DDS between Humble and Jazzy |

Launch arguments of the rover model (`launch/sim.launch.py`): `lidar_lasers` (32), `lidar_samples` (1024),
`lidar_gpu` (true), `imu_rate` (100), `wheel_mu` (0.5). Logs: `runs/gazebo.log`, `runs/explore_<tag>_rover<k>.*`.

### Results

`explore.sh` (MARE, Gazebo) prints per rover: travel, farthest distance from the start, odometry error RMSE and
maximum tilt, 'not clear' stops and dead nodes; the time series is in `runs/explore_<tag>[_rover<k>].csv`
(`t, gt_x, gt_y, gt_z, odom_err, travel`). Map fusion against ground truth:

```bash
python3 envs/common/tools/eval_fused.py runs/skid_<tag> <gt of robot0>.txt <gt of robot1>.txt ... [--lever x,y,z] [--png out.png]
```

## Shared nodes (`envs/common/nodes`)

Each environment sets these parameters in its `launch/cute*.launch.py`.

| Node | What | Parameters (default) |
|---|---|---|
| `planner_adapter.py` | simulator -> planner: odometry in a world frame at the start, the planner's TF tree (`world -> body -> lidar`), the lidar as xyz | `odom_source` (`gt`; or an estimator topic), `correction_source` (`''`; SOLiD's loop-corrected odometry), `gt_topic` (`/odom`), `cloud_topic` (`/lidar/points`), `lidar_xyz`, `lidar_quat` (lidar in base_link), `est_base_xyz` (base_link in the estimator body), `world_frame`/`body_frame`/`lidar_frame` (`world`/`rover_base`/`rover_lidar`), `min_range` (0.3) |
| `elevation_map.py` | elevation map for GBPlanner ground mode: mean lidar z per cell, the footprint filled with the rover's ground height | `res` (0.5), `half_size` (40), `extent` (300), `max_range` (40), `footprint_radius` (2.5), `base_height` (0.05), `world_frame` |
| `travel_fill.py` | CUTE travel map: never-seen cells under the rover get a fixed cost | `radius` (2.0), `fill` (0.0) |
| `follower.py` | pure-pursuit follower (PCI trajectory -> cmd_vel) | `v` (1.2), `w` (0.5), `lookahead` (2.5), `turn_in_place_rad` (1.0), `discrete_steer` (true: MarsLab arcs; false: continuous), `w_arc`, `arc_on_rad`, `arc_off_rad`, `aligned_rad`, `cmd_topic` |
| `cmd_limit.py` | acceleration limits between the follower and the rover (step commands tip small rovers over in lunar gravity) | `acc_v` (0.1), `acc_w` (0.2), `timeout` (0.5), `cmd_topic` |

Map fusion over a fleet (`envs/common/launch/skid_fleet.launch.py`, started by `SKID=1`): `odom_ns` (each rover's
odometry namespace, robot0 first; `.` for none), `params` (the environment's `config/skid/<env>.yaml`), `save_dir`,
`odom` (`solid/odometry`), `cloud` (`cloud_registered_body`). Robot 0 anchors the fused map.

## Per-environment settings

Parameters that depend on the simulator or the rover live in each environment's `config/`, never in the shared nodes:

| File | What changes between environments |
|---|---|
| `config/fastlio/fast_lio_<env>.yaml` | lidar type and lines, extrinsic (lidar in the IMU), range, IMU noise; gravity is set at build time (`GRAVITY=3.72` Mars, `1.62` Moon) |
| `config/fastlio/solid_<env>.yaml` | SOLiD's FOV, range and extrinsic for the rover's own loop closures |
| `config/cute_ros2/gbplanner_config.yaml` | robot box, footprint, sensor offset and pitch, speed, inclination limits |
| `config/cute_ros2/heuristic_travel.yaml` | traversability thresholds (slope, step, roughness) for the rover's size |
| `config/cute_ros2/height_mapping.yaml`, `pci_config.yaml`, `voxblox_config.yaml`, `main_tree.xml` | height map, trajectory tracking, volumetric map, behaviour tree |
| `config/skid/<env>.yaml` | map fusion: lidar offset, descriptor range, SOLiD bins, registration thresholds, PCM |
| `config/gsat/` (MarsLab) | GSAT checkpoints (`marslab_<scene>.pth`) and data collection |
| `config/scenes/<scene>/` (MarsLab) | per-scene overrides of any of the above |

## Notes

- MarsLab renders with ray tracing at about 0.1-0.4x real time; MARE's lidar is four GPU depth captures (10 Hz with one
  rover, 6.4 Hz with two); benchmark_lunar's lidar is software-rendered (~1.3 frames per wall second each).
- FAST-LIO needs the rover standing still for its first seconds (gravity and bias initialization); `explore.sh` and
  `odometry.sh` wait for that.
- Cyclone DDS (benchmark_lunar) has participant indices off: a fleet has far more than ten ROS processes per host.
- Moving the repository: delete the workspaces' `build/`, `install/`, `log/` and re-run `scripts/setup.sh`.
