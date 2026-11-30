# SKiD-SLAM++ on MARE

The [MARE](https://github.com/raulcastar/MARE-Lunar-Simulator) environment of SKiD-SLAM++: lunar rovers
(Leo_Raph, Yutu) in Unreal Engine 5.7 with the [GNC-Moon-Simulator](https://github.com/raulcastar/GNC-Moon-Simulator)
ROS 2 Jazzy stack, all in Docker on Linux.

**Status (2026-11-30):** one Leo_Raph rover explores autonomously with CUTE-Planner on FAST-LIO + SOLiD (71 m travelled,
57 m from the start in 300 sim s, 0.19 m odometry RMSE); FAST-LIO + SOLiD track it within 0.04-0.08 m on fixed drives.
One to three rovers explore together (FLEET, see Several rovers; three rovers, 150 sim s: 31-35 m each). SKiD-SLAM map
fusion runs with `SKID=1` (settings `config/skid/mare.yaml`, not tuned yet); GSAT is next.

This folder holds only what is specific to MARE. The three MARE repositories are submodules in `thirdparty/`;
SKiD-SLAM comes from the repository root, CUTE-Planner from `exploration/thirdparty/`, the shared nodes from `../../common` (overview: [`exploration/README.md`](../../../README.md)), as for
[`../../isaac_sim/marslab`](../../isaac_sim/marslab/README.md).

## Quick start

### 1. Requirements

- Linux with an NVIDIA GPU (Vulkan), Docker with the NVIDIA container runtime, and Git LFS.
- Access to Epic's Unreal Engine container images: link your GitHub account to an Epic Games account
  (epicgames.com → Account → Apps and Accounts → GitHub), accept the invitation to the EpicGames GitHub
  organisation, then `docker login ghcr.io` with a GitHub personal access token that has `read:packages`.
- About 90 GB of disk: the Unreal image `ghcr.io/epicgames/unreal-engine:dev-slim-5.7.4` is 73.5 GB, the
  repositories 1.2 GB with LFS, the GNC images about 3 GB (shared layers), plus the shader cache volume.
- 32 GB of RAM or more.
- Python 3 with PyYAML on the host (`common/config.py` reads the run and robot configs: `sudo apt install python3-yaml`).
- GitHub access to the private sparolab/CUTE_planner repository (`setup.sh` fetches it).

### 2. Set up (once)

```bash
git clone --recursive -b skid-slam-pp git@github.com:sparolab/SKiD-SLAM.git
cd SKiD-SLAM/exploration/envs/unreal/mare
scripts/setup.sh
```

`setup.sh` pulls the LFS content, builds the Unreal image and MARE's plugins (`mare.sh build`, with MuJoCo:
the project's MuJoCo bridge does not build without it), runs MARE's smoke test, which compiles the shaders once
(about 20 min on 20 cores; `SMOKE=0` skips it) and loads every level, and builds the GNC images. The shader
cache stays in the Docker volume `mare-unreal-ddc`. Last, it starts the SKiD-SLAM++ container `$JAZZY_CT`
(`ros:jazzy-ros-base` + rmw_zenoh, repository root at `/ws`) and builds `skid_ws` (SKiD-SLAM + SOLiD's FAST-LIO).

### 3. Config

Every script reads its options from `config/run.yaml`; a run can override them with another file (`CONFIG=`, same
keys) or with environment variables (upper case). Every robot is a file in `config/robots/`.

```bash
scripts/run.sh                                  # config/run.yaml as it is
CONFIG=my_run.yaml scripts/run.sh               # a file with the keys to change, e.g. "fleet: 3" and "skid: 1"
FLEET=3 ROBOT=yutu scripts/run.sh               # environment variables win over both
```

| Option | Values (default first) | |
|---|---|---|
| `scene` | `lunar_terrain` | MARE's lunar terrain (one; the robot picks the Unreal level) |
| `robot` | `leo_raph`, `yutu` | `config/robots/<robot>.yaml` (see Robots) |
| `fleet`, `fleet_spacing` | `1`, `10` | rovers (rover 1 is the level's, no namespace; rover k is `/rover<k>`) and their spacing [m] |
| `planner` | `cute`, `gbplanner` | CUTE-Planner, or the same planner with CUTE off (plain GBPlanner3, for comparisons) |
| `odometry` | `fastlio`, `solid`, `gt` | FAST-LIO; FAST-LIO with SOLiD's loop correction; ground truth |
| `skid` | `0`, `1` | SKiD-SLAM map fusion over the rovers (`fleet` > 1) |
| `sim_s` | `300` | exploration time of `explore.sh` (sim seconds) |
| `gui` | `0` | `1`: the Unreal editor on your X display instead of headless (press Play) |
| `lidar` | `360 60 1024 128 10 100 keep` | HFOV, VFOV [deg], columns, channels, Hz, range [m], camera follow; `stock`: the Blueprint's 320 x 240 at 1 Hz |
| `gnc_extra` | | more GNC services, e.g. `mission_control_dashboard` (web UI on http://127.0.0.1:5000) |
| `jazzy_ct` | `mare-jazzy` | SKiD-SLAM++ container (rmw_zenoh, ROS domain 0) |

`LEVEL` overrides the robot's level (e.g. `/Game/Lunar_Terrain_Raph_MuJoCo`), `QUALITY` the camera render quality
(see `mare.sh`). `explore.sh` writes the options it ran with, and the robot file, to `runs/explore_<tag>_config.yaml`.

### 4. Run the simulator

```bash
scripts/run.sh            # GNC services + Unreal headless on the robot's level (fleet rovers); Play starts by itself
scripts/check.sh          # topic rates and a 20 s drive at 0.3 m/s
scripts/stop.sh           # stop Unreal and remove the GNC containers ($JAZZY_CT stays)
```

Unreal's log is `runs/unreal.log`. `thirdparty/MARE-Lunar-Simulator/docker/linux/mare.sh play|stop|status`
starts or stops Play in the running editor, and `docker/linux/progress.sh` there shows the shader compilation.
Build the dashboard image first if you use it: `cd thirdparty/GNC-Moon-Simulator && docker compose build mission_control_dashboard`.

### 5. Odometry check

```bash
scripts/run.sh                  # simulation first
scripts/odometry.sh my_tag [mixed|outback]   # FAST-LIO + SOLiD in $JAZZY_CT (ROVER=rover2 ...), a drive vs ground truth
```

`odometry.sh` launches `launch/odometry_mare.launch.py` (FAST-LIO, `config/fastlio/fast_lio_mare.yaml`, and SOLiD's
`solid_node` for the rover's own loop closures, `config/fastlio/solid_mare.yaml`) in the
SKiD-SLAM++ container on rmw_zenoh and runs `../../common/tools/odom_check.py`: a fixed `/cmd_vel` plan (straight, left and
right arcs, turn in place; about 125 sim s, 30-35 m) against GNC's `/odom` (Unreal's physics pose), with the
estimate placed in the ground-truth frame at its first pose. `outback` drives 12 m out and back to the start, so
SOLiD can close loops. Output: `runs/odom_<tag>_{fastlio,solid}.csv`, `runs/odometry_<tag>.log`.

On the way back SOLiD closed loops to the outbound keyframes (score 0.99, relative yaw 180-186 deg, about 2 s per
check). FAST-LIO drifts so little here that the loop closures change nothing measurable.

| Run (Lunar_Terrain_Raph, fresh spawn, 2026-11-30) | Path | Position RMSE / max | End error | End yaw error |
|---|---|---|---|---|
| FAST-LIO, LIDAR default, IMU from GNC | 34.5 m | 0.078 / 0.155 m | 0.10 m (0.29 %) | -0.18 deg |
| out and back (`outback`), FAST-LIO | 25.4 m | 0.040 / 0.124 m | 0.065 m (0.26 %) | -0.23 deg |
| same run, SOLiD (`solid/odometry`) | 25.4 m | 0.043 / 0.124 m | 0.067 m (0.26 %) | -0.23 deg |

The commands are rate-limited (0.1 m/s^2, 0.2 rad/s^2): with step commands the rover tipped over twice, once when stopping from 0.3 m/s and once at a switch from an arc to straight driving. A planner or path
follower on MARE needs the same limits.

### 6. Exploration

```bash
scripts/run.sh                  # simulation first
scripts/explore.sh my_tag 300   # CUTE-Planner + FAST-LIO, PCI initialization, then 300 sim s of autonomous exploration
GBPLANNER_PREFIX="gdb -batch -ex run -ex bt --args" scripts/explore.sh my_tag   # planner under gdb
ODOMETRY=solid scripts/explore.sh my_tag   # FAST-LIO with SOLiD's loop-closing correction (gt: ground truth)
PLANNER=gbplanner scripts/explore.sh my_tag 300   # the same planner with CUTE off (plain GBPlanner3), for comparisons
```

`launch/cute_mare.launch.py` runs, in the namespace `explore` with its own TF tree (`explore/tf`: world ->
rover_base -> rover_lidar, so nothing clashes with GNC's `/odom` and `odom -> base_link`): FAST-LIO (+ SOLiD),
`envs/common/nodes/planner_adapter.py` (robot odometry in a world frame at the start, the cloud as xyz), the elevation map, CUTE's
height mapping and heuristic travel map, GBPlanner with `cute_enable`, PCI, the pure-pursuit follower and
`envs/common/nodes/cmd_limit.py` (0.1 m/s^2, 0.2 rad/s^2). Elevation map, travel_fill and follower are the shared nodes in `envs/common/nodes`.
`../../common/tools/explore_check.py` reports travel, farthest distance from the start, odometry error and tilt; logs and CSV go
to `runs/explore_<tag>.*`.

| Run (Lunar_Terrain_Raph, 300 sim s, fresh spawn, 2026-11-30) | Travel | Farthest | Odometry error RMSE / max | Max tilt |
|---|---|---|---|---|
| FAST-LIO | 74.0 m | 69.5 m | 0.32 / 0.67 m | 5.9 deg |
| FAST-LIO (repeat) | 71.3 m | 40.9 m | 0.16 / 0.39 m | 12.6 deg |
| SOLiD's own odometry (before the fix below) | 47.5 m | 15.0 m | 0.66 / 1.98 m | 7.9 deg |
| FAST-LIO + SOLiD correction, `max_inclination` 20 deg | 70.6 m | 56.8 m | 0.19 / 0.62 m | 9.1 deg |

`config/cute_ros2/` is envs/isaac_sim/marslab's CUTE config scaled to Leo_Raph (0.45 x 0.45 m, base_link 0.09 m above the
ground, 0.3 m/s). What it took:
- **Collision box above the ground voxels.** The planner's vertices and box sit 0.4 m above the ground (box
  0.35-0.45 m): centred on base_link every start was "not clear", at 0.24-0.36 m 98 % of the edges hit ground voxels
  (0.15 m) on the 12 deg crater slopes. Terrain below the box is the wheel footprint's check on the travel map.
- **Travel criteria.** CUTE's lunar values (slope 20 deg, roughness 0.15 m, step 0.2 m); criteria scaled to the
  0.065 m wheels saturated so many cells that no edge left the start.
- **Lidar density.** 128 channels and a 0.2 m height map: from 0.55 m the rings are 0.5 m apart 4 m away, and a
  footprint with an unmeasured cell rejects the sample.
- **CUTE height-mapping fix** (`thirdparty/CUTE_planner`, `height_mapping_node.cpp` and `global_mapping_node.cpp`):
  the sensor origin for ray casting was composed as lidar<-base x base<-map instead of map<-base x base<-lidar. With
  MarsLab's unrotated lidar this was nearly harmless; with MARE's 20 deg pitched lidar the origin went below the
  ground in proportion to the distance from the start (1.3 m at 4.6 m), ray casting carved the height map down by
  ~1 m around the rover and the travel map saturated: exploration stopped after the first plans.

- **Slopes.** `max_inclination` 20 deg: with 30 deg the rover climbed a crater wall to about 35 deg and rolled back;
  CUTE's travel cost (slope weight 0.25) alone never blocks a slope.
- **SOLiD's odometry rate.** solid_node verifies each loop (GICP) inside its callback for 2-4 s, so `solid/odometry`
  came at 1.5-2 Hz instead of FAST-LIO's 10 Hz and the planner and follower drove on poses up to 2 m old (the
  "2 m error" of the first SOLiD runs was this lag). With `ODOMETRY=solid`, `envs/common/nodes/planner_adapter.py` applies SOLiD's
  latest correction (solid pose x FAST-LIO pose^-1 at the same stamp) to every FAST-LIO pose instead.
- **Planner crash fix** (`thirdparty/CUTE_planner`, `rrg.cpp`): CUTE keeps a vertex whose travel-map confidence fails
  in the graph without counting it towards `num_vertices_max`, so vertex ids passed the size of `edge_inclinations_`
  (400) and `gbplanner_node` crashed in `Rrg::expandGraph()` (SIGSEGV, 2 of 4 runs before the fix); the table grows now.

SOLiD's loops on MARE (`tools/solid_record.py` + `tools/solid_analyze.py`, two 300 s explorations): 13-14 of the
36-50 verified loops are more than 0.5 m off ground truth (up to 1.65 m), between keyframes 1.5-5 m apart; the
back-end's correction stayed at 0.04-0.25 m and never jumped, and solid_node's own pose was as accurate as FAST-LIO's
(0.05 vs 0.03-0.04 m RMSE). Harmless for one rover; to be tightened before SKiD-SLAM map fusion.

### 7. Several rovers

```bash
FLEET=2 scripts/run.sh                       # rover 2 (and 3, ...) next to the level's rover
docker exec $JAZZY_CT bash -c "$ROS2_ENV; python3 /ws/exploration/envs/unreal/mare/tools/fleet_check.py"   # drive both, rates
```

MARE puts one rover in a level and every link on a fixed port. `run.sh` with `FLEET=N` (default 1):
- before Play, `unreal/spawn_rovers.py` (over Python Remote Execution, nothing saved) spawns rovers 2..N from the level
  rover's Blueprint, 4 m apart (labels `MARE_rover<k>`), and moves every port of their components up by 100 (k - 1):
  rover link 3103, lidar 3107, cameras 3104-3106 for rover 2; `lidar_config.py` sets every rover's lidar;
- rovers 2..N get their own GNC rover, lidar and IMU nodes in containers `gnc-rover<k>-*` (the GNC images with
  `launch/gnc_rover.launch.py`): namespace `/rover<k>` (`/rover2/cmd_vel`, `/rover2/odom`, `/rover2/lidar/points`,
  `/rover2/imu/data`, TF in `/rover2/tf`), ports as above. GNC's params.yaml files are keyed by bare node names, which
  ROS 2 applies only in the root namespace, so the launch file rewrites them under `/**`.
- The simulation clock and the first rover stay as before (`/cmd_vel`, `/odom`, ...).

Check (2 rovers): rover 1 drove 1.94 m forward while rover 2 turned in place, each lidar at 6.4 Hz (10 Hz with one
rover: every lidar renders four depth captures), IMUs at 19 Hz.


### 8. Several rovers with map fusion (SKiD-SLAM)

```bash
FLEET=3 scripts/run.sh                                  # 1. the simulator with three rovers (FLEET_SPACING m behind each other)
FLEET=3 SKID=1 scripts/explore.sh my_tag 300            # 2. a stack per rover + SKiD-SLAM over them, 300 sim s
FLEET=3 SKID=1 PLANNER=gbplanner scripts/explore.sh my_tag 300   # the same with plain GBPlanner3 (CUTE off)
scripts/stop.sh                                         # 3. stop the simulator
```

`SKID=1` (with `FLEET` > 1) starts `../../common/launch/skid_fleet.launch.py` next to the stacks: one SKiD-SLAM
instance per rover reads that rover's FAST-LIO + SOLiD (`/<rover>/solid/odometry`, `cloud_registered_body`); rover 1 is
`robot0` and anchors the fused map. Settings: `config/skid/mare.yaml`. It also records every rover's ground truth
(GNC `/odom`, `/rover<k>/odom`: Unreal's physics pose) with `../../common/tools/gt_record.py`. When the time is up the stacks stop, SKiD-SLAM writes its keyframes and
`explore.sh` prints, per robot, the fused keyframes against ground truth (`../../common/tools/eval_fused.py`):

```
SKiD-SLAM: runs/skid_my_tag (N fused transforms)
robot0: 66 keyframes | fused vs GT RMSE ... m, max ... m | own odometry after a best 2-D fit RMSE ... m
robot1: 70 keyframes | fused vs GT RMSE ... m ...       # or "not fused": no loop with the others yet
```

| Output | What |
|---|---|
| `runs/explore_<tag>_skid.log` | SKiD-SLAM: verified / rejected loops (`grep verified`), PCM, `frame transform` lines (robot-to-robot estimates) |
| `runs/skid_<tag>/robot<i>_keyframes.txt` | keyframes of robot i in its own odometry frame (TUM) |
| `runs/skid_<tag>/robot<i>_keyframes_map.txt` | the same in the fused frame (robot 0's), once robot i is merged |
| `runs/skid_<tag>/gt_<i>.txt` | ground truth of robot i (TUM) |

Robots merge once they have seen the same place: loops need SOLiD candidates that KISS-Matcher registers with at
least `min_kiss_inliers` inliers and that PCM finds mutually consistent (`start_threshold` loops). Rovers that never
come within a few metres of each other stay unmerged.

### 9. Robots

| Robot | Level | GNC rover | Lidar | Size-dependent settings |
|---|---|---|---|---|
| `leo_raph` | `/Game/Lunar_Terrain_Raph` | `leo_raph` | (0.185, 0, 0.465), 20 deg down | the base settings under `config/` (0.45 x 0.45 m rover) |
| `yutu` | `/Game/Lunar_Terrain_Yutu` | `yutu` | (0.111, 0.084, 0.959), 20 deg down | box 1.5 x 1.2 m, footprint 1.4 x 1.0 m, base 0.17 m, travel limits for 0.17 m wheels, 0.2 m/s, 8 deg/s; drives 2 m forward before planning (its pitched lidar sees no ground within 1.5 m, so the planner has no edge out of the start) |

A robot file has four parts: `model` (Unreal level, GNC rover type, Blueprint class copied for `fleet` > 1),
`nodes` (parameters of the shared nodes), `eval` (ground-truth topic, lever arm) and `config` (overrides of the
component settings, keyed by their path under `config/`, e.g. `fastlio/fast_lio_mare.yaml`). MARE has one rover per
level, so the robot picks the level; GNC's rover node drives both types (`GNC_ROVER` selects its parameters and URDF).

### 10. What runs

```
Unreal (MARE, container mare-unreal)                 GNC-Moon-Simulator (one container per node, rmw_zenoh)
 rover Blueprint (TCP-Unreal)    ── TCP 3003 ──►  component_rover_leo_raph   /cmd_vel → wheels, /odom, /tf
 UnrealLidarCam                  ── TCP 3007 ──►  component_lidar            /lidar/points (organized PointCloud2, frame lidar)
 UnrealSimClock                  ── TCP 3008 ──►  component_sim_clock        /clock
                                                  component_imu              /imu/data (from /odom twist)
                                                  component_robot_description  /tf_static, /robot_description
                                                  zenoh_router               rmw_zenoh router (TCP 7447)
```

Everything uses the host network: ports 3003-3008, 5000-5001 (dashboard) and 7447 (Zenoh) must be free, so
only one MARE simulation runs per machine. ROS 2 nodes that join must use `RMW_IMPLEMENTATION=rmw_zenoh_cpp`
(ROS domain 0).

Check on BARO (4x RTX 3090), `Lunar_Terrain_Raph`, headless, default `LIDAR`: all four links connected;
`/lidar/points` 10.0 Hz, 64 x 1024 (360 x 60 deg; 128 channels since); `/odom` 25 Hz; `/imu/data` 30 Hz; real-time factor 0.99;
20 s of `/cmd_vel` 0.3 m/s moved the rover 0.9-6.7 m (it starts slowly from a standstill).

## Integration notes (SKiD-SLAM++ on MARE)

- **LiDAR.** The rover Blueprint's UnrealLidarCam scans a camera-like 320 x 240 window (90 x 74 deg) once per
  second, from the pose of `Navcam_Center`. `run.sh` turns it into a spinning lidar before Play starts
  (`LIDAR`, default `360 60 1024 128 10 100 keep`: HFOV, VFOV, columns, channels, Hz, max range, follow camera;
  `LIDAR=stock` keeps the Blueprint's pattern). The component builds its beams at BeginPlay, so
  `unreal/remote_setup.py` stops Play over Python Remote Execution, `unreal/lidar_config.py` sets the values in the
  editor world without change notification (a notified edit re-runs the rover's construction script and breaks
  its component references), and Play starts again; no asset is changed. Fields: x, y, z, intensity, ring,
  column (no per-point time), frame `lidar`. With `GUI=1` the pattern is not changed.
- **IMU.** `component_imu` differentiates the odometry twist and adds 9.81 m/s^2 gravity (not the Moon's 1.62);
  it is not an independent inertial sensor (no noise or bias). FAST-LIO is therefore built with its default
  gravity; with a lunar IMU, build it with `GRAVITY=1.62` (`scripts/build_fastlio.sh`).
- **Point times.** A scan is rendered in one frame, so all points share the message time; FAST-LIO reads the cloud
  as Ouster fields (`lidar_type: 3`) with t = 0. Its Velodyne handler would invent per-point times from the azimuth.
- **One rover per level.** The rover links use fixed ports, so several rovers need one Blueprint and one set
  of ports per rover (and namespaced GNC nodes).
- **Middleware.** GNC runs on rmw_zenoh; the SKiD-SLAM++ container (`$JAZZY_CT`, default `mare-jazzy`) runs on
  rmw_zenoh too (`ROS2_ENV` in `scripts/env.sh`).
- **Tipping.** Step changes of `/cmd_vel` tip the rover over in lunar gravity (see FAST-LIO); exploration drives
  through `envs/common/nodes/cmd_limit.py`.

## Layout

| Path | What |
|---|---|
| `scripts/` | `setup.sh`, `run.sh`, `odometry.sh`, `explore.sh`, `stop.sh`, `check.sh`, `env.sh` (reads the config), `capture.sh`, `rviz_capture.sh` |
| `config/run.yaml`, `config/robots/` | run options; one file per robot |
| `config/fastlio/`, `config/cute_ros2/`, `config/skid/`, `launch/` | FAST-LIO, SOLiD, CUTE-Planner and SKiD-SLAM settings; `odometry_mare`, `cute_mare` and `gnc_rover` launch files |
| `../../common/` | shared: `config.py`, `nodes/` (`planner_adapter.py`, `cmd_limit.py`, elevation map, follower, travel_fill), `launch/skid_fleet.launch.py`, `tools/` (`explore_check.py`, `odom_check.py`, `gt_record.py`, `eval_fused.py`) |
| `unreal/` | Python run inside the Unreal editor: `remote_setup.py` (over Remote Execution), `spawn_rovers.py`, `lidar_config.py` (copied to MARE's `Saved/skidpp/` by `run.sh`) |
| `tools/` | `drive_check.py` (`check.sh`), `solid_record.py` + `solid_analyze.py` (SOLiD loops vs ground truth), `fleet_check.py` (several rovers) |
| `thirdparty/MARE-Lunar-Simulator` | Unreal project (levels, rovers, sensor plugins) and its Docker scripts (`docker/linux/`) |
| `thirdparty/GNC-Moon-Simulator` | ROS 2 GNC stack (rover base, sensors, planner, mission control) |
| `thirdparty/Unreal-Moon-Terrain-Generation` | Terrain Studio: terrain, craters, rocks, ground-truth masks |
| `runs/`, `skid_ws/`, `cute_ws/` | logs, build workspaces (not tracked) |

`setup.sh` keeps MARE-Lunar-Simulator's git directory inside its folder rather than under the root
`.git/modules`: MARE's build runs git in its container, which mounts only `thirdparty/`.
