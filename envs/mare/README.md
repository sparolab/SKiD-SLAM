# SKiD-SLAM++ on MARE

The [MARE](https://github.com/raulcastar/MARE-Lunar-Simulator) environment of SKiD-SLAM++: lunar rovers
(Leo_Raph, Yutu) in Unreal Engine 5.7 with the [GNC-Moon-Simulator](https://github.com/raulcastar/GNC-Moon-Simulator)
ROS 2 Jazzy stack, all in Docker on Linux.

**Status (2026-11-30):** the simulator and the GNC services run headless, the rover drives from `/cmd_vel`, and
FAST-LIO tracks it (0.08 m RMSE over 34 m, see FAST-LIO below). Next: SOLiD, CUTE-Planner, GSAT and SKiD-SLAM map
fusion; one rover per level so far.

This folder holds only what is specific to MARE. The three MARE repositories are submodules in `thirdparty/`;
SKiD-SLAM and the shared components come from the repository root (`../../thirdparty/`), as for
[`../marslab`](../marslab/README.md).

## Quick start

### 1. Requirements

- Linux with an NVIDIA GPU (Vulkan), Docker with the NVIDIA container runtime, and Git LFS.
- Access to Epic's Unreal Engine container images: link your GitHub account to an Epic Games account
  (epicgames.com → Account → Apps and Accounts → GitHub), accept the invitation to the EpicGames GitHub
  organisation, then `docker login ghcr.io` with a GitHub personal access token that has `read:packages`.
- About 90 GB of disk: the Unreal image `ghcr.io/epicgames/unreal-engine:dev-slim-5.7.4` is 73.5 GB, the
  repositories 1.2 GB with LFS, the GNC images about 3 GB (shared layers), plus the shader cache volume.
- 32 GB of RAM or more.

### 2. Set up (once)

```bash
git clone --recursive -b skid-slam-pp git@github.com:sparolab/SKiD-SLAM.git
cd SKiD-SLAM/envs/mare
scripts/setup.sh
```

`setup.sh` pulls the LFS content, builds the Unreal image and MARE's plugins (`mare.sh build`, with MuJoCo:
the project's MuJoCo bridge does not build without it), runs MARE's smoke test, which compiles the shaders once
(about 20 min on 20 cores; `SMOKE=0` skips it) and loads every level, and builds the GNC images. The shader
cache stays in the Docker volume `mare-unreal-ddc`. Last, it starts the SKiD-SLAM++ container `$JAZZY_CT`
(`ros:jazzy-ros-base` + rmw_zenoh, repository root at `/ws`) and builds `skid_ws` (SKiD-SLAM + SOLiD's FAST-LIO).

### 3. Run

```bash
scripts/run.sh                                   # GNC services + Unreal headless on Lunar_Terrain_Raph, Play starts by itself
LEVEL=/Game/Lunar_Terrain_Yutu scripts/run.sh    # the Yutu rover
GUI=1 scripts/run.sh                             # the Unreal editor on your X display instead (press Play)
GNC_EXTRA=mission_control_dashboard scripts/run.sh   # also the web mission control on http://127.0.0.1:5000
scripts/check.sh                                 # topic rates and a 20 s drive at 0.3 m/s
scripts/stop.sh                                  # stop Unreal and remove the GNC containers ($JAZZY_CT stays)
```

Unreal's log is `runs/unreal.log`. `thirdparty/MARE-Lunar-Simulator/docker/linux/mare.sh play|stop|status`
starts or stops Play in the running editor, and `docker/linux/progress.sh` there shows the shader compilation.
Build the dashboard image first if you use it: `cd thirdparty/GNC-Moon-Simulator && docker compose build mission_control_dashboard`.

| Variable | Default | |
|---|---|---|
| `LEVEL` | `/Game/Lunar_Terrain_Raph` | also `/Game/Lunar_Terrain_Yutu`, `/Game/Lunar_Terrain_Raph_MuJoCo` |
| `GUI` | `0` | `1`: editor window instead of headless |
| `GNC_EXTRA` | | more GNC services, e.g. `mission_control_dashboard component_stereo_depth component_path_planner` |
| `LIDAR` | `360 60 1024 64 10 100 keep` | lidar pattern (see Integration notes); `stock` = the Blueprint's 320 x 240 at 1 Hz |
| `QUALITY` | `high` | camera render quality (`project` keeps the project's settings); see `mare.sh` |

### 4. FAST-LIO

```bash
scripts/run.sh                  # simulation first
scripts/odometry.sh my_tag      # FAST-LIO in $JAZZY_CT + a 2 min drive compared with ground truth
```

`odometry.sh` launches `launch/odometry_mare.launch.py` (FAST-LIO, `config/fastlio/fast_lio_mare.yaml`) in the
SKiD-SLAM++ container on rmw_zenoh and runs `tools/odom_check.py`: a fixed `/cmd_vel` plan (straight, left and
right arcs, turn in place; about 125 sim s, 30-35 m) against GNC's `/odom` (Unreal's physics pose), with the
estimate placed in the ground-truth frame at its first pose. Output: `runs/odom_<tag>.csv`, `runs/fastlio_<tag>.log`.

| Run (Lunar_Terrain_Raph, fresh spawn, 2026-11-30) | Path | Position RMSE / max | End error | End yaw error |
|---|---|---|---|---|
| FAST-LIO, LIDAR default, IMU from GNC | 34.5 m | 0.078 / 0.155 m | 0.10 m (0.29 %) | -0.18 deg |

The commands are rate-limited (0.1 m/s^2, 0.2 rad/s^2): with step commands the rover tipped over twice in lunar
gravity, once when stopping from 0.3 m/s and once at a switch from an arc to straight driving. A planner or path
follower on MARE needs the same limits.

### 5. What runs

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
`/lidar/points` 10.0 Hz, 64 x 1024 (360 x 60 deg); `/odom` 25 Hz; `/imu/data` 30 Hz; real-time factor 0.99;
20 s of `/cmd_vel` 0.3 m/s moved the rover 0.9-6.7 m (it starts slowly from a standstill).

## Integration notes (SKiD-SLAM++ on MARE)

- **LiDAR.** The rover Blueprint's UnrealLidarCam scans a camera-like 320 x 240 window (90 x 74 deg) once per
  second, from the pose of `Navcam_Center`. `run.sh` turns it into a spinning lidar before Play starts
  (`LIDAR`, default `360 60 1024 64 10 100 keep`: HFOV, VFOV, columns, channels, Hz, max range, follow camera;
  `LIDAR=stock` keeps the Blueprint's pattern). The component builds its beams at BeginPlay, so
  `unreal/remote_lidar.py` stops Play over Python Remote Execution, `unreal/lidar_config.py` sets the values in the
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
- **Tipping.** Step changes of `/cmd_vel` tip the rover over in lunar gravity (see FAST-LIO).

## Layout

| Path | What |
|---|---|
| `scripts/` | `setup.sh`, `run.sh`, `stop.sh`, `check.sh`, `odometry.sh`, `env.sh` (shared settings) |
| `config/fastlio/`, `launch/` | FAST-LIO settings and launch file for MARE |
| `unreal/` | Python run inside the Unreal editor: `remote_lidar.py`, `lidar_config.py` (copied to MARE's `Saved/skidpp/` by `run.sh`) |
| `tools/` | `drive_check.py` (rates and a short drive, `check.sh`), `odom_check.py` (odometry vs ground truth, `odometry.sh`) |
| `thirdparty/MARE-Lunar-Simulator` | Unreal project (levels, rovers, sensor plugins) and its Docker scripts (`docker/linux/`) |
| `thirdparty/GNC-Moon-Simulator` | ROS 2 GNC stack (rover base, sensors, planner, mission control) |
| `thirdparty/Unreal-Moon-Terrain-Generation` | Terrain Studio: terrain, craters, rocks, ground-truth masks |
| `runs/`, `skid_ws/` | logs, build workspace (not tracked) |

`setup.sh` keeps MARE-Lunar-Simulator's git directory inside its folder rather than under the root
`.git/modules`: MARE's build runs git in its container, which mounts only `thirdparty/`.
