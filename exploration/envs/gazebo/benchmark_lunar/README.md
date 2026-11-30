# SKiD-SLAM++ on benchmark_lunar (Gazebo)

The [benchmark_lunar](https://github.com/er1c-cartman/benchmark_lunar) environment of SKiD-SLAM++: AgileX Scout v2
rovers on its lunar world (Gazebo Classic 11, ROS 2 Humble, gravity 1.62 m/s^2) with the SKiD-SLAM++ stack on ROS 2 Jazzy.

**Status (2026-11-30):** one to three rovers explore autonomously with CUTE-Planner on FAST-LIO (three rovers, 300
sim s: 73-79 m travelled each, odometry RMSE 0.2-1.0 m). SKiD-SLAM map fusion runs with `SKID=1`: on three rovers it merged rover2 and rover3 (start within 0.9 m, 1 deg) but
not rover1 in 300 sim s (settings not tuned yet). Not yet: GSAT.

benchmark_lunar is a submodule (`thirdparty/benchmark_lunar`); only its simulator packages are built (scout_description,
scout_gazebo, scout_msgs, velodyne_description, velodyne_gazebo_plugins), not its Nav2 / elevation-mapping benchmark.
The rover model with SKiD-SLAM++'s sensors is `urdf/scout_skidpp.urdf.xacro`. SKiD-SLAM comes from the repository root,
CUTE-Planner from `exploration/thirdparty/`, the simulator-independent nodes from `../../common` (overview: [`exploration/README.md`](../../../README.md)).

## Quick start

### 1. Requirements

- Linux with Docker; no GPU needed (the lidar is rendered by Mesa on a virtual X server).
- About 6 GB of disk (the Gazebo image, the ROS 2 Jazzy image, the builds).

### 2. Set up (once)

```bash
git clone --recursive -b skid-slam-pp git@github.com:sparolab/SKiD-SLAM.git
cd SKiD-SLAM/exploration/envs/gazebo/benchmark_lunar
scripts/setup.sh
```

`setup.sh` builds the image `skidpp/gazebo:humble` (`docker/Dockerfile`: ROS 2 Humble + Gazebo Classic 11 + Xvfb),
starts two containers with the repository root at `/ws` (`$GZ_CT` = `gz-humble`, the simulator; `$JAZZY_CT` =
`gz-jazzy`, SKiD-SLAM++), builds `gz_ws` (the simulator packages), `skid_ws` (SKiD-SLAM + SOLiD's FAST-LIO, built with
`GRAVITY=1.62`: the Gazebo IMU measures the Moon's gravity) and `cute_ws` (CUTE-Planner).

### 3. Run

```bash
scripts/run.sh                     # lunar world + one Scout (rover1), headless; waits for its lidar
FLEET=3 scripts/run.sh             # three rovers, FLEET_SPACING (10) m apart
scripts/odometry.sh my_tag mixed   # FAST-LIO + SOLiD on rover1 (ROVER=...) and a drive against ground truth
scripts/explore.sh my_tag 300      # CUTE-Planner + FAST-LIO for every rover, 300 sim s (same FLEET as run.sh)
FLEET=3 SKID=1 scripts/explore.sh my_tag 300   # + SKiD-SLAM map fusion: runs/explore_my_tag_skid.log, keyframes in runs/skid_my_tag/
scripts/stop.sh
```

| Variable | Default | |
|---|---|---|
| `FLEET`, `FLEET_SPACING` | `1`, `10` | rovers and their spacing (rover k is (k - 1) x spacing m to the left of rover 1) |
| `ODOMETRY` | `fastlio` | `explore.sh`: `fastlio`, `solid` (FAST-LIO with SOLiD's loop-closing correction), `gt` |
| `SKID` | `0` | `explore.sh`: SKiD-SLAM map fusion over the rovers (`FLEET` > 1; `config/skid/benchmark_lunar.yaml`) |
| `ROS_DOMAIN_ID` | `81` | both containers |
| `GZ_CT`, `JAZZY_CT` | `gz-humble`, `gz-jazzy` | container names |

Every rover is in its namespace: `/rover<k>/velodyne_points` (32 x 1024, 360 x 60 deg, -45..+15 deg, 30 m),
`/rover<k>/imu/data` (100 Hz), `/rover<k>/cmd_vel`, `/rover<k>/odom` (wheel odometry), `/rover<k>/gt_odom`
(ground truth, Gazebo p3d); its odometry in `/rover<k>/fastlio/...`, its CUTE stack in `rover<k>_explore`.
Logs: `runs/gazebo.log`, `runs/explore_<tag>_rover<k>.log` and `.csv`, `runs/odometry_<tag>.log`.

## Results (2026-11-30)

| Run | Travel | Farthest from start | Odometry error RMSE / max |
|---|---|---|---|
| FAST-LIO, `odometry.sh mixed` (31.9 m, arcs and turns) | - | - | 0.95 / 2.08 m (end 2.45 %) |
| Exploration, one rover, 300 sim s | 75.8 m | 47.6 m | 1.48 / 2.56 m |
| Exploration, three rovers, 300 sim s (real-time factor 0.27) | 73.5 / 77.3 / 78.9 m | 22.6 / 53.0 / 48.5 m | 0.77 / 0.99 / 0.18 m |

No node died and no rover stopped with "not clear".

## What it took

- **Wheel friction 0.5.** With Gazebo's default (mu 1) the skid-steered Scout stick-slipped when turning, and the
  contact corrections rotated it without velocity: the link's angular velocity, which the IMU (and p3d's twist)
  reports, turned 1.63x the real yaw (gyro integral 169.5 vs 104.1 deg in one turn), and FAST-LIO lost its heading on
  the smooth terrain. At 0.5 the gap is 1.4 % and the rover still climbs ~27 deg.
- **GPU lidar on a virtual X server.** Gazebo's CPU ray sensor against the lunar heightmap stalled the simulation as
  soon as the lidar had a subscriber; the GPU ray sensor (benchmark_lunar's choice) runs under Xvfb with Mesa
  (`run.sh` starts it). It renders about 1.3 lidar frames per wall second whatever the resolution, so with several
  rovers `run.sh` slows the physics down (`gz physics -u`, real-time factor ~1 / (1.2 FLEET)): each lidar still gets
  4-5 scans per sim second, and everything runs on sim time. One rover: real-time factor ~1, lidar ~4.8 Hz.
- **One lidar name per rover.** The VLP-16 macro names its plugin's ROS namespace after the sensor; with the same name
  on every rover gzserver crashed when the second rover spawned (`${ns}_vlp16`).
- **Cyclone DDS between Humble and Jazzy**, with participant indices off (`CYCLONEDDS_URI` in `scripts/env.sh`):
  Cyclone otherwise numbers the participants of a domain on a host and refuses new ones after about ten, and a three-
  rover fleet has dozens of processes (nodes failed to start, and `ros2` CLI checks saw nothing).
- **A still start for FAST-LIO.** It initializes gravity and the IMU biases from a static window; `odom_check.py` waits
  5 s before driving (driving at once put a 4.4 m offset into the estimate) and `explore.sh` initializes the planners
  only after the stacks have run for a while.
- Elevation-map checks in `explore.sh` wait up to ~200 s of wall time (the first map needs odometry and a few scans).

Known issues: the lidar runs at ~4.8 Hz (software rendering); FAST-LIO is less accurate than on MARE (0.95 vs 0.08 m
RMSE on the turning route), likely from that and the smooth terrain. Rendering on the GPU (e.g. VirtualGL) would allow
10 Hz and real-time fleets. The CUTE settings are the MARE ones scaled to the Scout and not tuned further.

## Layout

| Path | What |
|---|---|
| `docker/Dockerfile` | ROS 2 Humble + Gazebo Classic 11 + Xvfb |
| `urdf/scout_skidpp.urdf.xacro` | Scout v2 (body and wheels from scout_description) with the sensors and plugins above |
| `launch/sim.launch.py` | headless gzserver on `moon.world`, FLEET rovers |
| `launch/odometry.launch.py`, `config/fastlio/` | FAST-LIO (`lidar_type: 3`, t = 0: a GPU scan is one rendering) and SOLiD per rover |
| `launch/cute.launch.py`, `config/cute_ros2/` | CUTE-Planner per rover, scaled to the Scout (footprint 0.95 x 0.75 m, base_link 0.235 m above the ground) |
| `scripts/` | `setup.sh`, `run.sh`, `stop.sh`, `odometry.sh`, `explore.sh`, `env.sh` |
| `config/skid/benchmark_lunar.yaml` | SKiD-SLAM map fusion (MarsLab's settings with the VLP-16's offset and 30 m range) |
| `tools/` | `rates.py` (sensor rates, a short drive), `odom_check.py`, `explore_check.py`, `gt_record.py` (ground truth for `../../common/tools/eval_fused.py`) |
| `thirdparty/benchmark_lunar` | the benchmark (submodule) |
| `runs/`, `gz_ws/`, `skid_ws/`, `cute_ws/` | logs and build workspaces (not tracked) |
