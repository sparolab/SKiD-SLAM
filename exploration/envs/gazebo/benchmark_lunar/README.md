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
- Python 3 with PyYAML on the host (`common/config.py` reads the run and robot configs: `sudo apt install python3-yaml`).
- GitHub access to the private sparolab/CUTE_planner repository (`setup.sh` fetches it).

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

### 3. Config

Every script reads its options from `config/run.yaml`; a run can override them with another file (`CONFIG=`, same
keys) or with environment variables (upper case). Every robot is a file in `config/robots/`.

```bash
scripts/run.sh                                  # config/run.yaml as it is
CONFIG=my_run.yaml scripts/run.sh               # a file with the keys to change, e.g. "fleet: 3" and "skid: 1"
FLEET=3 FLEET_SPACING=4 scripts/run.sh          # environment variables win over both
```

| Option | Values (default first) | |
|---|---|---|
| `scene` | `moon` | benchmark_lunar's `moon.world` (the only one) |
| `robot` | `scout_v2` | `config/robots/<robot>.yaml` (see Robots) |
| `fleet`, `fleet_spacing` | `1`, `10` | rovers `rover1`..`rover<fleet>` (namespace `/rover<k>`), rover k (k - 1) x spacing m to the left of rover 1 |
| `planner` | `cute`, `gbplanner` | CUTE-Planner, or the same planner with CUTE off (plain GBPlanner3, for comparisons) |
| `odometry` | `fastlio`, `solid`, `gt` | FAST-LIO; FAST-LIO with SOLiD's loop correction; ground truth |
| `skid` | `0`, `1` | SKiD-SLAM map fusion over the rovers (`fleet` > 1) |
| `sim_s` | `300` | exploration time of `explore.sh` (sim seconds) |
| `ros_domain_id`, `gz_ct`, `jazzy_ct` | `81`, `gz-humble`, `gz-jazzy` | ROS 2 domain (Cyclone DDS) and containers |

`explore.sh` writes the options it ran with, and the robot file, to `runs/explore_<tag>_config.yaml`.

### 4. Run the simulator

```bash
scripts/run.sh            # lunar world + fleet rovers of robot, headless; returns when every lidar publishes
scripts/stop.sh
```

With several rovers `run.sh` slows the physics down so that every software-rendered lidar still gets 4-5 scans per
sim second (real-time factor ~0.27 for three; everything runs on sim time). Log: `runs/gazebo.log`.

Every rover is in its namespace: `/rover<k>/velodyne_points` (32 x 1024, 360 x 60 deg, -45..+15 deg, 30 m),
`/rover<k>/imu/data` (100 Hz), `/rover<k>/cmd_vel`, `/rover<k>/odom` (wheel odometry), `/rover<k>/gt_odom`
(ground truth, Gazebo p3d); its odometry in `/rover<k>/fastlio/...`, its stack in `rover<k>_explore`.

### 5. Odometry check

```bash
scripts/odometry.sh my_tag mixed     # FAST-LIO + SOLiD on rover1 (ROVER=rover2 ...) and a fixed drive vs ground truth
```

The fixed drive (`../../common/tools/odom_check.py`, `mixed`: straight, arcs, a turn; `outback`: out and back) prints
the position RMSE, end error and yaw error of `fastlio/odometry` and `solid/odometry`; CSV in `runs/odom_<tag>_*.csv`.

### 6. Exploration

```bash
scripts/explore.sh my_tag 300                    # a stack per rover, PCI's initialization motion, 300 sim s
PLANNER=gbplanner scripts/explore.sh my_tag 300  # the same planner with CUTE off
ODOMETRY=solid scripts/explore.sh my_tag 300     # FAST-LIO with SOLiD's loop correction
```

`explore.sh` starts one stack per rover (`launch/cute.launch.py`: FAST-LIO + SOLiD, the shared adapter, elevation map,
CUTE's height mapping and heuristic travel map, GBPlanner/CUTE, PCI, follower, cmd_limit), triggers the
initialization and automatic planning, records every rover for `sim_s` (`../../common/tools/explore_check.py`) and
stops the stacks. It prints per rover `SUMMARY` (travel, farthest from the start, odometry error, tilt) and the
'not clear' / dead-node counts; logs `runs/explore_<tag>_rover<k>.log` and `.csv`.

### 7. Several rovers with map fusion (SKiD-SLAM)

```bash
FLEET=3 scripts/run.sh                                  # 1. the simulator with three rovers (FLEET_SPACING=4: they overlap from the start)
FLEET=3 SKID=1 scripts/explore.sh my_tag 300            # 2. a stack per rover + SKiD-SLAM over them, 300 sim s
FLEET=3 SKID=1 PLANNER=gbplanner scripts/explore.sh my_tag 300   # the same with plain GBPlanner3 (CUTE off)
scripts/stop.sh                                         # 3. stop the simulator
```

`SKID=1` (with `FLEET` > 1) starts `../../common/launch/skid_fleet.launch.py` next to the stacks: one SKiD-SLAM
instance per rover reads that rover's FAST-LIO + SOLiD (`/rover<k>/solid/odometry`, `cloud_registered_body`); rover 1 is
`robot0` and anchors the fused map. Settings: `config/skid/benchmark_lunar.yaml`. It also records every rover's ground truth
(`/rover<k>/gt_odom`, Gazebo p3d) with `../../common/tools/gt_record.py`. When the time is up the stacks stop, SKiD-SLAM writes its keyframes and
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

### 8. Robots

| Robot | Model | Lidar | |
|---|---|---|---|
| `scout_v2` | AgileX Scout v2 (benchmark_lunar's `scout_description`) + `urdf/scout_skidpp.urdf.xacro` | 32 x 1024, 30 m, 0.538 m above base_link | skid-steer, 0.925 x 0.38 m, base_link 0.235 m above the ground |

A robot file has four parts: `model` (xacro, its arguments such as the lidar resolution, IMU rate and wheel
friction, spawn height), `nodes` (parameters of the shared nodes), `eval` (ground-truth topic, lever arm from the
estimator body: FAST-LIO tracks imu_link) and `config` (overrides of the component settings, keyed by their path
under `config/`). benchmark_lunar ships only the Scout; another robot needs its xacro with the same sensor plugins
(namespace `/rover<k>`) and a robot file.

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
| `launch/sim.launch.py` | headless gzserver on `moon.world`, fleet rovers of the robot's model |
| `config/run.yaml`, `config/robots/` | run options; one file per robot |
| `launch/odometry.launch.py`, `config/fastlio/` | FAST-LIO (`lidar_type: 3`, t = 0: a GPU scan is one rendering) and SOLiD per rover |
| `launch/cute.launch.py`, `config/cute_ros2/` | CUTE-Planner per rover, scaled to the Scout (footprint 0.95 x 0.75 m, base_link 0.235 m above the ground) |
| `scripts/` | `setup.sh`, `run.sh`, `odometry.sh`, `explore.sh`, `stop.sh`, `env.sh` (reads the config) |
| `config/skid/benchmark_lunar.yaml` | SKiD-SLAM map fusion (MarsLab's settings with the VLP-16's offset and 30 m range) |
| `tools/` | `rates.py` (sensor rates, a short drive) |
| `../../common/` | shared: `config.py`, `nodes/`, `launch/skid_fleet.launch.py`, `tools/` (`explore_check.py`, `odom_check.py`, `gt_record.py`, `eval_fused.py`) |
| `thirdparty/benchmark_lunar` | the benchmark (submodule) |
| `runs/`, `gz_ws/`, `skid_ws/`, `cute_ws/` | logs and build workspaces (not tracked) |
