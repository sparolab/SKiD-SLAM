# SKiD-SLAM# on MARE

The [MARE](https://github.com/raulcastar/MARE-Lunar-Simulator) environment of SKiD-SLAM#: lunar rovers
(Leo_Raph, Yutu) in Unreal Engine 5.7 with the [GNC-Moon-Simulator](https://github.com/raulcastar/GNC-Moon-Simulator)
ROS 2 Jazzy stack, all in Docker on Linux.

**Status (2026-11-30):** one Leo_Raph rover explores autonomously with CUTE-Planner on FAST-LIO + SOLiD (71 m travelled,
57 m from the start in 300 sim s, 0.19 m odometry RMSE); FAST-LIO + SOLiD track it within 0.04-0.08 m on fixed drives.
One to three rovers explore together (FLEET, see Several rovers; three rovers, 150 sim s: 31-35 m each). SKiD-SLAM map
fusion runs with `SKID=1` (settings `config/skid/mare.yaml`, not tuned yet); GSAT is next.

This folder holds only what is specific to MARE. The three MARE repositories are submodules in `thirdparty/`;
SKiD-SLAM comes from the repository root, CUTE-Planner from `exploration/thirdparty/`, the shared nodes from `../../../sharp/fleet` (overview: [`exploration/README.md`](../../../README.md)), as for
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
- Python 3 with PyYAML on the host (`sharp/fleet/config.py` reads the run and robot configs: `sudo apt install python3-yaml`).

### 2. Set up (once)

```bash
git clone --recursive -b skid-slam-sharp git@github.com:sparolab/SKiD-SLAM.git
cd SKiD-SLAM/exploration/envs/unreal/mare
scripts/setup.sh
```

`setup.sh` pulls the LFS content, builds the Unreal image and MARE's plugins (`mare.sh build`, with MuJoCo:
the project's MuJoCo bridge does not build without it), runs MARE's smoke test, which compiles the shaders once
(about 20 min on 20 cores; `SMOKE=0` skips it) and loads every level, and builds the GNC images. The shader
cache stays in the Docker volume `mare-unreal-ddc`. Last, it starts the SKiD-SLAM# container `$JAZZY_CT`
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
| `robot` | `leo_raph`, `yutu`, `h1`, `h1_mid360`, `h1_mid360_inv` | `config/robots/<robot>.yaml` (see Robots) |
| `fleet`, `fleet_spacing` | `1`, `10` | rovers (rover 1 is the level's, no namespace; rover k is `/rover<k>`) and their spacing [m] |
| `fleet_robots` | | one robot per member, robot 1 first, e.g. `leo_raph,h1,h1` (see Humanoid); sets `fleet` and `robot` |
| `rover_start` | `0 0 0` | moves the level's rover (and the row with it): x, y [m, Unreal's axes], turn [deg, clockwise from above] |
| `humanoid_start` | `0 0 0` | moves the humanoids from their place in the row: x, y [m, Unreal's axes], turn [deg, clockwise from above] |
| `planner` | `cute`, `gbplanner` | CUTE-Planner, or the same planner with CUTE off (plain GBPlanner3, for comparisons) |
| `odometry` | `fastlio`, `solid`, `gt` | FAST-LIO; FAST-LIO with SOLiD's loop correction; ground truth |
| `skid` | `0`, `1` | SKiD-SLAM map fusion over the rovers (`fleet` > 1) |
| `mission` | `explore`, `rocks` | `rocks` (`fleet` > 1): robot 1 explores and registers rocks, the others walk to view points beside them (`goto.py`, `rock_alloc.py`); see section 12 |
| `rover_route` | file | `mission: rocks`: robot 1 drives this recorded route (`../../../sharp/fleet/tools/make_route.py`) instead of exploring |
| `alloc_method` | `outline`, `distance`, `nearest`, `none` | `mission: rocks`: how the others choose view points (`../../../sharp/fleet/nodes/allocate.py`), for comparisons |
| `mission_s` | `0` | `mission: rocks`: its length [s]; rocks that can be reached in time come first (0: open end) |
| `rocks` | `0`, `1` | exploring robots register rocks (`rock_map.py`); score against `tools/rocks_truth.py` |
| `sim_s` | `300` | exploration time of `explore.sh` (sim seconds) |
| `gpu` | | GPU Unreal renders on (Vulkan adapter number); empty: Unreal's choice |
| `gui` | `0` | `1`: the Unreal editor on your X display instead of headless (press Play) |
| `lidar` | `360 60 1024 128 10 100 keep` | HFOV, VFOV [deg], columns, channels, Hz, range [m], camera follow; `stock`: the Blueprint's 320 x 240 at 1 Hz |
| `lidar_pixel_centres` | `1`, `0` | `1`: undo the pixel error of MARE's lidar plugin and stagger the cloud's rows, for every robot (see Humanoid) |
| `gnc_extra` | | more GNC services, e.g. `mission_control_dashboard` (web UI on http://127.0.0.1:5000) |
| `jazzy_ct` | `mare-jazzy` | SKiD-SLAM# container (rmw_zenoh, ROS domain 0) |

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
SKiD-SLAM# container on rmw_zenoh and runs `../../../sharp/fleet/tools/odom_check.py`: a fixed `/cmd_vel` plan (straight, left and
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
`sharp/fleet/nodes/planner_adapter.py` (robot odometry in a world frame at the start, the cloud as xyz), the elevation map, CUTE's
height mapping and heuristic travel map, GBPlanner with `cute_enable`, PCI, the pure-pursuit follower and
`sharp/fleet/nodes/cmd_limit.py` (0.1 m/s^2, 0.2 rad/s^2). Elevation map, travel_fill and follower are the shared nodes in `sharp/fleet/nodes`.
`../../../sharp/fleet/tools/explore_check.py` reports travel, farthest distance from the start, odometry error and tilt; logs and CSV go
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
- **CUTE height-mapping fix** (`thirdparty/CUTE-Planner`, `height_mapping_node.cpp` and `global_mapping_node.cpp`):
  the sensor origin for ray casting was composed as lidar<-base x base<-map instead of map<-base x base<-lidar. With
  MarsLab's unrotated lidar this was nearly harmless; with MARE's 20 deg pitched lidar the origin went below the
  ground in proportion to the distance from the start (1.3 m at 4.6 m), ray casting carved the height map down by
  ~1 m around the rover and the travel map saturated: exploration stopped after the first plans.
- **CUTE maps under a swaying humanoid** (in CUTE-Planner since `90b2b31`): a scan was placed with the latest pose, the one of the
  scan before (0.1 s, 1.7 deg for the walking H1: 14 cm at 5 m, 29 cm at 9 m), and `heuristic_travel` read neighbours past the edge
  of its ring buffer, which closed open ground along x, y = +-10, +-30 m from the start. Both sent the H1 long ways round.

- **Slopes.** `max_inclination` 20 deg: with 30 deg the rover climbed a crater wall to about 35 deg and rolled back;
  CUTE's travel cost (slope weight 0.25) alone never blocks a slope.
- **SOLiD's odometry rate.** solid_node verifies each loop (GICP) inside its callback for 2-4 s, so `solid/odometry`
  came at 1.5-2 Hz instead of FAST-LIO's 10 Hz and the planner and follower drove on poses up to 2 m old (the
  "2 m error" of the first SOLiD runs was this lag). With `ODOMETRY=solid`, `sharp/fleet/nodes/planner_adapter.py` applies SOLiD's
  latest correction (solid pose x FAST-LIO pose^-1 at the same stamp) to every FAST-LIO pose instead.
- **Planner crash fix** (`thirdparty/CUTE-Planner`, `rrg.cpp`): CUTE keeps a vertex whose travel-map confidence fails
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

`SKID=1` (with `FLEET` > 1) starts `../../../sharp/fleet/launch/skid_fleet.launch.py` next to the stacks: one SKiD-SLAM
instance per rover reads the odometry the rovers drive on (`fastlio/odometry`; `solid/odometry` with `ODOMETRY=solid`) and `cloud_registered_body`; rover 1 is
`robot0` and anchors the fused map. Settings: `config/skid/mare.yaml`. It also records every rover's ground truth
(GNC `/odom`, `/rover<k>/odom`: Unreal's physics pose) with `../../../sharp/fleet/tools/gt_record.py`. When the time is up the stacks stop, SKiD-SLAM writes its keyframes and
`explore.sh` prints, per robot, the fused keyframes against ground truth (`../../../sharp/fleet/tools/eval_fused.py`):

```
SKiD-SLAM: runs/skid_my_tag (N fused transforms)
robot0: 66 keyframes | fused vs GT RMSE ... m, max ... m | own odometry after a best 3-D fit RMSE ... m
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

With `ODOMETRY=fastlio` a fleet runs without `solid_node`, so SOLiD's loop closing within a robot is off: the node publishes no pose while it
verifies a loop, 2-37 s each on H1s, which left SKiD-SLAM without keyframes (open item: it should keep publishing). All stacks share
one machine: maps and planners run at nice 10, SKiD-SLAM at nice 15, so FAST-LIO and the followers come first.

### 9. Robots

| Robot | Level | GNC rover | Lidar | Size-dependent settings |
|---|---|---|---|---|
| `leo_raph` | `/Game/Lunar_Terrain_Raph` | `leo_raph` | (0.185, 0, 0.465), 20 deg down | the base settings under `config/` (0.45 x 0.45 m rover) |
| `yutu` | `/Game/Lunar_Terrain_Yutu` | `yutu` | (0.111, 0.084, 0.959), 20 deg down | box 1.5 x 1.2 m, footprint 1.4 x 1.0 m, base 0.17 m, travel limits for 0.17 m wheels, 0.2 m/s, 8 deg/s; drives 2 m forward before planning (its pitched lidar sees no ground within 1.5 m, so the planner has no edge out of the start) |

A robot file has four parts: `model` (Unreal level, GNC rover type, Blueprint class copied for `fleet` > 1),
`nodes` (parameters of the shared nodes), `eval` (ground-truth topic, lever arm) and `config` (overrides of the
component settings, keyed by their path under `config/`, e.g. `fastlio/fast_lio_mare.yaml`). MARE has one rover per
level, so the robot picks the level; GNC's rover node drives both types (`GNC_ROVER` selects its parameters and URDF).

### 10. Humanoid (Unitree H1)

```bash
scripts/setup_h1.sh                                       # once; setup.sh runs it too (H1=0 scripts/setup.sh skips it)
ROBOT=h1 scripts/run.sh                                   # the H1 in place of the level's rover; h1_mid360: the other lidar
docker exec $JAZZY_CT bash -c "$ROS2_ENV; python3 /ws/exploration/envs/unreal/mare/tools/humanoid_check.py"   # walk 75 s, rates
FLEET_ROBOTS=leo_raph,h1,h1 scripts/run.sh                # a rover and two H1s in one level (humanoid_check.py rover2)
```

`odometry.sh` and `explore.sh` take the same `ROBOT` / `FLEET_ROBOTS`. An H1 has the topics of a rover: `cmd_vel` (vx 0..1 m/s,
forward only, and wz), `odom` (ground truth of `torso_link`), `lidar/points`, `imu/data`, TF, and `fallen`.

| Robot | Lidar on the head |
|---|---|
| `h1` | the rovers' pattern: 360 x 60 deg, 1024 x 128, 10 Hz, 100 m, 20 deg down |
| `h1_mid360` | 360 x 59 deg (-7..+52), 360 x 60, 10 Hz, 40 m, level: it sees no flat ground nearer than about 14 m |
| `h1_mid360_inv` | the same, upside down (-52..+7) |

Walking, 2026-12-25: `humanoid_check.py` (75 sim s) from three starts, level, 8 deg downhill and 7 deg side slope: no fall in 7 runs, 0.39-0.40 m/s
at 0.4 commanded. `explore.sh`, 150 sim s: no fall in 4 runs (3 on ground truth, 1 on FAST-LIO), 57-60 m travelled, 27-39 m from the start.
Two falls in 39 later live drives (`odometry.sh`, `explore.sh`): once it walked onto a 0.5 m rock beside the planned route, once it leaned over
slowly while standing at zero command (7 to 13 deg in 8 s, then it toppled). Standing for 60 s it fell from two of four starts, on side
slopes of 6 and 9 deg after 11 and 16 s: do not let it wait on a slope.
Two other ways to stand were tried in the plugin and dropped (2026-12-26). Without the forward offset it keeps while standing, the H1 wanders off,
1.7-8.3 m in a minute. Holding its place along its heading keeps it within 0.6 m, but it fell in 2 of 8 stands, as often as before.
Runs with the same start and the same commands repeat to the centimetre (fixed time step): vary the start, repeats are not new samples.
Exploration passes our limits only sometimes with this policy: it can fall before the first command.
The real-time factor with one H1 is 1.0.

FAST-LIO on the H1 (`odometry.sh`, 35 m, three starts, position RMSE, 2026-12-25): `h1` 0.19 / 0.36 / 0.08 m, `h1_mid360` 0.29 /
1.25 / 1.32 m, `h1_mid360_inv` 0.44 / 0.33 / 1.24 m, measured with the lidar as MARE publishes it. UnrealLidarCam reads a beam's range
from the nearest pixel of its depth image but places the point on the beam, which is up to 0.47 deg (Mid-360 pattern) or 0.16 deg (the
rovers') away from that pixel's ray. That puts ground points 2-6 cm (0.4-2 cm) too high or low, in a pattern that moves with the sensor.
`lidar_pixel_centres: 1` places them on the pixel's ray (`nodes/unreal_lidar.py`). On one recorded `h1_mid360` drive that brought FAST-LIO from
0.50-0.76 m to 0.04 m in four replays, and live (same three starts, IMU queue 2000): `h1_mid360` 0.028 / 0.023 / 0.035 m, `h1` 0.061 /
0.525 / 0.071 m. The second start of `h1` failed the 0.30 m limit until `unreal_lidar.py` also staggered the rows of the cloud: FAST-LIO
keeps every 4th point, in a cloud of 1024 columns always the same 256 of them. Then `h1` 0.046 / 0.032 / 0.022 m, `h1_mid360` 0.029 / 0.025 /
0.035 m (2026-12-26), Leo_Raph 0.055-0.059 m in four drives. The staggering was chosen for that pattern; our test rule for the cause was
not met (one recording failed without it, two were needed), and with every 4th point replays and live drives of the same start differed.
Use `h1_mid360` for odometry only: level on the head it sees no ground nearer than about 14 m, so the planner has no terrain to plan on.
FAST-LIO takes the mean of its first 11-36 IMU samples as the gyro bias. An H1 sways while it stands, so a start can go wrong: 94, 35 and 26 deg/s
were taken in three starts, which diverged at once (1 of 20 starts of a standing H1; none of 20 with more than 500 samples, at most
6 deg/s). `build_fastlio.sh` therefore builds it with a start that averages 2 s of samples
(`mapping.imu_init_time`): none of 20 starts diverged. The robot must stand still until then.

Leo_Raph + 2 H1s with map fusion (`FLEET_ROBOTS=leo_raph,h1,h1 SKID=1 scripts/explore.sh`, 150 sim s, 2026-12-26): in three runs in a row all
three robots explored (Leo_Raph 31-35 m, the H1s 47-62 m, odometry 0.03-0.17 m RMSE) and were in one map within 0.01-0.09 m RMSE of the
ground truth. That met our limits **conditionally**: the real-time factor was 0.60 where we had asked for 0.7, so the runs were accepted
because no lidar scan and no IMU sample was lost and no pose came later than 0.3 s. They used a fine-tuned walking policy that is not part of
this repository, 500 start samples for FAST-LIO on the H1s, one start position, and Unreal pinned to 3 of 10 CPU cores. With the published
policy there is one run of 40 sim s (all fused within 0.05 m). After one of the three runs an H1 fell while it stood without commands on a slope.

- **Physics and clock.** The rovers stay on Unreal's physics; the H1s walk on MuJoCo (Unreal Robotics Lab), stepped by the plugin
  `unreal/MAREHumanoid` up to each frame's simulation time, so all share `/clock`. Both use 9.81 m/s^2. Each H1 has its own 40 m
  heightfield that follows it over the level's terrain. The two engines do not collide with each other: a rover and an H1 see each
  other in the lidar but pass through each other; H1s do collide with H1s.
- **Walking.** NVIDIA's Isaac Lab policy `Isaac-Velocity-Rough-H1-v0` at 50 Hz, on the simulator's base velocity and terrain
  heights, not on sensors. The plugin ramps the commands (0.3 m/s^2, 0.5 rad/s^2) and corrects the policy's own speed and heading
  bias. At zero command it stands nearly without stepping, and on a side slope it can lean over slowly until it falls. It falls over rocks it walks into, and turning on the spot
  on slopes is its weak point: in plain MuJoCo about 1 in 10 trials fell during 24 s of it on 7-12 deg slopes.
- **Cost.** Unreal's overlap events of the H1s' parts are switched off after Play starts (`unreal/humanoid_play.py`): nothing used them and
  they took 10 ms per robot and frame.
- **IMU.** The MuJoCo model's accelerometer and gyro in `torso_link`, 250 Hz (means of two 2 ms steps), plus white noise
  (`nodes: h1_link`). The lidar does not see the H1's own body.
  FAST-LIO's queue of 10 samples lost 16.7 % of them in a counted 132 s drive; `../../../sharp/fleet/build_fastlio.sh` builds it with
  2000 (none lost in the same drive repeated).
- **Files.** The model is MuJoCo Menagerie's (BSD 3-Clause, `unreal/h1/LICENSE`); `setup_h1.sh` fetches its meshes and
  the policy, which is not part of this repository (NVIDIA's terms apply to it).
  The first run imports the model into `Content/MuJoCoImports` (a few minutes); run `setup_h1.sh` again after changing
  `unreal/h1/h1.xml`.

### 11. What runs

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

Check on 4x RTX 3090, `Lunar_Terrain_Raph`, headless, default `LIDAR`: all four links connected;
`/lidar/points` 10.0 Hz, 64 x 1024 (360 x 60 deg; 128 channels since); `/odom` 25 Hz; `/imu/data` 30 Hz; real-time factor 0.99.
Send the rover at most about 20 commands per simulated second. Unreal works through a backlog of them one after the other: at 80/s
(`odom_check.py` without `--cmd-hz`) it first moved 50 s late, replayed old commands and overturned in 3 of 6 drives. `odometry.sh` now
sends 15/s and `cmd_limit.py` 20/s, both followed within 0.1 s; four such drives took the same route (33.3-33.4 m).

### 12. Mission rocks

`MISSION=rocks` with `FLEET_ROBOTS=leo_raph,h1,h1`: Leo_Raph explores and registers rocks, the H1s share out the view points that show
sides nobody has seen. First run (2026-12-26, 300 sim s, real-time factor 0.50-0.56), against six conditions set before it: all met.
Both H1s were on the rover's map after 89 and 100 s, within 0.06 m; they reached five view points, walked 98 and 99 m, did not fall and
stayed at least 0.45 m from true rocks of 0.25 m or more; 17 true rocks were registered. Two visits to rocks of 0.25 m showed nothing in the
H1's own lidar and are still counted as seen. `goto.py` alone reached 10 of 10 points on its fifth version; four before failed, mostly
because of the two faults in CUTE's maps (see 6). The run used a walking policy and two map fusion fixes that are not in this repository.

**Comparing ways to choose view points.** Robot 1 can drive a recorded route instead of exploring, so that every run shows the others the same rocks:

```bash
# route 1; 2: ROVER_START="-28.65 -14.13 180" HUMANOID_START="0 0 90"; 3: ROVER_START="22.35 -14.13 330" HUMANOID_START="0 0 -90"
ROVER_START="3 12 30" HUMANOID_START="0 0 -90" FLEET_ROBOTS=leo_raph,h1,h1 scripts/run.sh
FLEET_ROBOTS=leo_raph,h1,h1 MISSION=rocks MISSION_S=500 ALLOC_METHOD=outline ROVER_ROUTE=config/routes/route1.json scripts/explore.sh my_tag 500
```

`../../../sharp/fleet/tools/scan_rec.py`, started beside the run, saves the scans of all robots at their true poses; `rocks_seen.py` there computes the
share of the true outline they show (`--seconds 500 --height 0.25`). `make_route.py` makes a route from a recorded run. Results of the three ways on the
three routes: [`../../../sharp/README.md`](../../../sharp/README.md#bar_chart-results). No difference between them is shown; 5 of the 12 runs were invalid because
an H1 without a task fell.

**Films.** `FILM="VIEW;VIEW" scripts/run.sh` adds cameras that follow the robots (`unreal/MAREHumanoid/.../MareFilm.h` describes a view). The H1s' poses
are always recorded, in `Saved/skidsharp/h1_poses.bin`.

## Integration notes (SKiD-SLAM# on MARE)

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
  gravity; with a lunar IMU, build it with `GRAVITY=1.62` (`../../../sharp/fleet/build_fastlio.sh`).
- **Point times.** A scan is rendered in one frame, so all points share the message time; FAST-LIO reads the cloud
  as Ouster fields (`lidar_type: 3`) with t = 0. Its Velodyne handler would invent per-point times from the azimuth.
- **One rover per level.** The rover links use fixed ports, so several rovers need one Blueprint and one set
  of ports per rover (and namespaced GNC nodes).
- **Middleware.** GNC runs on rmw_zenoh; the SKiD-SLAM# container (`$JAZZY_CT`, default `mare-jazzy`) runs on
  rmw_zenoh too (`ROS2_ENV` in `scripts/env.sh`).
- **Tipping.** Step changes of `/cmd_vel` tip the rover over in lunar gravity (see FAST-LIO); exploration drives
  through `sharp/fleet/nodes/cmd_limit.py`.

## Layout

| Path | What |
|---|---|
| `scripts/` | `setup.sh`, `run.sh`, `odometry.sh`, `explore.sh`, `stop.sh`, `check.sh`, `env.sh` (reads the config), `capture.sh`, `rviz_capture.sh` |
| `config/run.yaml`, `config/robots/` | run options; one file per robot |
| `config/fastlio/`, `config/cute_ros2/`, `config/skid/`, `launch/` | FAST-LIO, SOLiD, CUTE-Planner and SKiD-SLAM settings; `odometry_mare`, `cute_mare` and `gnc_rover` launch files |
| `../../../sharp/fleet/` | shared: `config.py`, `nodes/` (`planner_adapter.py`, `cmd_limit.py`, elevation map, follower, travel_fill), `launch/skid_fleet.launch.py`, `tools/` (`explore_check.py`, `odom_check.py`, `gt_record.py`, `eval_fused.py`) |
| `unreal/` | Python run inside the Unreal editor: `remote_setup.py` (over Remote Execution), `spawn_rovers.py`, `lidar_config.py` (copied to MARE's `Saved/skidsharp/` by `run.sh`) |
| `nodes/`, `launch/robot.launch.py` | `h1_link.py` (an H1's cmd_vel, odom, IMU), `unreal_lidar.py` (lidar of the H1s, optionally of the rovers) |
| `unreal/MAREHumanoid/`, `unreal/h1/` | the H1's Unreal plugin; its MuJoCo model and the policy converter |
| `tools/` | `humanoid_check.py`, `drive_check.py` (`check.sh`), `solid_record.py` + `solid_analyze.py` (SOLiD loops vs ground truth), `fleet_check.py` (several rovers), `rocks_truth.py` (the level's true rocks), `goto_check.py` (`goto.py` to given points against ground truth) |
| `thirdparty/MARE-Lunar-Simulator` | Unreal project (levels, rovers, sensor plugins) and its Docker scripts (`docker/linux/`) |
| `thirdparty/GNC-Moon-Simulator` | ROS 2 GNC stack (rover base, sensors, planner, mission control) |
| `thirdparty/Unreal-Moon-Terrain-Generation` | Terrain Studio: terrain, craters, rocks, ground-truth masks |
| `runs/`, `skid_ws/`, `cute_ws/` | logs, build workspaces (not tracked) |

`setup.sh` keeps MARE-Lunar-Simulator's git directory inside its folder rather than under the root
`.git/modules`: MARE's build runs git in its container, which mounts only `thirdparty/`.
