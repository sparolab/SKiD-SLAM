# SKiD-SLAM++: Multi-Robot Exploration

Multi-rover autonomous exploration on top of SKiD-SLAM: each rover runs **FAST-LIO + SOLiD** (odometry with its
own loop closures), **CUTE-Planner** (graph-based exploration with a traversability map: heuristic or **GSAT**), and
**SKiD-SLAM** merges the rovers' maps when they meet. The same stack, scripts, options and outputs in three planetary
simulators.

| Simulator | Folder | Robots | Status (2026-11-30) |
|---|---|---|---|
| [MarsLab](https://github.com/kimhoyun-robotair/MarsLab) (Isaac Sim 5.1) | [`envs/isaac_sim/marslab`](envs/isaac_sim/marslab/README.md) | Perseverance, Curiosity, Spirit, Opportunity; 1-3 | exploration + GSAT + map fusion |
| [MARE](https://github.com/raulcastar/MARE-Lunar-Simulator) (Unreal Engine 5.7) | [`envs/unreal/mare`](envs/unreal/mare/README.md) | Leo_Raph, Yutu; 1-3 | exploration + map fusion |
| [benchmark_lunar](https://github.com/er1c-cartman/benchmark_lunar) (Gazebo Classic 11) | [`envs/gazebo/benchmark_lunar`](envs/gazebo/benchmark_lunar/README.md) | AgileX Scout v2; 1-3 | exploration + map fusion |

Everything runs in Docker; ROS 2 Jazzy on the SKiD-SLAM++ side. The SKiD-SLAM core (`../ros2`, `../core`) and its
dependencies (`../thirdparty/{SOLiD,KISS-Matcher,small_gicp}`) are the repository's own; this folder holds the rest.

## Layout

```
exploration/
├── envs/
│   ├── common/                     simulator-independent parts, used by every environment
│   │   ├── config.py               run options and robot configs (every script and launch file reads through it)
│   │   ├── nodes/                  planner_adapter, elevation_map, travel_fill, follower, cmd_limit
│   │   ├── launch/skid_fleet.launch.py   SKiD-SLAM map fusion over a fleet
│   │   └── tools/                  explore_check, odom_check, gt_record, eval_fused
│   ├── isaac_sim/marslab/          MarsLab (+ nodes/: MarsLab adapter, GSAT; ros2/: the GBPlanner port)
│   ├── unreal/mare/                MARE    (+ unreal/: Python run inside the Unreal editor)
│   └── gazebo/benchmark_lunar/     Gazebo  (+ urdf/, docker/)
└── thirdparty/
    ├── CUTE_planner/               exploration planner (branch ros2_gbplanner3, private)
    ├── GSAT_Traversability/        learned traversability (branch ros2)
    └── sparo-kiss-icp/             KISS-ICP odometry (MarsLab, odometry: kiss)
```

Every environment folder has the same parts:

| Path | What |
|---|---|
| `scripts/setup.sh` | once: submodules, images, containers, builds |
| `scripts/run.sh` | start the simulator with `fleet` rovers of `robot`; returns when they are ready |
| `scripts/odometry.sh [TAG] [PLAN]` | FAST-LIO + SOLiD on one rover and a fixed drive against ground truth |
| `scripts/explore.sh [TAG] [SIM_S]` | a planner stack per rover, initialization, `sim_s` of exploration with metrics (+ map fusion with `skid: 1`) |
| `scripts/stop.sh` | stop everything |
| `scripts/env.sh` | reads the config (sourced by the others) |
| `config/run.yaml` | run options (below) |
| `config/robots/<robot>.yaml` | everything that depends on the robot |
| `config/fastlio/`, `config/cute_ros2/`, `config/skid/` | component settings (tuned for the default robot) |
| `launch/` | the stack per rover: odometry, planner (maps, GBPlanner/CUTE, PCI, follower) |
| `tools/` | environment-specific checks |
| `runs/` | logs and results (not tracked) |
| `*_ws/` | colcon workspaces (not tracked; rebuild after moving the repository) |

## Install

```bash
git clone -b skid-slam-pp git@github.com:sparolab/SKiD-SLAM.git
cd SKiD-SLAM/exploration/envs/<simulator>/<env>
scripts/setup.sh            # once: fetches the submodules it needs, builds; requirements in the environment's README
```

| | MarsLab | MARE | benchmark_lunar |
|---|---|---|---|
| GPU | RTX (ray tracing) | NVIDIA (Vulkan) | none (lidar rendered by Mesa) |
| Image | `nvcr.io/nvidia/isaac-sim:5.1.0` | `ghcr.io/epicgames/unreal-engine:dev-slim-5.7.4` (Epic account linked to GitHub) | built (`docker/Dockerfile`) |
| Disk | Isaac Sim image + 0.7-1.9 GB per scene | about 90 GB | about 6 GB |
| Setup | `ACCEPT_EULA=Y scripts/setup.sh` (`GSAT=1`, `SCENES="..."`) | `scripts/setup.sh` (first shader compile ~20 min) | `scripts/setup.sh` |

## Run

The same commands in every environment, from its folder:

```bash
scripts/run.sh                          # the simulator (config/run.yaml)
scripts/odometry.sh my_tag mixed        # optional: odometry on a fixed drive vs ground truth
scripts/explore.sh my_tag 300           # exploration, 300 sim s, metrics per rover
scripts/stop.sh

FLEET=3 scripts/run.sh                  # three rovers
FLEET=3 SKID=1 scripts/explore.sh my_tag 600     # ... with SKiD-SLAM map fusion
PLANNER=gbplanner scripts/explore.sh my_tag      # GBPlanner instead of CUTE
ROBOT=yutu scripts/run.sh               # another robot (config/robots/)
```

## Config

Options come from `config/run.yaml`; a run can override them with another file (`CONFIG=my_run.yaml`, same keys) or
with environment variables (upper case, e.g. `FLEET=3`), which win over both. `explore.sh` writes the options it ran
with, and the robot file, to `runs/explore_<tag>_config.yaml`.

| Option | MarsLab | MARE | benchmark_lunar | |
|---|---|---|---|---|
| `scene` | `main_crater`, `jezero_plain`, `grand_canyon`, `mars_base` | `lunar_terrain` | `moon` | the map |
| `robot` | `perseverance`, `curiosity`, `spirit`, `opportunity` | `leo_raph`, `yutu` | `scout_v2` | `config/robots/<robot>.yaml` |
| `fleet` | 1-3 | 1-3 | 1-3 | number of rovers |
| `fleet_spacing` | (per scene: `config/scenes/<scene>/fleet_<n>.yaml`) | 10 m | 10 m | distance between the rovers' starts |
| `planner` | `cute`, `gbplanner` | `cute`, `gbplanner` | `cute`, `gbplanner` | CUTE-Planner or GBPlanner (MarsLab: the earlier ROS 2 port; elsewhere CUTE's planner with CUTE off) |
| `travel` | `heuristic`, `gsat` | | | CUTE's traversability map |
| `odometry` | `fastlio`, `solid`, `gt`, `kiss` | `fastlio`, `solid`, `gt` | `fastlio`, `solid`, `gt` | FAST-LIO; with SOLiD's loop closures; ground truth; KISS-ICP |
| `skid` | `0`, `1` | `0`, `1` | `0`, `1` | SKiD-SLAM map fusion (`fleet` > 1) |
| `sim_s` | 300 | 300 | 300 | `explore.sh` duration (sim seconds) |
| containers, ROS domain | `isaac_ct`, `jazzy_ct`, `ros_domain_id` (73) | `jazzy_ct` (rmw_zenoh, domain 0); `gui`, `lidar`, `gnc_extra` | `gz_ct`, `jazzy_ct`, `ros_domain_id` (81) | |

Defaults (first value) are in each `config/run.yaml`. GSAT (`travel`) has a trained model for MarsLab only so far.

### Robots

A robot file (`config/robots/<robot>.yaml`) holds everything that depends on the robot, in four parts:

```yaml
description: ...
model:    # how the simulator builds it: MarsLab profile (+ lidar / IMU overrides), MARE level + GNC rover type,
          # Gazebo xacro + arguments
nodes:    # parameters of the shared nodes: planner_adapter (lidar pose, estimator body), elevation_map (footprint,
          # base height), follower (speeds, lookahead), cmd_limit, travel_fill (MarsLab: marslab_adapter)
eval:     # ground-truth topic and the lever arm from the estimator body (explore.sh skid: 1, odometry.sh)
config:   # overrides of the component settings, keyed by their path under config/:
  fastlio/fast_lio_<env>.yaml: {mapping: {extrinsic_T: [...]}}
  cute_ros2/gbplanner_config.yaml: {RobotParams: {size: [...]}, PlanningParams: {cute_footprint_length: ...}}
  cute_ros2/heuristic_travel.yaml: {step_crit: ...}
  skid/<env>.yaml: {fastlio: {lidar_offset: [...]}}
  cute_ros2/pci_config.yaml: {init_motion_enable: true, init_motion: {x_forward: 2.0}}
```

The component files under `config/` are tuned for each environment's default robot; another robot overrides what
differs (lidar mount, size, footprint, travel limits, speeds). A new robot is a new file.

Every robot explores on its own with CUTE and FAST-LIO (2026-12-01, one rover, `explore.sh`, no "not clear" stop):

| Environment | Robot | Sim s | Travel | Odometry error RMSE | What its file changes |
|---|---|---|---|---|---|
| Gazebo | `scout_v2` | 120 | 23.2 m | 1.68 m | (default) |
| MARE | `leo_raph` | 120 | 25.9 m | 0.04 m | (default) |
| MARE | `yutu` | 180 | 21.1 m | 0.04 m | size, speeds; drives 2 m before planning (its pitched lidar sees no ground within 1.5 m) |
| MarsLab | `perseverance` | 180 | 11.1 m | 0.05 m | (default) |
| MarsLab | `curiosity` | 180 | 33.1 m | 0.07 m | lidar added; self-filter box to the arm turret |
| MarsLab | `spirit` | 120 | 29.5 m | 0.08 m | lidar added; half-size box, footprint, speeds; self-filter box over the solar wings |
| MarsLab | `opportunity` | 180 | 33.1 m | 0.14 m | same as `spirit` |

A robot that stays put with many "not clear" lines usually sees itself (widen the self filter: `min_range` or
MarsLab's `self_box_*`) or has no edge out of its start (collision box in the terrain, or unseen ground around it).

## Results

`explore.sh` prints per rover:

```
rover1_explore SUMMARY 300 sim s: travel 76.77 m, farthest 62.83 m, odom err RMSE 0.678 m (max 1.733), max tilt 12.3 deg
rover1_explore: 'not clear' 0, nodes died during the run: 0
```

with the time series in `runs/explore_<tag>_<rover>.csv` (`t, gt_x, gt_y, gt_z, odom_err, travel`). With `skid: 1` it
records every rover's ground truth (`envs/common/tools/gt_record.py`) and prints the fused keyframes against it per
robot (`envs/common/tools/eval_fused.py`):

```
SKiD-SLAM: runs/skid_my_tag (10 fused transforms)
robot0: 69 keyframes | fused vs GT RMSE 0.70 m, max 1.54 m | own odometry after a best 2-D fit RMSE 0.19 m
robot1: 22 keyframes | fused vs GT RMSE 0.93 m, max 1.59 m | own odometry after a best 2-D fit RMSE 0.25 m
```

"not fused" means that robot never shared a place with the others: robots merge when they meet (SOLiD proposes
places, KISS-Matcher must register them with `min_kiss_inliers` inliers, PCM must find the loops consistent).
Keyframes and ground truth: `runs/skid_<tag>/`; loops and robot-to-robot transforms: `runs/explore_<tag>_skid.log`.

## Shared nodes (`envs/common/nodes`)

Their robot-dependent parameters come from the robot file (`nodes:`); topics from the launch files.

| Node | What | Parameters (default) |
|---|---|---|
| `planner_adapter.py` | simulator -> planner: odometry in a world frame at the start, the planner's TF tree (`world -> body -> lidar`), the lidar as xyz (MARE, Gazebo; MarsLab has `nodes/marslab_adapter.py`) | `odom_source` (`gt`; or an estimator topic), `correction_source` (`''`; SOLiD's loop-corrected odometry), `gt_topic`, `cloud_topic`, `lidar_xyz`, `lidar_quat` (lidar in base_link), `est_base_xyz` (base_link in the estimator body), `world_frame`/`body_frame`/`lidar_frame`, `min_range` (0.3) |
| `elevation_map.py` | elevation map for GBPlanner ground mode: mean lidar z per cell, the footprint filled with the rover's ground height | `res` (0.5), `half_size` (40), `extent` (300), `max_range` (40), `footprint_radius` (2.5), `base_height` (0.05), `world_frame` |
| `travel_fill.py` | CUTE travel map: never-seen cells under the rover get a fixed cost | `radius` (2.0), `fill` (0.0) |
| `follower.py` | pure-pursuit follower (PCI trajectory -> cmd_vel) | `v` (1.2), `w` (0.5), `lookahead` (2.5), `turn_in_place_rad` (1.0), `discrete_steer` (true: rocker-bogie arcs; false: continuous, skid-steer), `w_arc`, `arc_on_rad`, `arc_off_rad`, `aligned_rad`, `cmd_topic` |
| `cmd_limit.py` | acceleration limits between the follower and the rover (step commands tip small rovers over) | `acc_v` (0.1), `acc_w` (0.2), `timeout` (0.5), `cmd_topic` |

Map fusion over a fleet (`envs/common/launch/skid_fleet.launch.py`, started by `skid: 1`): `odom_ns` (each rover's
odometry namespace, robot0 first; `.` for none), `params` (`config/skid/<env>.yaml` with the robot's overrides),
`save_dir`, `odom` (`solid/odometry`), `cloud` (`cloud_registered_body`). Robot 0 anchors the fused map.

## Notes

- MarsLab renders with ray tracing at about 0.1-0.4x real time; MARE's lidar is four GPU depth captures (10 Hz with one
  rover, 6.4 Hz with two); benchmark_lunar's lidar is software-rendered, so its fleets run slower than real time.
- FAST-LIO needs the rover standing still for its first seconds (gravity and bias initialization); `explore.sh` and
  `odometry.sh` wait for that. FAST-LIO is built per environment with its gravity (`GRAVITY=3.72` Mars, `1.62` Moon).
- The planners do not avoid each other: rovers started a few metres apart can collide.
- Moving the repository: delete the workspaces' `build/`, `install/`, `log/` and re-run `scripts/setup.sh`.
