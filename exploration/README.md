# SKiD-SLAM++ exploration

Distributed cooperative exploration for a heterogeneous robot team in Gazebo (ROS 1 Noetic). The robots start at
unknown poses relative to each other and there is no central server: each robot runs its own SKiD-SLAM back end and
registers its map to its teammates' with InLiER descriptors and Commerge++ matching, over a range-limited
robot-to-robot link. The team in the `campus` scene:

- **Scout** (wheeled): FAST-LIO odometry, GBPlanner 3 with CUTE traversability.
- **ANYmal C** (legged): tbai locomotion controller, a selectable LiDAR-inertial odometry backend, GBPlanner 3 with
  ART Planner navigation.
- **Drone**: KISS-IMU odometry, GBPlanner 3 in its aerial mode.

Mapping mode (SKiD-SLAM on recorded LiDAR/IMU data) is described in the [root README](../README.md).

## 1. Requirements and install

- Linux host with Docker and BuildKit (`docker buildx`), network access during the build.
- About 16 GB of disk for the image, 16 GB of RAM or more, 2-3 hours for the first build.
- No GPU is needed: Gazebo renders its sensors on a headless X display in the container.

```bash
git clone -b skid-slam-pp https://github.com/sparolab/SKiD-SLAM.git
cd SKiD-SLAM
SKID_OUTPUTS=<outputs> bash docker/run.sh --exploration
```

This builds the image `skid-slam:exploration` from the checked-out commit (uncommitted changes are not part of it),
starts the container `skid-exploration` and opens a shell in it. `<outputs>` is a host folder for the run
directories, mounted at `/sspp_outputs`; without `SKID_OUTPUTS` they go to the docker volume
`skid-exploration-outputs`. The image holds the repository (`/opt/skid-slam`), its built catkin workspace
(`/sspp_ws`), the Gazebo scenes, the ANYmal C model, KISS-IMU, the tbai controller and the Python environments of
Commerge++ and Rerun. `/opt/skid_env/MANIFEST.txt` in the image lists the commits and packages it is made of.

| `docker/run.sh` | |
|---|---|
| `--build-only` | build the image, start no container |
| `--rebuild` | build even when the image exists |
| `--dry-run` | print the commands instead of running them |
| `SKID_JOBS=<n>` | parallel build jobs per stage (default 4) |
| `SKID_GPUS=<value>` | value for `docker run --gpus` (default: none) |
| `SKID_KISS_PYDEPS=<file>` | KISS-IMU's Python package list in `exploration/docker/` (default `kiss_pydeps38.txt`, CPU torch) |

Stop and remove the container with `docker rm -f skid-exploration`.

### Optional parts

**GPU build of KISS-IMU's torch.** The default image carries the CPU build of torch. KISS-IMU uses torch only
when `SKID_KISSIMU_WARMSTART` is set. For the CUDA 12.1 build (about 4 GB more), build the image by hand with the
build argument, then start it with a GPU:

```bash
SKID_KISS_PYDEPS=kiss_pydeps38_cu121.txt SKID_GPUS=all bash docker/run.sh --exploration --rebuild
```

**BIEVR-LIO for the ANYmal** (`SKID_R2_LIO_BACKEND=bievr`). Not in the image. Inside the container:

```bash
SSPP_BIEVR_LIO=1 bash exploration/scripts/setup.sh --env campus-ros1   # fetch the pinned BIEVR-LIO sources
bash exploration/scripts/setup_bievr_lio.sh                            # Ceres 2.2.0 + BIEVR-LIO into /opt/bievr_lio
skid-build-ws bievr_lio_ros1                                           # the ROS 1 node
```

Without these steps the package is skipped at build time and `SKID_R2_LIO_BACKEND=bievr` stops the run with one
line. Details: `envs/common/ros1/bievr_lio_ros1/README.md`.

**Your own checkout in the environment.** The Dockerfile target `env` is the image without the repository and its
workspace, for a checkout mounted at `/opt/skid-slam`:

```bash
mkdir -p <ctx> && git bundle create <ctx>/skid-slam.bundle HEAD
docker buildx build -f exploration/docker/Dockerfile.noetic --target env -t skid-slam:exploration-env <ctx>
docker run -d --name skid-env --init --shm-size 2g \
  -v <repo>:/opt/skid-slam -v <outputs>:/sspp_outputs skid-slam:exploration-env
docker exec -it skid-env bash
git submodule update --init                             # inside, once per checkout
bash exploration/scripts/setup.sh --env campus-ros1     # inside, once per checkout: submodules, patches, links
skid-build-ws                                           # inside: catkin build of /sspp_ws (JOBS=<n>, default 4)
```

## 2. Quick start

Inside the container:

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus
```

Three robots explore the campus scene until 1700 s of simulated time. The run is headless (no Gazebo or RViz
window). Ctrl-C stops it through its own cleanup.

| Argument | Default | Meaning |
|---|---|---|
| `config` | (pass `campus`) | run profile `exploration/configs/<config>.env` |
| `stop` | `1700` | stop at this simulated time, s |
| `seed` | empty | Gazebo seed (empty: 103) |
| `output_dir` | empty | where the run directory goes (empty: `$SKID_OUTPUTS`, else `/sspp_outputs`) |
| `rerun` | empty | `true` / `false`: record `skid.rrd` (empty: the profile's setting, `true` for `campus`) |

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus stop:=600 seed:=7 output_dir:=/sspp_outputs/try1
```

**Outputs.** Each run writes one folder `anchor_run_XXXXXX/` below `/sspp_outputs` (`<outputs>` on the host); the
file `LAST_RUN_<slot>` there holds the path of the latest run. See [Outputs and logs](#6-outputs-and-logs).

**Viewing.** The run records `<run folder>/skid.rrd` for [Rerun](https://rerun.io): a team map placed by one
robot's own merge, each robot's own map with its planner graph and frontiers, a chase view per robot, and RSSI and
event plots. Open it on the host with a viewer of the same version as the logger (0.46.1); the viewer needs a GPU:

```bash
uv venv --python 3.12 <venv>
uv pip install --python <venv>/bin/python rerun-sdk==0.46.1
<venv>/bin/rerun <outputs>/anchor_run_XXXXXX/skid.rrd      # a recording, finished or still growing
```

The first run converts the scene mesh for the viewer once, which takes a few minutes and about 20 GB of memory;
`rerun:=false` skips the recording. Layout and live streaming: `envs/common/ros1/skid_rerun/README.md`.

## 3. Robots and odometry

| Robot | Platform | LiDAR | Odometry | Planner | Navigation / control |
|---|---|---|---|---|---|
| `robot1` | Scout | OS1-64 | FAST-LIO | GBPlanner 3 + CUTE | AEDE local planner |
| `robot2` | ANYmal C | Livox Avia | FAST-LIO (default) or BIEVR-LIO | GBPlanner 3 | ART Planner, tbai controller |
| `robot3` | Drone | Livox Mid-360 | KISS-IMU | GBPlanner 3 aerial | aerial flight backend |

Ground truth from the simulator is logged for evaluation only and is not an input of any robot.

**ANYmal backend.** `SKID_R2_LIO_BACKEND=fastlio` (default) or `bievr` (optional, see
[Optional parts](#optional-parts)):

```bash
SKID_R2_LIO_BACKEND=bievr roslaunch skid_slam run.launch mode:=exploration config:=campus
```

**ANYmal re-level.** `SKID_R2_RELEVEL=on` corrects the roll and pitch of the ANYmal's odometry frame from the mean
accelerometer reading over `SKID_R2_RELEVEL_TAU_S` seconds (default 20). It uses the IMU acceleration and the
backend's own odometry only, works with either backend, and writes `<run folder>/robot2_relevel_status.jsonl`.

**Third-party parts.** All are fetched at pinned commits by the image build; none is copied into this repository
except as patches (`patches/`).

| Part | Source | Licence |
|---|---|---|
| SKiD-SLAM++ (this repository) | | BSD-3-Clause |
| FAST-LIO | `thirdparty/SOLiD/thirdparty/FAST_LIO` | see upstream |
| KISS-IMU | `sparolab/KISS-IMU` | see upstream |
| BIEVR-LIO (optional) | `ethz-asl/BIEVR-LIO` | BSD-3-Clause |
| Ceres 2.2.0 (with BIEVR-LIO) | `ceres-solver` | BSD-3-Clause |
| InLiER | `LTU-RAI/InLiER` | see upstream |
| Commerge++ | `sparolab/Commerge`, branch `commergepp` | see upstream |
| KISS-Matcher, small_gicp | `MIT-SPARK/KISS-Matcher`, `koide3/small_gicp` | see upstream |
| GBPlanner 3 + CUTE | `sparolab/CUTE-Planner` | see upstream |
| ART Planner | `leggedrobotics/art_planner` | see upstream |
| tbai controller | `tbai-lab/tbai_ros`, `tbai-lab/tbai` | see upstream |
| ANYmal C model | generated from `ntnu-arl/gbplanner_ros` (its licence is kept as `UPSTREAM_LICENSE`) | see upstream |
| AEDE scenes and local planner | `HongbiaoZ/autonomous_exploration_development_environment` | see upstream |
| CHAMP, Scout / Husky / Livox simulation | `chvmp/champ`, `chvmp/robots`, `agilexrobotics/ugv_gazebo_sim`, `dongjineee/husky`, `Livox-SDK/livox_laser_simulation`, `chvmp/yocs_velocity_smoother` | see upstream |
| Scout IMU sensor plugin | `envs/common/ros1/skid_hardware/LICENSE.scout_ros_imu_sensor` | Apache-2.0 |

## 4. How it works

1. **RSSI rendezvous at the anchor.** The robots do not know each other's poses. Each one explores with its own
   planner while the signal strength of a fixed RF anchor guides it toward the anchor, where it holds.
2. **Map fusion.** Robots that meet register their maps (InLiER descriptors, Commerge++ matching, consistency
   checks) and each robot's SKiD-SLAM back end optimises the robot-frame graph. Every robot keeps its own estimate
   of its teammates' frames.
3. **First CBBA auction.** Once a fusion is accepted, the robots divide the unexplored regions of the fused map by
   a consensus-based bundle auction.
4. **Travel** to the assigned region.
5. **Release on arrival.** On arrival the robot drops its assignment and
6. **explores freely** with its own planner.
7. **Proximity meeting.** When two joined robots come close again, they register once, optimise, exchange the
   corrected poses and hold one auction. A stall or exhausted frontiers also start an auction.

Stages 5-7 are behind switches. The default profile `campus` leaves them off: it is the older flow, in which the
team plans its next meeting at each meeting (`SKID_MEET=periodic`) and a robot keeps its region until the next
auction. This default will change. The profile `campus_flow` is `campus` with the switches of the designed flow on:

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus_flow
```

| Set by `campus_flow` | Value | `campus` | Meaning |
|---|---|---|---|
| `SKID_COOP_RELEASE_ON_ARRIVAL` | `on` | `off` | drop the assigned region on arrival and explore freely |
| `SKID_COOP_KEEP_TARGET` | `on` | `off` | a travelling robot keeps its region through a round it did not start |
| `SKID_COOP_FREE_LOCAL` | `on` | `off` | a freely exploring robot bids only on nearby regions in a round it did not start |
| `SKID_COOP_IDLE_GAP` | `on` | `off` | idle rounds also keep the smallest time between auctions |
| `SKID_COOP_AUCTION_MIN_GAP_S` | `60` | `0` | smallest time between two auctions, s |
| `SKID_COOP_TARGET_LOCAL` | `on` | `off` | the planner's local step goes toward the assigned region |
| `SKID_COOP_TARGET_STRICT` | `on` | not set (off) | the planner takes a region target only when it is set and fresh |
| `SKID_MEET_MATE_PROXIMITY_M` | `30` | `0` | proximity meeting: joined robots closer than this, m |
| `SKID_MEET_MATE_REGISTER` | `on` | `off` | the proximity meeting registers first, then holds its auction |
| `SKID_INTRA_NATURAL` | `on` | `off` | intra-robot loop closing also at meetings that were not planned |
| `SKID_INTRA_ODOM_CONSISTENCY` | `on` | `off` | intra-robot loops must agree with the odometry's relative pose |
| `SKID_R2_RELEVEL` | `on` | `off` | ANYmal re-level |
| `SKID_R2_MAX_SPEED` | `0.5` | empty (0.3) | ANYmal speed, m/s |
| `SKID_AERIAL_BELOW_BAND_CLIMB`, `SKID_AERIAL_INFLIGHT_HEIGHT`, `SKID_DRONE_GROUND_CAP_STALE` | `on` | `off` | drone: recovery when its body is below the height band |
| `SKID_GB_BOUND_XY` | `150` | not set (460) | mission box: half extent around each robot's start, m |

Every other setting is the same in both profiles (`scripts/test_flow_profile.sh` checks it), and each of these is
still overridable from the environment.

## 5. Configuration

A run is defined by a **run profile**, `configs/campus.env` or `configs/campus_flow.env`, layered on a **base condition**, `configs/sspp.env`
(planners, start poses, merge settings). In a profile, `NAME=VALUE` is fixed and `NAME?=VALUE` is a default that
the calling environment overrides, as in the commands above. A variable that neither file sets is also read from
the environment. To change a fixed value, copy `configs/campus.env` to `configs/<name>.env`, edit it and pass
`config:=<name>`.

Every option is documented at the top of `scripts/run_scene.sh`; `configs/known_options.txt` lists every known
name, and a run warns about any `SKID_*` variable that is not in it. The switches a user is most likely to touch
(value in the `campus` run; "env" = overridable from the environment, "profile" = fixed, change it in a copy):

| Option | `campus` value | Set from | Meaning |
|---|---|---|---|
| `SKID_R2_LIO_BACKEND` | `fastlio` | env | ANYmal odometry: `fastlio` or `bievr` |
| `SKID_R2_RELEVEL` | `off` | env | ANYmal re-level (roll / pitch from the accelerometer) |
| `SKID_R2_RELEVEL_TAU_S` | `20` | env | averaging time of the re-level, s |
| `SKID_R2_MAX_SPEED` | empty | env | ANYmal speed, m/s (empty: the platform's 0.3) |
| `SKID_R1_LIO_BACKEND`, `SKID_R3_LIO_BACKEND` | `fastlio`, `kissimu` | profile | Scout and drone odometry |
| `SKID_ANYMAL_CONTROLLER` | `tbai` | env | ANYmal locomotion controller: `tbai` or `champ` |
| `SKID_R1_PLANNER`, `SKID_R2_PLANNER`, `SKID_R3_PLANNER` | `cute`, `gbplanner`, `gbplanner` | env | exploration planner per robot |
| `SKID_SOLO` | empty | env | `robot1` / `robot2` / `robot3`: launch only that robot |
| `SKID_GB_BOUND_XY`, `SKID_GB_BOUND_Z` | `460`, `65` | env | mission box: half extents of GBPlanner's global box around each robot's start, m |
| `SKID_GB_AERIAL_Z_MIN`, `SKID_GB_AERIAL_Z_MAX` | `-6`, `8` | env | drone: height limits of that box, m in the drone's map frame |
| `SKID_DRONE_MIN_AGL`, `SKID_DRONE_MAX_AGL` | `0.8`, `5.0` | env | drone: body height above observed ground, m |
| `SKID_RELAY_LINK_MODE` | `rssi` | profile | robot-to-robot link: `rssi` (up while the RSSI is above `SKID_RELAY_THRESHOLD_DBM`, default -70 dBm) or `ideal` (every message delivered) |
| `SKID_WHOLE_TEAM_RENDEZVOUS` | `true` | profile | a robot keeps the anchor guidance until its merge holds the whole team |
| `SKID_WHOLE_TEAM_MAX_WAIT_S` | `200` | env | longest wait for the whole team at the anchor, s |
| `SKID_MEET_DIRECT` | `on` | profile | registration at a meeting on the last keyframes of the arriving robot |
| `SKID_CROSS_LEVEL_GATE` | `on` | profile | drop a registration whose transform tilts more than 1 deg |
| `SKID_INTRA_LOOP` | `on` | profile | intra-robot loop closing |
| `SKID_INTRA_ODOM_CONSISTENCY` | `off` | env | intra-robot loops must agree with the odometry's relative pose |
| `SKID_GB_COOP`, `SKID_COOP_CBBA` | `on`, `on` | profile | cooperative stage after the fusion, with CBBA auctions |
| `SKID_COOP_RELEASE_ON_ARRIVAL` | `off` | env | drop the assigned region on arrival and explore freely |
| `SKID_COOP_FREE_EXPLORE_S` | `0` | env | with release on arrival: auction after this long in free exploration, s (0 = no timer) |
| `SKID_COOP_KEEP_TARGET` | `off` | env | a travelling robot keeps its region through a round it did not start |
| `SKID_COOP_FREE_LOCAL` | `off` | env | a freely exploring robot bids only on regions within 10 m in a round it did not start |
| `SKID_COOP_AUCTION_MIN_GAP_S` | `0` | env | smallest time between two auctions, s (0 = off) |
| `SKID_MEET_MATE_PROXIMITY_M` | `0` | env | proximity meeting: joined robots closer than this, m (0 = off) |
| `SKID_MEET_MATE_REGISTER` | `off` | env | the proximity meeting registers first, then holds its auction |
| `SKID_MEET_MATE_REGISTER_TIMEOUT_S` | `60` | env | the auction comes at the latest this long after the meeting opened, s |
| `SKID_MEET_DIRECT_RETRY_S` | `0` | env | retry the meeting registration of an unjoined pair after this long, s (0 = off) |
| `SKID_DRONE_GROUND_CAP` | `on` | profile | drone goals no higher than the ground its LiDAR can still measure |
| `SKID_AERIAL_BELOW_BAND_CLIMB`, `SKID_AERIAL_INFLIGHT_HEIGHT` | `off`, `off` | env | drone: climb back into the height band; recheck the band in flight |
| `SKID_SIM_RTF_MAX` | `0.2` | env | cap of the simulation speed, x real time (0 = none) |
| `SKID_SLOT` | `43` | env | port slot, to run beside another run (Gazebo port 14612 + 10 x slot) |
| `SKID_GAZEBO_SEED` | `103` | env or `seed:=` | Gazebo seed |
| `SKID_RERUN` | `true` | env or `rerun:=` | record `skid.rrd` |
| `SKID_R2_SENSOR_BAG_S` | `0` | env | record the ANYmal's raw sensors to `robot2_sensors.bag` until this simulated time, s |
| `SKID_OUTPUTS` | `/sspp_outputs` | env or `output_dir:=` | where run folders go |

**Removed names.** `SKID_HF_*` variables only give a warning; the backend value `fastlio_hf` and
`SKID_INITIAL_MEETING=on` stop the run with one line.

**Scene and environment files.** The scene is `campus` (`envs/gazebo/campus/ros1`: world and
`campus_three.launch`); its scene profile is `envs/common/ros1/skid_exploration/config/scenes/campus.yaml`, the
fleet `config/fleets/heterogeneous.yaml` there, and the start poses are in `configs/sspp.env`.

**Mission box.** GBPlanner explores inside a global box around each robot's own start pose. Shrink it to keep the
robots, the drone above all, over the area of interest:

```bash
SKID_GB_BOUND_XY=<m> SKID_GB_AERIAL_Z_MIN=<m> SKID_GB_AERIAL_Z_MAX=<m> \
  roslaunch skid_slam run.launch mode:=exploration config:=campus
```

## 6. Outputs and logs

`<outputs>/anchor_run_XXXXXX/`:

| File | Content |
|---|---|
| `scene_profile_env.txt`, `runtime_env.txt` | every `SKID_*` setting and the ports of the run, as launched |
| `exit_reason.txt` | why and at which simulated time the run ended |
| `launch.log` | roslaunch output |
| `ros_logs/` | every node's log |
| `registration.log` | registration requests, approvals, rejections and map joins, as they happen |
| `skid_merge/events_robot<n>.jsonl` | merge events of each robot: candidates, verdicts, joins, keyframes |
| `skid_merge/fusion_robot<n>.jsonl` | the robot-frame graph after each optimisation |
| `coop_cbba_robot<n>.jsonl` | auctions: bids, assignments, give-backs, phases, meetings |
| `coop_status_robot<n>.jsonl` | cooperative steering status |
| `link_log.csv`, `link_state.csv`, `link_drops.csv` | the robot-to-robot link: log, link state, dropped messages |
| `robot<n>_rssi_inlet.jsonl` | RSSI rendezvous decisions |
| `gt_lio_diag.jsonl` | simulator pose and odometry of each robot over time (evaluation only) |
| `robot2_art_nav.jsonl`, `tbai_falls.jsonl`, `tbai_twist.jsonl`, `tbai_logs/` | ANYmal navigation and controller |
| `robot2_relevel_status.jsonl` | ANYmal re-level correction (with `SKID_R2_RELEVEL=on`) |
| `robot3_aerial_events.jsonl` | drone flight events |
| `keyframes/robot<n>.kfdump` | keyframe points and poses |
| `sim_rtf.log` | the simulation speed cap |
| `scan_health.txt` | scans the merge asked for and received, written at the end |
| `skid.rrd` | Rerun recording |

Scripts that read a run folder (none of them touches a running simulation):

```bash
python3 exploration/scripts/scene_runs/registration_watch.py <run folder>   # registration summary
python3 exploration/scripts/scene_runs/scan_health.py <run folder>          # scan health of the merge
```

`tools/lio_check/` holds offline odometry checks on recorded bags (usage at the top of each script; `run_all.sh
RAW_BAG OUT_DIR` runs the whole check). When comparing `gt_lio_diag.jsonl` odometry with ground truth, align the
two at the odometry origin first: each robot's odometry starts in its own frame.

## 7. Tests

The image's workspace is built without tests. These run from the repository root without a simulation:

```bash
bash exploration/scripts/test_known_options.sh             # the option list matches the sources and the profiles
bash exploration/scripts/test_run_scene_removed_names.sh   # removed names are refused or warned about
bash exploration/scripts/test_run_scene_relevel.sh         # re-level options
bash exploration/scripts/test_run_scene_gt_refusal.sh      # ground-truth merge switches are refused
bash exploration/scripts/test_mate_arrival_level.sh        # arrival-level option
bash exploration/scripts/test_run_scene_bievr_backend.sh   # BIEVR-LIO backend checks
bash exploration/scripts/test_flow_profile.sh              # campus_flow = campus + the flow switches
```

Core library (gtest) and the cooperative logic (pytest):

```bash
cmake -S core -B build -DSKID_CORE_BUILD_TESTS=ON && cmake --build build && ctest --test-dir build -j1
cd exploration/envs/common/ros1/skid_coop && python3 -m pytest test
```

## 8. Known issues and limits

- Keyframes sent while a robot-to-robot link is down are held for 30 s and then dropped; the teammate never
  receives them.
- Nothing keeps the drone over mapped ground unless the mission box is set. Over empty space its LiDAR odometry
  diverges.
- An odometry divergence guard is not included yet: a diverged odometry is not detected or contained.
- The registration of an assigned region is a single attempt.
- A proximity-meeting registration rarely succeeds when the robots are more than about 20 m apart.
- `coop_node` may exit with a segmentation fault when the run shuts down; the outputs are not affected.
- One ANYmal C per run (tbai), and `campus` is the only scene.
- Exploration is ROS 1 only.

## 9. Layout

```
exploration/
├── configs/      run profiles (campus.env, campus_flow.env), base condition (sspp.env), known_options.txt
├── docker/       Dockerfile.noetic (targets exploration, env, base), skid-build-ws, manifest.sh
├── envs/
│   ├── common/ros1/   robot packages: skid_exploration, skid_coop, skid_rendezvous, skid_keyframe,
│   │                  skid_link_relay, skid_rf_sim, skid_hardware, skid_tbai, skid_rerun, aerial/, ...
│   └── gazebo/campus/ros1/   the campus world and campus_three.launch
├── patches/      our changes to third-party projects, applied by setup.sh
├── scripts/      setup.sh, setup_tbai.sh, setup_rerun.sh, setup_bievr_lio.sh, run_run13.sh, run_scene.sh,
│                 known_options.sh, test_*.sh, scene_runs/ (run helpers)
├── thirdparty/   submodules (fetched by setup.sh)
└── tools/        lio_check/ (offline odometry checks), explored_volume/ (explored-volume metric)
```

The merge and back-end code shared with mapping is in `core/` and `ros1/` at the repository root. Mapping mode,
citation and licence: [root README](../README.md).
