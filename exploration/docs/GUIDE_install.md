# Installation guide (SKiD-SLAM++ exploration)

[← exploration README](../README.md)

## Requirements

- Linux host with Docker and BuildKit (`docker buildx`), network access during the build.
- 80 GB of free disk for the first build: the image is 17 GB unpacked (newer Docker versions keep the packed 6 GB as well and show 23 GB), the build cache 42 GB.
- The first build took about 1.5 hours with the default four build jobs on four cores, and 1 hour with `SKID_JOBS=8` on ten (2026-12-27, from a fresh
  clone with an empty cache, on a machine with other work). The compilers used up to 11 GB of memory with eight jobs.
- A later build (`--rebuild` after `git pull`) takes the environments and the submodules from the build cache and compiles the workspace again: measured
  12.5 min against 60 min for the first build, 8 jobs. `docker builder prune` or `docker buildx prune` throws the cache away; each later build adds about 11 GB to it.
- No GPU is needed: Gazebo renders its sensors on a headless X display in the container.

## Image

```bash
git clone -b skid-pp-refactoring https://github.com/sparolab/SKiD-SLAM.git
cd SKiD-SLAM
SKID_OUTPUTS=<outputs> SKID_ASSETS_DIR=<extra files> bash docker/run.sh --exploration
```

This builds the image `skid-slam:exploration` from the checked-out commit (uncommitted changes are not part of it),
starts the container `skid-exploration-<your user number>` and opens a shell in it. `<outputs>` is a host folder for the run
directories, mounted at `/skidpp_outputs`; without `SKID_OUTPUTS` they go to the docker volume
`skid-exploration-outputs-<your user number>`. The image holds the repository (`/opt/skid-slam`), its built catkin workspace
(`/skidpp_ws`), the Gazebo scenes, the ANYmal C model, KISS-IMU, BIEVR-LIO, the tbai controller and the Python environments of
Commerge++ and Rerun. `/opt/skid_env/MANIFEST.txt` in the image lists the commits and packages it is made of.

| `docker/run.sh` | |
|---|---|
| `--build-only` | build the image, start no container |
| `--rebuild` | build even when the image exists |
| `--dry-run` | print the commands instead of running them |
| `SKID_JOBS=<n>` | parallel build jobs per stage (default 4) |
| `SKID_ASSETS_DIR=<folder>` | host folder for the files that are not in the repository, mounted at `/opt/skid_assets` ([guide](GUIDE_run_all.md)) |
| `SKID_GPUS=<value>` | value for `docker run --gpus` (default: none) |
| `SKID_KISS_PYDEPS=<file>` | KISS-IMU's Python package list in `exploration/docker/` (default `kiss_pydeps38.txt`, CPU torch) |

Stop and remove your container with `docker rm -f skid-exploration-${SKID_USER:-$(id -u)}`. Several people on one machine: [guide](GUIDE_run_all.md#several-people-on-one-machine).

## GPU build of KISS-IMU's torch

The default image carries the CPU build of torch. KISS-IMU uses torch only when `SKID_KISSIMU_WARMSTART` is set. For
the CUDA 12.1 build (about 4 GB more), rebuild with the other package list and start the container with a GPU:

```bash
SKID_KISS_PYDEPS=kiss_pydeps38_cu121.txt SKID_GPUS=all bash docker/run.sh --exploration --rebuild
```

## ANYmal D

The Gazebo scenes use an ANYmal D that walks with a learned blind policy (`SKID_R2_ROBOT=auto`). Without its files they stop before the start and name the command.
The D's files are **not part of this repository or the image**, because no licence is stated for its policy. `scripts/setup/fetch_assets.sh anymal_d` gets the robot
model ([tbai-lab/gazebo_robotic_assets](https://github.com/tbai-lab/gazebo_robotic_assets) at `92d4036`, BSD-3-Clause, ANYbotics AG) and the policy
([kubjonai/tbai-models](https://huggingface.co/kubjonai/tbai-models) at `d5ed9fa`, no licence stated) into `$SKID_ASSETS_DIR/anymal_d` and builds the policy's node there from the
image's tbai sources ([tbai-lab/tbai_ros](https://github.com/tbai-lab/tbai_ros) `95896b5`). Another folder: `SKID_ANYMAL_D_ENV`.

That node gets one addition of ours, [`anymal_d_hold.hpp`](../ros1/skid_tbai/anymal_d/anymal_d_hold.hpp) (`HOLD`: the joints are held where they are while the
robot stands). The image also holds an ANYmal C, used only with `SKID_R2_ROBOT=anymal_c`: it does not start reliably ([known issues](KNOWN_ISSUES.md)), and its results are not those of the D.

## BIEVR-LIO

`SKID_R2_LIO_BACKEND=bievr` (set in `configs/flow.env`) selects BIEVR-LIO for the ANYmal. The image carries its library (`/opt/bievr_lio`,
with Ceres 2.2.0 linked in statically) and the built node, so the backend is only a choice of the run command. In an
environment without that prefix the package `bievr_lio_ros1` is skipped at build time and
`SKID_R2_LIO_BACKEND=bievr` stops the run with one line (`fastlio` runs without it); [`bievr_lio_ros1/README.md`](../ros1/bievr_lio_ros1/README.md) has the build
steps.

## Your own checkout in the environment

The Dockerfile target `env` is the image without the repository and its workspace, for a checkout mounted at
`/opt/skid-slam`:

```bash
mkdir -p <ctx> && git bundle create <ctx>/skid-slam.bundle HEAD
docker buildx build -f exploration/docker/Dockerfile.noetic --target env -t skid-slam:exploration-env <ctx>
docker run -d --name skid-env --init --shm-size 2g \
  -v <repo>:/opt/skid-slam -v <outputs>:/skidpp_outputs skid-slam:exploration-env
docker exec -it skid-env bash
git submodule update --init                             # inside, once per checkout
bash exploration/scripts/setup/setup_workspace.sh --env campus-ros1     # inside, again after every git pull: submodules, patches, links
skid-build-ws                                           # inside, again after every git pull: catkin build of /skidpp_ws (JOBS=<n>, default 4)
```

FAST-LIO (third party) does not wait for its own generated header, so a first parallel build can stop at
`fast_lio/Pose6D.h: No such file or directory`. `skid-build-ws` then builds once more by itself; with a plain
`catkin build`, run it a second time.

## Third-party parts

All are fetched at pinned commits by the image build; none is copied into this repository except as patches
(`exploration/patches/`).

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
| Mine meshes (not in the image) | `engcang/gazebo_maps`, [how to get them](../envs/gazebo/ros1/docs/mine.md) | BSD-3-Clause |
| ANYmal D model (not in the image) | [ANYmal D](#anymal-d) | BSD-3-Clause |
| ANYmal D policy (not in the image) | [ANYmal D](#anymal-d) | none stated |
| HERCULES simulator (not in the image; built on the host for town and city) | `lunarlab-gatech/HERCULES`, our patches and scripts: `envs/hercules/sim` | every part with its licence: [LICENSES.md](../envs/hercules/sim/LICENSES.md); Unreal: each user with an own Epic account |
| Scout IMU sensor plugin, from `gazebo_ros_pkgs` 2.9.3 | `ros1/skid_hardware/LICENSE.scout_ros_imu_sensor` | Apache-2.0 |

## Tests

The image's workspace is built without tests. These run from the repository root without a simulation:

```bash
bash exploration/scripts/test/test_known_options.sh             # the option list matches the sources and the profiles
bash exploration/scripts/test/test_run_scene_removed_names.sh   # removed names are refused or warned about
bash exploration/scripts/test/test_run_scene_relevel.sh         # re-level options
bash exploration/scripts/test/test_run_scene_gt_refusal.sh      # ground-truth merge switches are refused
bash exploration/scripts/test/test_mate_arrival_level.sh        # arrival-level option
bash exploration/scripts/test/test_run_scene_meet_register_at.sh  # when the proximity meeting registers
bash exploration/scripts/test/test_run_scene_bievr_backend.sh   # BIEVR-LIO backend checks
bash exploration/scripts/test/test_flow_profile.sh              # common settings only in flow.env; short and long names; campus_basic
bash exploration/scripts/test/test_docker_run.sh                # one command per scene from the host, and the settings it passes on
python3 exploration/scripts/test/test_run_hercules_host.py       # ... town and city from one command, with stand-ins for docker and the simulator (3 minutes)
python3 exploration/scripts/test/test_stop_closed_terminal.py    # Ctrl-C while the terminal closes leaves no process and no lock (45 s)
bash exploration/scripts/test/test_no_run_started.sh            # no test of this list starts a simulation
bash exploration/scripts/test/test_stale_display.sh             # the display lock of a stopped container is cleared, a running server left alone (needs Xvfb)
bash exploration/scripts/test/test_sensor_bag_end.sh           # what waits to end the ANYmal's sensor recording ends with the run
bash exploration/scripts/test/test_check_start_fence.sh         # the start check finds a missing or wrong fence, and no false one, in every scene (2 minutes)
bash exploration/scripts/test/test_check_start_ask_missing.sh   # ... robots and relay that are not set alike for lost map parts
bash exploration/scripts/test/test_check_start_functions.sh     # ... each function, size and limit of a robot that is not as decided, in Gazebo and in HERCULES
bash exploration/scripts/test/test_run_scene_body_options.sh    # the body options of the local planner: off, values, what they need
bash exploration/scripts/test/test_body_check.sh                # ... and the calculation behind them, with the bodies of the Scout and the Husky (needs g++)
bash exploration/scripts/test/test_anymal_choice.sh             # ANYmal D or C
bash exploration/scripts/test/test_coop_keep_homing.sh          # SKID_COOP_KEEP_HOMING
bash exploration/scripts/test/test_aerial_body_radius.sh        # SKID_AERIAL_BODY_RADIUS_M
bash exploration/scripts/test/test_run_scene_fence.sh           # simulation geofence option
bash exploration/scripts/test/test_run_scene_rssi_adaptive.sh   # adaptive weights of the radio guidance: what they need, their values
bash exploration/scripts/test/test_run_scene_keep_way.sh        # SKID_ART_KEEP_WAY: off by default, refused without the live obstacles
bash exploration/scripts/test/test_run_scene_meet_direct_retry.sh  # retry of a meeting's registration: a number of seconds, 0 or off
bash exploration/scripts/test/test_intra_4dof.sh                # 4-DoF intra-loop option
bash exploration/scripts/test/test_intra_own_loops.sh           # a robot's own loops: options, launch parameters, profiles
bash exploration/scripts/test/test_coop_reassign_clear.sh       # SKID_COOP_REASSIGN_CLEAR: values, launch files, profiles
bash exploration/scripts/test/test_gbplanner_patches.sh         # GBPlanner's patches apply in setup.sh's order
bash exploration/scripts/test/test_run_scene_first_auction.sh   # first auction with the whole team only
bash exploration/scripts/test/test_planner_ros2_pin.sh            # ROS 2 planner script: the submodule's commit, setup.sh's patch order
python3 exploration/scripts/test/test_paths.py                    # every path that a script, launch file or CMakeLists.txt works out from its own place is there
```

Core library (gtest) and the cooperative logic (pytest):

```bash
cmake -S core -B build -DSKID_CORE_BUILD_TESTS=ON && cmake --build build && ctest --test-dir build -j1
cd exploration/common/skid_coop && python3 -m pytest test
```

The merge worker (plain scripts, in the exploration container, with the worker's own Python): places by SOLiD, the level gate, the rules before a join, and what decides on a registration between two robots:

```bash
for t in core/commergepp/test_*.py; do /opt/skidpp_commergepp/bin/python "$t" || break; done
```

The programs that judge a run (pytest, no ROS, two minutes):

```bash
python3 -m pytest exploration/evaluation/test
```

The ANYmal's navigation adapter (pytest, in the exploration container with the workspace sourced): live obstacles, the look along a path, the planner's answers; and the turn at the start. And which robot gets which function,
size and limit from the launch files:

```bash
cd exploration/ros1/skid_exploration && python3 -m pytest -p no:cacheprovider test/art/test_art_*.py test/planner/test_start_look_around.py test/launch/test_robot_launch_*.py
```

The settings, launch files and bridge of town and city (in the same container, without the simulator):

```bash
cd exploration/envs/hercules/ros1/test && bash test_settings.sh && python3 -m pytest -p no:cacheprovider test_launch.py test_bridge.py test_chain_nodes.py
```

The drone's flight layer and what stands between it and the planner, in the exploration container with the workspace sourced (the first command builds the tests, the image has none):

```bash
(cd /skidpp_ws && catkin build skid_aerial_navigation --no-deps --catkin-make-args all tests)
for t in /skidpp_ws/devel/lib/skid_aerial_navigation/aerial_*_test; do $t || break; done      # one of them needs a file and is skipped
(cd exploration/ros1/skid_exploration && python3 -m pytest -p no:cacheprovider test/planner/test_gbplanner_aerial_bridge_*.py test/planner/test_drone_*.py test/launch/test_drone_*.py)
python3 exploration/ros1/aerial/skid_aerial_navigation/test/nearby_ground_node_test.py    # the built node above a made van, own roscore, three minutes
```

## Layout

```
exploration/
├── configs/      common settings (flow.env), run profiles (campus.env, mine.env, indoor.env, tunnel.env, campus_basic.env; town.env, city.env for HERCULES), base condition
│                 (skidpp.env), known_options.txt
├── docs/         guides: installation, configuration, outputs, known issues
├── docker/       Dockerfile.noetic (targets exploration, env, base), skid-build-ws, manifest.sh; Dockerfile.jazzy (ROS 2 build dependencies only)
├── ros1/         our ROS 1 packages: skid_exploration, skid_coop, skid_rendezvous, skid_keyframe, skid_link_relay, skid_rf_sim,
│                 skid_hardware, skid_tbai, skid_rerun, skid_energy (gates in the command path), skid_energy_model (optional battery
│                 model), aerial/, ...
├── ros2/         their ROS 2 port
├── common/       what both use, one folder per package: skid_coop, skid_keyframe, skid_link_relay, skid_rendezvous, skid_rerun
├── envs/         what belongs to one simulator
│   ├── gazebo/ros1/   the scenes campus, mine, indoor and tunnel: worlds and launch files
│   ├── hercules/ros1/ HERCULES scenes town and city: bridge, robots, maps, run_hercules.sh
│   └── hercules/sim/  the HERCULES simulator itself: patches, build and start scripts
├── patches/      our changes to third-party projects, applied by setup.sh
├── scripts/      what a person types; setup/, run/ (helpers) and test/ below it (scripts/README.md)
├── thirdparty/   submodules (fetched by setup.sh)
└── tools/        lio_check/ (offline odometry checks), explored_volume/ (explored-volume metric)
```

The merge and back-end code shared with mapping is in `core/` and `ros1/` at the repository root. Mapping mode,
citation and licence: [root README](../../README.md).
