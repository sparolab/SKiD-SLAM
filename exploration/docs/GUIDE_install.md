# Installation guide (SKiD-SLAM++ exploration)

[← exploration README](../README.md)

To run the scenes, follow [run the scenes](GUIDE_run_all.md); this page is the reference behind its first two steps.

## Requirements

- An x86-64 Linux host with Docker and BuildKit (`docker buildx`), and network access during the build. `./skid doctor` checks this.
- A user that may use Docker (group `docker`), not root: the user inside the image gets your number.
- 80 GB of free disk for the first build. The image is 17 GB unpacked (Docker versions that keep the packed layers as well show about 23 GB), the build cache 42 GB.
- Time: about 1.5 hours with the default four build jobs, about 1 hour with `SKID_JOBS=8`. The compilers use up to 11 GB of memory with eight jobs.
- A later build takes the environments and the submodules from the build cache and compiles the workspace again: about 12.5 minutes with eight jobs. Each one adds about 11 GB to the cache. `docker buildx prune` throws the cache away.
- For a run: 24 GB of available memory. No GPU for the Gazebo scenes: they render on a headless display in the container.

## Image

```bash
./skid setup campus             # builds the image and fetches the files of the ANYmal D
./skid setup campus --rebuild   # builds it again, for example after a git pull
./skid setup campus --dry-run   # prints the commands
```

The image `skid-slam:exploration` is built from the checked-out commit; uncommitted changes are not part of it. It holds

- the repository (`/opt/skid-slam`) and its built catkin workspace (`/skidpp_ws`),
- the scenes campus, indoor and tunnel, and the model of the ANYmal C,
- FAST-LIO, BIEVR-LIO, KISS-IMU and the tbai controller,
- the Python environments of Commerge++ and of the Rerun logger.

`/opt/skid_env/MANIFEST.txt` in the image lists the commits and packages that it is made of.

| Environment variable | |
|---|---|
| `SKID_IMAGE=<name>` | name of the image (default `skid-slam:exploration`) |
| `SKID_PULL=1` | pull `SKID_IMAGE` from its registry instead of building it |
| `SKID_JOBS=<n>` | build jobs per stage (default 4) |
| `SKID_BUILDER=<name>` | buildx builder (default: the current one) |
| `SKID_ASSETS_DIR=<folder>` | host folder for the downloaded files (default `~/skid_slam_data/assets`), in the container `/opt/skid_assets` |
| `SKID_OUTPUTS=<folder>` | host folder for the runs (default `~/skid_slam_data/outputs`), in the container `/skidpp_outputs` |
| `SKID_GPUS=<value>` | value for `docker run --gpus` when the container is made (default: none) |
| `SKID_KISS_PYDEPS=<file>` | list of Python packages for KISS-IMU, a file in `exploration/docker/` (default `kiss_pydeps38.txt`, CPU build of torch) |

The container, how to open a shell in it and how to remove it: [run the scenes](GUIDE_run_all.md#the-container). Several people on one machine: [the same guide](GUIDE_run_all.md#several-people-on-one-machine).

### The methods to compare with

`./skid setup baselines` builds a second image on top, `skid-slam:exploration-baselines`, with [four other planners](../baselines/README.md) for `./skid run <scene> --method <name>`.

### GPU build of torch

KISS-IMU uses torch only when `SKID_KISSIMU_WARMSTART` is set, and the image has the CPU build of it. For the CUDA 12.1 build, about 4 GB more:

```bash
SKID_KISS_PYDEPS=kiss_pydeps38_cu121.txt ./skid setup campus --rebuild
docker rm -f skid-exploration-${SKID_USER:-$(id -u)}      # the container of the old image, if there is one
SKID_GPUS=all ./skid run campus
```

This build is not verified.

## ANYmal D

robot2 of the Gazebo scenes is an ANYmal D that walks with a learned blind policy. Without its files these scenes stop before the start and name the command.
The files are **not part of this repository or the image**, because no licence is stated for the policy. `./skid setup` gets them, for every Gazebo scene:

- the robot model from [tbai-lab/gazebo_robotic_assets](https://github.com/tbai-lab/gazebo_robotic_assets) at `92d4036` (BSD-3-Clause, ANYbotics AG),
- the policy from [kubjonai/tbai-models](https://huggingface.co/kubjonai/tbai-models) at `d5ed9fa` (no licence stated; do not pass it on),
- the policy's node, built from the tbai sources in the image ([tbai-lab/tbai_ros](https://github.com/tbai-lab/tbai_ros) at `95896b5`).

They go to `$SKID_ASSETS_DIR/anymal_d`. That folder must be on a disk that is not mounted `noexec`. The node gets one addition of ours, [`anymal_d_hold.hpp`](../ros1/skid_tbai/anymal_d/anymal_d_hold.hpp): the joints are held where they are while the robot stands.

The image also holds an ANYmal C, used only with `SKID_R2_ROBOT=anymal_c`. It does not start reliably ([known issues](KNOWN_ISSUES.md)), and its results are not those of the D.

## BIEVR-LIO

`SKID_R2_LIO_BACKEND=bievr`, set in `configs/flow.env`, selects BIEVR-LIO for the ANYmal. The image has its library (`/opt/bievr_lio`, with Ceres 2.2.0) and its node. In an environment without that folder the package
`bievr_lio_ros1` is skipped at build time, and the setting stops a run with one line; `fastlio` works without it. Build steps: [`bievr_lio_ros1`](../ros1/bievr_lio_ros1/README.md).

## Your own checkout

`./skid` runs the code that is in the image. To work on the code there are two ways.

**Rebuild the image.** Commit your change, then `./skid setup campus --rebuild`.

**Mount your checkout.** The Dockerfile target `env` is the image without the repository and its built workspace. Mount your checkout at `/opt/skid-slam`:

```bash
mkdir -p <ctx> && git bundle create <ctx>/skid-slam.bundle HEAD
docker buildx build -f exploration/docker/Dockerfile.noetic --target env -t skid-slam:exploration-env \
  --build-arg HOST_UID=$(id -u) --build-arg HOST_GID=$(id -g) --load <ctx>
docker run -d --name skid-env --init --shm-size 2g -v <repo>:/opt/skid-slam \
  -v <outputs>:/skidpp_outputs -v <assets>:/opt/skid_assets skid-slam:exploration-env
docker exec -it skid-env bash
```

In that shell:

```bash
git submodule update --init                                          # once per checkout
bash exploration/scripts/setup/setup_workspace.sh --env campus-ros1  # submodules, patches, scenes, links; again after every git pull
skid-build-ws                                                        # catkin build of /skidpp_ws; JOBS=<n>, default 4
./skid run campus --stop 300
```

`skid-build-ws <package>` builds one package. FAST-LIO does not wait for its own generated header, so a first parallel build can stop at `fast_lio/Pose6D.h: No such file or directory`; `skid-build-ws` then builds once more by itself.
With a plain `catkin build`, run it a second time.

## Third-party parts

The image build and `./skid setup` fetch all of them at fixed versions. The repository holds patches to some of them ([list](../patches/README.md)) and a few copied files, which the table names. A patch, and a file that is copied, stays under the licence of its origin.

| Part | Source | Licence |
|---|---|---|
| SKiD-SLAM++ (this repository) | | BSD-3-Clause |
| FAST-LIO | `hku-mars/FAST_LIO`, the copy in `thirdparty/SOLiD/thirdparty/FAST_LIO` | GPL-2.0 |
| SOLiD | `sparolab/SOLiD` | BSD-3-Clause |
| KISS-IMU | `sparolab/KISS-IMU` | BSD-3-Clause |
| BIEVR-LIO | `ethz-asl/BIEVR-LIO` | BSD-3-Clause |
| Ceres 2.2.0 (with BIEVR-LIO) | `ceres-solver` | BSD-3-Clause |
| InLiER | `LTU-RAI/InLiER` | MIT |
| Commerge++ | `sparolab/Commerge` | BSD-3-Clause |
| KISS-Matcher, small_gicp | `MIT-SPARK/KISS-Matcher`, `koide3/small_gicp` | MIT |
| Maximum clique finder of PCM (copied) | `thirdparty/fast_max-clique_finder` | [COPYRIGHT](../../thirdparty/fast_max-clique_finder/COPYRIGHT) |
| CUTE-Planner | `sparolab/CUTE-Planner` | GPL-3.0 |
| GBPlanner 3 | `ntnu-arl/gbplanner_ros`, through CUTE-Planner | BSD-3-Clause |
| ART Planner | `leggedrobotics/art_planner` | BSD-3-Clause |
| Planner of the drone's flight layer (part of FUEL, copied) | `ros1/aerial/skid_aerial_navigation/vendor/fuel` | [GPL-3.0](../ros1/aerial/skid_aerial_navigation/vendor/fuel/LICENSE) |
| tbai controller | `tbai-lab/tbai_ros`, `tbai-lab/tbai` | MIT (as stated in the packages of `tbai_ros`) |
| ANYmal C model | generated from `ntnu-arl/gbplanner_ros` (its licence is kept as `UPSTREAM_LICENSE`) | see upstream |
| AEDE scenes and local planner | `HongbiaoZ/autonomous_exploration_development_environment` | BSD (as stated in its packages) |
| CHAMP and its robot descriptions | `chvmp/champ`, `chvmp/robots` | BSD-3-Clause (`champ`), see upstream (`robots`) |
| Scout, Husky, Livox simulation | `agilexrobotics/ugv_gazebo_sim`, `dongjineee/husky`, `Livox-SDK/livox_laser_simulation` | see upstream, BSD, MIT |
| Velocity smoother | `chvmp/yocs_velocity_smoother` | BSD |
| Scout IMU sensor plugin (copied from `gazebo_ros_pkgs` 2.9.3) | `ros1/skid_hardware` | [Apache-2.0](../ros1/skid_hardware/LICENSE.scout_ros_imu_sensor) |
| Map of the mine (not in the image) | `engcang/gazebo_maps`, [details](../envs/gazebo/ros1/docs/mine.md) | BSD-3-Clause |
| ANYmal D model (not in the image) | [ANYmal D](#anymal-d) | BSD-3-Clause |
| ANYmal D policy (not in the image) | [ANYmal D](#anymal-d) | none stated |
| Map `city` | made from the public HERCULES dataset, [notice](../envs/hercules/ros1/maps/NOTICE_city.md) | CC BY 4.0 |
| HERCULES simulator (not in the image; built on the host for town and city) | `lunarlab-gatech/HERCULES`, our patches and scripts in `envs/hercules/sim` | every part with its licence: [LICENSES.md](../envs/hercules/sim/LICENSES.md); Unreal: each user with an Epic account of their own |

## Tests

```bash
./skid test                  # start scripts, settings and patches
./skid test scripts fence    # only the tests whose name contains "fence"
./skid test eval             # the evaluation programs, the cooperative logic and the merge
./skid test core             # builds the ROS-free C++ library with its tests, and runs them (10 GB of free memory)
./skid test all              # all three
```

None of them starts a simulator. On the host they run in a new container, on the code in the image: after a change commit and rebuild first, or work in [your own checkout](#your-own-checkout).

The packages have more tests. They need the built workspace, so type them in `./skid shell`:

```bash
# the merge worker: places by SOLiD, the level gate, the rules before a join
for t in core/commergepp/test_*.py; do /opt/skidpp_commergepp/bin/python "$t" || break; done

# the robot side: ART adapter, drone bridge, launch files
(cd exploration/ros1/skid_exploration && python3 -m pytest -p no:cacheprovider \
  test/art/test_art_*.py test/launch/test_*.py test/planner/test_start_look_around.py test/planner/test_gbplanner_aerial_bridge_*.py test/planner/test_drone_*.py)

# town and city: settings, launch files and the bridge, without the simulator
(cd exploration/envs/hercules/ros1/test && bash test_settings.sh && python3 -m pytest -p no:cacheprovider test_launch.py test_bridge.py test_chain_nodes.py)

# the flight layer of the drone; the first command builds its tests, which the image does not have
(cd /skidpp_ws && catkin build skid_aerial_navigation --no-deps --catkin-make-args all tests)
for t in /skidpp_ws/devel/lib/skid_aerial_navigation/aerial_*_test; do $t || break; done
```
