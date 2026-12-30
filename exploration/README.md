<div align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="../assets/logo_pp_dark.svg" />
    <img src="../assets/logo_pp_light.svg" alt="SKiD-SLAM++: SKiD-SLAM + Heterogeneous Fleet + Cooperative Exploration" width="640" />
  </picture>
  <br />
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS-Noetic-blue" /></a>
  <a href="#docker"><img src="https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white" /></a>
</div>

______________________________________________________________________

> **Not the version for counted runs yet** (state: 29 December 2026). This branch, `skid-pp-refactoring`, is a restructuring of `skid-slam-pp` at 8ca989e. On it, campus, mine and tunnel were started twice and indoor three times, for 100 s each; with the code that ROS 1 and ROS 2 share in `common/`, once each in campus, mine and tunnel. What was changed since then concerns the mapping mode, the texts and one test; recorded registrations of exploration give the same result before and after. Town and city were not started, there is no longer run, and no image was built from it. Until then use `skid-slam-pp` for results.

A wheeled, a legged and a flying robot start at unknown poses, find each other, fuse their maps without a central server, and divide the unexplored space among themselves:

- :satellite: **Odometry**: each robot runs its own LiDAR-inertial odometry: [FAST-LIO](https://github.com/hku-mars/FAST_LIO) (Scout), [BIEVR-LIO](https://github.com/ethz-asl/BIEVR-LIO) (ANYmal), [KISS-IMU](https://github.com/sparolab/KISS-IMU) (drone).
- :mag: **Place recognition**: keyframes carry [SOLiD](https://github.com/sparolab/SOLiD) descriptors, shared over a range-limited robot-to-robot link.
- :jigsaw: **Registration**: between robots [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher), refined by [small_gicp](https://github.com/koide3/small_gicp); a dense check and a level gate screen each result. A robot's own loops: the same, and they must agree with its odometry; [InLiER](https://github.com/LTU-RAI/InLiER) and GICP stay as options. With `SKID_MATCHER=inlier` Commerge++ ([Commerge](https://github.com/sparolab/Commerge), branch `commergepp`) selects and registers overlapping regions instead.
- :shield: **Outlier rejection**: pairwise consistency maximization (PCM) keeps only mutually consistent registrations.
- :world_map: **Map fusion**: each robot's [SKiD-SLAM](../README.md) back end optimizes the robot-frame graph and keeps its own estimate of its teammates' frames.
- :signal_strength: **Rendezvous**: before the first fusion, the signal strength (RSSI) of a fixed RF anchor guides the robots toward one place.
- :dart: **Task allocation and exploration**: a consensus-based bundle auction (CBBA) assigns the regions of the fused map; each robot explores with GBPlanner 3 ([gbplanner_ros](https://github.com/ntnu-arl/gbplanner_ros)), with [CUTE-Planner](https://github.com/sparolab/CUTE-Planner) traversability on the Scout and [ART Planner](https://github.com/leggedrobotics/art_planner) navigation on the ANYmal.

Mapping on recorded LiDAR/IMU data (SKiD-SLAM) is in the [root README](../README.md). Exploration runs in Gazebo on ROS 1 Noetic; the scenes `town` and `city` run in the HERCULES simulator.

**town or city on a shared server without a display, step by step from the clone: [guide](docs/GUIDE_run_all.md#on-a-shared-server-from-the-clone-to-a-run).** What is known not to work yet: [known issues](docs/KNOWN_ISSUES.md). Going on with this code: [hand-over notes](CLAUDE.md).

______________________________________________________________________

## :package: Installation

```bash
git clone -b skid-pp-refactoring https://github.com/sparolab/SKiD-SLAM.git
cd SKiD-SLAM
```

### Docker

```bash
SKID_OUTPUTS=<outputs> SKID_ASSETS_DIR=<extra files> bash docker/run.sh --exploration
```

This builds the image `skid-slam:exploration` with everything in it (about 17 GB, 1 to 1.5 hours the first time, 80 GB of free disk for the build, no GPU needed), starts the container and opens a shell in it. `<outputs>` is a host folder for the run directories, `<extra files>` one for the files of the mine and the ANYmal D ([fetched with one command](docs/GUIDE_run_all.md)).

### From source

<details>
  <summary><strong>Your own checkout in the environment image</strong></summary>

The Dockerfile target `env` is the image without the repository and its workspace, for a checkout mounted at `/opt/skid-slam`:

```bash
mkdir -p <ctx> && git bundle create <ctx>/skid-slam.bundle HEAD
docker buildx build -f exploration/docker/Dockerfile.noetic --target env -t skid-slam:exploration-env <ctx>
docker run -d --name skid-env --init --shm-size 2g \
  -v <repo>:/opt/skid-slam -v <outputs>:/skidpp_outputs skid-slam:exploration-env
docker exec -it skid-env bash
git submodule update --init                             # inside, once per checkout
bash exploration/scripts/setup.sh --env campus-ros1     # inside, again after every git pull: submodules, patches, links
skid-build-ws                                           # inside, again after every git pull: catkin build of /skidpp_ws
```

</details>

Build options, the GPU build, what the image holds and the third-party parts: [installation guide](docs/GUIDE_install.md).

______________________________________________________________________

## :rocket: Run

Inside the container:

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus
```

Three robots explore the campus scene for 1000 s of simulated time (`stop:=<seconds>` for another length) after the start (every robot in the simulator, the ANYmal standing). The profile caps the simulation at 0.2 x real time (`SKID_SIM_RTF_MAX`); the last three runs of that length reached 0.10 to 0.12, so it takes about 2 to 3 hours. The run is headless; Ctrl-C stops it. Each run writes one folder `anchor_run_XXXXXX/` to `<outputs>`, with a [Rerun](https://rerun.io) recording `skid.rrd` to watch it.

### Scenes

The scene is the last word of the command:

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus   # campus
roslaunch skid_slam run.launch mode:=exploration config:=mine     # mine
roslaunch skid_slam run.launch mode:=exploration config:=indoor   # indoor: start checked, full run not yet verified
roslaunch skid_slam run.launch mode:=exploration config:=tunnel   # tunnel: start checked, full run not yet verified
```

`town` and `city` run in the HERCULES simulator, which has an image of its own: `bash docker/run.sh town` on the host starts both ([what it needs](docs/GUIDE_run_all.md#hercules)). The older flow on the campus, called `campus` until 2026-12-27, is now `campus_basic`.

robot2 is an ANYmal D in the Gazebo scenes; its files are fetched once with `bash exploration/scripts/fetch_assets.sh anymal_d` ([installation guide](docs/GUIDE_install.md#anymal-d)).

**All scenes step by step, with the files each one needs: [run everything](docs/GUIDE_run_all.md).**

See the guides for the launch arguments, the run folder and the viewer: [launch](../ros1/launch/GUIDE.md) · [outputs](docs/GUIDE_outputs.md) · [known issues](docs/KNOWN_ISSUES.md).

Judge a finished run by the 14 pass lines: `python3 exploration/evaluation/judge_run.py <run folder>` ([how to read it](evaluation/README.md)).

______________________________________________________________________

## :gear: Configuration

A run is one profile in `configs/` (`campus`, `mine`, `indoor`, `tunnel`, `campus_basic`; `town` and `city` for HERCULES) on the common settings `configs/flow.env` and the base condition `configs/skidpp.env`; every setting is a `SKID_*` variable. See the [configuration guide](docs/GUIDE_config.md) for the profiles, the switches, the robots' odometry backends and the mission box.

______________________________________________________________________

## Citation

SKiD-SLAM++ is unpublished work in progress. Its map fusion is SKiD-SLAM; if you use this code in your research, please cite the SKiD-SLAM paper: [IEEE T-FR](https://doi.org/10.1109/TFR.2026.3721725) · [arXiv:2610.38141](https://arxiv.org/abs/2610.38141).

```bibtex
@article{kim2026skidslam,
  author  = {Kim, Hogyun and Kim, Juwon and Cho, Dongjin and Choi, Jiwon and Yang, Geonmo and Jeong, Seokhwan and Lee, Jiyun and Park, Miryeong and Lim, Hyungtae and Cho, Younggun},
  title   = {{SKiD-SLAM}: Resource-Aware Distributed Multi-Robot {LiDAR} {SLAM} for Planetary Missions with Field Deployments at Analog Sites},
  journal = {IEEE Transactions on Field Robotics},
  volume  = {3},
  pages   = {813--841},
  year    = {2026},
  doi     = {10.1109/TFR.2026.3721725},
  eprint  = {2610.38141},
  archivePrefix = {arXiv},
}
```

## Acknowledgements

SKiD-SLAM++ builds on [SKiD-SLAM](../README.md), [FAST-LIO](https://github.com/hku-mars/FAST_LIO), [KISS-IMU](https://github.com/sparolab/KISS-IMU), [BIEVR-LIO](https://github.com/ethz-asl/BIEVR-LIO), [InLiER](https://github.com/LTU-RAI/InLiER), [Commerge](https://github.com/sparolab/Commerge), [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher), [small_gicp](https://github.com/koide3/small_gicp), [GBPlanner](https://github.com/ntnu-arl/gbplanner_ros), [CUTE-Planner](https://github.com/sparolab/CUTE-Planner), [ART Planner](https://github.com/leggedrobotics/art_planner), [tbai](https://github.com/tbai-lab/tbai_ros), [CHAMP](https://github.com/chvmp/champ) and the [Autonomous Exploration Development Environment](https://github.com/HongbiaoZ/autonomous_exploration_development_environment). We thank the authors for open-sourcing their work. Licences: [installation guide](docs/GUIDE_install.md#third-party-parts).
