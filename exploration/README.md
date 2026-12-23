<div align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="../assets/logo_pp_dark.svg" />
    <img src="../assets/logo_pp_light.svg" alt="SKiD-SLAM++: SKiD-SLAM + Heterogeneous Fleet + Cooperative Exploration" width="640" />
  </picture>
  <br />
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS-Noetic-blue" /></a>
  <a href="#docker"><img src="https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white" /></a>
  <br />
  <img src="../assets/skidpp_demo.png" alt="Three robots exploring the campus scene (simulation)" width="80%" />
  <p>
    <strong>SKiD-SLAM++: Distributed Cooperative Exploration<br />
    for Heterogeneous Multi-Robot Teams</strong>
  </p>
  <p>Three robots exploring the campus scene (simulation)</p>
</div>

______________________________________________________________________

A wheeled, a legged and a flying robot start at unknown poses, find each other, fuse their maps without a central server, and divide the unexplored space among themselves:

- :satellite: **Odometry**: each robot runs its own LiDAR-inertial odometry: [FAST-LIO](https://github.com/hku-mars/FAST_LIO) (Scout, ANYmal C), [KISS-IMU](https://github.com/sparolab/KISS-IMU) (drone), or [BIEVR-LIO](https://github.com/ethz-asl/BIEVR-LIO) as an option for the ANYmal C.
- :mag: **Place recognition**: keyframes carry [InLiER](https://github.com/LTU-RAI/InLiER) descriptors, shared over a range-limited robot-to-robot link.
- :jigsaw: **Registration**: Commerge++ ([Commerge](https://github.com/sparolab/Commerge), branch `commergepp`) selects overlapping regions and registers them; a dense check and a level gate screen each result.
- :shield: **Outlier rejection**: pairwise consistency maximization (PCM) keeps only mutually consistent registrations.
- :world_map: **Map fusion**: each robot's [SKiD-SLAM](../README.md) back end optimizes the robot-frame graph and keeps its own estimate of its teammates' frames.
- :signal_strength: **Rendezvous**: before the first fusion, the signal strength (RSSI) of a fixed RF anchor guides the robots toward one place.
- :dart: **Task allocation and exploration**: a consensus-based bundle auction (CBBA) assigns the regions of the fused map; each robot explores with GBPlanner 3 ([gbplanner_ros](https://github.com/ntnu-arl/gbplanner_ros)), with [CUTE-Planner](https://github.com/sparolab/CUTE-Planner) traversability on the Scout and [ART Planner](https://github.com/leggedrobotics/art_planner) navigation on the ANYmal C.

<p align="center"><img src="../assets/pipeline_pp.svg" alt="SKiD-SLAM++ pipeline" width="95%" /></p>

Mapping on recorded LiDAR/IMU data (SKiD-SLAM) is in the [root README](../README.md). Exploration runs in Gazebo on ROS 1 Noetic.

______________________________________________________________________

## :package: Installation

```bash
git clone -b skid-slam-pp https://github.com/sparolab/SKiD-SLAM.git
cd SKiD-SLAM
```

### Docker

```bash
SKID_OUTPUTS=<outputs> bash docker/run.sh --exploration
```

This builds the image `skid-slam:exploration` with everything in it (about 16 GB, 2-3 hours the first time, 16 GB of RAM or more, no GPU needed), starts the container and opens a shell in it. `<outputs>` is a host folder for the run directories.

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
bash exploration/scripts/setup.sh --env campus-ros1     # inside, once per checkout: submodules, patches, links
skid-build-ws                                           # inside: catkin build of /skidpp_ws
```

</details>

Build options, the GPU build, what the image holds and the third-party parts: [installation guide](docs/GUIDE_install.md).

______________________________________________________________________

## :rocket: Run

Inside the container:

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus
```

Three robots explore the campus scene until 1700 s of simulated time. The run is headless; Ctrl-C stops it. Each run writes one folder `anchor_run_XXXXXX/` to `<outputs>`, with a [Rerun](https://rerun.io) recording `skid.rrd` to watch it.

### Designed flow

The profile `campus_flow` is `campus` with the switches of the designed cooperative flow on: release on arrival, free exploration and proximity meetings (stages 5-7 of the figure).

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus_flow
```

See the guides for the launch arguments, the run folder and the viewer: [launch](../ros1/launch/GUIDE.md) · [outputs](docs/GUIDE_outputs.md) · [known issues](docs/KNOWN_ISSUES.md).

______________________________________________________________________

## :gear: Configuration

A run is one profile in `configs/` (`campus`, `campus_flow`) on top of the base condition `configs/skidpp.env`; every setting is a `SKID_*` variable. See the [configuration guide](docs/GUIDE_config.md) for the profiles, the switches, the robots' odometry backends and the mission box.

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
