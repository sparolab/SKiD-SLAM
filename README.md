<div align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/logo_dark.svg" />
    <img src="assets/logo_light.svg" alt="SKiD-SLAM: SOLiD + KiSS-Matcher + Distributed SLAM" width="560" />
  </picture>
  <br />
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS-Noetic-blue" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS2-Humble-blue" /></a>
  <a href="#quick-start"><img src="https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white" /></a>
  <br />
  <a href="https://sparolab.github.io/research/skid_slam/"><img src="https://img.shields.io/badge/Project-Page-blue" /></a>
  <a href="https://arxiv.org/abs/2610.38141"><img src="https://img.shields.io/badge/arXiv-b33737?logo=arXiv" /></a>
  <a href="https://doi.org/10.1109/TFR.2026.3721725"><img src="https://img.shields.io/badge/IEEE-T--FR-00629B?logo=ieee&logoColor=white" /></a>
  <img src="https://img.shields.io/badge/YouTube-FF0000?logo=youtube&logoColor=white" />
  <a href="#run-with-a-coding-agent"><img src="https://img.shields.io/badge/Claude%20Code-ready-D97757?logo=claude&logoColor=white" alt="Claude Code ready" /></a>
  <a href="#run-with-a-coding-agent"><img src="https://img.shields.io/badge/Codex-ready-000000?logo=data:image/svg%2bxml;base64,PHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCAyNCAyNCI+PHJlY3QgeD0iMS41IiB5PSIzIiB3aWR0aD0iMjEiIGhlaWdodD0iMTgiIHJ4PSIzIiBmaWxsPSJub25lIiBzdHJva2U9IndoaXRlIiBzdHJva2Utd2lkdGg9IjIiLz48cGF0aCBkPSJNNiA5bDMuNSAzTDYgMTUiIGZpbGw9Im5vbmUiIHN0cm9rZT0id2hpdGUiIHN0cm9rZS13aWR0aD0iMiIgc3Ryb2tlLWxpbmVjYXA9InJvdW5kIiBzdHJva2UtbGluZWpvaW49InJvdW5kIi8+PHBhdGggZD0iTTEyIDE1LjVoNiIgc3Ryb2tlPSJ3aGl0ZSIgc3Ryb2tlLXdpZHRoPSIyIiBzdHJva2UtbGluZWNhcD0icm91bmQiLz48L3N2Zz4=" alt="Codex ready" /></a>
  <br />
  <img src="assets/skid_slam_demo.gif" alt="SKiD-SLAM on the Majang (left) and planetary analog (right) datasets" width="95%" />
  <p>
    <strong>[IEEE T-FR 2026] SKiD-SLAM: Resource-Aware Distributed Multi-Robot<br />
    LiDAR SLAM for Planetary Missions with Field Deployments at Analog Sites</strong>
  </p>
</div>

______________________________________________________________________

This repository holds two things:

- **SKiD-SLAM**, multi-robot LiDAR SLAM. Each robot maps on its own; when robots recognize each other's places, their maps are merged into one. It runs on recorded data or on your robots, with ROS 1 or ROS 2.
- **SKiD-SLAM++**, cooperative exploration built on it. A wheeled, a legged and a flying robot start at unknown poses in a simulator, find each other, merge their maps without a central server and divide the unexplored space among themselves. ROS 1 only; unpublished work in progress. More: [`exploration/`](exploration/README.md).

<p align="center"><img src="assets/pipeline.png" alt="SKiD-SLAM pipeline" width="95%" /></p>

How the maps are merged:

- **Odometry**: LiDAR-inertial odometry on each robot, [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) by default. On ROS 2 also [FAST-LIO](https://github.com/hku-mars/FAST_LIO) with [SOLiD](https://github.com/sparolab/SOLiD) loop closing.
- **Place recognition**: robots exchange compact [SOLiD](https://github.com/sparolab/SOLiD) descriptors of their keyframes.
- **Registration**: a candidate loop is aligned coarsely by [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher), then finely by [small_gicp](https://github.com/koide3/small_gicp).
- **Outlier rejection**: pairwise consistency maximization (PCM) keeps only loops that agree with one another.
- **Map fusion**: the transforms between the robots are optimized, and every map is placed in one frame.

## Quick start

Everything runs in Docker through one command, `./skid`. Clone **this branch**: the exploration and `./skid` are not on `main`.

```bash
git clone -b skid-pp-refactoring https://github.com/sparolab/SKiD-SLAM.git
cd SKiD-SLAM
./skid help                      # all commands; ./skid help run explains one
```

**Explore a simulated scene** (no data needed):

```bash
./skid doctor                    # what this machine lacks
./skid setup campus              # build the image and fetch the files of the scene, once
./skid run campus --stop 300     # three robots, 300 simulated seconds; without --stop 1000
./skid eval                      # judge the newest run
```

The run has no window. Its results, with a recording for the [Rerun](https://rerun.io) viewer, go to a new folder in `~/skid_slam_data/outputs` ([what is in it](exploration/docs/GUIDE_outputs.md)). The simulation runs at a fifth of real time or slower: 1000 simulated seconds take two to three hours. After a run shorter than 1000 s, `./skid eval` leaves some criteria open ("not shown").

**Explore with another planner**, for comparison:

```bash
./skid setup baselines           # after ./skid setup campus, once: fetch and build the four planners
./skid run campus --method mgg   # mgg, heha, mtare or mui_tare; without --method our own, skidpp
```

What each method is, how it was connected and in which scenes it starts: [methods to compare with](exploration/baselines/README.md).

**Map a bag of three robots:**

```bash
./skid setup mapping             # build the image, once (ROS 2: mapping-ros2)
xhost +local:docker              # let RViz in the container use your display
./skid run majang --bag /path/to/majang.bag
```

`majang` and `planetary_analog` are the datasets of the paper. Their bags are not available for download from this repository. For your own robots, write a parameter file and keep the results: [launch guide](ros1/launch/GUIDE.md).

## Requirements

| | Mapping | Exploration: campus, mine, indoor, tunnel | Exploration: town, city |
| --- | --- | --- | --- |
| Software | Linux, Docker | the same, with Docker buildx | the same, with the NVIDIA container toolkit |
| Simulator | none | Gazebo, in the image | [HERCULES](https://github.com/lunarlab-gatech/HERCULES), built by `./skid setup town`; needs your own [Epic Games account](exploration/envs/hercules/sim/README.md) |
| GPU | none | none | NVIDIA |
| Memory | not measured | 32 GB; a run uses up to 22 GB | the same, and up to 3.5 GB for the simulator |
| Free disk | about 10 GB, and the bags | 80 GB for the build; the image takes 17 GB | the same, and about 50 GB for the simulator |
| First build | about 10 to 20 minutes | 1 to 1.5 hours | the same, and about 20 minutes, without the download of the Unreal image |

## Scenes and their state

| Scene | Simulator | Robots | State |
| --- | --- | --- | --- |
| `campus` | Gazebo | Scout, ANYmal D, drone | no criterion failed in the last complete runs of 1000 s |
| `mine` | Gazebo | Scout, ANYmal D, drone | no criterion failed in the last complete runs of 1000 s |
| `indoor` | Gazebo | Scout, ANYmal D, drone | only starts of 100 s; not for comparisons, the ANYmal's position can jump ([more](exploration/docs/KNOWN_ISSUES.md#indoor-tunnel-the-anymals-position-jumps-during-its-turn-at-the-start)) |
| `tunnel` | Gazebo | Scout, ANYmal D, drone | only starts of 100 s; not for comparisons, the ANYmal's position can jump ([more](exploration/docs/KNOWN_ISSUES.md#indoor-tunnel-the-anymals-position-jumps-during-its-turn-at-the-start)) |
| `town` | HERCULES | Husky, Go2, drone | complete runs, some with a failed criterion |
| `city` | HERCULES | Husky, Go2, drone | complete runs, some with a failed criterion: the team may meet late or not at all ([24 runs](exploration/docs/RUNS.md)) |

The criteria are the [14 lines](exploration/evaluation/README.md) that `./skid eval` prints. There are few runs of each scene, so they do not show how often a run succeeds. They were made with earlier states of this code; the present one has only had short starts ([runs](exploration/docs/RUNS.md)). One default has changed since: with `SKID_RSSI_ADAPTIVE=on` a robot adapts how strongly the radio signal guides it to the others. In city it brought the whole team together within 600 s in 10 of 12 runs, against 1 of 12 without it; `SKID_RSSI_ADAPTIVE=off` gives the former behaviour. What is known to go wrong: [known issues](exploration/docs/KNOWN_ISSUES.md).

The exploration packages for ROS 2 are [incomplete](exploration/ros2/README.md): no scene runs with them.

## Repository

| Path | Contents |
| --- | --- |
| `skid`, `cli/` | the command and its sub-commands |
| [`core/`](core/README.md) | the C++ library without ROS: map fusion, loop closing, region auctions, radio link model |
| `ros1/`, `ros2/` | the package `skid_slam`: mapping nodes, launch files, parameters. `ros1/` also has the map-merging nodes of the exploration |
| [`exploration/`](exploration/README.md) | SKiD-SLAM++: packages, scenes, settings, scripts, evaluation, guides, and four other planners to compare with |
| `docker/` | Dockerfiles of the mapping images |
| `thirdparty/`, `exploration/thirdparty/` | git submodules; our changes to them are in `exploration/patches/` |

## Where to read on

| You want to | Read |
| --- | --- |
| run every scene, step by step | [run guide](exploration/docs/GUIDE_run_all.md) |
| change a setting of a run | `./skid options`, [configuration guide](exploration/docs/GUIDE_config.md) |
| map your own bags | launch guide for [ROS 1](ros1/launch/GUIDE.md) or [ROS 2](ros2/launch/GUIDE.md) |
| tune the mapping | parameter guide for [ROS 1](ros1/config/GUIDE.md) or [ROS 2](ros2/config/GUIDE.md) |
| use the C++ library | [core](core/README.md) |
| change the code | [CONTRIBUTING](CONTRIBUTING.md) |

## Mapping without Docker

<details>
  <summary><strong>ROS 1 (Noetic)</strong></summary>

```bash
sudo add-apt-repository ppa:borglab/gtsam-release-4.0
sudo apt install libgtsam-dev libgtsam-unstable-dev libflann-dev liblz4-dev libtbb-dev

# clone this repository into ~/catkin_ws/src, then in the clone:
git submodule update --init          # not --recursive
cd ~/catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

</details>

<details>
  <summary><strong>ROS 2 (Humble)</strong></summary>

```bash
sudo apt install ros-humble-gtsam libflann-dev liblz4-dev libtbb-dev

# clone this repository into ~/ros2_ws/src, then in the clone:
git submodule update --init          # not --recursive
cd ~/ros2_ws && colcon build --base-paths src/SKiD-SLAM/ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# instead of colcon build, for the FAST-LIO front end (frontend:=fastlio); also installs Livox-SDK2:
src/SKiD-SLAM/ros2/scripts/build_fastlio.sh
```

</details>

`git submodule update --init` leaves the submodules of the exploration empty; `git submodule status` marks them with `-`. The mapping does not need them.

## Run with a coding agent

[`AGENTS.md`](AGENTS.md) tells a coding agent how to build SKiD-SLAM, run it and check the results. Paste this into yours, in an empty folder:

```text
Clone the branch skid-pp-refactoring of https://github.com/sparolab/SKiD-SLAM, read its AGENTS.md, and follow it to run SKiD-SLAM on this machine. Ask me what you need along the way.
```

## Citation

If you use SKiD-SLAM or SKiD-SLAM++ in your research, please cite our paper: [IEEE T-FR](https://doi.org/10.1109/TFR.2026.3721725) · [arXiv:2610.38141](https://arxiv.org/abs/2610.38141). GitHub's **Cite this repository** button (from [`CITATION.cff`](CITATION.cff)) gives the same entry in APA and BibTeX.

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

## Contributing

Pull requests are welcome: [CONTRIBUTING](CONTRIBUTING.md) explains the tests and the build.

<a href="https://github.com/sparolab/SKiD-SLAM/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=sparolab/SKiD-SLAM" />
</a>

## Licence

[BSD 3-Clause](LICENSE). The submodules and the files that `./skid setup` downloads keep their own licences ([list for the exploration](exploration/docs/GUIDE_install.md#third-party-parts)). No licence is stated for the walking policy of the ANYmal D: use it yourself, do not pass it on.

## Acknowledgements

SKiD-SLAM builds on [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM), [FAST-LIO](https://github.com/hku-mars/FAST_LIO), [DiSCo-SLAM](https://github.com/RobustFieldAutonomyLab/DiSCo-SLAM), [SOLiD](https://github.com/sparolab/SOLiD), [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher), and [small_gicp](https://github.com/koide3/small_gicp). We thank the authors for open-sourcing their work.

## Special Thanks

We sincerely thank **[Yewei Huang](https://yeweihuang.github.io/)** for open-sourcing [DiSCo-SLAM](https://github.com/RobustFieldAutonomyLab/DiSCo-SLAM), which serves as the backbone of SKiD-SLAM.
