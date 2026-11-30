<div align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/logo_dark.svg" />
    <img src="assets/logo_light.svg" alt="SKiD-SLAM: SOLiD + KiSS-Matcher + Distributed SLAM" width="560" />
  </picture>
  <br />
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS-Noetic-blue" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS2-Humble-blue" /></a>
  <a href="#docker"><img src="https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white" /></a>
  <br />
  <a href="https://sparolab.github.io/research/skid_slam/"><img src="https://img.shields.io/badge/Project-Page-blue" /></a>
  <a href="https://arxiv.org/abs/2610.38141"><img src="https://img.shields.io/badge/arXiv-b33737?logo=arXiv" /></a>
  <a href="https://doi.org/10.1109/TFR.2026.3721725"><img src="https://img.shields.io/badge/IEEE-T--FR-00629B?logo=ieee&logoColor=white" /></a>
  <img src="https://img.shields.io/badge/YouTube-FF0000?logo=youtube&logoColor=white" />
  <a href="#robot-run-with-your-agent"><img src="https://img.shields.io/badge/Claude%20Code-ready-D97757?logo=claude&logoColor=white" alt="Claude Code ready" /></a>
  <a href="#robot-run-with-your-agent"><img src="https://img.shields.io/badge/Codex-ready-000000?logo=data:image/svg%2bxml;base64,PHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCAyNCAyNCI+PHJlY3QgeD0iMS41IiB5PSIzIiB3aWR0aD0iMjEiIGhlaWdodD0iMTgiIHJ4PSIzIiBmaWxsPSJub25lIiBzdHJva2U9IndoaXRlIiBzdHJva2Utd2lkdGg9IjIiLz48cGF0aCBkPSJNNiA5bDMuNSAzTDYgMTUiIGZpbGw9Im5vbmUiIHN0cm9rZT0id2hpdGUiIHN0cm9rZS13aWR0aD0iMiIgc3Ryb2tlLWxpbmVjYXA9InJvdW5kIiBzdHJva2UtbGluZWpvaW49InJvdW5kIi8+PHBhdGggZD0iTTEyIDE1LjVoNiIgc3Ryb2tlPSJ3aGl0ZSIgc3Ryb2tlLXdpZHRoPSIyIiBzdHJva2UtbGluZWNhcD0icm91bmQiLz48L3N2Zz4=" alt="Codex ready" /></a>
  <br />
  <img src="assets/skid_slam_demo.gif" alt="SKiD-SLAM on the Majang (left) and planetary analog (right) datasets" width="95%" />
  <p>
    <strong>[IEEE T-FR 2026] SKiD-SLAM: Resource-Aware Distributed Multi-Robot<br />
    LiDAR SLAM for Planetary Missions with Field Deployments at Analog Sites</strong>
  </p>
</div>

______________________________________________________________________

Each robot maps on its own, and the maps merge into one as soon as the robots recognize each other:

- :satellite: **Odometry**: each robot runs LiDAR-inertial odometry: [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) (default) or [SOLiD](https://github.com/sparolab/SOLiD)'s FAST-LIO SLAM ([FAST-LIO](https://github.com/hku-mars/FAST_LIO) + SOLiD loop closing; ROS 2, `frontend:=fastlio`).
- :mag: **Place recognition**: robots share compact [SOLiD](https://github.com/sparolab/SOLiD) descriptors.
- :jigsaw: **Registration**: candidate loops are aligned coarse-to-fine, [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) → [small_gicp](https://github.com/koide3/small_gicp).
- :shield: **Outlier rejection**: pairwise consistency maximization (PCM) keeps only mutually consistent loops.
- :world_map: **Map fusion**: the inter-robot transforms are optimized and every map snaps into a common frame.

<p align="center"><img src="assets/pipeline.png" alt="SKiD-SLAM pipeline" width="95%" /></p>

### SKiD-SLAM++ (branch `skid-slam-pp`)

This branch extends SKiD-SLAM into a multi-robot exploration stack: SKiD-SLAM map fusion (with a terrain
descriptor, `fastlio.descriptor_mode: surface_height`) + [CUTE-Planner](https://github.com/sparolab/CUTE_planner)
exploration + [GSAT](https://github.com/sparolab/GSAT_Traversability) traversability. The shared components live in
`thirdparty/` (SOLiD, CUTE_planner, GSAT_Traversability, sparo-kiss-icp); each simulation or robot environment has
its own folder under `envs/` that uses them, with its own run guide:

| Folder | Environment | Status |
|---|---|---|
| [`envs/isaac_sim/marslab/`](envs/isaac_sim/marslab/README.md) | [MarsLab](https://github.com/kimhoyun-robotair/MarsLab) (Isaac Sim 5.1, ROS 2 Jazzy): Perseverance rovers, 1-3 per scene | full stack runs (exploration + traversability + map fusion) |
| [`envs/unreal/mare/`](envs/unreal/mare/README.md) | [MARE](https://github.com/raulcastar/MARE-Lunar-Simulator) (Unreal Engine 5.7, ROS 2 Jazzy): lunar rovers Leo_Raph and Yutu | 1-3 rovers explore with CUTE-Planner on FAST-LIO; SKiD-SLAM fusion and GSAT not yet |
| [`envs/gazebo/benchmark_lunar/`](envs/gazebo/benchmark_lunar/README.md) | [benchmark_lunar](https://github.com/er1c-cartman/benchmark_lunar) (Gazebo Classic 11 on ROS 2 Humble, SKiD-SLAM++ on Jazzy): AgileX Scout v2 rovers | 1-3 rovers explore with CUTE-Planner on FAST-LIO; SKiD-SLAM fusion and GSAT not yet |

```bash
git clone --recursive -b skid-slam-pp git@github.com:sparolab/SKiD-SLAM.git
cd SKiD-SLAM/envs/isaac_sim/marslab   # or envs/unreal/mare, envs/gazebo/benchmark_lunar; see the README there
```

______________________________________________________________________

## :package: Installation

```bash
git clone https://github.com/sparolab/SKiD-SLAM.git
cd SKiD-SLAM && git submodule update --init
```

### Docker

```bash
xhost +local:docker

# ROS 1
docker build -f docker/Dockerfile.noetic -t skid-slam:noetic .
docker run -it --rm --net=host -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v /path/to/bags:/data skid-slam:noetic

# ROS 2
docker build -f docker/Dockerfile.humble -t skid-slam:humble .
docker run -it --rm --net=host -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v /path/to/bags:/data skid-slam:humble
```

### From source

<details open>
  <summary><strong>ROS 1 (Noetic)</strong></summary>

```bash
sudo add-apt-repository ppa:borglab/gtsam-release-4.0
sudo apt install libgtsam-dev libgtsam-unstable-dev libflann-dev liblz4-dev libtbb-dev

# clone into ~/catkin_ws/src
cd ~/catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release
```

</details>

<details open>
  <summary><strong>ROS 2 (Humble)</strong></summary>

```bash
sudo apt install ros-humble-gtsam libflann-dev liblz4-dev libtbb-dev

# clone (with --recursive) into ~/ros2_ws/src
cd ~/ros2_ws && colcon build --base-paths src/SKiD-SLAM/ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release

# or, with the FAST-LIO front end (frontend:=fastlio): installs Livox-SDK2 and builds FAST-LIO + SOLiD too
src/SKiD-SLAM/scripts/build_fastlio.sh
```

</details>

______________________________________________________________________

## :rocket: Run

```bash
# ROS 1
roslaunch skid_slam run.launch config:=majang
rosbag play --clock majang.bag

# ROS 2 (frontend:=liosam by default; frontend:=fastlio for FAST-LIO, see below)
ros2 launch skid_slam run.launch.py config:=majang
ros2 bag play majang --clock
```

See the launch guides for all arguments and outputs: [ROS 1](ros1/launch/GUIDE.md) · [ROS 2](ros2/launch/GUIDE.md).

### FAST-LIO front end (ROS 2)

`frontend:=fastlio` runs [SOLiD](https://github.com/sparolab/SOLiD)'s FAST-LIO SLAM per robot instead of LIO-SAM:
[FAST-LIO](https://github.com/hku-mars/FAST_LIO) + SOLiD loop closing, whose keyframes feed the same map fusion.

```bash
ros2 launch skid_slam run.launch.py config:=<config> frontend:=fastlio fastlio_params:=<fast_lio.yaml> solid_config:=<solid.yaml>
```

Configs follow SOLiD's ([guide](https://github.com/sparolab/SOLiD/blob/main/slam/config/GUIDE.md)); all arguments,
including reading a FAST-LIO that already runs, are in the [launch guide](ros2/launch/GUIDE.md). FAST-LIO takes the IMU
only from a reliable publisher.

______________________________________________________________________

## :robot: Run with your agent

Open [Claude Code](https://claude.com/claude-code) or [Codex](https://openai.com/codex/) in an empty folder and paste:

```text
Clone https://github.com/sparolab/SKiD-SLAM, read its AGENTS.md, and follow it to build SKiD-SLAM and run it on the majang dataset on this machine. Ask me what you need along the way.
```

The agent follows [`AGENTS.md`](AGENTS.md): it builds SKiD-SLAM, prepares the data, runs it, and checks the results.

______________________________________________________________________

## :gear: Configuration

All parameters are read at runtime from one YAML file per dataset. See the configuration guides: [ROS 1](ros1/config/GUIDE.md) · [ROS 2](ros2/config/GUIDE.md).

______________________________________________________________________

## Citation

If you use SKiD-SLAM in your research, please cite our paper: [IEEE T-FR](https://doi.org/10.1109/TFR.2026.3721725) · [arXiv:2610.38141](https://arxiv.org/abs/2610.38141). GitHub's **Cite this repository** button (from [`CITATION.cff`](CITATION.cff)) gives the same entry in APA and BibTeX.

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

We envision SKiD-SLAM as a community-driven project and love to see it grow through contributions from the community. We would love to see your face in the list below, just open a Pull Request!

<a href="https://github.com/sparolab/SKiD-SLAM/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=sparolab/SKiD-SLAM" />
</a>

## Acknowledgements

SKiD-SLAM builds on [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM), [FAST-LIO](https://github.com/hku-mars/FAST_LIO), [DiSCo-SLAM](https://github.com/RobustFieldAutonomyLab/DiSCo-SLAM), [SOLiD](https://github.com/sparolab/SOLiD), [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher), and [small_gicp](https://github.com/koide3/small_gicp). We thank the authors for open-sourcing their work.

## Special Thanks

We sincerely thank **[Yewei Huang](https://yeweihuang.github.io/)** for open-sourcing [DiSCo-SLAM](https://github.com/RobustFieldAutonomyLab/DiSCo-SLAM), which serves as the backbone of SKiD-SLAM.
