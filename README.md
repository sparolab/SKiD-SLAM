<div align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/logo_dark.svg" />
    <img src="assets/logo_light.svg" alt="SKiD-SLAM: SOLiD + KiSS-Matcher + Distributed SLAM" width="560" />
  </picture>
  <br />
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS-Noetic-blue" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS2-Humble-blue" /></a>
  <a href="#docker-by-hand-mapping"><img src="https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white" /></a>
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

> **SKiD-SLAM++** (work in progress): cooperative exploration with a heterogeneous robot team in Gazebo, built on this map fusion. See [`exploration/`](exploration/README.md).

______________________________________________________________________

## :package: Installation

Choose what you want; the install has the same switch as the run.

| What you want | Install (once) | Run | Disk / time |
| --- | --- | --- | --- |
| **Mapping** (default): SKiD-SLAM on your robots' data | `bash docker/run.sh` (ROS 2: `--ros2`), or [from source](#from-source) | `roslaunch skid_slam run.launch config:=majang` | clone + mapping submodules 0.55 GB; image about 3-4 GB, about 10-20 min |
| **Exploration**: SKiD-SLAM++ in Gazebo, three robots (ROS 1) | `bash docker/run.sh --exploration` | `roslaunch skid_slam run.launch mode:=exploration config:=campus` | image about 17 GB, 80 GB of free disk and 1 to 1.5 h for the first build, 24 GB of free memory for a run |

```bash
git clone -b skid-pp-refactoring https://github.com/sparolab/SKiD-SLAM.git   # exploration is on this branch, not on main
cd SKiD-SLAM
bash docker/run.sh                 # mapping: builds skid-slam:noetic and opens a shell in it
bash docker/run.sh --exploration   # exploration: builds skid-slam:exploration, starts it and opens a shell in it
```

Mapping never downloads or builds anything of exploration. A plain `git submodule update --init` (what
`docker/run.sh` and the from-source steps do) fetches the five mapping submodules only; the eleven that exploration
needs (the Gazebo fleet, planners, KISS-IMU, BIEVR-LIO) are marked `update = none` in `.gitmodules` and are
fetched only with `--checkout` by the exploration setup. `exploration/` carries a `CATKIN_IGNORE`, so a catkin
workspace that holds this repository builds `skid_slam` alone, and the mapping image's build context leaves the
folder out.

`git submodule status` therefore shows a leading `-` (not initialised) for those eleven in a mapping clone. That is
expected, not an error. To fetch them without the exploration setup script:

```bash
GIT_LFS_SKIP_SMUDGE=1 git submodule update --init --checkout \
  exploration/thirdparty/art_planner exploration/thirdparty/aede exploration/thirdparty/ugv_gazebo_sim \
  exploration/thirdparty/livox_laser_simulation exploration/thirdparty/champ exploration/thirdparty/champ_robots \
  exploration/thirdparty/husky exploration/thirdparty/yocs_velocity_smoother exploration/thirdparty/CUTE-Planner \
  exploration/thirdparty/BIEVR-LIO thirdparty/KISS-IMU
```

(`--checkout` overrides `update = none`; `GIT_LFS_SKIP_SMUDGE=1` leaves out ART Planner's learned cost model, which
is not used. This fetches the sources only: `exploration/scripts/setup/setup_workspace.sh --env campus-ros1` also applies the
patches, fetches CUTE-Planner's planner tree and the scenes, and links the workspace.)

Exploration is one image with everything built in (`exploration/docker/Dockerfile.noetic`): the repository at the
commit you have checked out and its catkin workspace, the Gazebo scenes, KISS-IMU's Python dependencies, the tbai controller of the ANYmal, the
Commerge++ and Rerun Python environments. Nothing has to be prepared by hand. The run records
`<run directory>/skid.rrd` for the [Rerun](https://rerun.io) viewer 0.46.1 (`rerun:=false` turns it off; the first
recording converts the campus mesh once, about 3 minutes and 20 GB of memory). Details and the developer setup
(repository mounted, workspace built by hand): [exploration/README.md](exploration/README.md).

The mapping example needs the `majang` bags (about 23 GB). They are not publicly downloadable from this repository;
use your own three-robot LiDAR/IMU bags with a config in `ros1/config/params/`, or ask the authors for the dataset.

### Docker by hand (mapping)

```bash
xhost +local:docker
git submodule update --init          # the five mapping submodules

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

# clone into ~/catkin_ws/src, then in the clone: git submodule update --init   (mapping submodules only)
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
src/SKiD-SLAM/ros2/scripts/build_fastlio.sh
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

### One entry point: mapping and exploration (ROS 1)

`run.launch` has one switch, `mode`:

```bash
roslaunch skid_slam run.launch config:=majang                     # mapping (default): SKiD-SLAM on your robots' data
roslaunch skid_slam run.launch mode:=exploration config:=campus   # exploration: SKiD-SLAM++ in Gazebo (three robots)
```

| | `mode:=mapping` (default) | `mode:=exploration` |
| --- | --- | --- |
| What runs | SKiD-SLAM for three robots on LiDAR/IMU topics (a bag, real robots) | Gazebo campus, three heterogeneous robots exploring, each with its own SKiD-SLAM merge |
| `config` | dataset parameters `ros1/config/params/<config>.yaml` | run profile `exploration/configs/<config>.env` (`campus`) |
| Other arguments | `rviz`, `save_*`, `robot0..2` ([guide](ros1/launch/GUIDE.md)) | `stop` (simulated s, default 1000), `seed`, `output_dir`, `rerun`, `rviz` (headless: prints a note) |
| Needs | the `skid_slam` package | **runs inside the `skid-slam:exploration` image** (`bash docker/run.sh --exploration`, [Installation](#package-installation)) |
| ROS 2 | yes | not yet (`ros2 launch ... mode:=exploration` stops with "exploration is ROS 1 only for now") |

Mapping is unchanged by the switch and builds without anything from `exploration/`. Exploration uses the ROS master
of the same `roslaunch`, so `rostopic`, RViz or Rerun started beside it see the run; Ctrl-C stops the run and only the
run. All other exploration settings (the `SKID_*` switches) live in `exploration/configs/`, the common ones in `flow.env` and what belongs to a scene in its profile, not on the command line.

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
