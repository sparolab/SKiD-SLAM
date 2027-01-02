<div align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="../assets/logo_pp_dark.svg" />
    <img src="../assets/logo_pp_light.svg" alt="SKiD-SLAM++: SKiD-SLAM + Heterogeneous Fleet + Cooperative Exploration" width="640" />
  </picture>
  <br />
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS-Noetic-blue" /></a>
  <a href="#quick-start"><img src="https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white" /></a>
</div>

______________________________________________________________________

A wheeled, a legged and a flying robot start at poses that they do not know of each other. They find each other, fuse their maps without a central server, and divide the unexplored space among themselves.

SKiD-SLAM++ is the exploration part of this repository. It builds on the map fusion of [SKiD-SLAM](../README.md), which also runs alone on recorded LiDAR and IMU data.

**State.** Unpublished work in progress, in simulation only, on ROS 1 Noetic. `campus`, `mine`, `town` and `city` have finished runs of 1000 simulated seconds; for `indoor` and `tunnel` only the start is checked, and the ANYmal's position can jump there ([more](docs/KNOWN_ISSUES.md#indoor-tunnel-the-anymals-position-jumps-during-its-turn-at-the-start)). In `town` and `city` some functions of single robots that are on there have not been tried yet. The [ROS 2 port](ros2/README.md) has run no scene.
What does not work yet is in the [known issues](docs/KNOWN_ISSUES.md).

## Quick start

On a Linux host with Docker, in the cloned repository ([requirements and clone](docs/GUIDE_run_all.md#1-get-and-build-once)):

```bash
./skid doctor                     # what is there and what is missing
./skid setup campus               # once: builds the image, 1 to 1.5 hours, 80 GB of free disk
./skid run campus --stop 300      # a first run of 300 simulated seconds, at least 25 minutes
./skid check                      # in a second terminal, about 5 minutes after the start
./skid eval                       # after the run
```

`./skid help` lists all commands. The whole way, for every scene: [run the scenes](docs/GUIDE_run_all.md).

| Scene | Simulator | Place | Robots |
|---|---|---|---|
| `campus` | Gazebo | outdoor campus | Scout, ANYmal D, drone |
| `mine` | Gazebo | [mine](envs/gazebo/ros1/docs/mine.md) | the same |
| `indoor`, `tunnel` | Gazebo | corridors: [indoor](envs/gazebo/ros1/docs/indoor.md), [tunnel](envs/gazebo/ros1/docs/tunnel.md) | the same |
| `town`, `city` | [HERCULES](envs/hercules/ros1/README.md) | 200 x 200 m, and about 230 x 150 m | Husky, Go2, drone |

## What runs on each robot

| | robot1, wheeled | robot2, legged | robot3, flying |
|---|---|---|---|
| Gazebo | Scout, one OS1-64 | ANYmal D, one Livox Avia | drone, two Livox Mid-360 |
| HERCULES | Husky, 64 rings | Go2, 40 rings | drone, 70 rings |
| Odometry | [FAST-LIO](https://github.com/hku-mars/FAST_LIO) | [BIEVR-LIO](https://github.com/ethz-asl/BIEVR-LIO) | [KISS-IMU](https://github.com/sparolab/KISS-IMU) |
| Exploration planner | [GBPlanner 3](https://github.com/ntnu-arl/gbplanner_ros) with [CUTE-Planner](https://github.com/sparolab/CUTE-Planner) | GBPlanner 3 | GBPlanner 3, aerial |
| Way to the next goal | local planner of [AEDE](https://github.com/HongbiaoZ/autonomous_exploration_development_environment) | [ART Planner](https://github.com/leggedrobotics/art_planner) | flight layer, [`skid_aerial_navigation`](ros1/aerial/skid_aerial_navigation) |

Every robot also runs its own copy of the same team software. There is no server.

- **Keyframes** (`skid_keyframe`): each keyframe gets a [SOLiD](https://github.com/sparolab/SOLiD) descriptor. Its scan stays on the robot until a teammate asks for it.
- **Map fusion** (`skid_merge`): SOLiD proposes places that two robots have both seen, [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) aligns the two scans, [small_gicp](https://github.com/koide3/small_gicp) refines the result.
  A dense check and a level gate test each registration, pairwise consistency maximization (PCM) keeps those that agree with each other, and a pose graph gives the frames of the teammates.
- **Own loops** (`skid_intra`): the same matching inside one robot's own map, against the drift of its odometry.
- **Cooperation** (`skid_coop`): teammates' maps in the robot's own frame, the auction of unexplored regions (CBBA), and meetings.
- **Radio guidance** (`skid_rendezvous`): the signal strength (RSSI) of a fixed radio anchor leads each robot to one place before the maps are fused.

[Commerge++](https://github.com/sparolab/Commerge) drives the matching in a worker process of its own (`core/commergepp`). [InLiER](https://github.com/LTU-RAI/InLiER) descriptors are an option: `./skid run campus SKID_MATCHER=inlier`.

## How the pieces talk

```
  LiDAR, IMU ──► odometry ──► keyframes ──► map fusion ◄──┐
                    │                           │         │  link: keyframe poses and descriptors, scans on request,
                    │                           ▼         │        explored cells, auction and meeting messages
                    │                      cooperation ◄──┴──► the same programs on the other robots
                    ▼                           │ region
   RSSI ──► radio guidance ──► GBPlanner 3 ◄────┘
                                    │ path
                                    ▼
                  AEDE | ART Planner | flight layer ──► robot
```

- Inside a robot: ROS topics below its name, `/robot1/...`.
- Between robots: only messages below `/<robot>/skid/out/`. The link relay (`skid_link_relay`) hands them to `/<other robot>/skid/link/<robot>/` while the radio level between the two is -70 dBm or more. What cannot be delivered within 30 s is dropped.
- The radio (`skid_rf_sim`) is simulated from distance alone: it knows no walls.
- Ground truth is read by the simulation of radio and link, by the logs, the viewer and the evaluation. Odometry, map fusion and planning do not get it. The outline of the test area on the campus and in the city is the one thing that the planners are told about the place.

## What a run does

1. **Start.** The robots stand far apart and know no pose but their own. The ANYmal turns once on the spot to see around itself.
2. **Gathering.** Each robot explores with its own planner while the radio anchor pulls it closer. At the anchor it waits for the others.
3. **Fusion.** Robots that are near each other register their maps. After that each one knows where the teammates are, in its own frame.
4. **First auction.** When every robot holds the whole team, they divide the unexplored regions of the fused map.
5. **Exploration.** A robot travels to its region, gives it back on arrival and explores freely from there.
6. **Meetings.** Two robots that come within 30 m of each other register once more, exchange corrected poses and what they have explored, and hold an auction. A robot that has nothing left to explore asks for one too.
7. **End** at the stop time, 1000 simulated seconds by default. The run folder then holds every log, and `exit_reason.txt` says why the run ended.

`./skid eval` judges it by [14 lines](evaluation/README.md): did the robots meet, are the frames right, did a robot fall, touch something or stand still.

## Methods to compare with

Four other multi-robot planners run on the same robots, sensors, odometry, navigation, radio link and evaluation, in the place of our planner on the two ground robots:

| `--method` | Planner |
|---|---|
| `mgg` | [MGGPlanner](https://github.com/MISTLab/MGGPlanner): the robots share their graphs |
| `heha` | [HEHA](https://github.com/rap-lab-org/public_HEHA_exploration): one central planner |
| `mtare` | [M-TARE](https://github.com/caochao39/mtare_planner): one planner on each robot; the start poses are given |
| `mui_tare` | MUI-TARE, written by us from its paper: there is no public code |

```bash
./skid setup baselines            # once, after ./skid setup campus
./skid run campus --method mgg
```

What each one gets, what differs from the published method, which scenes it takes and what has run so far: [baselines](baselines/README.md).

## Folders

```
exploration/
├── baselines/    the methods to compare with
├── configs/      one file per scene, the common settings (flow.env), the base condition (skidpp.env)
├── docs/         the guides below
├── docker/       Dockerfile.noetic (the image of all runs), Dockerfile.baselines (the methods to compare with, on top of it), Dockerfile.jazzy (build environment of the ROS 2 port)
├── ros1/         our ROS 1 packages
├── ros2/         their ROS 2 port
├── common/       code that both use
├── envs/         what belongs to one simulator: gazebo/ros1, hercules/ros1, hercules/sim (the simulator itself)
├── evaluation/   judging a run, explored volume, error of the merged map
├── patches/      our changes to other projects
├── scripts/      what ./skid calls: setup/, run/, test/
├── thirdparty/   the other projects, as submodules
└── tools/        lio_check: LiDAR-inertial odometry checked on recorded bags
```

The map fusion itself is in [`core/`](../core), without ROS, and in [`ros1/`](../ros1) at the root of the repository.

## Guides

| | |
|---|---|
| [Run the scenes](docs/GUIDE_run_all.md) | from a clean machine to a judged run |
| [Installation](docs/GUIDE_install.md) | requirements, the image, your own checkout, third-party parts and their licences, tests |
| [Configuration](docs/GUIDE_config.md) | profiles and settings; `./skid options` lists the settings |
| [Outputs](docs/GUIDE_outputs.md) | every file of a run folder, and the viewer |
| [Judging a run](evaluation/README.md) | the 14 lines |
| [Runs](docs/RUNS.md) | what was run, and what it shows |
| [Methods to compare with](baselines/README.md) | MGGPlanner, HEHA, M-TARE, MUI-TARE |
| [Known issues](docs/KNOWN_ISSUES.md) | what fails, and what is not tested |
| [Glossary](docs/GLOSSARY.md) | the names in this code |
| [Patches](patches/README.md) | what we changed in other projects |
| [Scripts](scripts/README.md) | what is behind `./skid` |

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
