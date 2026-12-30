# Third-party parts and their licences

[← exploration README](README.md)

This repository is under the BSD 3-Clause License ([LICENSE](../LICENSE)). The parts below come from other projects or derive from them, and stay under the licence of their origin.
The required notices are in [NOTICE](../NOTICE). This is a list, not legal advice.

"No licence file" means: there is no licence file in the upstream repository. What its packages state in `package.xml` is given beside it.

## Copied or derived files in this repository

Paths are relative to the root of the repository.

| Files | Origin | Licence |
|---|---|---|
| `ros1/src` and `ros2/src`: `imageProjection`, `featureExtraction`, `imuPreintegration`, `mapOptmization`; `utility.h`, `utility.hpp`; `cloud_info`, `CloudInfo`; parts of `config/params`, `config/rviz`, `CMakeLists.txt` | [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) | BSD-3-Clause |
| `context_info.msg`, `ContextInfo.msg` | [LIO-SAM of DiSCo-SLAM](https://github.com/yeweihuang/LIO-SAM) | BSD-3-Clause |
| parts of `core/src/map_fusion.cpp`, `ros1/src/mapFusion.cpp`, `ros2/src/mapFusion.cpp` | [DiSCo-SLAM](https://github.com/RobustFieldAutonomyLab/DiSCo-SLAM) | no licence file |
| `core/src/intra/loop_check.cpp`, `core/src/intra/level_pose_graph.cpp` (parts) | [SOLiD](https://github.com/sparolab/SOLiD) | BSD-3-Clause |
| `exploration/common/skid_keyframe/include/skid_keyframe/commerge_types.hpp` | [Commerge](https://github.com/sparolab/Commerge) `9a9e354` | BSD-3-Clause |
| `thirdparty/fast_max-clique_finder` | Fast Max-Clique Finder, as shipped with [robust_multirobot_map_merging](https://github.com/lajoiepy/robust_multirobot_map_merging) | its own, [COPYRIGHT](../thirdparty/fast_max-clique_finder/COPYRIGHT) (Northwestern University) |
| `exploration/ros1/aerial/skid_aerial_navigation/vendor/fuel` | [FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL) `662dd23`, [changes](ros1/aerial/skid_aerial_navigation/vendor/fuel/README.md) | GPL-3.0 |
| `exploration/ros1/skid_hardware/{src,include/skid_hardware}/scout_ros_imu_sensor.*` | [gazebo_ros_pkgs](https://github.com/ros-simulation/gazebo_ros_pkgs) 2.9.3 | [Apache-2.0](ros1/skid_hardware/LICENSE.scout_ros_imu_sensor) |
| `exploration/ros1/skid_hardware/urdf/ouster_os1_64_sim.urdf.xacro` | `VLP-16.urdf.xacro` of velodyne_simulator, in [AEDE](https://github.com/HongbiaoZ/autonomous_exploration_development_environment) `bf0cba7` | BSD-3-Clause (Dataspeed Inc.) |
| `exploration/ros1/skid_hardware/config/gbplanner/{scout,husky,anymal_c,hercules_husky,hercules_go2}` | configuration of [CUTE-Planner](https://github.com/sparolab/CUTE-Planner); `skid_bridge.yaml` is our own | GPL-3.0 |
| `exploration/ros1/skid_hardware/config/gbplanner/drone` | configuration of [GBPlanner 3](https://github.com/ntnu-arl/gbplanner_ros); `skid_bridge.yaml` and `skid_rssi.yaml` are our own | BSD-3-Clause |
| `exploration/ros1/skid_hardware/config/husky/control.yaml` | [husky](https://github.com/dongjineee/husky) `9238e49` | BSD-3-Clause |
| `exploration/ros1/bievr_lio_ros1/config/params.yaml` | [BIEVR-LIO](https://github.com/ethz-asl/BIEVR-LIO) `c604b70` | BSD-3-Clause |
| `exploration/ros1/skid_tbai/src/{state_publisher,joint_controller,contact_sensor}.cpp` | Gazebo plugins of [tbai_ros](https://github.com/tbai-lab/tbai_ros) `release_v3.1.0`; Euler angles from [OCS2](https://github.com/leggedrobotics/ocs2) | tbai_ros: no licence file, packages state MIT; OCS2: BSD-3-Clause |
| `exploration/envs/gazebo/ros1/worlds/mine_fixed_anchor_three.world` | [gazebo_maps](https://github.com/engcang/gazebo_maps) `6ecf68c` | BSD-3-Clause |
| `exploration/envs/hercules/ros1/maps/city.json` | [HERCULES dataset](https://huggingface.co/datasets/GeorgiaTech/HERCULES), [changes](envs/hercules/ros1/maps/NOTICE_city.md) | CC BY 4.0 |
| `exploration/baselines/skid_mgg/config/mggplanner_config.yaml` | `mgg_simple.yaml` of [MGGPlanner](https://github.com/MISTLab/MGGPlanner) `e571ad8`, changed | BSD-3-Clause |
| `exploration/baselines/skid_heha/config/*.yaml` (parts) | `hall.yaml` of [HEHA](https://github.com/rap-lab-org/public_HEHA_exploration) `1a17791` | no licence file |
| `exploration/envs/hercules/sim` | patches to HERCULES and values of the Husky model | [LICENSES.md](envs/hercules/sim/LICENSES.md) |

The maps `town.json` and `wiring.json` are our own.

### Packages that contain or link GPL code

| Package | Why | What follows |
|---|---|---|
| `skid_aerial_navigation` (ROS 1) | contains the files from FUEL | the package is under the GPL |
| `skid_rendezvous` (ROS 1) | links the library of `skid_aerial_navigation`; its own source files use only a message of that package | the source files are BSD-3-Clause; pass on built programs under GPL-3.0 |
| `skid_aerial_navigation` (ROS 2) | messages only, no file from FUEL | `package.xml` names the same licence as in ROS 1 |

`skid_exploration` and `skid_rerun` use messages and start the nodes as separate programs.

## Patches

A patch holds lines of the project it changes, and is under the licence of that project. What each one does: [patches/README.md](patches/README.md).

| Patch | Project, commit | Licence |
|---|---|---|
| `aede.patch` | [AEDE](https://github.com/HongbiaoZ/autonomous_exploration_development_environment) `bf0cba7`, `local_planner` | no licence file for the repository; the package states BSD |
| `art_planner.patch` | [ART Planner](https://github.com/leggedrobotics/art_planner) `2f3fde6` | BSD-3-Clause; the ODE in its folder `ode`: LGPL-2.1 or later, or BSD-3-Clause |
| `champ.patch` | [CHAMP](https://github.com/chvmp/champ) `7f7d917` | BSD-3-Clause |
| `husky.patch` | [husky](https://github.com/dongjineee/husky) `9238e49` | BSD-3-Clause |
| `livox_laser_simulation.patch` | [livox_laser_simulation](https://github.com/Livox-SDK/livox_laser_simulation) `1cce107` | MIT |
| `ugv_gazebo_sim.patch` | [ugv_gazebo_sim](https://github.com/agilexrobotics/ugv_gazebo_sim) `27633a9`, `scout_gazebo_sim` | no licence file; the package states BSD; the changed files name Ruixiang Du (2019) |
| `after_cute/gbplanner_ros.patch`, `after_cute_ros2/gbplanner_ros.patch` | [gbplanner_ros](https://github.com/sparolab/gbplanner_ros) `4cd6776` with the patch of [CUTE-Planner](https://github.com/sparolab/CUTE-Planner) `90b2b31` | BSD-3-Clause; the lines from CUTE-Planner: GPL-3.0 |
| `adaptive_obb_min_points.patch` in both folders | `adaptive_obb_ros` in gbplanner_ros `4cd6776` | BSD-3-Clause as part of gbplanner_ros; [its own repository](https://github.com/ntnu-arl/adaptive_obb_ros) has no licence file |
| the other patches in `after_cute` and `after_cute_ros2` | gbplanner_ros `4cd6776` | BSD-3-Clause |
| `fast_lio_ros2.patch` | [FAST-LIO](https://github.com/hku-mars/FAST_LIO) branch ROS2, `cc3c9e8` | GPL-2.0 (its LICENSE; its `package.xml` states BSD) |
| `bievr_lio_ros2.patch` | [BIEVR-LIO](https://github.com/ethz-asl/BIEVR-LIO) `c604b70` | BSD-3-Clause |
| `baselines/skid_mgg/patches/MGGPlanner.patch` | [MGGPlanner](https://github.com/MISTLab/MGGPlanner) `e571ad8` | BSD-3-Clause; the kdtree in it has its own notice in its files |
| `baselines/skid_mgg/patches/pci_general.patch` | [pci_general](https://github.com/ntnu-arl/pci_general) `152eb2d` | BSD-2-Clause |
| `baselines/skid_mgg/patches/adaptive_obb_ros.patch` | [adaptive_obb_ros](https://github.com/ntnu-arl/adaptive_obb_ros) `7dc24c9` | no licence file |
| `baselines/skid_heha/patches/heha.patch` | [HEHA](https://github.com/rap-lab-org/public_HEHA_exploration) `1a17791` | no licence file |
| `baselines/skid_mtare/patches/mtare_planner.patch` | [mtare_planner](https://github.com/caochao39/mtare_planner) `57b0a18` | no licence file for its own code; the package `tare_planner` states BSD |
| `baselines/skid_muitare/patches/tare_team.patch` | [tare_planner](https://github.com/caochao39/tare_planner) `4450059` | no licence file; the package states BSD |
| `envs/hercules/sim/patches` | HERCULES `ebbcf6e` | MIT, [LICENSES.md](envs/hercules/sim/LICENSES.md) |

GBPlanner 3 with CUTE-Planner's patch applied is a program under GPL-3.0.

## Fetched, not in this repository

`git submodule`, the image build (`./skid setup`) and the setup scripts get these from their origin. A built image holds them: whoever passes an image on has to follow these licences too.

| Part | Origin, commit | Licence |
|---|---|---|
| SOLiD | `sparolab/SOLiD` `867abba` | BSD-3-Clause |
| FAST-LIO, submodule of SOLiD | `hku-mars/FAST_LIO` `7cc4175` (ROS 1), `cc3c9e8` (ROS 2) | GPL-2.0 (its LICENSE) |
| Livox drivers and SDKs, for FAST-LIO | `Livox-SDK/livox_ros_driver`, `livox_ros_driver2`, `Livox-SDK`, `Livox-SDK2` | MIT for the parts their licence file names |
| KISS-Matcher | `MIT-SPARK/KISS-Matcher` `e3440b6` | MIT |
| small_gicp | `koide3/small_gicp` `57c1106` | MIT |
| InLiER | `LTU-RAI/InLiER` `d053dc9` | MIT |
| Commerge++ | `sparolab/Commerge` `f6bf358` | BSD-3-Clause |
| KISS-IMU | `sparolab/KISS-IMU` `d76083b` | BSD-3-Clause |
| BIEVR-LIO | `ethz-asl/BIEVR-LIO` `c604b70` | BSD-3-Clause |
| Ceres 2.2.0, for BIEVR-LIO | `ceres-solver/ceres-solver` `8533139` | BSD-3-Clause |
| CUTE-Planner | `sparolab/CUTE-Planner` `90b2b31` | GPL-3.0 |
| GBPlanner 3, with voxblox | `sparolab/gbplanner_ros` `4cd6776`, a fork of `ntnu-arl/gbplanner_ros` | BSD-3-Clause |
| ART Planner | `leggedrobotics/art_planner` `2f3fde6` | BSD-3-Clause |
| AEDE | `HongbiaoZ/autonomous_exploration_development_environment` `bf0cba7` | no licence file for the repository, packages state BSD; `velodyne_simulator` in it: BSD-3-Clause |
| Scenes campus, indoor, tunnel | downloaded by AEDE's own script | none stated |
| CHAMP | `chvmp/champ` `7f7d917` | BSD-3-Clause |
| CHAMP robot configurations | `chvmp/robots` `83d5981` | no licence file, packages state BSD |
| Velocity smoother | `chvmp/yocs_velocity_smoother` `5950b00` | BSD-3-Clause |
| Husky | `dongjineee/husky` `9238e49` | BSD-3-Clause |
| Scout simulation | `agilexrobotics/ugv_gazebo_sim` `27633a9` | no licence file, packages `scout_gazebo_sim` and `scout_description` state BSD |
| Livox simulation | `Livox-SDK/livox_laser_simulation` `1cce107` | MIT |
| ANYmal C model | generated by `scripts/setup/setup_anymal_c.py` from `ntnu-arl/gbplanner_ros` `f9904bb` | BSD-3-Clause, kept beside the model as `UPSTREAM_LICENSE` |
| tbai controller | `tbai-lab/tbai_ros` `95896b5`, `tbai-lab/tbai` `e97306e` | no licence file; the packages of `tbai_ros` state MIT; `tbai_ocs2` in `tbai`: BSD-3-Clause |
| Mine scene, not in the image | `engcang/gazebo_maps` `6ecf68c` | BSD-3-Clause |
| ANYmal D model, not in the image | `tbai-lab/gazebo_robotic_assets` `92d4036` | BSD-3-Clause |
| ANYmal D walking policy, not in the image | `kubjonai/tbai-models` `d5ed9fa` on Hugging Face | none stated: do not pass it on |
| HERCULES simulator, not in the image | [list](envs/hercules/sim/LICENSES.md) | as listed there. Unreal Engine: every user accepts Epic's licence alone |
| MGGPlanner, pci_general, adaptive_obb_ros, HEHA, mtare_planner, tare_planner: only with `./skid setup baselines` | as in the table of the patches | as there. The two TARE projects bundle or-tools (Apache-2.0) |
| Commerge, read by MUI-TARE: only with `./skid setup baselines` | `sparolab/Commerge` `9a9e354` | BSD-3-Clause |

This repository holds no file of the Unreal Engine, no robot mesh and no network weights.

### Python and system packages

They are installed from PyPI, conda-forge and the package servers of Ubuntu and ROS, each under its own licence. The lists:

- `core/commergepp/requirements.txt`: map merging
- `exploration/docker/kiss_pydeps38.txt`, `kiss_pydeps38_cu121.txt`, `kiss_pydeps312.txt`: KISS-IMU
- `exploration/ros1/skid_rerun/requirements.txt`: the Rerun viewer
- `exploration/scripts/setup/tbai_env.lock`: the conda environment of tbai
- `exploration/envs/hercules/sim/requirements.txt`: the HERCULES simulator
- `docker/Dockerfile.noetic`, `docker/Dockerfile.humble`, `exploration/docker/Dockerfile.noetic`, `exploration/docker/Dockerfile.jazzy`: system packages
