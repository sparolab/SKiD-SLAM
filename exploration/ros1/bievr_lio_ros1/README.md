# bievr_lio_ros1

Optional odometry backend `SKID_R2_LIO_BACKEND=bievr`: [BIEVR-LIO](https://github.com/ethz-asl/BIEVR-LIO)
(LiDAR + IMU; BSD-3-Clause, Autonomous Systems Lab, ETH Zurich) for the simulated ANYmal (robot2) instead of FAST-LIO.
The default stays `fastlio`.

Nothing of BIEVR-LIO is in this repository. The pinned commit `c604b70` is the submodule
`exploration/thirdparty/BIEVR-LIO` (`exploration/scripts/setup/setup_workspace.sh` fetches it only with `SKIDPP_BIEVR_LIO=1`); this package holds only the build recipe of the
upstream ROS 1 node `process_topics` and our configuration.

## Build

Inside the build container (Ubuntu 20.04 / ROS Noetic):

```bash
exploration/scripts/setup/setup_bievr_lio.sh            # Ceres 2.2.0 (static) + bievr_lio into /opt/bievr_lio
cd /skidpp_ws && catkin build bievr_lio_ros1        # BIEVR_LIO_ROOT=<prefix> for another prefix
```

Without the prefix the package is skipped (`bievr_lio_ros1: SKIPPED ...` in the CMake output), the rest of the
workspace still builds and `run_scene.sh` refuses `SKID_R2_LIO_BACKEND=bievr` with exit code 2.

BIEVR-LIO needs Ceres 2.2 (`ceres::Manifold`); the image has Ubuntu's 1.14 for the planners. The script builds Ceres
2.2.0 as a static library with position-independent code into the prefix and links it into `libbievr_lio.so`, so no
second `libceres.so` exists and no other package can find 2.2. Eigen 3.3.7, glog 0.4, TBB 2020.1, SuiteSparse 5.7.1
and yaml-cpp are the image's.

## Run

`SKID_R2_LIO_BACKEND=bievr` (robot2 only, avia LiDAR). `skid_exploration/launch/include/lio_backend.launch` starts

- `process_topics` with `config/bievr_<sensor>.yaml` and `config/params.yaml`
  (`SKID_BIEVR_SENSOR_CONFIG` / `SKID_BIEVR_PARAMS` name other files),
- `skid_exploration/scripts/odometry/bievr_odom_relay.py`: the gated cloud with a zero per-point time field in, BIEVR-LIO's
  pose relative to its first pose out on `/<robot>/lio_core/odometry` (`camera_init -> body`, one pose per gated scan
  with the scan's stamp), and the start check (`EVENT bievr_init_ok`, or `EVENT bievr_init_not_standstill` /
  `EVENT bievr_init_timeout` and exit code 3, which ends the run).

`SKID_R2_RELEVEL=on` can be combined with it, as with any odometry backend.

## Test

```bash
python3 -m pytest exploration/ros1/skid_exploration/test/odometry/test_bievr_odom_relay.py   # the relay
bash exploration/scripts/test/test_run_scene_bievr_backend.sh                                # the option check of run_scene.sh
```
