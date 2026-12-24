# bievr_lio_ros2

Optional odometry backend `SKID_R2_LIO_BACKEND=bievr`, ROS 2: twin of
`exploration/envs/common/ros1/bievr_lio_ros1`. It builds the upstream ROS 2 node `process_topics` of
[BIEVR-LIO](https://github.com/ethz-asl/BIEVR-LIO) (BSD-3-Clause, Autonomous Systems Lab, ETH Zurich) at `c604b70`, from the
checkout named by `BIEVR_LIO_SRC` (default: the submodule), with `exploration/patches/bievr_lio_ros2.patch` applied to a copy
in the build folder. Nothing of BIEVR-LIO is in this repository. Without the checkout or its library the package is
skipped at build time and the launch file refuses `bievr`, as in ROS 1.

`exploration/scripts/setup_odometry_ros2.sh` puts the library (`bievr_lio`, `bievr_ros_common`) into the workspace. Ceres is
Ubuntu 24.04's 2.2.0, the version ROS 1 builds as a static library.

The configuration files are those of the ROS 1 package (the node reads plain YAML in both). The name is that of upstream's
own ROS 2 package: do not put `interfaces/ros2` into the same workspace.
