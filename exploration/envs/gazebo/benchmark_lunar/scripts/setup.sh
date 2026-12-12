#!/usr/bin/env bash
# One-time setup: benchmark_lunar (submodule), the Gazebo image and gz_ws (only the simulator's packages: scout_description,
# scout_gazebo, scout_msgs, velodyne_description, velodyne_gazebo_plugins; benchmark_lunar's Nav2 / elevation-mapping
# stack is not built), and the SKiD-SLAM++ Jazzy container with skid_ws (FAST-LIO built for the Moon's 1.62 m/s^2,
# which the Gazebo IMU measures) and cute_ws (CUTE-Planner).
set -euo pipefail
source "$(dirname "$0")/env.sh"
# Submodules: the shared ones (SKiD-SLAM: SOLiD, KISS-Matcher, small_gicp; CUTE-Planner, private: needs access to
# sparolab/CUTE-Planner) and this environment's. SOLiD's FAST-LIO is fetched by scripts/build_fastlio.sh.
git -C "$ROOT" submodule update --init thirdparty/SOLiD thirdparty/KISS-Matcher thirdparty/small_gicp \
  exploration/thirdparty/CUTE-Planner exploration/envs/gazebo/benchmark_lunar/thirdparty/benchmark_lunar
BUILD=0 bash "$ROOT/exploration/thirdparty/CUTE-Planner/ros2/setup.sh"   # CUTE-Planner: its submodules and patches (built below in cute_ws)
docker build -q -t "$GZ_IMAGE" "$ENV_DIR/docker" >/dev/null
for ct in "$GZ_CT:$GZ_IMAGE" "$JAZZY_CT:$JAZZY_IMAGE"; do
  docker ps -a --format '{{.Names}}' | grep -qx "${ct%%:*}" ||
    docker run -d --init --name "${ct%%:*}" --network host --ipc host -v "$ROOT":/ws "${ct#*:}" sleep infinity >/dev/null
done
docker exec "$GZ_CT" bash -lc "source /opt/ros/humble/setup.bash && mkdir -p $W/gz_ws && cd $W/gz_ws && \
  colcon build --base-paths $W/thirdparty/benchmark_lunar --packages-select scout_description scout_gazebo scout_msgs \
  velodyne_description velodyne_gazebo_plugins --cmake-args -DCMAKE_BUILD_TYPE=Release"
docker exec "$JAZZY_CT" bash -lc '
set -e; apt-get update -qq
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq python3-colcon-common-extensions python3-numpy git cmake build-essential \
  libgoogle-glog-dev libgflags-dev libeigen3-dev libpcl-dev libflann-dev liblz4-dev libtbb-dev \
  libprotobuf-dev protobuf-compiler libzmq3-dev libopencv-dev ros-jazzy-cv-bridge ros-jazzy-interactive-markers \
  ros-jazzy-pcl-ros ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-eigen ros-jazzy-gtsam ros-jazzy-grid-map \
  ros-jazzy-behaviortree-cpp ros-jazzy-rmw-cyclonedds-cpp >/dev/null
source /opt/ros/jazzy/setup.bash
mkdir -p '$W'/skid_ws && cd '$W'/skid_ws && GRAVITY=1.62 /ws/scripts/build_fastlio.sh
# cute_ws: CUTE-Planner (thirdparty/CUTE-Planner, ROS 2 tree ros2/) for scripts/explore.sh.
mkdir -p '$W'/cute_ws && ln -sfn ../../../../thirdparty/CUTE-Planner/ros2 '$W'/cute_ws/src
cd '$W'/cute_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release'
echo "Setup done: scripts/run.sh"
