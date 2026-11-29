#!/usr/bin/env bash
# Legacy: GBPlanner ROS 1 original (thirdparty/gbplanner, catkin) in a Noetic container, driven through
# the TCP relay in legacy_ros1/bridge/. Used for the equivalence tests against the ROS 2 port.
set -euo pipefail
source "$(dirname "$0")/../scripts/env.sh"; cd "$WS"
mkdir -p catkin_ws; ln -sfn ../thirdparty/gbplanner catkin_ws/src
docker ps -a --format '{{.Names}}' | grep -qx "$NOETIC_CT" || docker run -d --init --name "$NOETIC_CT" --network host --ipc host -v "$ROOT":/ws "$NOETIC_IMAGE" sleep infinity
[ -n "${APT_MIRROR:-}" ] && docker exec "$NOETIC_CT" sed -i "s#http://\(archive\|security\).ubuntu.com#http://$APT_MIRROR#" /etc/apt/sources.list
docker exec "$NOETIC_CT" bash -lc '
set -e; apt-get update -qq
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq python3-catkin-tools libgoogle-glog-dev libgflags-dev libprotobuf-dev protobuf-compiler autoconf libtool \
  ros-noetic-joy ros-noetic-twist-mux ros-noetic-interactive-marker-twist-server ros-noetic-octomap-msgs ros-noetic-octomap-ros \
  ros-noetic-pcl-ros ros-noetic-tf-conversions ros-noetic-eigen-conversions ros-noetic-grid-map python3-matplotlib \
  libzmq3-dev libsqlite3-dev python3-rosdep >/dev/null
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init >/dev/null
rosdep update -q >/dev/null
rosdep install --from-paths /ws/marslab/thirdparty/gbplanner --ignore-src -r -y -q --skip-keys "planner_gazebo_sim ugv_gazebo gazebo_ros gazebo_plugins" >/dev/null 2>&1 || true
export PATH=/usr/bin:$PATH          # system CMake 3.16 (CMake >= 3.27 breaks the pinned catkin packages)
cd /ws/marslab/catkin_ws && source /opt/ros/noetic/setup.bash
catkin init >/dev/null
catkin config -DCMAKE_BUILD_TYPE=Release --blacklist planner_gazebo_sim ugv_gazebo >/dev/null
catkin build -j"$(nproc)" --no-status'
