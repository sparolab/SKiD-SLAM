#!/usr/bin/env bash
# One-time setup: submodules, MarsLab LiDAR patch + Jezero Plain scene, containers, GBPlanner build.
set -euo pipefail
source "$(dirname "$0")/env.sh"; cd "$WS"
git submodule update --init --recursive
mkdir -p runs catkin_ws
ln -sfn ../thirdparty/gbplanner catkin_ws/src

# MarsLab: 1.0 m LiDAR min range and 90 deg vertical FOV (the stock 45 deg leaves 5 m around the rover unseen).
git -C thirdparty/MarsLab apply --reverse --check ../../config/marslab/perseverance_lidar.patch 2>/dev/null \
  || git -C thirdparty/MarsLab apply ../../config/marslab/perseverance_lidar.patch
sed -e 's/headless: false/headless: true/' thirdparty/MarsLab/configs/config.yaml > thirdparty/MarsLab/configs/config_headless.yaml
SCENE=thirdparty/MarsLab/assets/scene/jezero_plain/jezero_plain.usdz   # from the MarsLab README's scene folder
[ -f "$SCENE" ] || { mkdir -p "$(dirname "$SCENE")"; curl -L -o "$SCENE" "https://drive.usercontent.google.com/download?id=1T9kq7QLv0lZEskkLRqq-l-FMAhIW66aV&export=download&confirm=t"; }

docker ps -a --format '{{.Names}}' | grep -qx "$ISAAC_CT" || docker run -d --init --name "$ISAAC_CT" --gpus all --network host --ipc host --user 0:0 \
  --entrypoint bash -e ACCEPT_EULA="${ACCEPT_EULA:?set ACCEPT_EULA=Y after reading the Isaac Sim licence}" -e PRIVACY_CONSENT=Y \
  -v "$WS":/ws "$ISAAC_IMAGE" -lc 'sleep infinity'
docker ps -a --format '{{.Names}}' | grep -qx "$NOETIC_CT" || docker run -d --init --name "$NOETIC_CT" --network host --ipc host -v "$WS":/ws "$NOETIC_IMAGE" sleep infinity
# APT_MIRROR=kr.archive.ubuntu.com etc. when archive.ubuntu.com is not reachable.
[ -n "${APT_MIRROR:-}" ] && docker exec "$NOETIC_CT" sed -i "s#http://\(archive\|security\).ubuntu.com#http://$APT_MIRROR#" /etc/apt/sources.list
docker exec "$NOETIC_CT" bash -lc '
set -e; apt-get update -qq
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq python3-catkin-tools libgoogle-glog-dev libgflags-dev libprotobuf-dev protobuf-compiler autoconf libtool \
  ros-noetic-joy ros-noetic-twist-mux ros-noetic-interactive-marker-twist-server ros-noetic-octomap-msgs ros-noetic-octomap-ros \
  ros-noetic-pcl-ros ros-noetic-tf-conversions ros-noetic-eigen-conversions ros-noetic-grid-map python3-matplotlib \
  libzmq3-dev libsqlite3-dev python3-rosdep >/dev/null
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init >/dev/null
rosdep update -q >/dev/null
rosdep install --from-paths /ws/thirdparty/gbplanner --ignore-src -r -y -q --skip-keys "planner_gazebo_sim ugv_gazebo gazebo_ros gazebo_plugins" >/dev/null 2>&1 || true
export PATH=/usr/bin:$PATH          # system CMake 3.16 (CMake >= 3.27 breaks the pinned catkin packages)
cd /ws/catkin_ws && source /opt/ros/noetic/setup.bash
catkin init >/dev/null
catkin config -DCMAKE_BUILD_TYPE=Release --blacklist planner_gazebo_sim ugv_gazebo >/dev/null
catkin build -j"$(nproc)" --no-status'
echo "Setup done: scripts/run.sh"
