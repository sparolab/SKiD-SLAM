#!/usr/bin/env bash
# One-time setup: submodules, MarsLab LiDAR patch + Jezero Plain scene, Isaac Sim and ROS 2 Jazzy
# containers, the ROS 2 GBPlanner port (ros2/) and CUTE-Planner (thirdparty/CUTE_planner, branch ros2_gbplanner3)
# in its own workspace cute_ws (same package names as ros2/). LEGACY_ROS1=1 also builds the ROS 1 original.
set -euo pipefail
source "$(dirname "$0")/env.sh"; cd "$WS"
git submodule update --init --recursive
mkdir -p runs port_ws cute_ws odom_ws/src gsat_ws skid_ws/src
ln -sfn ../ros2 port_ws/src
ln -sfn ../thirdparty/CUTE_planner/ros2_ws/src cute_ws/src
# KISS-ICP (odometry:=kiss) and the GSAT data collector, each in its own workspace.
ln -sfn ../../thirdparty/sparo-kiss-icp/ros odom_ws/src/kiss_icp
ln -sfn ../thirdparty/GSAT_Traversability gsat_ws/src
# skid_ws: SKiD-SLAM (map fusion) and, from its thirdparty/SOLiD, SOLiD's FAST-LIO SLAM (odometry:=fastlio):
# FAST-LIO (hku-mars/FAST_LIO ROS 2) + solid_ros. FAST-LIO gets Mars gravity and C++17 (Jazzy) patches.
ln -sfn ../../thirdparty/SKiD-SLAM skid_ws/src/SKiD-SLAM
FASTLIO=thirdparty/SKiD-SLAM/thirdparty/SOLiD/thirdparty/FAST_LIO_ROS2
for P in fast_lio_mars_gravity fast_lio_jazzy_cxx17; do
  git -C $FASTLIO apply --reverse --check ../../../../../config/fastlio/$P.patch 2>/dev/null \
    || git -C $FASTLIO apply ../../../../../config/fastlio/$P.patch
done
rm -rf skid_ws/livox_ros_driver2 && cp -r thirdparty/SKiD-SLAM/thirdparty/SOLiD/thirdparty/livox_ros_driver2 skid_ws/
cp skid_ws/livox_ros_driver2/package_ROS2.xml skid_ws/livox_ros_driver2/package.xml   # its ROS 2 manifest

# MarsLab: 1.0 m LiDAR min range and 90 deg vertical FOV (the stock 45 deg leaves 5 m around the rover unseen).
# IMU at 60 Hz (the physics rate; the stock 30 Hz is too sparse for FAST-LIO).
# multi_rover: extra_rovers in the config spawns more rovers into the same world (/rover2/..., ...).
for P in perseverance_lidar perseverance_imu60 multi_rover; do
  git -C thirdparty/MarsLab apply --reverse --check ../../config/marslab/$P.patch 2>/dev/null \
    || git -C thirdparty/MarsLab apply ../../config/marslab/$P.patch
done
sed -e 's/headless: false/headless: true/' thirdparty/MarsLab/configs/config.yaml > thirdparty/MarsLab/configs/config_headless.yaml
# Two Perseverance rovers, the second 8 m to the left of the first.
{ cat thirdparty/MarsLab/configs/config_headless.yaml; cat config/marslab/fleet_2.yaml; } > thirdparty/MarsLab/configs/config_headless_fleet2.yaml
SCENE=thirdparty/MarsLab/assets/scene/jezero_plain/jezero_plain.usdz   # from the MarsLab README's scene folder
[ -f "$SCENE" ] || { mkdir -p "$(dirname "$SCENE")"; curl -L -o "$SCENE" "https://drive.usercontent.google.com/download?id=1T9kq7QLv0lZEskkLRqq-l-FMAhIW66aV&export=download&confirm=t"; }

docker ps -a --format '{{.Names}}' | grep -qx "$ISAAC_CT" || docker run -d --init --name "$ISAAC_CT" --gpus all --network host --ipc host --user 0:0 \
  --entrypoint bash -e ACCEPT_EULA="${ACCEPT_EULA:?set ACCEPT_EULA=Y after reading the Isaac Sim licence}" -e PRIVACY_CONSENT=Y \
  -v "$WS":/ws "$ISAAC_IMAGE" -lc 'sleep infinity'
docker ps -a --format '{{.Names}}' | grep -qx "$JAZZY_CT" || docker run -d --init --name "$JAZZY_CT" --network host --ipc host -v "$WS":/ws "$JAZZY_IMAGE" sleep infinity
# APT_MIRROR=kr.archive.ubuntu.com etc. when archive.ubuntu.com is not reachable.
[ -n "${APT_MIRROR:-}" ] && docker exec "$JAZZY_CT" sed -i "s#http://\(archive\|security\).ubuntu.com#http://$APT_MIRROR#" /etc/apt/sources.list.d/ubuntu.sources
docker exec "$JAZZY_CT" bash -lc '
set -e; apt-get update -qq
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq python3-colcon-common-extensions python3-numpy python3-matplotlib \
  libgoogle-glog-dev libgflags-dev libprotobuf-dev protobuf-compiler libzmq3-dev libeigen3-dev \
  ros-jazzy-pcl-ros ros-jazzy-grid-map ros-jazzy-behaviortree-cpp ros-jazzy-interactive-markers \
  ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-eigen ros-jazzy-cv-bridge \
  ros-jazzy-gtsam libflann-dev liblz4-dev libtbb-dev libpcl-dev git cmake build-essential >/dev/null
source /opt/ros/jazzy/setup.bash
cd /ws/port_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
cd /ws/cute_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
cd /ws/odom_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
cd /ws/gsat_ws && colcon build --packages-select gsat_ros --cmake-args -DCMAKE_BUILD_TYPE=Release
[ -f /usr/local/lib/liblivox_lidar_sdk_shared.so ] || { git clone -q --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git /tmp/Livox-SDK2 \
  && cmake -S /tmp/Livox-SDK2 -B /tmp/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release && make -C /tmp/Livox-SDK2/build -j8 install; }
S=src/SKiD-SLAM/thirdparty/SOLiD
cd /ws/skid_ws && colcon build --base-paths livox_ros_driver2 $S/thirdparty/FAST_LIO_ROS2 $S/slam/common/ros2 src/SKiD-SLAM/ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy'
[ "${LEGACY_ROS1:-0}" = 1 ] && bash legacy_ros1/setup_ros1.sh
echo "Setup done: scripts/run.sh"
