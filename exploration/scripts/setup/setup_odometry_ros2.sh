#!/usr/bin/env bash
# Put the third-party odometry backends of the ROS 2 exploration mode into a colcon workspace.
#   exploration/scripts/setup/setup_odometry_ros2.sh <workspace> [--fastlio DIR] [--livox DIR] [--bievr DIR | --no-bievr]
#                                              [--kissimu DIR]
# Makes <workspace>/src/skid_odometry/ (written anew each time) with copies of the pinned sources; the submodules stay
# unmodified. DIR names a checkout to copy instead of the submodule; it must be at the pinned commit.
#   fast_lio            hku-mars/FAST_LIO branch ROS2 cc3c9e8 (SOLiD's thirdparty/FAST_LIO_ROS2) with
#                       patches/fast_lio_ros2.patch (lidar_type 104 = MARSIM), C++17 as ros2/scripts/build_fastlio.sh
#   livox_ros_driver2   FAST-LIO's message dependency (SOLiD's thirdparty/livox_ros_driver2), ROS 2 manifest
#   bievr_lio, bievr_ros_common   BIEVR-LIO c604b70's library and shared headers. Its ROS 2 node is built by
#                       exploration/ros2/bievr_lio_ros2, which needs the checkout: build with BIEVR_LIO_SRC=<checkout>
#                       (default: the submodule)
#   kiss_imu_ros2       KISS-IMU ros-wrappers d76083b (thirdparty/KISS-IMU); at run time KISS_IMU_ROOT names the checkout
# Then, with exploration/ros2 in the workspace too:
#   colcon build --packages-up-to skid_exploration --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=$ROS_DISTRO
# System packages (Ubuntu 24.04 / Jazzy): Livox-SDK2 (ros2/scripts/build_fastlio.sh installs it), ros-jazzy-pcl-ros,
# libceres-dev 2.2, libtbb-dev, libyaml-cpp-dev; KISS-IMU's python packages: docker/kiss_pydeps312.txt.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../../.." && pwd)"
solid="$repo/thirdparty/SOLiD"
fastlio="" livox="" bievr="" kissimu="" with_bievr=1
usage() { sed -n '2,4p' "${BASH_SOURCE[0]}" >&2; exit 2; }
[[ $# -ge 1 && "$1" != -* ]] || usage
ws="$1"; shift
while [[ $# -gt 0 ]]; do
  case "$1" in
    --fastlio) fastlio="${2:?}"; shift 2 ;;
    --livox) livox="${2:?}"; shift 2 ;;
    --bievr) bievr="${2:?}"; shift 2 ;;
    --no-bievr) with_bievr=0; shift ;;
    --kissimu) kissimu="${2:?}"; shift 2 ;;
    *) usage ;;
  esac
done

if [[ -z "$fastlio" || -z "$livox" ]]; then
  git -C "$repo" submodule update --init thirdparty/SOLiD
  git -C "$solid" submodule update --init --recursive thirdparty/FAST_LIO_ROS2 thirdparty/livox_ros_driver2
fi
if [[ -z "$bievr" && "$with_bievr" == 1 ]]; then
  git -C "$repo" submodule update --init --checkout exploration/thirdparty/BIEVR-LIO
fi
[[ -n "$kissimu" ]] || git -C "$repo" submodule update --init --checkout thirdparty/KISS-IMU
fastlio="${fastlio:-$solid/thirdparty/FAST_LIO_ROS2}"
livox="${livox:-$solid/thirdparty/livox_ros_driver2}"
bievr="${bievr:-$repo/exploration/thirdparty/BIEVR-LIO}"
kissimu="${kissimu:-$repo/thirdparty/KISS-IMU}"

# the checkout's commit: git's, or the file .skid_commit of a copy without its git data
at() {
  local have; have="$(cat "$1/.skid_commit" 2>/dev/null || git -C "$1" rev-parse HEAD 2>/dev/null || true)"
  [[ "$have" == "$2"* ]] || { echo "setup_odometry_ros2: $1 is at ${have:-an unknown commit}, not the pinned $2." >&2; exit 2; }
}
at "$fastlio" cc3c9e8b1469b33b8072764d6db2348ed6dc597f
at "$livox" 21445540f0d100dc86a7e6df312dd70bbdb4afdf
at "$kissimu" d76083be402f817951c57f57711e64ee39bbc7b5
[[ "$with_bievr" == 0 ]] || at "$bievr" c604b70c762ac160ea89296c74f870d0b2287bfe
[[ -f "$fastlio/include/ikd-Tree/ikd_Tree.cpp" ]] || {
  echo "setup_odometry_ros2: $fastlio has no include/ikd-Tree (git submodule update --init --recursive)." >&2; exit 2; }

out="$ws/src/skid_odometry"
rm -rf "$out"; mkdir -p "$out"
copy() { mkdir -p "$out/$2"; tar -C "$1" --exclude=.git -cf - . | tar -C "$out/$2" --no-same-owner -xf -; }

copy "$fastlio" fast_lio
patch -d "$out/fast_lio" -p1 --forward --fuzz=0 < "$repo/exploration/patches/fast_lio_ros2.patch"
sed -i 's/-std=c++14/-std=c++17/g; s/-std=c++0x //; s/set(CMAKE_CXX_STANDARD 14)/set(CMAKE_CXX_STANDARD 17)/' \
  "$out/fast_lio/CMakeLists.txt"
copy "$livox" livox_ros_driver2
cp "$out/livox_ros_driver2/package_ROS2.xml" "$out/livox_ros_driver2/package.xml"
copy "$kissimu/kiss_imu_ros2" kiss_imu_ros2
if [[ "$with_bievr" == 1 ]]; then
  copy "$bievr/BIEVR" bievr_lio
  copy "$bievr/interfaces/ros_common" bievr_ros_common
fi
echo "setup_odometry_ros2: $out: $(ls "$out" | tr '\n' ' ')"
