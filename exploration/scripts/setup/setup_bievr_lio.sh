#!/usr/bin/env bash
# Build BIEVR-LIO's library for the odometry backend SKID_R2_LIO_BACKEND=bievr (robot2, LiDAR + IMU).
#   exploration/scripts/setup/setup_bievr_lio.sh [--prefix /opt/bievr_lio] [--src <checkout of BIEVR-LIO>]
#                                          [--build <scratch folder>] [--jobs 2]
# The run profiles use this backend for robot2 (configs/flow.env); the exploration image has it built.
# Without the prefix the package bievr_lio_ros1 is skipped at build time and run_scene.sh refuses the backend.
# Third-party code, unmodified, none of it copied into this repository:
#   BIEVR-LIO   ethz-asl/BIEVR-LIO c604b70c762ac160ea89296c74f870d0b2287bfe (BSD-3-Clause, Autonomous Systems Lab, ETH
#               Zurich), the submodule exploration/thirdparty/BIEVR-LIO (fetched here unless --src names a checkout,
#               which must be at that commit: by git, or by a file .skid_commit in a copy without git data)
#   Ceres       ceres-solver 2.2.0 = 85331393dc0dff09f6fb9903ab0c4bfa3e134b01 (BSD-3-Clause), cloned into the scratch
#               folder. BIEVR-LIO needs Ceres 2.2 (ceres::Manifold); Ubuntu 20.04 packages 1.14.
# Steps (inside the build container, Ubuntu 20.04 / ROS Noetic; uses the image's Eigen 3.3.7, glog 0.4, TBB 2020.1,
# SuiteSparse 5.7.1, yaml-cpp):
#   1. Ceres 2.2.0, STATIC with position-independent code, into <prefix>: no libceres.so is added to the system, so
#      the image's libceres 1.14 (.so.1) stays the only shared Ceres and nothing else can pick up 2.2 by accident
#   2. bievr_lio (shared, carries Ceres) and the header-only bievr_ros_common by plain CMake into <prefix>
#   3. the upstream ROS 1 node's source and header (interfaces/ros1: src/process_topics.cpp, include/bievr_lio_ros/)
#      copied to <prefix>/share/bievr_lio/ros1, with LICENSE and COMMIT
# Then build the node in the workspace (the package is SKIPPED without the prefix):
#   BIEVR_LIO_ROOT=<prefix> catkin build bievr_lio_ros1        (the default prefix needs no variable)
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../../.." && pwd)"
bievr_commit=c604b70c762ac160ea89296c74f870d0b2287bfe
ceres_tag=2.2.0; ceres_commit=85331393dc0dff09f6fb9903ab0c4bfa3e134b01
prefix=/opt/bievr_lio; src=""; build=""; jobs=2
usage() { sed -n '2,5p' "${BASH_SOURCE[0]}" >&2; exit 2; }
while [[ $# -gt 0 ]]; do
  case "$1" in
    --prefix) prefix="${2:?}"; shift 2 ;;
    --src) src="${2:?}"; shift 2 ;;
    --build) build="${2:?}"; shift 2 ;;
    --jobs) jobs="${2:?}"; shift 2 ;;
    *) usage ;;
  esac
done
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || { echo "setup_bievr_lio: --jobs must be a positive integer." >&2; exit 2; }
if [[ -z "$src" ]]; then
  git -C "$repo" submodule update --init --checkout exploration/thirdparty/BIEVR-LIO
  src="$repo/exploration/thirdparty/BIEVR-LIO"
fi
[[ -f "$src/BIEVR/CMakeLists.txt" && -f "$src/interfaces/ros1/src/process_topics.cpp" ]] || {
  echo "setup_bievr_lio: no BIEVR-LIO checkout at $src (BIEVR/CMakeLists.txt, interfaces/ros1/src/process_topics.cpp)." >&2; exit 2; }
# the checkout's commit: git's, or the file .skid_commit of a copy without its git data (the image build writes it)
have="$(cat "$src/.skid_commit" 2>/dev/null || git -C "$src" rev-parse HEAD 2>/dev/null || true)"
[[ "$have" == "$bievr_commit" ]] || {
  echo "setup_bievr_lio: $src is at ${have:-an unknown commit}, not the pinned $bievr_commit." >&2; exit 2; }
own_build=0
if [[ -z "$build" ]]; then build="$(mktemp -d)"; own_build=1; fi
cleanup() { if [[ "$own_build" == 1 ]]; then rm -rf "$build"; fi; }
trap cleanup EXIT
mkdir -p "$build" "$prefix"

if [[ ! -e "$prefix/lib/cmake/Ceres/CeresConfig.cmake" ]]; then
  rm -rf "$build/ceres"
  git clone --quiet --depth 1 --branch "$ceres_tag" https://github.com/ceres-solver/ceres-solver.git "$build/ceres"
  got="$(git -C "$build/ceres" rev-parse HEAD)"
  [[ "$got" == "$ceres_commit" ]] || { echo "setup_bievr_lio: Ceres tag $ceres_tag is $got, not the pinned $ceres_commit." >&2; exit 2; }
  nice -n 19 cmake -S "$build/ceres" -B "$build/ceres/build" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$prefix" -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF -DUSE_CUDA=OFF -DEXPORT_BUILD_DIR=OFF \
    -DCMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=ON -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON
  nice -n 19 cmake --build "$build/ceres/build" -j"$jobs"
  cmake --install "$build/ceres/build" >/dev/null
fi

# Ceres_DIR pins the prefix's Ceres 2.2 ahead of the system's 1.14 for both packages
common=(-DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$prefix" -DCMAKE_PREFIX_PATH="$prefix"
        -DCeres_DIR="$prefix/lib/cmake/Ceres" -DCMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=ON
        -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON)
nice -n 19 cmake -S "$src/BIEVR" -B "$build/bievr_lio" "${common[@]}" -DBUILD_SHARED_LIBS=ON \
  -DCMAKE_INSTALL_LIBDIR=lib
nice -n 19 cmake --build "$build/bievr_lio" -j"$jobs"
cmake --install "$build/bievr_lio" >/dev/null
nice -n 19 cmake -S "$src/interfaces/ros_common" -B "$build/bievr_ros_common" "${common[@]}" -DCMAKE_INSTALL_LIBDIR=lib
cmake --build "$build/bievr_ros_common" >/dev/null
cmake --install "$build/bievr_ros_common" >/dev/null

share="$prefix/share/bievr_lio"
rm -rf "$share/ros1"; mkdir -p "$share/ros1/src" "$share/ros1/include"
cp "$src/interfaces/ros1/src/process_topics.cpp" "$share/ros1/src/"
cp -r "$src/interfaces/ros1/include/bievr_lio_ros" "$share/ros1/include/"
cp "$src/LICENSE" "$share/LICENSE"
cp "$build/ceres/LICENSE" "$share/LICENSE.ceres" 2>/dev/null || true
echo "$bievr_commit" > "$share/COMMIT"
echo "BIEVR-LIO library ready: BIEVR_LIO_ROOT=$prefix (BIEVR-LIO $bievr_commit, Ceres $ceres_tag)"
