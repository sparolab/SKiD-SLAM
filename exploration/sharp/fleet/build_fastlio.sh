#!/usr/bin/env bash
# scripts/build_fastlio.sh (SKiD-SLAM with SOLiD's FAST-LIO) for another gravity than FAST-LIO's hard-coded 9.81 m/s^2.
# Run from the colcon workspace root:  GRAVITY=3.72 build_fastlio.sh [cmake args]   (3.72 Mars; unset: 9.81)
# fast_lio_gravity.patch turns the constant into the compile definition FASTLIO_GRAVITY_E4.
# fast_lio_imu_queue.patch: IMU queue 2000 instead of 10 (40 ms at 250 Hz: a scan that took longer lost samples).
# fast_lio_init_time.patch: gravity and gyro bias from the first 2 s of IMU samples (parameter mapping.imu_init_time) instead
# of 10 samples: a humanoid that sways while it stands gave a wrong bias of up to 30 deg/s. The robot must not turn or walk then.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; ROOT="$(cd "$HERE/../../.." && pwd)"
SOLID="$ROOT/thirdparty/SOLiD"; LIO="$SOLID/thirdparty/FAST_LIO_ROS2"
# The containers run git as root on the host user's checkout.
export GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=safe.directory GIT_CONFIG_VALUE_0='*'
[ -n "$(ls -A "$LIO" 2>/dev/null)" ] ||
  git -C "$SOLID" submodule update --init --recursive thirdparty/FAST_LIO_ROS2 thirdparty/livox_ros_driver2
git -C "$LIO" checkout -- include/common_lib.h include/use-ikfom.hpp src/laserMapping.cpp src/IMU_Processing.hpp
git -C "$LIO" apply "$HERE/fast_lio_gravity.patch" "$HERE/fast_lio_imu_queue.patch" "$HERE/fast_lio_init_time.patch"
FLAGS="-O3 -DNDEBUG"   # CMAKE_CXX_FLAGS_RELEASE carries the definition: FAST-LIO's CMakeLists overwrites CMAKE_CXX_FLAGS
[ -z "${GRAVITY:-}" ] || FLAGS+=" -DFASTLIO_GRAVITY_E4=$(python3 -c "print(round(float('$GRAVITY') * 10000))")"
exec "$ROOT/scripts/build_fastlio.sh" "-DCMAKE_CXX_FLAGS_RELEASE=$FLAGS" "$@"
