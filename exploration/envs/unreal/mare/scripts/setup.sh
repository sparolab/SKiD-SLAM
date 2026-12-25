#!/usr/bin/env bash
# One-time setup: MARE submodules (Git LFS), the Unreal Engine 5.7 image and MARE's plugins, the GNC images.
# Needs Docker with the NVIDIA runtime, Git LFS, and access to Epic's ghcr.io images (see README).
set -euo pipefail
source "$(dirname "$0")/env.sh"
git lfs version >/dev/null 2>&1 || { echo "Git LFS is required (git lfs version failed)" >&2; exit 1; }
# Submodules: the shared ones (SKiD-SLAM: SOLiD, KISS-Matcher, small_gicp; CUTE-Planner, private: needs access to
# sparolab/CUTE-Planner) and this environment's. SOLiD's FAST-LIO is fetched by ../../../sharp/fleet/build_fastlio.sh.
git -C "$ROOT" submodule update --init --checkout thirdparty/SOLiD thirdparty/KISS-Matcher thirdparty/small_gicp \
  exploration/thirdparty/CUTE-Planner exploration/envs/unreal/mare/thirdparty
BUILD=0 bash "$ROOT/exploration/thirdparty/CUTE-Planner/ros2/setup.sh"   # CUTE-Planner: its submodules and patches (built below in cute_ws)
for r in MARE-Lunar-Simulator GNC-Moon-Simulator Unreal-Moon-Terrain-Generation; do git -C "$TP/$r" lfs pull; done

# MARE's build runs git inside its container, which mounts only thirdparty/: MARE-Lunar-Simulator's git
# directory has to live inside it, not under the root .git/modules (where git submodule puts it).
if [ -f "$MARE/.git" ]; then
  gd="$(cd "$MARE" && cd "$(sed 's/^gitdir: //' .git)" && pwd)"
  rm "$MARE/.git" && mv "$gd" "$MARE/.git"
  git config --file "$MARE/.git/config" --unset core.worktree || true
  # Nested submodules (URLab) keep their git directories under it.
  find "$MARE" -mindepth 2 -name .git -type f | while read -r f; do
    sm="$(dirname "${f#$MARE/}")"
    [ -d "$MARE/.git/modules/$sm" ] || continue
    echo "gitdir: $(realpath --relative-to="$(dirname "$f")" "$MARE/.git/modules/$sm")" > "$f"
    git config --file "$MARE/.git/modules/$sm/config" core.worktree "$(realpath --relative-to="$MARE/.git/modules/$sm" "$(dirname "$f")")"
  done
fi

# Unreal: the image (on Epic's ghcr.io base) and the plugins. MuJoCo is on because the project's MuJoCo bridge
# plugin does not build without Unreal Robotics Lab (URLab), which MUJOCO=1 fetches and builds.
"$MARE_SH" build
# The first start compiles shaders (about 20 min on 20 cores); the smoke test does that once and checks every level.
[ "${SMOKE:-1}" = 1 ] && "$MARE_SH" smoke 2>&1 | tee "$ENV_DIR/runs/smoke.log" | grep --line-buffered MARE_SMOKE

# GNC-Moon-Simulator (ROS 2 Jazzy, rmw_zenoh): base image, then the services used here.
( cd "$GNC" && docker build -q -t gnc_moon_simulator/base:1.0 -f docker/base.Dockerfile docker >/dev/null \
  && docker compose build $GNC_SERVICES )
# SKiD-SLAM#: ROS 2 Jazzy container on rmw_zenoh; skid_ws = SKiD-SLAM + SOLiD's FAST-LIO SLAM, cute_ws = CUTE-Planner. FAST-LIO keeps
# 9.81 m/s^2: GNC's IMU (component_imu) adds that gravity, not the Moon's.
docker ps -a --format '{{.Names}}' | grep -qx "$JAZZY_CT" ||
  docker run -d --init --name "$JAZZY_CT" --network host --ipc host -v "$ROOT":/ws "$JAZZY_IMAGE" sleep infinity
[ -n "${APT_MIRROR:-}" ] && docker exec "$JAZZY_CT" sed -i "s#http://\(archive\|security\).ubuntu.com#http://$APT_MIRROR#" /etc/apt/sources.list.d/ubuntu.sources
docker exec "$JAZZY_CT" bash -lc '
set -e; apt-get update -qq
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq python3-colcon-common-extensions python3-numpy git cmake build-essential \
  libgoogle-glog-dev libgflags-dev libeigen3-dev libpcl-dev libflann-dev liblz4-dev libtbb-dev \
  libprotobuf-dev protobuf-compiler libzmq3-dev libopencv-dev ros-jazzy-cv-bridge ros-jazzy-interactive-markers \
  ros-jazzy-rmw-zenoh-cpp ros-jazzy-pcl-ros ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-eigen ros-jazzy-gtsam \
  ros-jazzy-grid-map ros-jazzy-behaviortree-cpp >/dev/null
source /opt/ros/jazzy/setup.bash
mkdir -p /ws/exploration/envs/unreal/mare/skid_ws && cd /ws/exploration/envs/unreal/mare/skid_ws && /ws/exploration/sharp/fleet/build_fastlio.sh
# cute_ws: CUTE-Planner (thirdparty/CUTE-Planner, ROS 2 tree ros2/) for scripts/explore.sh.
mkdir -p /ws/exploration/envs/unreal/mare/cute_ws && ln -sfn ../../../../thirdparty/CUTE-Planner/ros2 /ws/exploration/envs/unreal/mare/cute_ws/src
cd /ws/exploration/envs/unreal/mare/cute_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release'
[ "${H1:-1}" = 1 ] && "$ENV_DIR/scripts/setup_h1.sh"   # the H1 humanoid (H1=0 skips it)
echo "Setup done: scripts/run.sh"
