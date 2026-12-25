#!/usr/bin/env bash
# One-time setup: submodules, MarsLab patches + scenes (SCENES), Isaac Sim and ROS 2 Jazzy
# containers, and CUTE-Planner (../../../thirdparty/CUTE-Planner)
set -euo pipefail
source "$(dirname "$0")/env.sh"; cd "$WS"
# Submodules: the shared ones (SKiD-SLAM: SOLiD, KISS-Matcher, small_gicp; CUTE-Planner, private: needs access to
# sparolab/CUTE-Planner) and this environment's (MarsLab, GSAT).
# SOLiD's FAST-LIO is fetched by ../../common/build_fastlio.sh.
git -C "$ROOT" submodule update --init --checkout thirdparty/SOLiD thirdparty/KISS-Matcher thirdparty/small_gicp \
  exploration/thirdparty/CUTE-Planner exploration/thirdparty/GSAT_Traversability \
  exploration/envs/isaac_sim/marslab/thirdparty/MarsLab
BUILD=0 bash "$ROOT/exploration/thirdparty/CUTE-Planner/ros2/setup.sh"   # CUTE-Planner: its submodules and patches (built below in cute_ws)
mkdir -p runs cute_ws gsat_ws skid_ws/src
ln -sfn ../../../../thirdparty/CUTE-Planner/ros2 cute_ws/src
# The GSAT data collector in its own workspace.
ln -sfn ../../../../thirdparty/GSAT_Traversability gsat_ws/src
# skid_ws: SKiD-SLAM (map fusion, the repository root) and, from ../../../thirdparty/SOLiD, SOLiD's FAST-LIO SLAM (odometry:=fastlio),
# built by ../../common/build_fastlio.sh with Mars gravity (GRAVITY=3.72, below).

# MarsLab: LiDAR 1.0 m min range, 90 deg vertical FOV (the stock 45 deg leaves 5 m around the rover unseen) and
# 360 deg horizontal FOV (the stock 220 deg leaves the rear blind). IMU at 60 Hz (the physics rate; the stock
# 30 Hz is too sparse for FAST-LIO). Both patch the stock perseverance.yaml, so it is reset first.
# multi_rover: extra_rovers in the config spawns more rovers into the same world (/rover2/..., ...).
# topcam: MARSLAB_TOPCAM="cx,cy,z,hfov_deg,width,height" adds a world-fixed overhead camera (/topcam/image_raw) for videos.
# The patches overlap (multi_rover and topcam both change main.py), so a reverse check per patch cannot tell
# whether the set is applied: every file they touch is reset (new files removed) and all are applied again.
ML_PATCHES="perseverance_lidar perseverance_imu60 multi_rover topcam"
for P in $ML_PATCHES; do git -C thirdparty/MarsLab apply --numstat ../../config/marslab/$P.patch 2>/dev/null \
  || git -C thirdparty/MarsLab apply --numstat -R ../../config/marslab/$P.patch; done | cut -f3 | sort -u | while read -r f; do
  if git -C thirdparty/MarsLab ls-files --error-unmatch "$f" >/dev/null 2>&1; then git -C thirdparty/MarsLab checkout -- "$f"
  else rm -f "thirdparty/MarsLab/$f"; fi
done
for P in $ML_PATCHES; do git -C thirdparty/MarsLab apply ../../config/marslab/$P.patch; done
sed -e 's/headless: false/headless: true/' thirdparty/MarsLab/configs/config.yaml > thirdparty/MarsLab/configs/config_headless.yaml
# Scenes from the MarsLab README's scene folder; SCENES picks which to download (Grand Canyon 1 GB, Mars Base
# 1.9 GB on request). Settings per scene live in config/scenes/<scene>/ (README, Scenes).
declare -A SCENE_ID=([jezero_plain]=1T9kq7QLv0lZEskkLRqq-l-FMAhIW66aV [main_crater]=1xQfSNdATxxLKDnyyQgm2n2u7dTERSIoK
                     [grand_canyon]=16t84yvJ6PDeLnEove06I8X6cAjdMLyqP [mars_base]=1aNW-Ebpd9bsauHRJmXqsqQuZbCWqv5Om)
for S in ${SCENES:-jezero_plain main_crater}; do
  F=thirdparty/MarsLab/assets/scene/$S/$S.usdz
  [ -f "$F" ] || { mkdir -p "$(dirname "$F")"; curl -L -o "$F" "https://drive.usercontent.google.com/download?id=${SCENE_ID[$S]}&export=download&confirm=t"; }
done
# H1's walking policy (config/robots/h1.yaml): NVIDIA's pretrained Isaac Lab checkpoint, not kept in this repository.
H1_URL=https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/IsaacLab/PretrainedCheckpoints/rsl_rl/Isaac-Velocity-Rough-H1-v0/checkpoint.pt
H1_SHA=15710657f43b714ddfe249d1a56db1d27682fb7801101f88dbe5a6bf17898a88
H1_FILE=policies/h1_rough.pt
if ! echo "$H1_SHA  $H1_FILE" | sha256sum -c --status 2>/dev/null; then
  mkdir -p policies
  curl -fL -o "$H1_FILE.part" "$H1_URL" || { echo "Could not download the H1 policy from $H1_URL: robot h1 will not run; put the file at $PWD/$H1_FILE and run setup.sh again" >&2; exit 1; }
  echo "$H1_SHA  $H1_FILE.part" | sha256sum -c --status || { rm -f "$H1_FILE.part"; echo "The H1 policy at $H1_URL is not the tested file (sha256 $H1_SHA)" >&2; exit 1; }
  mv "$H1_FILE.part" "$H1_FILE"
fi

# ISAAC_GPUS='"device=0"' gives the container one GPU (default all).
docker ps -a --format '{{.Names}}' | grep -qx "$ISAAC_CT" || docker run -d --init --name "$ISAAC_CT" --gpus "${ISAAC_GPUS:-all}" --network host --ipc host --user 0:0 \
  --entrypoint bash -e ACCEPT_EULA="${ACCEPT_EULA:?set ACCEPT_EULA=Y after reading the Isaac Sim licence}" -e PRIVACY_CONSENT=Y \
  -v "$ROOT":/ws "$ISAAC_IMAGE" -lc 'sleep infinity'
docker ps -a --format '{{.Names}}' | grep -qx "$JAZZY_CT" || docker run -d --init --name "$JAZZY_CT" --network host --ipc host -v "$ROOT":/ws "$JAZZY_IMAGE" sleep infinity
# APT_MIRROR=kr.archive.ubuntu.com etc. when archive.ubuntu.com is not reachable.
[ -n "${APT_MIRROR:-}" ] && docker exec "$JAZZY_CT" sed -i "s#http://\(archive\|security\).ubuntu.com#http://$APT_MIRROR#" /etc/apt/sources.list.d/ubuntu.sources
docker exec "$JAZZY_CT" bash -lc '
set -e; apt-get update -qq
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq python3-colcon-common-extensions python3-venv python3-numpy python3-matplotlib \
  libgoogle-glog-dev libgflags-dev libprotobuf-dev protobuf-compiler libzmq3-dev libeigen3-dev \
  ros-jazzy-pcl-ros ros-jazzy-grid-map ros-jazzy-behaviortree-cpp ros-jazzy-interactive-markers \
  ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-eigen ros-jazzy-cv-bridge \
  ros-jazzy-gtsam libflann-dev liblz4-dev libtbb-dev libpcl-dev git cmake build-essential >/dev/null
source /opt/ros/jazzy/setup.bash
cd /ws/exploration/envs/isaac_sim/marslab/cute_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
cd /ws/exploration/envs/isaac_sim/marslab/gsat_ws && colcon build --packages-select gsat_ros --cmake-args -DCMAKE_BUILD_TYPE=Release
cd /ws/exploration/envs/isaac_sim/marslab/skid_ws && GRAVITY=3.72 /ws/exploration/envs/common/build_fastlio.sh'
# GSAT=1: PyTorch (CPU) venv for nodes/gsat_travel.py (CUTE travel:=gsat); sees the ROS 2 Python packages.
[ "${GSAT:-0}" = 1 ] && docker exec "$JAZZY_CT" bash -c 'python3 -m venv --system-site-packages /ws/exploration/envs/isaac_sim/marslab/gsat_venv &&
  /ws/exploration/envs/isaac_sim/marslab/gsat_venv/bin/pip install -q --index-url https://download.pytorch.org/whl/cpu torch==2.4.1 &&
  /ws/exploration/envs/isaac_sim/marslab/gsat_venv/bin/pip install -q tqdm'
# MarsLab run configs per scene: configs/config_headless_<scene>[_fleet<n>].yaml
docker exec "$JAZZY_CT" python3 /ws/exploration/envs/isaac_sim/marslab/scripts/make_marslab_configs.py
echo "Setup done: scripts/run.sh"
