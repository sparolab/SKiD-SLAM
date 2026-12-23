#!/usr/bin/env bash
# The environment of the tbai locomotion controller of the simulated ANYmal C (blind NMPC + whole-body control,
# github.com/tbai-lab/tbai_ros), built outside the catkin workspace, as in the source stack (ros1/tools/setup/setup_tbai.sh).
# tbai builds in a conda toolchain (gcc 13, pinocchio, OCS2); the system's ROS Noetic is not touched. Only two
# processes come from this environment, its controller node and its MPC node; they talk to our ROS master. Its
# message package tbai_ros_msgs is linked into the catkin workspace by setup.sh (SKIDPP_TBAI_ENV).
#   SKIDPP_TBAI_ENV   where the environment goes (default /opt/tbai)
#   SKIDPP_TBAI_JOBS  build jobs (default 4)
# Pinned: micromamba 2.10.0 (checksum), every conda package (tbai_env.lock next to this script, copied from the source stack:
# tbai_ros/.conda/all-gpu-free.yaml as resolved on 2026-12-14, with empy 3.3.4: empy 4 breaks ROS message
# generation), tbai_ros release_v3.1.0 (95896b5), tbai e97306e (the commit tbai_ros's justfile pins).
# Patches: every exploration/patches/tbai/*.patch is applied to tbai_ros/dependencies/tbai (none so far).
# Needs curl, bzip2, git, about 9 GB and 40-60 minutes with 4 jobs.
set -euo pipefail

scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"  # exploration/scripts/
lock="${scripts}/tbai_env.lock"
patches="${scripts}/../patches/tbai"
dir="${SKIDPP_TBAI_ENV:-/opt/tbai}"
jobs="${SKIDPP_TBAI_JOBS:-4}"
micromamba_version="2.10.0"
micromamba_build="0"
micromamba_sha256="9a97976244929bbae28fb1fae504e74a3e7e6d1932870e3a03321f01b7fbd07b"
tbai_ros_commit="95896b5a257c178083ea7a5c1b118d2f7ae6f7bb"
tbai_commit="e97306e29a54e91a0fa7e6bb965ffd8264d79a03"

mkdir -p "${dir}/bin" "${dir}/home"
if [[ ! -x "${dir}/bin/micromamba" ]]; then
  archive="$(mktemp --suffix=.tar.bz2)"
  # The exact conda-forge build: micro.mamba.pm/api/micromamba/linux-64/<version> serves the newest build of a
  # version, so its checksum changes when conda-forge rebuilds it (2.10.0 build 1 appeared on 2026-12-21).
  curl -fsSL "https://conda.anaconda.org/conda-forge/linux-64/micromamba-${micromamba_version}-${micromamba_build}.tar.bz2" -o "${archive}"
  printf '%s  %s\n' "${micromamba_sha256}" "${archive}" | sha256sum --check --status ||
    { echo "setup_tbai.sh: micromamba ${micromamba_version}-${micromamba_build}: checksum is not ${micromamba_sha256}" >&2; exit 1; }
  tar -xjf "${archive}" -C "${dir}" bin/micromamba
  rm -f "${archive}"
fi

# Everything below runs without the caller's ROS environment: the conda prefix has its own ROS.
run() {
  env -i HOME="${dir}/home" PATH=/usr/bin:/bin MAMBA_ROOT_PREFIX="${dir}/mamba" LANG=C.UTF-8 \
    SKIDPP_TBAI_JOBS="${jobs}" bash -eo pipefail -c "$1"   # no -u: conda's activation scripts read unset variables
}

if [[ ! -f "${dir}/.environment_done" ]]; then
  rm -rf "${dir}/mamba/envs/tbai"
  run "nice -n 15 '${dir}/bin/micromamba' create -y -n tbai --file '${lock}'"
  run "eval \"\$('${dir}/bin/micromamba' shell hook -s bash)\"; micromamba activate tbai; \
       pip install --no-deps docstring_parser==0.18.0 ruamel.yaml==0.18.17 ruamel.yaml.clib==0.2.15 shapely==2.2.0 simple-parsing==0.1.9"
  run "'${dir}/bin/micromamba' clean -a -y >/dev/null"
  touch "${dir}/.environment_done"
fi

src="${dir}/ws/src/tbai_ros"
if [[ ! -d "${src}/.git" ]]; then
  mkdir -p "${dir}/ws/src"
  git clone --branch release_v3.1.0 --depth 1 https://github.com/tbai-lab/tbai_ros.git "${src}"
  [[ "$(git -C "${src}" rev-parse HEAD)" == "${tbai_ros_commit}" ]] || { echo "tbai_ros: release_v3.1.0 is not ${tbai_ros_commit}" >&2; exit 1; }
  # of its submodules the blind MPC needs two: grid_map, and elevation_mapping_cupy for its plane_segmentation packages
  # (build dependencies of tbai_ros_ocs2 and tbai_ros_mpc)
  git -C "${src}" submodule update --init --depth 1 dependencies/grid_map dependencies/elevation_mapping_cupy
fi
if [[ ! -d "${src}/dependencies/tbai/.git" ]]; then
  git clone https://github.com/tbai-lab/tbai.git --single-branch --branch=main "${src}/dependencies/tbai"
  git -C "${src}/dependencies/tbai" checkout -q "${tbai_commit}"
  if compgen -G "${patches}/*.patch" >/dev/null; then
    for p in "${patches}"/*.patch; do git -C "${src}/dependencies/tbai" apply --whitespace=nowarn "$p" && echo "tbai: $(basename "$p") applied"; done
  fi
fi

cat > "${dir}/activate.sh" <<ACTIVATE
# source me (in a shell without another ROS environment): the tbai environment and its workspace
export MAMBA_ROOT_PREFIX="${dir}/mamba"
eval "\$("${dir}/bin/micromamba" shell hook -s bash)"
micromamba activate tbai
[ -f "${dir}/ws/devel/setup.bash" ] && source "${dir}/ws/devel/setup.bash"
export ROS_LOG_DIR="\${ROS_LOG_DIR:-${dir}/home/roslog}"
ACTIVATE

if [[ ! -x "${dir}/ws/devel/lib/tbai_ros_mpc/simple_blind" || ! -x "${dir}/ws/devel/lib/tbai_ros_mpc/quadruped_mpc_node" ]]; then
  run "source '${dir}/activate.sh'; cd '${src}'; \
       nice -n 15 cmake -B'${dir}/build_tbai' -Sdependencies/tbai -DBUILD_SHARED_LIBS=ON -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=\$CONDA_PREFIX; \
       nice -n 15 cmake --build '${dir}/build_tbai' --parallel \${SKIDPP_TBAI_JOBS}; \
       nice -n 15 cmake --build '${dir}/build_tbai' --target install >/dev/null"
  run "source '${dir}/activate.sh'; cd '${dir}/ws'; [ -d .catkin_tools ] || catkin init >/dev/null; \
       catkin config --cmake-args -Wno-dev -DCMAKE_BUILD_TYPE=Release >/dev/null; \
       nice -n 15 catkin build --no-status --no-notify -j\${SKIDPP_TBAI_JOBS} -p2 tbai_ros_mpc"
  rm -rf "${dir}/build_tbai"
fi
for node in simple_blind quadruped_mpc_node; do
  [[ -x "${dir}/ws/devel/lib/tbai_ros_mpc/${node}" ]] || { echo "tbai: ${node} was not built" >&2; exit 1; }
done
run "source '${dir}/activate.sh'; ! ldd '${dir}/ws/devel/lib/tbai_ros_mpc/simple_blind' | grep 'not found'"
echo "tbai environment ready: ${dir}"
