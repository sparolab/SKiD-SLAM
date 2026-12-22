#!/usr/bin/env bash
# The Python environment of the Rerun logger (SKID_RERUN=true, exploration/envs/common/ros1/skid_rerun):
# rerun-sdk needs Python >= 3.10, Noetic's system Python is 3.8 and is not touched. A uv-managed CPython 3.12 with skid_rerun/requirements.txt (everything pinned). The logger imports
# rospy and the message packages (pure Python) from the sourced workspace's PYTHONPATH.
#   SKID_RERUN_ENV   where the environment goes (default /opt/skid_rerun)
# Give the runs <env>/python as SKID_RERUN_PYTHON: a wrapper that puts the environment's packages before ROS's
# Python 3.8 paths.
set -euo pipefail

scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"  # exploration/scripts/
requirements="${SKID_RERUN_REQUIREMENTS:-${scripts}/../envs/common/ros1/skid_rerun/requirements.txt}"
uv_version="0.8.22"
uv_sha256="741ff1f5742c5a4a25d2f829e8395355e43f7a5ae2ebc6368e9ae2df0efb69cf"
python_version="3.12"
environment_dir="${SKID_RERUN_ENV:-/opt/skid_rerun}"
tool_dir="${environment_dir}/.uv-${uv_version}"
python_install_dir="${environment_dir}/.python"
archive="$(mktemp --suffix=.tar.gz)"
extract_dir="$(mktemp -d)"
trap 'rm -f "${archive}"; rm -rf "${extract_dir}"' EXIT

mkdir -p "${tool_dir}" "${python_install_dir}"
if [[ ! -x "${tool_dir}/uv" ]]; then
  curl -fsSL \
    "https://github.com/astral-sh/uv/releases/download/${uv_version}/uv-x86_64-unknown-linux-gnu.tar.gz" \
    -o "${archive}"
  printf '%s  %s\n' "${uv_sha256}" "${archive}" | sha256sum --check --status
  tar -xzf "${archive}" -C "${extract_dir}"
  install -m 0755 "${extract_dir}/uv-x86_64-unknown-linux-gnu/uv" "${tool_dir}/uv"
fi

export UV_PYTHON_INSTALL_DIR="${python_install_dir}" UV_CACHE_DIR="${environment_dir}/.cache" UV_NO_CONFIG=1
"${tool_dir}/uv" python install "${python_version}"
"${tool_dir}/uv" venv --python "${python_version}" --allow-existing "${environment_dir}"
env -u PYTHONPATH -u PYTHONHOME "${tool_dir}/uv" pip install --python "${environment_dir}/bin/python" -r "${requirements}"
rm -rf "${environment_dir}/.cache"
site="$("${environment_dir}/bin/python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
cat > "${environment_dir}/python" <<WRAPPER
#!/bin/bash
# Rerun logger interpreter: this environment's packages first, then the caller's PYTHONPATH (ROS Noetic, workspace).
export PYTHONPATH=${site}\${PYTHONPATH:+:\${PYTHONPATH}}
exec "${environment_dir}/bin/python" "\$@"
WRAPPER
chmod +x "${environment_dir}/python"
env -u PYTHONPATH -u PYTHONHOME PYTHONDONTWRITEBYTECODE=1 "${environment_dir}/python" -c \
  'import rerun, trimesh, collada, numpy, yaml, rospkg, netifaces; print("Rerun environment ready: rerun-sdk", rerun.__version__)'
