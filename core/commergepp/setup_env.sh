#!/usr/bin/env bash
# The Python environment of the per-robot Commerge++ workers (commergepp_worker.py), as the exploration framework's
# ros1/tools/setup/setup_commergepp.sh: Python 3.11 by uv, everything pinned in requirements.txt (the same
# file as the exploration framework's commergepp_requirements.txt). ROS's Python is not touched. InLiER builds its C++ core from
# source: a C++17 compiler, CMake >= 3.15 and Eigen 3 must be there.
#   SKIDPP_COMMERGEPP_ENV   where the environment goes (default /opt/skidpp_commergepp)
#   SKIDPP_COMMERGEPP_JOBS  jobs for InLiER's C++ core (default 4)
set -euo pipefail

requirements="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/requirements.txt"
uv_version="0.8.22"
uv_sha256="741ff1f5742c5a4a25d2f829e8395355e43f7a5ae2ebc6368e9ae2df0efb69cf"
environment_dir="${SKIDPP_COMMERGEPP_ENV:-/opt/skidpp_commergepp}"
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
"${tool_dir}/uv" python install 3.11.13
"${tool_dir}/uv" venv --python 3.11.13 --allow-existing "${environment_dir}"
# ROS's Python 3.8 packages are not for this interpreter; the C++ core of InLiER with at most 4 jobs.
env -u PYTHONPATH -u PYTHONHOME MAKEFLAGS="-j${SKIDPP_COMMERGEPP_JOBS:-4}" CMAKE_BUILD_PARALLEL_LEVEL="${SKIDPP_COMMERGEPP_JOBS:-4}" \
  "${tool_dir}/uv" pip install --python "${environment_dir}/bin/python" -r "${requirements}"
rm -rf "${environment_dir}/.cache"
env -u PYTHONPATH -u PYTHONHOME PYTHONDONTWRITEBYTECODE=1 "${environment_dir}/bin/python" -c \
  'import commergepp.inlier, inlier, small_gicp, gtsam, highspy; print("Commerge++ environment ready:", commergepp.__file__)'
