#!/usr/bin/env bash
# What an exploration environment is made of, as text on stdout: commits, Python packages per interpreter,
# conda packages of the tbai environment, system packages, checksums of the scene and robot model files.
# The image build writes it to /opt/skid_env/MANIFEST.txt. Run with other paths (the variables below) it describes
# any other environment the same way, so two environments can be compared with diff.
set -uo pipefail
kiss=${KISS_IMU_ROOT:-/opt/kiss}; kisspy=${SKID_KISSIMU_PYTHONPATH:-/opt/kiss_pydeps38}
tbai=${SKID_TBAI_ENV:-/opt/tbai}
cpp=${SKID_COMMERGEPP_PYTHON:-/opt/skidpp_commergepp/bin/python}; rr=${SKID_RERUN_PYTHON:-/opt/skid_rerun/python}
mesh=${SKIDPP_AEDE_ASSETS:-/opt/aede_mesh}; anymal=${SKIDPP_ANYMAL_C_GENERATED:-/opt/anymal_c_generated}
head() { git -C "$1" rev-parse HEAD 2>/dev/null || cat "$1/.skid_commit" 2>/dev/null || echo unknown; }
pylist() { env -u PYTHONPATH -u PYTHONHOME "$1" -c 'import importlib.metadata as m
print("python", __import__("sys").version.split()[0])
for n in sorted({(d.metadata["Name"] or "").lower().replace("_", "-") + "==" + d.version for d in m.distributions()}): print(n)' 2>&1; }
echo "## commits"
echo "KISS-IMU $(head "$kiss")"
echo "BIEVR-LIO $(cat "${BIEVR_LIO_ROOT:-/opt/bievr_lio}/share/bievr_lio/COMMIT" 2>/dev/null || echo "not installed")"
echo "tbai_ros $(head "$tbai/ws/src/tbai_ros")"
echo "tbai $(head "$tbai/ws/src/tbai_ros/dependencies/tbai")"
echo "## KISS-IMU python packages ($kisspy)"
ls "$kisspy" 2>/dev/null | sed -nE 's/^(.+)-([^-]+)\.dist-info$/\1==\2/p' | tr 'A-Z_' 'a-z-' | LC_ALL=C sort
echo "## Commerge++ interpreter"; pylist "$cpp"
echo "## Rerun interpreter"; pylist "$rr"   # the wrapper: its packages are a folder on PYTHONPATH
echo "## tbai conda packages"
ls "$tbai/mamba/envs/tbai/conda-meta" 2>/dev/null | sed -n 's/\.json$//p' | LC_ALL=C sort
echo "## scene and robot model files, sha256"
(cd "$mesh" 2>/dev/null && sha256sum campus/model.sdf campus/meshes/campus.dae 2>&1)
(cd "$anymal" 2>/dev/null && sha256sum anymal_c.urdf PROVENANCE.json 2>&1)
echo "## tools"
cmake --version 2>/dev/null | sed -n 1p; gazebo --version 2>/dev/null | sed -n 1p; python3 --version
echo "## system packages"
dpkg-query -W -f '${Package}=${Version}\n' | LC_ALL=C sort
