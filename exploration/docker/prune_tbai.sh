#!/usr/bin/env bash
# Remove from a built tbai environment what its two processes (simple_blind, quadruped_mpc_node) do not use at run
# time. NOT run by default: the image build runs it only with --build-arg TBAI_PRUNE=1, and it has not been tried
# in a build yet. Expected: about 1.7 GB less (5.3 GB -> 3.6 GB).
#   prune_tbai.sh /opt/tbai
# Basis (reference container, 2026-12-22): a running simple_blind maps 107 files of the environment, 259 MB:
# the ROS C++ libraries, pinocchio, hpp-fcl, OCS2, hpipm/blasfeo, boost, OpenCV core/imgproc/imgcodecs, libpython.
# No Qt, VTK, LLVM/clang, OpenVINO, PCL, Gazebo or OGRE library. It also compiles code at its first start
# (OCS2's CppAD code generation: C files -> shared libraries in /tmp/ocs2, with $CC of the environment), so the
# compilers, binutils and the sysroot stay; the generated C needs only the C library's headers (in the sysroot),
# not the environment's include/ folder.
# After removing, the two binaries must still resolve every library and the compiler must still link a shared
# library; else the script fails and names what is missing.
set -euo pipefail
dir=${1:?usage: prune_tbai.sh <tbai environment>}
env="$dir/mamba/envs/tbai"
[ -x "$dir/ws/devel/lib/tbai_ros_mpc/simple_blind" ] || { echo "prune_tbai.sh: no built tbai environment in $dir" >&2; exit 2; }
before=$(du -sm "$dir" | cut -f1)
cd "$env"
rm -rf include \
  lib/libQt5* lib/qt5 plugins qml translations mkspecs share/qt lib/python3.11/site-packages/PyQt5* \
  lib/libvtk* lib/vtk-9.2 lib/python3.11/site-packages/vtk* \
  lib/libLLVM* lib/libclang* lib/clang \
  lib/openvino-* lib/libopenvino* lib/libonnxruntime* lib/libtorch* \
  lib/sbcl lib/ruby share/rubygems lib/aarch64 \
  share/OGRE share/locale share/man man share/gtk-doc share/info share/icons \
  bin/doxygen bin/doxyapp bin/qmake
find lib -maxdepth 1 -name '*.a' -delete
find lib/python3.11 -name __pycache__ -prune -exec rm -rf {} +
fail=0
for b in simple_blind quadruped_mpc_node; do
  missing=$(bash -c 'source "$0/activate.sh" && ldd "$0/ws/devel/lib/tbai_ros_mpc/$1"' "$dir" "$b" | grep 'not found' || true)
  [ -z "$missing" ] || { echo "prune_tbai.sh: $b no longer resolves:"; echo "$missing"; fail=1; }
done
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
printf '#include <math.h>\n#include <stdlib.h>\n#include <string.h>\ndouble f(double x) { return sin(x); }\n' > "$tmp/t.c"
bash -c 'source "$0/activate.sh" && "$CC" -O1 -fPIC -shared "$1/t.c" -o "$1/t.so" -lm' "$dir" "$tmp" \
  || { echo "prune_tbai.sh: the environment's C compiler no longer links a shared library (needed at the controller's first start)"; fail=1; }
echo "prune_tbai.sh: $dir ${before} MB -> $(du -sm "$dir" | cut -f1) MB"
exit "$fail"
