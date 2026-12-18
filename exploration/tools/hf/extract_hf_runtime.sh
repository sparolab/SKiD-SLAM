#!/bin/bash
# Copy the GTSAM 4.3 runtime that Holistic Fusion loads out of a running kissimu-hf:noetic container (host side, read-only:
# `docker cp ... -` only, nothing is executed in or changed on the container).
# usage: extract_hf_runtime.sh OUTDIR [CONTAINER] [SSH_HOST]   (default: kissimu-hf on baro-ts, IDEA Manager's container)
#   -> OUTDIR/lib/{libgtsam.so.4.3.0, libmetis-gtsam.so, libcephes-gtsam.so.1.0.0 + soname links}, OUTDIR/SHA256SUMS;
#      mounted read-only as /hf_rt in the sim container (SKID_HF_LIB=/hf_rt/lib).
# These three are everything the HF node resolves from /usr/local/lib in kissimu-hf (ldd); all its other libraries are
# the same system/ROS paths as in sspp-explore. GTSAM 4.3 keeps the soname libgtsam.so.4 of the sim image's GTSAM 4.0
# (borglab PPA), so it must never be installed into the sim image; scripts/hf_node.sh puts OUTDIR/lib first on
# LD_LIBRARY_PATH for the HF process only (the HF binaries use RUNPATH, which LD_LIBRARY_PATH precedes).
set -eu
OUT=$1; C=${2:-kissimu-hf}; HOST=${3:-baro-ts}
mkdir -p "$OUT/lib"
for f in libgtsam.so libgtsam.so.4 libgtsam.so.4.3.0 libmetis-gtsam.so libcephes-gtsam.so libcephes-gtsam.so.1 \
         libcephes-gtsam.so.1.0.0; do
  ssh "$HOST" "docker cp $C:/usr/local/lib/$f -" | tar -x -C "$OUT/lib"
done
(cd "$OUT/lib" && sha256sum libgtsam.so.4.3.0 libmetis-gtsam.so libcephes-gtsam.so.1.0.0) > "$OUT/SHA256SUMS"
ssh "$HOST" "docker exec $C sha256sum /usr/local/lib/libgtsam.so.4.3.0 /usr/local/lib/libmetis-gtsam.so /usr/local/lib/libcephes-gtsam.so.1.0.0" |
  awk '{sub(".*/", "", $2); print $1 "  " $2}' | diff - "$OUT/SHA256SUMS" && echo "checksums match $HOST:$C"
ls -la "$OUT/lib"
