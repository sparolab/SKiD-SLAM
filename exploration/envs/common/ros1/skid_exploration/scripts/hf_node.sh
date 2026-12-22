#!/bin/bash
# Holistic Fusion's anymal_estimator_graph_node inside the sim container (SKID_R2_LIO_BACKEND=fastlio_hf).
# HF needs GTSAM 4.3, which exists only in the kissimu-hf:noetic image (GTSAM 4.3 built with gcc 10 + Eigen 3.4 under
# /usr/local; the sim image keeps GTSAM 4.0 from the borglab PPA). The sim image is not changed: run_scene's container
# mounts read-only (a) IDEA Manager's built HF workspace at SKID_HF_WS (default /hf_ws, devel layout linked to /hf_src)
# and (b) the HF runtime libraries copied (docker cp) out of a kissimu-hf:noetic container at SKID_HF_LIB (default /hf_rt/lib, see
# exploration/tools/hf/extract_hf_runtime.sh). Only this process sees them (LD_LIBRARY_PATH is set here, not in the container).
# roslaunch's arguments (__name, __log, remaps) are passed through.
HF_WS=${SKID_HF_WS:-/hf_ws}
HF_LIB=${SKID_HF_LIB:-/hf_rt/lib}
BIN=$HF_WS/devel/lib/anymal_estimator_graph/anymal_estimator_graph_node
[ -x "$BIN" ] || { echo "hf_node.sh: no HF build at $BIN" >&2; exit 2; }
[ -d "$HF_LIB" ] || { echo "hf_node.sh: no HF runtime libraries at $HF_LIB" >&2; exit 2; }
export LD_LIBRARY_PATH=$HF_LIB:$HF_WS/devel/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
# Line-buffered, so the last lines before an abort reach the log.
exec stdbuf -oL -eL "$BIN" "$@"
