#!/bin/bash
# run_case.sh PAY_DIR OUT_DIR both|b_merge_off [TIMEOUT_S=60]
# Manual node-level check of SKID_MEET_MATE_REGISTER (no simulator): roundtrip.launch + meet_register_feeder.py.
# Needs a built workspace (skid_coop, skid_slam with the merge node, skid_hardware, skid_msgs), sourced by SKID_WS
# (default /skidpp_ws), the Commerge++ environment (SKID_COMMERGEPP_PYTHON) and PAY_DIR/robot1.pay, robot2.pay:
#   g++ -O2 -std=c++17 -I core/include -I thirdparty/InLiER/cpp/inlier_core/include -I thirdparty/SOLiD/cpp/include \
#       -I /usr/include/eigen3 kf2payload.cpp core/src/replay/kfdump.cpp -lz -o kf2payload
#   ./kf2payload <run>/keyframes/robot1.kfdump PAY_DIR/robot1.pay T0 T1     (likewise robot2; T0 T1: a span of the
#   run, in seconds, that holds the pair's join, e.g. from 2 min before it to 30 s after)
# both: the join, meeting 1 on both robots (open, request, report, closed, one fusion_complete), then a teammate
# without keyframes (the worker cannot try). b_merge_off: robot2's merge node without the switch (timeout path).
# Exit code 0 = every check passed; the checks are printed.
set -u
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
pay=$1; out=$2; case=$3; timeout_s=${4:-60}
source "${SKID_WS:-/skidpp_ws}/devel/setup.bash"
export SKID_MEET_MATE_REGISTER=on SKID_MEET_MATE_PROXIMITY_M=20 SKID_MEET_DIRECT=on SKID_CROSS_LEVEL_GATE=on SKID_MERGE_MIN_AREA=6
export ROS_LOG_DIR=$out/ros_logs MEET_TIMEOUT_S=$timeout_s PYTHONDONTWRITEBYTECODE=1
rm -rf "$out"; mkdir -p "$out/skid_merge" "$ROS_LOG_DIR"
nice roslaunch "$here/roundtrip.launch" log_dir:="$out" timeout_s:="$timeout_s" \
  merge_b_register:=$([ "$case" = b_merge_off ] && echo false || echo true) > "$out/launch.log" 2>&1 &
L=$!
sleep 6
nice python3 "$here/meet_register_feeder.py" "$pay" "$out" "$case" 2>&1 | tee "$out/feeder.log"
rc=${PIPESTATUS[0]}
kill -INT $L; wait $L 2>/dev/null
exit "$rc"
