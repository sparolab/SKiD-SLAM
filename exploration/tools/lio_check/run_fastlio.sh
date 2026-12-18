#!/bin/bash
# Offline FAST-LIO on one prep.py bag, on its own ROS master. Writes OUT_TUM and OUT_TUM.cpu.json.
# usage: run_fastlio.sh PREP_BAG SENSOR(os1|avia|mid360) OUT_TUM PORT [RATE]
# Needs FAST-LIO (ROS 1) built in $FASTLIO_WS (default /sspp_outputs/lio_check_20261217/build/ws).
set -eu
BAG=$1; SENSOR=$2; OUT=$3; PORT=$4; RATE=${5:-1}
HERE=$(cd "$(dirname "$0")" && pwd)
set +u; source /opt/ros/noetic/setup.bash
source "${FASTLIO_WS:-/sspp_outputs/lio_check_20261217/build/ws}/devel/setup.bash"; set -u
export ROS_MASTER_URI=http://127.0.0.1:$PORT ROS_IP=127.0.0.1
LOG=$OUT.log; : > "$LOG"
rosmaster --core -p "$PORT" >> "$LOG" 2>&1 & MASTER=$!
trap 'kill $LOGGER $LIO $MASTER 2>/dev/null; wait 2>/dev/null' EXIT
until rosparam set /use_sim_time true 2>/dev/null; do sleep 0.5; done
rosparam load "$HERE/fastlio/$SENSOR.yaml" /
python3 "$HERE/odom_to_tum.py" /Odometry "$OUT" >> "$LOG" 2>&1 & LOGGER=$!
rosrun fast_lio fastlio_mapping __name:=laserMapping >> "$LOG" 2>&1 & LIO=$!
sleep 2
# idle cost of FAST-LIO's 5 kHz polling loop (wall-time bound, independent of data)
read -r iu0 is0 < <(awk '{print $14, $15}' /proc/$LIO/stat); iw0=$(date +%s.%N)
sleep 10
read -r u0 s0 < <(awk '{print $14, $15}' /proc/$LIO/stat)
w0=$(date +%s.%N)
IDLE=$(python3 -c "print(($u0+$s0-$iu0-$is0)/$(getconf CLK_TCK)/($w0-$iw0))")
rosbag play -q --clock -r "$RATE" "$BAG" >> "$LOG" 2>&1
# let FAST-LIO drain its buffers: wait until the output stops growing for 5 s
prev=-1; while :; do n=$(wc -l < "$OUT"); [ "$n" = "$prev" ] && break; prev=$n; sleep 5; done
read -r u1 s1 < <(awk '{print $14, $15}' /proc/$LIO/stat)
w1=$(date +%s.%N)
HZ=$(getconf CLK_TCK)
alive=$(kill -0 $LIO 2>/dev/null && echo true || echo false)
python3 - "$OUT" "$u0" "$s0" "$u1" "$s1" "$w0" "$w1" "$HZ" "$RATE" "$alive" "$BAG" "$IDLE" <<'EOF'
import json, sys, rosbag
out, u0, s0, u1, s1, w0, w1, hz, rate, alive, bag, idle = sys.argv[1:]
wall = float(w1) - float(w0)
cpu = (int(u1) + int(s1) - int(u0) - int(s0)) / float(hz)
work = cpu - float(idle) * wall  # data-driven part (scales with simulated time)
info = rosbag.Bag(bag).get_type_and_topic_info().topics
n = info["/points"].message_count if "/points" in info else 0
b = rosbag.Bag(bag); dur = b.get_end_time() - b.get_start_time()
json.dump({"cpu_s": cpu, "wall_s": wall, "sim_s": dur, "scans": n, "rate": float(rate),
           "idle_poll_cores": float(idle), "work_cpu_s": work, "work_cores_at_rtf1": work / dur,
           "work_cpu_s_per_scan": work / max(n, 1), "alive": alive == "true"},
          open(out + ".cpu.json", "w"), indent=1)
EOF
