#!/bin/bash
# Smoke run of the logger without a simulation, inside the exploration container (no viewer: .rrd only):
# builds skid_msgs + skid_rerun in /tmp/ws, starts a ROS master on SKID_SMOKE_PORT (14911), the synthetic publishers
# (synth_pub.py: 30 s of simulated time) and the logger, and writes $SKID_SMOKE_OUT/smoke.rrd.
#   SKID_SMOKE_OUT   output folder (default /skidpp_outputs/skid_rerun_smoke)
#   SKID_SMOKE_STOP  the logger's ~stop_s, s of simulated time (default 0 = the end marker on shutdown only)
#   SKID_RERUN_PYTHON the Rerun environment's interpreter (default /skidpp_outputs/rerun_env/python)
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
PKG=$(cd "$HERE/../.." && pwd)
ROS1=$(cd "$PKG/.." && pwd)
OUT=${SKID_SMOKE_OUT:-/skidpp_outputs/skid_rerun_smoke}
PORT=${SKID_SMOKE_PORT:-14911}
PY=${SKID_RERUN_PYTHON:-/skidpp_outputs/rerun_env/python}
source /opt/ros/noetic/setup.bash
mkdir -p /tmp/ws/src "$OUT"
ln -sfn "$ROS1/skid_msgs" /tmp/ws/src/skid_msgs
ln -sfn "$PKG" /tmp/ws/src/skid_rerun
[ -f /tmp/ws/devel/setup.bash ] || (cd /tmp/ws && catkin_make -j4 >/tmp/build.log 2>&1 || { tail -30 /tmp/build.log; exit 1; })
source /tmp/ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:$PORT ROS_HOSTNAME=localhost
roscore -p "$PORT" >/tmp/roscore.log 2>&1 &
CORE=$!
sleep 4
rosparam set /use_sim_time true
rm -f "$OUT/smoke.rrd"
python3 "$HERE/synth_pub.py" _duration:=30 >"$OUT/pub.log" 2>&1 &
PUB=$!
"$PY" "$PKG/scripts/skid_rerun_logger.py" __name:=skid_rerun_logger _recording:="$OUT/smoke.rrd" \
  _mesh_cache:=/tmp/meshcache _run_dir:=/tmp/run "_robots:=[robot1, robot2, robot3]" \
  _platforms/robot2:=anymal_c _stop_s:=${SKID_SMOKE_STOP:-0} >"$OUT/logger.log" 2>&1 &
LOG=$!
wait $PUB
sleep 3
kill -INT $LOG 2>/dev/null || true; sleep 3; kill $LOG 2>/dev/null || true
kill -INT $CORE 2>/dev/null || true; wait $CORE 2>/dev/null || true
ls -la "$OUT"
