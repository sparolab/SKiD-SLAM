#!/usr/bin/env bash
# SKiD-SLAM check on MarsLab: three rovers drive fixed, overlapping routes on Main Crater (nodes/route_drive.py
# on ground truth), each runs SOLiD's FAST-LIO SLAM (launch/odom_marslab.launch.py), SKiD-SLAM fuses them
# (../../../sharp/fleet/launch/skid_fleet.launch.py). tools/skid/kf_recorder.py stores keyframes + GT for offline studies, and the
# fused poses are compared with GT every 3 min (stops after two checks over 15 m).
#   tools/skid/route_run.sh TAG        -> runs/skid_TAG/ (SKiD keyframes), runs/kf_TAG.npz, runs/TAG_*.log
# Main Crater only (routes below). Needs scripts/setup.sh and the skid_ws build. About 1.5 h (0.19x real time).
set -uo pipefail
source "$(dirname "$0")/../../scripts/env.sh"
TAG=${1:?usage: route_run.sh TAG}
cd "$WS"
E="export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0 ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source /opt/ros/jazzy/setup.bash; source /ws/exploration/envs/isaac_sim/marslab/skid_ws/install/setup.bash"

stop_all() {   # SIGINT first: SKiD-SLAM and the recorder save on shutdown. Patterns via stdin (no self-match).
  docker exec -i "$JAZZY_CT" bash -s <<'IN'
pkill -f nodes/route_drive.py; for p in skid_slam_fastlioKeyframes skid_slam_mapFusion kf_recorder.py; do pkill -INT -f $p; done
sleep 15; pkill -9 -f skid_slam_; pkill -f skid_fleet.launch; pkill -f odom_marslab.launch
IN
  scripts/stop.sh >/dev/null 2>&1
}
stop_all
docker exec "$JAZZY_CT" rm -rf "/ws/exploration/envs/isaac_sim/marslab/runs/skid_$TAG"
docker exec -d "$ISAAC_CT" bash -lc "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; cd /ws/exploration/envs/isaac_sim/marslab/thirdparty/MarsLab && ISAAC_SIM_PATH=/isaac-sim marslab/isaac_python.sh marslab/main.py --config configs/config_headless_main_crater_fleet3.yaml > /ws/exploration/envs/isaac_sim/marslab/runs/marslab.log 2>&1"
t=0; until grep -q "Wheel parking brake engaged" runs/marslab.log 2>/dev/null; do sleep 5; t=$((t+5)); [ $t -gt 900 ] && { echo "MarsLab start timeout"; exit 1; }; done
sleep 20
for r in rover rover2 rover3; do
  docker exec -d "$JAZZY_CT" bash -lc "$E; ros2 launch /ws/exploration/envs/isaac_sim/marslab/launch/odom_marslab.launch.py rover:=$r ns:=${r}_explore scene:=main_crater 2>&1 | head -c 50000000 > /ws/exploration/envs/isaac_sim/marslab/runs/${TAG}_odom_$r.log"
done
docker exec -d "$JAZZY_CT" bash -lc "$E; ros2 launch /ws/exploration/sharp/fleet/launch/skid_fleet.launch.py odom_ns:=/rover_explore,/rover2_explore,/rover3_explore params:=/ws/exploration/envs/isaac_sim/marslab/config/skid/marslab.yaml save_dir:=/ws/exploration/envs/isaac_sim/marslab/runs/skid_$TAG 2>&1 | head -c 50000000 > /ws/exploration/envs/isaac_sim/marslab/runs/${TAG}_skid.log"
docker exec -d "$JAZZY_CT" bash -lc "$E; python3 /ws/exploration/envs/isaac_sim/marslab/tools/skid/kf_recorder.py /ws/exploration/envs/isaac_sim/marslab/runs/kf_$TAG.npz rover rover2 rover3 2.0 --ros-args -p use_sim_time:=true > /ws/exploration/envs/isaac_sim/marslab/runs/kf_$TAG.log 2>&1"
sleep 40

# Routes (MarsLab world x,y): rover and rover2 drive the same loop 30 m apart, rover3 crosses it three times
# and starts 60 s later; a rover waits for one ahead and, with priority > 0, sidesteps when stuck head-on.
LOOP="7.0,-6.0,40.0,-10.0,54.0,-28.0,55.0,-30.0,30.0,-45.0,23.0,-38.0,5.0,-30.0"
route() {   # rover, waypoints, priority, start delay [s]
  local others=() o
  for o in rover rover2 rover3; do [[ $o == "$1" ]] || others+=("\\\"/$o/GT_Trajectory\\\""); done
  docker exec -d "$JAZZY_CT" bash -lc "$E; python3 /ws/exploration/envs/isaac_sim/marslab/nodes/route_drive.py --ros-args -r __node:=route_$1 \
    -p use_sim_time:=true -p cmd_topic:=/$1/cmd_vel -p odom_topic:=/$1/GT_Trajectory \
    -p \"others:=[$(IFS=,; echo "${others[*]}")]\" -p \"waypoints:=[$2]\" -p loops:=1 -p priority:=$3 \
    -p start_delay_s:=$4 > /ws/exploration/envs/isaac_sim/marslab/runs/route_${TAG}_$1.log 2>&1"
}
route rover  "$LOOP,0.0,0.0" 0 0.0
route rover2 "0.0,0.0,$LOOP" 1 0.0
route rover3 "-2.0,14.0,4.0,-3.0,7.0,-6.0,30.0,-45.0,23.0,-38.0,5.0,-30.0,40.0,-10.0,54.0,-28.0,55.0,-30.0" 2 60.0

bad=0; t=0
while docker exec "$JAZZY_CT" pgrep -f nodes/route_drive.py >/dev/null; do
  sleep 180; t=$((t+180))
  r=$(docker exec "$JAZZY_CT" bash -lc "$E; timeout 30 python3 /ws/exploration/envs/isaac_sim/marslab/tools/skid/fuse_check.py 2>/dev/null")
  echo "$(date +%H:%M) $r | died $(grep -c 'process has died' runs/${TAG}_skid.log)"
  if echo "$r" | grep -qE "robot[12] ([2-9][0-9]|1[5-9]|[0-9]{3})\."; then bad=$((bad+1)); else bad=0; fi
  [ $bad -ge 2 ] && { echo "fused pose more than 15 m off twice: stopping"; break; }
  [ $t -gt 12000 ] && { echo "timeout"; break; }
done
grep -h -E "route done|skipped|sidestep" runs/route_${TAG}_*.log | cut -c50-160
stop_all
ls "runs/skid_$TAG"
