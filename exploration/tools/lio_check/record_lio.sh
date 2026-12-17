#!/bin/bash
# Records raw LiDAR + IMU + GT of all three robots for the offline LIO check (lio_check_20261217).
# Read-only on the run: it only adds one subscriber per topic (every recorded topic already has a subscriber in the
# stack, so no lazy publisher changes state). Runs at nice 19 on cores 18-19, stops itself at STOP.
#
# Usage, inside the run's container (sspp-explore-dev), started right after run_scene.sh:
#   STOP=600 /sspp_outputs/lio_check_20261217/record_lio.sh            # waits for the next new LAST_RUN
#   STOP=600 /sspp_outputs/lio_check_20261217/record_lio.sh /sspp_outputs/anchor_run_XXXX   # explicit run dir
# Env: STOP (sim s, default 600), SLOT (as run_scene.sh, default 0), OUT (default /sspp_outputs/lio_check_20261217),
#      LIGHT=1 (odometry + GT topics only, for closed-loop runs), CORES (default 18,19), SPLIT_S (sim s per bag part, default 300; parts <run>_lio_<i>.bag, a part is
#      final once the next part exists).
set -u
taskset -cp "${CORES:-18,19}" $$ >/dev/null 2>&1; renice -n 19 -p $$ >/dev/null 2>&1
OUTS=${SKID_OUTPUTS:-/sspp_outputs}
LAST=$OUTS/LAST_RUN${SLOT:+_$SLOT}
STOP=${STOP:-600}
OUT=${OUT:-$OUTS/lio_check_20261217}
CORES=${CORES:-18,19}
SPLIT_S=${SPLIT_S:-300}
RUN=${1:-}
if [ -z "$RUN" ]; then
  old=$(cat "$LAST" 2>/dev/null)
  echo "record_lio: waiting for a new run in $LAST (current: ${old:-none})"
  while :; do RUN=$(cat "$LAST" 2>/dev/null); [ -n "$RUN" ] && [ "$RUN" != "$old" ] && break; sleep 2; done
fi
P=$((14611 + 10 * 10#${SLOT:-0}))
set +u; source /opt/ros/noetic/setup.bash; set -u
export ROS_MASTER_URI=http://127.0.0.1:$P ROS_IP=127.0.0.1
until rostopic list >/dev/null 2>&1; do sleep 2; done
NAME=$(basename "$RUN")
mkdir -p "$OUT/bags"
BAG=$OUT/bags/${NAME}_lio.bag
TOPICS=(/tf_static /gazebo/model_states /robot3/aerial/ground_truth/body_odometry)
for r in robot1 robot2 robot3; do
  if [ "${LIGHT:-0}" = 1 ]; then   # closed-loop evaluation: odometry + GT only, no clouds
    TOPICS+=(/$r/fastlio/odometry /$r/lio_core/odometry /$r/state_estimation)
  else
    TOPICS+=(/$r/velodyne_points /$r/imu/data /$r/fastlio/odometry)
  fi
done
echo "record_lio: run $RUN master $ROS_MASTER_URI -> $BAG until sim ${STOP} s"
# rosbag uses sim time (/use_sim_time is set by the run); every message gets the sim receipt time.
nice -n 19 taskset -c "$CORES" rosbag record --lz4 --tcpnodelay -b 2048 --split --duration="$SPLIT_S" -O "$BAG" "${TOPICS[@]}" \
  __name:=lio_check_bag > "$OUT/bags/${NAME}_record.log" 2>&1 &
REC=$!
trap 'kill -INT $REC 2>/dev/null; wait $REC' EXIT INT TERM
while sleep 5; do
  kill -0 $REC 2>/dev/null || { echo "record_lio: rosbag exited early"; break; }
  rostopic list >/dev/null 2>&1 || { echo "record_lio: master gone"; break; }
  s=$(tail -n 1 "$RUN/gt_lio_diag.jsonl" 2>/dev/null | python3 -c 'import json,sys; print(int(json.load(sys.stdin)["t"]))' 2>/dev/null || echo 0)
  [ "$s" -ge "$STOP" ] && { echo "record_lio: sim $s s >= STOP, stopping"; break; }
done
kill -INT $REC 2>/dev/null; wait $REC; trap - EXIT
for a in "$OUT/bags/${NAME}"_lio_*.bag.active; do
  [ -f "$a" ] && { echo "record_lio: reindexing $a"; rosbag reindex "$a" && mv "$a" "${a%.active}"; }
done
ls -la "$OUT/bags/" | grep "$NAME"
