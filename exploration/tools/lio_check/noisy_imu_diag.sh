#!/bin/bash
# DIAGNOSIS ONLY: FAST-LIO on part 0 with GT-derived IMU, noise-free and with datasheet noise (gt_imu_diag.py), one job at a time.
# usage: noisy_imu_diag.sh RAW_BAG DIR ; jobs = "robot seed" lines (seed none = noise-free) from $JOBS
set -u
T=$(cd "$(dirname "$0")" && pwd); RAW=$1; D=$2; cd "$D"
set +u; source /opt/ros/noetic/setup.bash; source "${FASTLIO_WS:-/sspp_outputs/lio_check_20261217/build/ws}/devel/setup.bash"; set -u
declare -A S=([robot1]=os1 [robot2]=avia [robot3]=mid360)
port=15800; fail=0
while read -r -u 3 r seed; do
  [ -n "$r" ] || continue
  tag=diag_noisyimu_${r}_s$seed; [ "$seed" = none ] && tag=diag_noisyimu_${r}_clean
  [ -f $tag.json ] && { echo "skip $tag"; continue; }
  port=$((port + 1))
  if [ "$seed" = none ]; then N=(--noise none); else N=(--noise auto --seed "$seed"); fi
  python3 "$T/gt_imu_diag.py" "$RAW" "$r" prep_$r.bag $tag.bag "${N[@]}" > $tag.gen.log 2>&1 || { echo "GEN_FAIL $tag"; fail=1; continue; }
  bash "$T/run_fastlio.sh" $tag.bag ${S[$r]} $tag.tum $port 1 > $tag.run.log 2>&1
  python3 "$T/eval_traj.py" "$RAW" "$r" $tag.tum --label $tag --json $tag.json > /dev/null 2>$tag.eval.log || { echo "EVAL_FAIL $tag"; fail=1; continue; }
  rm -f $tag.bag
  echo "done $tag $(python3 -c "import json;e=json.load(open('$tag.json'));print('ATE %.3f final %.3f yaw %.2f div %s'%(e['ate_rmse_m'],e['final_err_m'],e['final_yaw_err_deg'],e['diverged']))")"
done 3<<< "$JOBS"
echo "NOISY_DIAG_DONE fail=$fail"
