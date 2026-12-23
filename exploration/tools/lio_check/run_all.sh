#!/bin/bash
# Whole offline LIO check on one bag from record_lio.sh: IMU check, prep, KISS-ICP, FAST-LIO, evaluation.
# usage: run_all.sh RAW_BAG OUT_DIR [IMU_TOPIC_FMT]   (inside a container with ROS Noetic + the FAST-LIO build)
# SETTLE: s after the first scan before the start gate may open (3; 0 when the bag starts after the spawn).
set -u
RAW=$1; OUT=$2; IMUF=${3:-}; [ -n "$IMUF" ] || IMUF='/{r}/imu/data'
T=$(cd "$(dirname "$0")" && pwd)
set +u; source /opt/ros/noetic/setup.bash; set -u
export PYTHONPATH=${KISS_PY:+$KISS_PY:}${PYTHONPATH:-}   # KISS_PY: folder with the kiss_icp Python package, when it is not installed
mkdir -p "$OUT"; cd "$OUT"
python3 "$T/imu_check.py" "$RAW" --out . --imu-topic-fmt "$IMUF" > imu_check.log 2>&1 &
declare -A S=([robot1]=os1 [robot2]=avia [robot3]=mid360) PORT=([robot1]=15711 [robot2]=15721 [robot3]=15731)
for r in robot1 robot2 robot3; do
  (
    imu=${IMUF//\{r\}/$r}
    python3 "$T/prep.py" "$RAW" $r prep_$r.bag --imu-topic "$imu" --settle "${SETTLE:-3}" > prep_$r.log 2>&1 || exit 1
    end=$(python3 -c "import rosbag; b=rosbag.Bag('prep_$r.bag'); print(max(t.to_sec() for _,_,t in b.read_messages(topics=['/points'])))")
    python3 "$T/kiss_run.py" prep_$r.bag $r kiss_$r.tum > kiss_$r.log 2>&1
    python3 "$T/eval_traj.py" "$RAW" $r kiss_$r.tum --label kiss --json eval_kiss_$r.json --input-end "$end" > /dev/null
    bash "$T/run_fastlio.sh" prep_$r.bag ${S[$r]} fastlio_$r.tum ${PORT[$r]} 1
    python3 "$T/eval_traj.py" "$RAW" $r fastlio_$r.tum --label fastlio --json eval_fastlio_$r.json --input-end "$end" > /dev/null
  ) &
done
wait
python3 "$T/summarize.py" . | tee summary.md
# fail loudly: any missing or empty result is an error
bad=0
for r in robot1 robot2 robot3; do for m in fastlio kiss; do
  [ -s eval_${m}_$r.json ] || { echo "MISSING eval_${m}_$r.json (see prep_$r.log, ${m}_$r.log)" >&2; bad=1; }
done; done
[ -s imu_check_robot1.json ] || { echo "MISSING imu_check (see imu_check.log)" >&2; bad=1; }
exit $bad
