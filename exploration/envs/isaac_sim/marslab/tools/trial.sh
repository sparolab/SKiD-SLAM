#!/usr/bin/env bash
# One exploration trial with metrics: scripts/run.sh (same options: SCENE, FLEET, PLANNER, TRAVEL, ODOMETRY, SKID)
# plus, per rover, tools/closed_loop_metrics.py (GT travel / farthest from start over SIM_S sim seconds) and,
# with SKID=1, tools/skid/kf_recorder.py (keyframes + GT for tools/skid/eval_fused.py). Stops everything with
# scripts/stop.sh (SKiD-SLAM saves first) and keeps the results under runs/trials/TAG/.
#   FLEET=3 SKID=1 PLANNER=cute TRAVEL=gsat SCENE=main_crater tools/trial.sh TAG [SIM_S=600]
# A rover whose odometry chain is silent 60 s after the start fails the trial (seen once: FAST-LIO not starting).
set -uo pipefail
TAG=${1:?usage: tools/trial.sh TAG [SIM_S]}
SIM=${2:-600}
cd "$(dirname "$0")/.."
source scripts/env.sh
FLEET=${FLEET:-1}; SKID=${SKID:-0}
case "$FLEET" in 1) rovers=(rover) ;; 2) rovers=(rover rover2) ;; 3) rovers=(rover rover2 rover3) ;; *) echo "FLEET 1-3"; exit 2 ;; esac
OUT=runs/trials/$TAG
mkdir -p "$OUT"
U=(docker exec --user "$(id -u):$(id -g)" --env "HOME=/ws/exploration/envs/isaac_sim/marslab/runs/home-$(id -u)/jazzy" "$JAZZY_CT")
E="source /opt/ros/jazzy/setup.bash; source /ws/exploration/envs/isaac_sim/marslab/skid_ws/install/setup.bash; export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONUNBUFFERED=1"

{ echo "TAG=$TAG SIM=$SIM SCENE=${SCENE:-main_crater} FLEET=$FLEET PLANNER=${PLANNER:-cute} TRAVEL=${TRAVEL:-heuristic} SKID=$SKID ODOMETRY=${ODOMETRY:-fastlio}"; date; } > "$OUT/info.txt"
scripts/run.sh --no-rviz > "$OUT/run.log" 2>&1 || { echo "run.sh failed:"; tail -5 "$OUT/run.log"; scripts/stop.sh >/dev/null 2>&1; exit 1; }

for r in "${rovers[@]}"; do
    "${U[@]}" bash -c "$E; python3 /ws/exploration/envs/isaac_sim/marslab/tools/closed_loop_metrics.py $SIM /ws/exploration/envs/isaac_sim/marslab/$OUT/$r.json /$r/GT_Trajectory > /ws/exploration/envs/isaac_sim/marslab/$OUT/$r.res 2>&1" &
done
if [[ $SKID == 1 ]]; then
    "${U[@]}" bash -c "$E; python3 /ws/exploration/envs/isaac_sim/marslab/tools/skid/kf_recorder.py /ws/exploration/envs/isaac_sim/marslab/$OUT/kf.npz ${rovers[*]} 2.0 --ros-args -p use_sim_time:=true > /ws/exploration/envs/isaac_sim/marslab/$OUT/kf.log 2>&1" &
fi
sleep 60
rates=$("${U[@]}" bash -c "$E; python3 /ws/exploration/envs/isaac_sim/marslab/tools/skid/topic_rates.py 10 ${rovers[*]}" 2>/dev/null)
echo "$rates" | tee "$OUT/rates.txt"
# (single rover: the stack has no namespace, so topic_rates.py does not see its odometry topic)
if [[ $FLEET != 1 ]] && echo "$rates" | grep -q "solid/odometry=0.0"; then
    echo "a rover has no odometry; trial aborted"; scripts/stop.sh >/dev/null 2>&1; exit 1
fi

wait $(jobs -p | head -n ${#rovers[@]})   # the metrics end after SIM_S sim seconds
"${U[@]}" bash -c "pkill -INT -f '[k]f_recorder'" ; sleep 5
scripts/stop.sh > /dev/null 2>&1
log=${PLANNER:-cute}
for r in "${rovers[@]}"; do
    f=runs/${log}.log; [[ $FLEET == 1 ]] || f=runs/${log}_$r.log
    cp "$f" "$OUT/planner_$r.log" 2>/dev/null
    echo "$r | $(tail -1 "$OUT/$r.res") | plans $(grep -c 'Best path:  size' "$f") no-feasible $(grep -c 'No feasible' "$f")"
done | tee "$OUT/summary.txt"
if [[ $SKID == 1 ]]; then
    cp runs/skid.log "$OUT/skid.log"; cp -r runs/skid "$OUT/skid" 2>/dev/null
    echo "skid verified $(grep -c verified "$OUT/skid.log") rejected $(grep -c 'rejected by' "$OUT/skid.log") | died $(grep -c 'process has died' "$OUT/skid.log") | ASan $(grep -c 'ERROR: AddressSanitizer' "$OUT/skid.log")" | tee -a "$OUT/summary.txt"
fi
echo TRIAL_DONE
