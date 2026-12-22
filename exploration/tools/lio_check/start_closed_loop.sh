#!/bin/bash
# Host side: waits for the desktop to be free of full runs, then starts the closed-loop FAST-LIO run in sspp-m3h (slot 1)
# with the LIGHT recorder. usage: start_closed_loop.sh STOP TAG HOST_OUTPUTS [CHECK_DIR]
#   HOST_OUTPUTS  the host folder the container has as /sspp_outputs
#   CHECK_DIR     folder below it for this check's logs (default lio_check)
# The repository must be mounted in the container at the path it has on the host.
set -u
[ $# -ge 3 ] || { echo "usage: start_closed_loop.sh STOP TAG HOST_OUTPUTS [CHECK_DIR]" >&2; exit 2; }
STOP=$1; TAG=$2; OUTPUTS=$3; CHECK=${4:-lio_check}; O=$OUTPUTS/$CHECK; C=/sspp_outputs/$CHECK
TOOLS=$(cd "$(dirname "$0")" && pwd); EXPLORATION=$(cd "$TOOLS/../.." && pwd)
mkdir -p "$O"
# live (non-zombie) gzserver in a container
gz() { docker exec "$1" ps -eo stat=,comm= 2>/dev/null | awk '$2=="gzserver" && $1 !~ /Z/ {f=1} END {exit !f}'; }
[ "${NO_WAIT:-0}" = 1 ] || until ! gz sspp-explore-dev; do sleep 20; done
echo "$(date) explore-dev free"
# the turn-cost alone reference starts automatically after the explore-dev run: give it up to WAIT_TURN_S to appear
[ "${NO_WAIT:-0}" = 1 ] || { n=0; until gz sspp-turn || [ $n -ge ${WAIT_TURN_S:-300} ]; do sleep 10; n=$((n+10)); done
gz sspp-turn && echo "$(date) turn reference running" || echo "$(date) no turn reference appeared in ${WAIT_TURN_S:-300} s"
while gz sspp-turn || gz sspp-explore-dev; do sleep 20; done; }
echo "$(date) explore-dev and turn free"
# FAST-LIO never beside another full run: refuse if any container other than sspp-turn (singles) has a live gzserver
for c in $(docker ps --format '{{.Names}}'); do [ "$c" = sspp-turn ] && continue; gz "$c" && { echo "NOT STARTED: live gzserver in $c"; exit 1; }; done
echo "load $(cut -d' ' -f1-3 /proc/loadavg)"
free_gb=$(free -g | awk '/Mem:/{print $7}'); echo "available ${free_gb} GB"
[ "$free_gb" -ge 31 ] || { echo "NOT STARTED: only ${free_gb} GB available (need 16 GB container + 15 GB free)"; exit 1; }
L=$OUTPUTS/LAST_RUN_1; old=$(cat $L 2>/dev/null)
docker exec -d sspp-m3h env -u ROS_MASTER_URI bash -c "cd $EXPLORATION && SKID_SLOT=1 SKID_CONFIG=sspp SKID_LIO_BACKEND=fastlio STOP=$STOP SKID_GAZEBO_SEED=103 T=10000 DLIM=10000 bash scripts/run_scene.sh > $C/$TAG.log 2>&1; echo \"RUN_EXIT rc=\$?\" >> $C/$TAG.log"
n=0; until [ "$(cat $L 2>/dev/null)" != "$old" ]; do sleep 2; n=$((n+1)); [ $n -gt 150 ] && { echo "NO NEW RUN DIR after 300 s"; tail -5 $O/$TAG.log; exit 1; }; done
RUN=$(cat $L); echo "run dir $RUN"
docker exec -d sspp-m3h env -u ROS_MASTER_URI bash -c "OUT=$C SLOT=1 STOP=$STOP LIGHT=1 SPLIT_S=100000 bash $TOOLS/record_lio.sh $RUN > $C/${TAG}_rec.log 2>&1"
docker exec -d sspp-m3h env -u ROS_MASTER_URI bash -c "set +u; source /opt/ros/noetic/setup.bash; export ROS_MASTER_URI=http://127.0.0.1:14621 ROS_IP=127.0.0.1; until rostopic list >/dev/null 2>&1; do sleep 1; done; taskset -c 18,19 nice -n 5 python3 $TOOLS/stream_check.py $C/${TAG}_streams.jsonl --raw $C/${TAG}_streams_raw.npz > $C/${TAG}_streams.log 2>&1"
echo "$(date) STARTED $TAG ($RUN); quota $(docker inspect sspp-m3h --format '{{.HostConfig.NanoCpus}}')"
