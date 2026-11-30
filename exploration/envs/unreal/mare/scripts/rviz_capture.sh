#!/usr/bin/env bash
# RViz of every rover's exploration stack, recorded without a display (scripts/explore.sh running, same FLEET):
# in $JAZZY_CT a virtual X server (Xvfb) shows one RViz per rover side by side (config/rviz/mare.rviz with the topics of
# explore / rover<k>_explore and /tf remapped to that stack's TF tree); ffmpeg records it, crops each window to its
# 3D view and puts them side by side at SPEED x.
#   scripts/rviz_capture.sh NAME [SECONDS=30] [FPS=4] [SPEED=2]   -> runs/NAME.mp4, runs/NAME.png (the middle frame)
# On a desktop, run rviz2 with the same layout and remaps (see README) instead.
set -euo pipefail
source "$(dirname "$0")/env.sh"
NAME=${1:?usage: scripts/rviz_capture.sh NAME [SECONDS] [FPS] [SPEED]}; SEC=${2:-30}; FPS=${3:-4}; SPEED=${4:-2}
docker exec -i "$JAZZY_CT" bash -s -- "$NAME" "$SEC" "$FPS" "$SPEED" "$FLEET" <<'IN'
set -eu
NAME=$1; SEC=$2; FPS=$3; SPEED=$4; FLEET=$5
set +u; source /opt/ros/jazzy/setup.bash; set -u
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0 DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1
W=$((960 * FLEET)); H=720; TMP=$(mktemp -d); OUT=/ws/exploration/envs/unreal/mare/runs; PIDS=()
Xvfb :99 -screen 0 "${W}x${H}x24" >/dev/null 2>&1 &
PIDS+=($!)
cleanup() { kill "${PIDS[@]}" 2>/dev/null || true; rm -rf "$TMP"; }
trap cleanup EXIT
sleep 2
CROPS=""; LABELS=""
for k in $(seq 1 "$FLEET"); do
  ns=explore; [ "$k" = 1 ] || ns=rover${k}_explore
  sed -e "s#/explore/#/$ns/#" -e "s#^  X: 0#  X: $(((k - 1) * 960))#" /ws/exploration/envs/unreal/mare/config/rviz/mare.rviz > "$TMP/$ns.rviz"
  rviz2 -d "$TMP/$ns.rviz" --ros-args -r /tf:=/$ns/tf -r /tf_static:=/$ns/tf_static -p use_sim_time:=true >/dev/null 2>&1 &
  PIDS+=($!)
  # The 3D view of window k: right of the Displays/Views dock (460 px), below the menu and tool bars (62 px).
  CROPS+="[0:v]crop=484:628:$(((k - 1) * 960 + 460)):62[v$k];"; LABELS+="[v$k]"
done
sleep 15
ffmpeg -nostdin -loglevel error -y -f x11grab -video_size "${W}x${H}" -framerate "$FPS" -i :99 -t "$SEC" -c:v libx264 -qp 0 "$TMP/raw.mkv"
ffmpeg -nostdin -loglevel error -y -i "$TMP/raw.mkv" -filter_complex "${CROPS}${LABELS}hstack=inputs=$FLEET,setpts=PTS/$SPEED,format=yuv420p" \
  -c:v libx264 -an "$OUT/$NAME.mp4" 2>/dev/null || \
ffmpeg -nostdin -loglevel error -y -i "$TMP/raw.mkv" -filter_complex "${CROPS}${LABELS}null,setpts=PTS/$SPEED,format=yuv420p" -c:v libx264 -an "$OUT/$NAME.mp4"
ffmpeg -nostdin -loglevel error -y -ss "$(python3 -c "print($SEC / $SPEED / 2)")" -i "$OUT/$NAME.mp4" -frames:v 1 "$OUT/$NAME.png"
chown 1000:1000 "$OUT/$NAME.mp4" "$OUT/$NAME.png" 2>/dev/null || true
echo "runs/$NAME.mp4, runs/$NAME.png"
IN
