#!/usr/bin/env bash
# Every PERIOD s (wall): rover camera frame + top-down planner snapshot into runs/cap, then a video.
source "$(dirname "$0")/../scripts/env.sh"
N=${N:-120}; PERIOD=${PERIOD:-10}; mkdir -p "$WS/runs/cap"
for k in $(seq -f %04g 0 $((N - 1))); do
  docker exec "$ISAAC_CT" bash -c "$(isaac_py_cmd /ws/marslab/tools/grab_camera.py /ws/marslab/runs/cap/cam_$k.png)" >/dev/null 2>&1
  docker exec "$NOETIC_CT" bash -lc "$ROS1_ENV; timeout 60 python3 /ws/marslab/legacy_ros1/tools/snapshot.py /ws/marslab/runs/cap/map_$k.png 30" >/dev/null 2>&1
  sleep "$PERIOD"
done
python3 "$WS/tools/make_video.py" "$WS/runs/cap" "$WS/runs/explore.mp4"
