#!/usr/bin/env bash
# Start the lunar world with FLEET rovers of ROBOT (headless gzserver in $GZ_CT; log runs/gazebo.log) and wait until
# every rover publishes its lidar. Options: config/run.yaml, CONFIG=<file>, or FLEET=2 FLEET_SPACING=4 scripts/run.sh
set -euo pipefail
source "$(dirname "$0")/env.sh"
"$(dirname "$0")/stop.sh" >/dev/null 2>&1 || true
# The lidar is a GPU ray sensor (benchmark_lunar's choice): rendered by Mesa on a virtual X server in $GZ_CT. Gazebo's
# CPU ray sensor against the lunar heightmap stalled the simulation as soon as the lidar had a subscriber.
docker exec "$GZ_CT" bash -c "pgrep -x Xvfb >/dev/null || (Xvfb :97 -screen 0 1280x720x24 >/dev/null 2>&1 &)"
docker exec -d "$GZ_CT" bash -c "export DISPLAY=:97; $GZ_ENV; ros2 launch $W/launch/sim.launch.py fleet:=$FLEET spacing:=$FLEET_SPACING robot:=$ROBOT > $W/runs/gazebo.log 2>&1"
for k in $(seq 1 "$FLEET"); do
  for _ in $(seq 60); do
    docker exec "$JAZZY_CT" bash -c "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source /opt/ros/jazzy/setup.bash; \
      timeout -s INT -k 3 6 ros2 topic echo --no-daemon --once /rover$k/velodyne_points --field width" 2>/dev/null | grep -q "[0-9]" && break
    sleep 2
  done
  echo "rover$k: $(docker exec "$JAZZY_CT" bash -c "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source /opt/ros/jazzy/setup.bash; \
    timeout -s INT -k 3 6 ros2 topic echo --no-daemon --once /rover$k/velodyne_points --field width" 2>/dev/null | head -1) lidar points per scan"
done
# Each lidar is rendered by Mesa in software at about 1.3 Hz of wall time whatever its resolution (the cost is the
# rendering of the lunar scene). With several rovers the physics is slowed down so that every lidar still gets about 4-5
# scans per sim second (real-time factor ~1 / (1.2 FLEET)); everything runs on sim time, experiments just take longer.
if [ "$FLEET" -gt 1 ]; then
  rate=$((1000 * 10 / (12 * FLEET)))
  docker exec "$GZ_CT" bash -c "source /usr/share/gazebo/setup.sh; gz physics -u $rate" && echo "physics update rate $rate Hz (real-time factor ~0.$((rate / 10)))"
fi
