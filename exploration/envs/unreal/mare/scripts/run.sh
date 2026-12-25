#!/usr/bin/env bash
# Start the GNC services and MARE (Unreal, headless, Play starts by itself) on the robot's level. Options:
# config/run.yaml (robot, fleet, fleet_spacing, lidar, gui, gnc_extra), CONFIG=<file>, or environment variables.
#   scripts/run.sh            headless (rendering offscreen; every sensor works)
#   GUI=1 scripts/run.sh      the Unreal editor on your X display; press Play there
#   FLEET=3 scripts/run.sh    three rovers: rovers 2..3 are spawned FLEET_SPACING m apart in a row
#                             to the left of the level's rover before Play
#                             (unreal/spawn_rovers.py) with ports +100 per rover, and get their own GNC rover,
#                             lidar and IMU nodes in /rover<k> (launch/gnc_rover.launch.py)
set -euo pipefail
source "$(dirname "$0")/env.sh"
( cd "$GNC" && docker compose up -d --force-recreate $GNC_SERVICES )
# GNC nodes of rovers 2..FLEET: the component images, each node in /rover<k> with its ports moved by 100 (k - 1).
gnc_extra() {   # k package port_param port
  local k=$1 pkg=$2 name=gnc-rover$1-${2#component_}
  docker rm -f "$name" >/dev/null 2>&1 || true
  docker run -d --rm --name "$name" --network host --ipc host -e ROS_DOMAIN_ID=0 -e RMW_IMPLEMENTATION=rmw_zenoh_cpp -e GNC_ROVER \
    -v "$GNC/$pkg":/opt/ros/jazzy/src/$pkg -v "$ENV_DIR/launch":/mare_launch:ro --entrypoint bash \
    "gnc_moon_simulator/$pkg:dev" -c "source /opt/ros/jazzy/setup.bash && cd /opt/ros/jazzy/src && colcon build >/dev/null \
      && source install/setup.bash && exec ros2 launch /mare_launch/gnc_rover.launch.py package:=$pkg ns:=rover$k \
      port_param:=$3 port:=$4" >/dev/null
}
for k in $(seq 2 "$FLEET"); do
  gnc_extra "$k" component_rover_leo_raph tcp_port $((3003 + 100 * (k - 1)))
  gnc_extra "$k" component_lidar port $((3007 + 100 * (k - 1)))
  gnc_extra "$k" component_imu none 0
done
# Unreal-side scripts (unreal/) run inside the container, which mounts only thirdparty/: copy them to MARE's Saved/.
mkdir -p "$MARE/Saved/skidsharp" && cp "$ENV_DIR"/unreal/*.py "$MARE/Saved/skidsharp/"
if [ "$GUI" = 1 ]; then
  exec "$MARE_SH" editor "$LEVEL"
fi
setsid nohup "$MARE_SH" headless "$LEVEL" > "$ENV_DIR/runs/unreal.log" 2>&1 < /dev/null &
echo "Unreal starting on $LEVEL (log: runs/unreal.log); waiting for the rover to connect ..."
for _ in $(seq 120); do
  docker logs --tail 20 gnc-moon-simulator-component_rover_leo_raph-1 2>&1 | grep -q "Unreal connected" && break
  sleep 5
done
docker logs --tail 20 gnc-moon-simulator-component_rover_leo_raph-1 2>&1 | grep -q "Unreal connected" ||
  { echo "Unreal did not connect within 10 min (first start compiles shaders): see runs/unreal.log" >&2; exit 1; }
echo "Rover connected."
# Extra rovers and the lidar pattern can only be set while Play is stopped: stop, spawn (unreal/spawn_rovers.py),
# set the lidars (unreal/lidar_config.py), play again.
if [ "$FLEET" -gt 1 ] || [ "$LIDAR" != stock ]; then
  docker compose -f "$MARE/docker/linux/compose.yaml" run --rm -T -e MARE_SUITE unreal bash -lc \
    "\$UE_ROOT/Engine/Binaries/ThirdParty/Python3/Linux/bin/python3 -I /work/MARE-Lunar-Simulator/Saved/skidsharp/remote_setup.py $FLEET $FLEET_SPACING $LIDAR" \
    2>&1 | grep -E "MARE_(LIDAR|FLEET|SETUP)" | tee -a "$ENV_DIR/runs/unreal.log"
fi
for k in $(seq 2 "$FLEET"); do
  for _ in $(seq 60); do docker logs --tail 30 "gnc-rover$k-rover_leo_raph" 2>&1 | grep -q "Unreal connected" && break; sleep 2; done
  docker logs --tail 30 "gnc-rover$k-rover_leo_raph" 2>&1 | grep -q "Unreal connected" && echo "rover$k connected." ||
    echo "rover$k did not connect: docker logs gnc-rover$k-rover_leo_raph" >&2
done
