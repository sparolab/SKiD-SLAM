#!/usr/bin/env bash
# Start the GNC services and MARE (Unreal, headless, Play starts by itself) on the robot's level. Options:
# config/run.yaml (robot, fleet, fleet_spacing, lidar, gui, gnc_extra), CONFIG=<file>, or environment variables.
#   scripts/run.sh            headless (rendering offscreen; every sensor works)
#   GUI=1 scripts/run.sh      the Unreal editor on your X display; press Play there
#   FLEET_ROBOTS=leo_raph,h1,h1 scripts/run.sh   a rover and two humanoids in one level (unreal/spawn_humanoids.py)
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
rover() { [ "${MEMBER_TYPES:$1-1:1}" = r ]; }
for k in $(seq 2 "$FLEET"); do
  rover "$k" || continue
  gnc_extra "$k" component_rover_leo_raph tcp_port $((3003 + 100 * (k - 1)))
  [ "$LIDAR_PIXEL_CENTRES" = 1 ] || gnc_extra "$k" component_lidar port $((3007 + 100 * (k - 1)))
  gnc_extra "$k" component_imu none 0
done
# Unreal-side scripts (unreal/) run inside the container, which mounts only thirdparty/: copy them to MARE's Saved/.
mkdir -p "$MARE/Saved/skidsharp" && cp "$ENV_DIR"/unreal/*.py "$MARE/Saved/skidsharp/"
if [[ $MEMBER_TYPES = *h* ]]; then
  [ -s "$MARE/Saved/skidsharp/h1/policy.bin" ] && [ -d "$MARE/Plugins/MAREHumanoid/Binaries" ] ||
    { echo "The humanoid is not set up: run scripts/setup_h1.sh" >&2; exit 1; }
  python3 "$ENV_DIR/scripts/humanoids_json.py" "$ENV_DIR" "$FLEET_ROBOTS" "$FLEET_SPACING" "$HUMANOID_START" > "$MARE/Saved/skidsharp/humanoids.json"
fi
if [ "$GUI" = 1 ]; then
  exec "$MARE_SH" editor "$LEVEL"
fi
setsid nohup "$MARE_SH" headless "$LEVEL" ${GPU:+-graphicsadapter=$GPU} > "$ENV_DIR/runs/unreal.log" 2>&1 < /dev/null &
echo "Unreal starting on $LEVEL (log: runs/unreal.log); waiting for the rover to connect ..."
if rover 1; then
  up() { docker logs --tail 20 gnc-moon-simulator-component_rover_leo_raph-1 2>&1 | grep -q "Unreal connected"; }
else   # no rover node to connect to: Play has started
  up() { "$MARE_SH" status 2>/dev/null | grep -q "playing: yes"; }
fi
for _ in $(seq 120); do up && break; sleep 5; done
up || { echo "Unreal did not start Play within 10 min (first start compiles shaders): see runs/unreal.log" >&2; exit 1; }
echo "Unreal is up."
# Extra rovers and the lidar pattern can only be set while Play is stopped: stop, spawn (unreal/spawn_rovers.py),
# set the lidars (unreal/lidar_config.py), play again.
if [ "$FLEET" -gt 1 ] || [ "$LIDAR" != stock ] || [ "$MEMBER_TYPES" = h ] || [ "$ROVER_START" != "0 0 0" ]; then
  docker compose -f "$MARE/docker/linux/compose.yaml" run --rm -T -e MARE_SUITE -e ROVER_START="$ROVER_START" unreal bash -lc \
    "\$UE_ROOT/Engine/Binaries/ThirdParty/Python3/Linux/bin/python3 -I /work/MARE-Lunar-Simulator/Saved/skidsharp/remote_setup.py $MEMBER_TYPES $FLEET_SPACING $LIDAR" \
    2>&1 | tee "$ENV_DIR/runs/remote_setup.log" | grep -E "MARE_(LIDAR|FLEET|SETUP)|Error|Failed" | tee -a "$ENV_DIR/runs/unreal.log"
  grep -q "MARE_SETUP Play restarted" "$ENV_DIR/runs/remote_setup.log" || { echo "Setting up the level failed: runs/remote_setup.log" >&2; exit 1; }
fi
# Our ROS nodes (nodes/: every humanoid's, the rovers' lidars with lidar_pixel_centres), after the level is set up: until then the level's rover is on robot 1's ports.
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[r]obot.launch.py|mare/[n]odes/'" || true
links() { rover "$1" && echo "$LIDAR_PIXEL_CENTRES" || echo 2; }   # TCP links from Unreal to robot K's nodes here
for k in $(seq 1 "$FLEET"); do
  [ "$(links "$k")" = 0 ] && continue
  ns=""; [ "$k" = 1 ] || ns=rover$k
  docker exec -d "$JAZZY_CT" bash -c "$ROS2_ENV; exec ros2 launch /ws/exploration/envs/unreal/mare/launch/robot.launch.py \
    robot:=${MEMBERS[k-1]} ${ns:+rover:=$ns} number:=$k pixel_centres:=$LIDAR_PIXEL_CENTRES > /ws/exploration/envs/unreal/mare/runs/robot$k.log 2>&1"
done
for k in $(seq 1 "$FLEET"); do
  n=$(links "$k"); [ "$n" = 0 ] && continue
  linked() { [ "$(grep -c "Unreal connected" "$ENV_DIR/runs/robot$k.log" 2>/dev/null)" -ge "$n" ]; }
  for _ in $(seq 60); do linked && break; sleep 2; done
  linked && echo "robot $k (${MEMBERS[k-1]}) connected." ||
    echo "robot $k (${MEMBERS[k-1]}) did not connect: runs/robot$k.log, runs/unreal.log" >&2
done
for k in $(seq 2 "$FLEET"); do
  rover "$k" || continue
  for _ in $(seq 60); do docker logs --tail 30 "gnc-rover$k-rover_leo_raph" 2>&1 | grep -q "Unreal connected" && break; sleep 2; done
  docker logs --tail 30 "gnc-rover$k-rover_leo_raph" 2>&1 | grep -q "Unreal connected" && echo "rover$k connected." ||
    echo "rover$k did not connect: docker logs gnc-rover$k-rover_leo_raph" >&2
done
