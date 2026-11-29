#!/usr/bin/env bash
# Start the GNC services and MARE (Unreal, headless, Play starts by itself) on LEVEL.
#   scripts/run.sh            headless (rendering offscreen; every sensor works)
#   GUI=1 scripts/run.sh      the Unreal editor on your X display; press Play there
set -euo pipefail
source "$(dirname "$0")/env.sh"
( cd "$GNC" && docker compose up -d --force-recreate $GNC_SERVICES )
# Unreal-side scripts (unreal/) run inside the container, which mounts only thirdparty/: copy them to MARE's Saved/.
mkdir -p "$MARE/Saved/skidpp" && cp "$ENV_DIR"/unreal/*.py "$MARE/Saved/skidpp/"
if [ "${GUI:-0}" = 1 ]; then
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
# The lidar pattern can only be changed while Play is stopped: stop, set (unreal/lidar_config.py), play again.
if [ "$LIDAR" != stock ]; then
  docker compose -f "$MARE/docker/linux/compose.yaml" run --rm -T -e MARE_SUITE unreal bash -lc \
    "\$UE_ROOT/Engine/Binaries/ThirdParty/Python3/Linux/bin/python3 -I /work/MARE-Lunar-Simulator/Saved/skidpp/remote_lidar.py $LIDAR" \
    2>&1 | grep MARE_LIDAR | tee -a "$ENV_DIR/runs/unreal.log"
fi
