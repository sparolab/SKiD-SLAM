#!/usr/bin/env bash
# Start MarsLab (headless) and the ROS 2 planner stack (adapter, elevation map, planner, PCI,
# follower), then start exploring and open RViz. PLANNER=cute selects CUTE-Planner.
# ODOMETRY selects the robot odometry: fastlio (default), gt or kiss.
set -euo pipefail

fail() {
    printf '%s\n' "$1" >&2
    exit 1
}

case "${1:-}" in
    ''|--no-rviz) ;;
    *) echo "Usage: scripts/run.sh [--no-rviz]" >&2; exit 2 ;;
esac
source "$(dirname "$0")/env.sh"
cd "$WS"
mkdir -p runs
exec 9>runs/run.lock
flock -n 9 || fail "MarsLab startup is already in progress."

docker start "$ISAAC_CT" "$JAZZY_CT" >/dev/null
docker exec "$JAZZY_CT" test -r "$PLANNER_WS/install/setup.bash" ||
    fail "The $PLANNER workspace has not been built. Run ACCEPT_EULA=Y scripts/setup.sh."
isaac_process='marslab/main[.]py --config configs/config_headless[.]yaml'
planner_process='ros2 launch /ws/launch/(gbplanner|cute)_marslab[.]launch[.]py'
if docker exec "$ISAAC_CT" pgrep -f "$isaac_process" >/dev/null ||
   docker exec "$JAZZY_CT" pgrep -f "$planner_process" >/dev/null; then
    fail "MarsLab or a planner is already running. Use scripts/stop.sh before restarting."
fi
# Clean up orphaned nodes that survived a previous launch.
scripts/stop.sh >/dev/null 2>&1 || true

host_uid=$(id -u)
runtime_home="runs/home-$host_uid"
mkdir -p "$runtime_home/isaac" "$runtime_home/jazzy"

# Isaac Sim's installation directory is accessible to its image group.
isaac_gid=$(docker exec "$ISAAC_CT" stat -c %g /isaac-sim)
isaac_home="/ws/$runtime_home/isaac"
isaac_user=(--user "$host_uid:$isaac_gid" --env "HOME=$isaac_home")
jazzy_user=(--user "$host_uid:$(id -g)" --env "HOME=/ws/$runtime_home/jazzy")

# Kit also writes caches inside its installation, even with XDG_CACHE_HOME set.
kit_cache=/isaac-sim/kit/cache
if ! docker exec "${isaac_user[@]}" "$ISAAC_CT" test -w "$kit_cache"; then
    docker exec --user 0:0 "$ISAAC_CT" bash -ec '
        cache_dir=$1
        cache_group=$2
        mkdir -p "$cache_dir"
        chgrp -R "$cache_group" "$cache_dir"
        chmod -R g+rwX "$cache_dir"
    ' bash "$kit_cache" "$isaac_gid"
fi

rm -f runs/marslab.log
docker exec -d "${isaac_user[@]}" \
    --env "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" \
    --env "XDG_CACHE_HOME=$isaac_home/.cache" \
    --env ISAAC_SIM_PATH=/isaac-sim \
    --workdir /ws/thirdparty/MarsLab \
    "$ISAAC_CT" bash -c '
        exec marslab/isaac_python.sh marslab/main.py \
            --config configs/config_headless.yaml > /ws/runs/marslab.log 2>&1
    '
echo "waiting for MarsLab ..."
until grep -q "Wheel parking brake engaged" runs/marslab.log 2>/dev/null; do
    sleep 5
    docker exec "$ISAAC_CT" pgrep -f "$isaac_process" >/dev/null ||
        fail "MarsLab exited during startup. See runs/marslab.log."
done
# GBPlanner warns per sample when something is off; cap the log size.
rm -f "runs/$PLANNER.log"
docker exec -d "${jazzy_user[@]}" --env "ODOMETRY=${ODOMETRY:-fastlio}" "$JAZZY_CT" bash -c "
    {
        $ROS2_ENV && ros2 launch '$PLANNER_LAUNCH' odometry:=\"\$ODOMETRY\"
    } 2>&1 | head -c 200000000 > '/ws/runs/$PLANNER.log'
"
echo "MarsLab is ready; waiting for $PLANNER to initialize ..."
sleep 20
# The PCI service can take a while to come up; retry with a timeout instead of blocking forever.
for i in {1..12}; do
    docker exec "$JAZZY_CT" pgrep -f "$planner_process" >/dev/null ||
        fail "$PLANNER exited during startup. See runs/$PLANNER.log."
    if docker exec "${jazzy_user[@]}" "$JAZZY_CT" bash -c "$ROS2_ENV && timeout 20 ros2 service call /planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger" 2>/dev/null | grep -F "success=True"; then
        break
    fi
    [[ $i != 12 ]] || fail "planner trigger failed; see runs/$PLANNER.log"
    sleep 5
done
echo "exploring; scripts/stop.sh to stop"
[[ ${1:-} != --no-rviz ]] || exit 0
if [[ -z ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]]; then
    echo "No graphical session detected. Run scripts/rviz.sh from a desktop terminal."
    exit 0
fi
echo "opening RViz ..."
exec scripts/rviz.sh 9>&-
