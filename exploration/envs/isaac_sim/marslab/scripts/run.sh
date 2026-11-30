#!/usr/bin/env bash
# Start MarsLab (headless) and the ROS 2 planner stack (adapter, elevation map, planner, PCI,
# follower), then start exploring and open RViz. CUTE-Planner by default; PLANNER=gbplanner runs the earlier GBPlanner port.
# ODOMETRY selects the robot odometry: fastlio (default), gt or kiss.
# FLEET=2 (or 3) starts two (three) Perseverance rovers in one world, each with its own planner stack
# (namespaces <rover>_explore). SCENE picks config/scenes/<scene>/ (default main_crater).
# TRAVEL (PLANNER=cute only) picks CUTE's travel map: heuristic (default) or gsat (runs/gsat/ or config/gsat/marslab_<scene>.pth,
# else Main Crater's). SKID=1 (FLEET>1) also starts SKiD-SLAM map fusion over the rovers (runs/skid.log,
# results in runs/skid/ when stopped with scripts/stop.sh).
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
FLEET=${FLEET:-1}
TRAVEL=${TRAVEL:-heuristic}
case "$TRAVEL" in heuristic|gsat) ;; *) fail "TRAVEL must be heuristic or gsat." ;; esac
[[ $TRAVEL == heuristic || $PLANNER == cute ]] || fail "TRAVEL=$TRAVEL needs PLANNER=cute."
SKID=${SKID:-0}
[[ $SKID == 0 || $FLEET != 1 ]] || fail "SKID=1 needs FLEET=2 or 3 (map fusion between rovers)."
SCENE=${SCENE:-main_crater}   # config/scenes/<scene>/ (MarsLab scene, rover layout, per-scene settings)
case "$FLEET" in
    1) marslab_config=configs/config_headless_$SCENE.yaml; rovers=(rover) ;;
    2) marslab_config=configs/config_headless_${SCENE}_fleet2.yaml; rovers=(rover rover2) ;;
    3) marslab_config=configs/config_headless_${SCENE}_fleet3.yaml; rovers=(rover rover2 rover3) ;;
    *) fail "FLEET must be 1, 2 or 3." ;;
esac
[[ -f thirdparty/MarsLab/$marslab_config ]] ||
    fail "No $marslab_config: config/scenes/$SCENE/ needs marslab.yaml (and fleet_$FLEET.yaml for FLEET>1); then run scripts/make_marslab_configs.py in the jazzy container."
[[ -f thirdparty/MarsLab/assets/scene/$SCENE/$SCENE.usdz ]] || fail "Scene $SCENE is not downloaded: SCENES=$SCENE scripts/setup.sh"
isaac_process='marslab/main[.]py --config configs/config_headless'
planner_process='ros2 launch /ws/exploration/envs/isaac_sim/marslab/launch/(gbplanner|cute)_marslab[.]launch[.]py'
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
isaac_home="/ws/exploration/envs/isaac_sim/marslab/$runtime_home/isaac"
isaac_user=(--user "$host_uid:$isaac_gid" --env "HOME=$isaac_home")
jazzy_user=(--user "$host_uid:$(id -g)" --env "HOME=/ws/exploration/envs/isaac_sim/marslab/$runtime_home/jazzy")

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
    --env "MARSLAB_TOPCAM=${MARSLAB_TOPCAM:-}" \
    --env "XDG_CACHE_HOME=$isaac_home/.cache" \
    --env "MARSLAB_LIVESTREAM=${LIVESTREAM:-0}" \
    --env "MARSLAB_LIVESTREAM_IP=${LIVESTREAM_IP:-}" \
    --env ISAAC_SIM_PATH=/isaac-sim \
    --workdir /ws/exploration/envs/isaac_sim/marslab/thirdparty/MarsLab \
    "$ISAAC_CT" bash -c '
        exec marslab/isaac_python.sh marslab/main.py \
            --config "$1" > /ws/exploration/envs/isaac_sim/marslab/runs/marslab.log 2>&1
    ' bash "$marslab_config"
echo "waiting for MarsLab ..."
until grep -q "Wheel parking brake engaged" runs/marslab.log 2>/dev/null; do
    sleep 5
    docker exec "$ISAAC_CT" pgrep -f "$isaac_process" >/dev/null ||
        fail "MarsLab exited during startup. See runs/marslab.log."
done
# GBPlanner warns per sample when something is off; cap the log size.
# One stack per rover; with FLEET>1 each runs in its own namespace (topics, TF) and log.
services=()
for rover in "${rovers[@]}"; do
    if [[ $FLEET == 1 ]]; then ns=''; log=$PLANNER.log; else ns=${rover}_explore; log=${PLANNER}_$rover.log; fi
    rm -f "runs/$log"
    extra=''
    [[ $PLANNER != cute ]] || extra="travel:=$TRAVEL"
    docker exec -d "${jazzy_user[@]}" --env "ODOMETRY=${ODOMETRY:-fastlio}" "$JAZZY_CT" bash -c "
        {
            $ROS2_ENV && ros2 launch '$PLANNER_LAUNCH' odometry:=\"\$ODOMETRY\" rover:=$rover ${ns:+ns:=$ns} scene:=$SCENE $extra
        } 2>&1 | head -c 200000000 > '/ws/exploration/envs/isaac_sim/marslab/runs/$log'
    "
    services+=("${ns:+/$ns}/planner_control_interface/std_srvs/automatic_planning")
done
if [[ $SKID == 1 ]]; then
    rover_list=$(IFS=,; echo "${rovers[*]}")
    # ASAN_OPTIONS only matters for a sanitizer build of skid_ws (leak report off: nodes are killed at the end)
    docker exec -d "${jazzy_user[@]}" --env "ASAN_OPTIONS=${ASAN_OPTIONS:-detect_leaks=0}" "$JAZZY_CT" bash -c "
        { $ROS2_ENV && ros2 launch /ws/exploration/envs/isaac_sim/marslab/launch/skid_marslab.launch.py rovers:=$rover_list scene:=$SCENE save_dir:=/ws/exploration/envs/isaac_sim/marslab/runs/skid; } 2>&1 | head -c 50000000 > /ws/exploration/envs/isaac_sim/marslab/runs/skid.log
    "
fi
echo "MarsLab is ready; waiting for $PLANNER to initialize ..."
sleep 20
# kReal does not run PCI's init_motion automatically. CUTE needs this initial
# motion to observe the ground in the LiDAR blind spot before building a graph.
if [[ $PLANNER == cute ]]; then
    for rover in "${rovers[@]}"; do
        if [[ $FLEET == 1 ]]; then ns=''; log=$PLANNER.log; else ns=${rover}_explore; log=${PLANNER}_$rover.log; fi
        service="${ns:+/$ns}/pci_initialization_trigger"
        echo "initializing $rover: executing the configured PCI initialization motion ..."
        for i in {1..12}; do
            docker exec "$JAZZY_CT" pgrep -f "$planner_process" >/dev/null ||
                fail "$PLANNER exited during initialization. See runs/$log."
            if docker exec "${jazzy_user[@]}" "$JAZZY_CT" bash -c "$ROS2_ENV && timeout 20 ros2 service call $service planner_msgs/srv/PciInitialization" 2>/dev/null | grep -F "success=True"; then
                break
            fi
            [[ $i != 12 ]] || fail "initialization trigger failed ($service); see runs/$log"
            sleep 5
        done
        # The service acknowledges the request before initMotion() executes.
        # Wait for PCI's completion marker before requesting automatic planning.
        init_deadline=$((SECONDS + 180))
        until grep -Fq 'initMotion() - Done' "runs/$log"; do
            docker exec "$JAZZY_CT" pgrep -f "$planner_process" >/dev/null ||
                fail "$PLANNER exited during initialization. See runs/$log."
            (( SECONDS < init_deadline )) || fail "initialization timed out for $rover; see runs/$log"
            sleep 2
        done
        echo "$rover initialization complete"
    done
fi
# The PCI service can take a while to come up; retry with a timeout instead of blocking forever.
for service in "${services[@]}"; do
    for i in {1..12}; do
        docker exec "$JAZZY_CT" pgrep -f "$planner_process" >/dev/null ||
            fail "$PLANNER exited during startup. See runs/$PLANNER*.log."
        if docker exec "${jazzy_user[@]}" "$JAZZY_CT" bash -c "$ROS2_ENV && timeout 20 ros2 service call $service std_srvs/srv/Trigger" 2>/dev/null | grep -F "success=True"; then
            break
        fi
        [[ $i != 12 ]] || fail "planner trigger failed ($service); see runs/$PLANNER*.log"
        sleep 5
    done
done
echo "exploring; scripts/stop.sh to stop"
[[ ${1:-} != --no-rviz ]] || exit 0
# The RViz layout shows the single-robot topics.
[[ $FLEET == 1 ]] || { echo "FLEET=$FLEET: RViz is not opened (single-robot layout)."; exit 0; }
if [[ -z ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]]; then
    echo "No graphical session detected. Run scripts/rviz.sh from a desktop terminal."
    exit 0
fi
echo "opening RViz ..."
exec scripts/rviz.sh 9>&-
