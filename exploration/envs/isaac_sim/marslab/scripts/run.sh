#!/usr/bin/env bash
# Start MarsLab (Isaac Sim, headless) with FLEET rovers of ROBOT (or the robots of FLEET_ROBOTS) in SCENE and wait until
# they are ready; the exploration stacks are started by scripts/explore.sh. Options: config/run.yaml, CONFIG=<file>, or
# environment variables (FLEET=3 SCENE=mars_base scripts/run.sh; FLEET_ROBOTS=perseverance,h1,h1 scripts/run.sh).
# Rover placement per scene and fleet size: config/scenes/<scene>/fleet_<n>.yaml. LIVESTREAM=1 streams the viewport over WebRTC.
set -euo pipefail

fail() {
    printf '%s\n' "$1" >&2
    exit 1
}

source "$(dirname "$0")/env.sh"
cd "$WS"
mkdir -p runs
exec 9>runs/run.lock
flock -n 9 || fail "MarsLab startup is already in progress."

docker start "$ISAAC_CT" "$JAZZY_CT" >/dev/null
[[ "$FLEET" =~ ^[123]$ ]] || fail "fleet must be 1, 2 or 3."
[[ -f thirdparty/MarsLab/assets/scene/$SCENE/$SCENE.usdz ]] || fail "Scene $SCENE is not downloaded: SCENES=$SCENE scripts/setup.sh"
if docker exec "$ISAAC_CT" pgrep -f "$SIM_PROCESS" >/dev/null; then
    fail "MarsLab is already running. Use scripts/stop.sh before restarting."
fi
[[ ! $FLEET_ROBOTS =~ h1 || -f ../../../sharp/humanoid/policies/h1_rough.pt ]] || fail "No walking policy: run exploration/sharp/humanoid/h1_policy.sh"
# MarsLab's config for this run and the program that runs it (MarsLab's main.py, or isaac/fleet_main.py with humanoids).
program=$(python3 scripts/make_run_config.py "$SCENE" "$FLEET_ROBOTS") || fail "could not write the MarsLab config"
# Clean up orphaned nodes that survived a previous launch.
scripts/stop.sh >/dev/null 2>&1 || true

host_uid=$(id -u)
runtime_home="runs/home-$host_uid"
mkdir -p "$runtime_home/isaac" "$runtime_home/jazzy"

# Isaac Sim's installation directory is accessible to its image group.
isaac_gid=$(docker exec "$ISAAC_CT" stat -c %g /isaac-sim)
isaac_home="/ws/exploration/envs/isaac_sim/marslab/$runtime_home/isaac"
isaac_user=(--user "$host_uid:$isaac_gid" --env "HOME=$isaac_home")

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
docker exec -d "${isaac_user[@]}" ${DDS_PROFILE:+--env "FASTRTPS_DEFAULT_PROFILES_FILE=$DDS_PROFILE"} \
    --env "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" \
    --env "LIDAR_SOURCE=$LIDAR_SOURCE" \
    --env "MARSLAB_TOPCAM=${MARSLAB_TOPCAM:-}" \
    --env "CAPTURE=${CAPTURE:-}" \
    --env "XDG_CACHE_HOME=$isaac_home/.cache" \
    --env "MARSLAB_LIVESTREAM=${LIVESTREAM:-0}" \
    --env "MARSLAB_LIVESTREAM_IP=${LIVESTREAM_IP:-}" \
    --env ISAAC_SIM_PATH=/isaac-sim \
    --workdir /ws/exploration/envs/isaac_sim/marslab/thirdparty/MarsLab \
    "$ISAAC_CT" bash -c '
        exec marslab/isaac_python.sh $1 > /ws/exploration/envs/isaac_sim/marslab/runs/marslab.log 2>&1
    ' bash "$program"
echo "MarsLab starting: $SCENE, $FLEET_ROBOTS (log: runs/marslab.log) ..."
until grep -q "Wheel parking brake engaged\|Fleet ready" runs/marslab.log 2>/dev/null; do
    sleep 5
    docker exec "$ISAAC_CT" pgrep -f "$SIM_PROCESS" >/dev/null ||
        fail "MarsLab exited during startup. See runs/marslab.log."
done
echo "MarsLab is ready: scripts/explore.sh [TAG] [SIM_S] to explore, scripts/stop.sh to stop."
