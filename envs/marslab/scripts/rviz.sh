#!/usr/bin/env bash
# Show MarsLab and CUTE's 2.5D traversability map on the current desktop.
# Prefer host Jazzy; otherwise use the existing Jazzy container (host networking).
set -eo pipefail
source "$(dirname "$0")/env.sh"

if [[ $# -gt 1 ]]; then
    echo "Usage: scripts/rviz.sh [layout.rviz]" >&2
    exit 2
fi
layout=${1:-$WS/config/rviz/marslab.rviz}
layout=$(realpath "$layout")
[[ -r $layout ]] || { echo "RViz layout not found: $layout" >&2; exit 1; }
export ROS_DOMAIN_ID

if [[ -r /opt/ros/jazzy/setup.bash ]]; then
    source /opt/ros/jazzy/setup.bash
    exec rviz2 -d "$layout" --ros-args -p use_sim_time:=true
fi

[[ -n ${DISPLAY:-} ]] || {
    echo "Open scripts/rviz.sh from an X11/XWayland desktop terminal (DISPLAY is unset)." >&2
    exit 1
}
docker exec "$JAZZY_CT" test -x /opt/ros/jazzy/bin/rviz2 || {
    echo "Install ros-jazzy-rviz2 and ros-jazzy-grid-map-rviz-plugin in $JAZZY_CT." >&2
    exit 1
}
rviz_user="$(id -u):$(id -g)"
rviz_tmp=$(docker exec --user "$rviz_user" "$JAZZY_CT" mktemp -d /tmp/marslab-rviz.XXXXXX)
trap 'docker exec --user "$rviz_user" "$JAZZY_CT" rm -rf "$rviz_tmp" >/dev/null 2>&1 || true' EXIT
docker exec -i --user "$rviz_user" "$JAZZY_CT" sh -c 'cat > "$1"' sh "$rviz_tmp/layout.rviz" < "$layout"

# Forward only this user's X11 cookie, without changing the server's access rules.
auth=${XAUTHORITY:-${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/gdm/Xauthority}
[[ -r $auth ]] || auth="$HOME/.Xauthority"
display_env=(--env "DISPLAY=$DISPLAY" --env QT_X11_NO_MITSHM=1)
if [[ -r $auth ]]; then
    docker exec -i --user "$rviz_user" "$JAZZY_CT" sh -c 'umask 077; cat > "$1"' sh "$rviz_tmp/Xauthority" < "$auth"
    display_env+=(--env "XAUTHORITY=$rviz_tmp/Xauthority")
fi
docker exec --user "$rviz_user" "${display_env[@]}" \
    --env "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" --env "ROS_LOG_DIR=$rviz_tmp/log" \
    --env "LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}" \
    "$JAZZY_CT" bash -c '
        source /opt/ros/jazzy/setup.bash
        exec rviz2 -d "$1" --ros-args -p use_sim_time:=true
    ' bash "$rviz_tmp/layout.rviz"
