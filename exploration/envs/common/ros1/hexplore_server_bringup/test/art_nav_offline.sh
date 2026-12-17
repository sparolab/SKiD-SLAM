#!/usr/bin/env bash
# art_nav_offline.sh OUT_DIR [test arguments]: offline test of the ART navigation layer (art_nav_offline_check.py)
# on a private ROS master. HEX_WS: the built workspace (default /hexplore_ws); ART_TEST_PORT: master port (21931).
out=$1; shift
here=$(cd "$(dirname "$0")" && pwd)
port=${ART_TEST_PORT:-21931}
mkdir -p "$out"
export PYTHONDONTWRITEBYTECODE=1 ROS_MASTER_URI=http://127.0.0.1:$port ROS_IP=127.0.0.1 DISABLE_ROS1_EOL_WARNINGS=1
export ROS_LOG_DIR=$(mktemp -d /tmp/art_offline_roslog.XXXXXX)
source "${HEX_WS:-/hexplore_ws}/devel/setup.bash"
rm -f "$out/robot1_art_nav.jsonl"
roslaunch --port=$port "$here/art_nav_offline.launch" log_dir:="$out" ${ART_TEST_LAUNCH_ARGS:-} > "$out/launch.log" 2>&1 &
launch=$!
sleep 6
python3 "${ART_TEST_SCRIPT:-$here/art_nav_offline_check.py}" --out "$out" "$@" > "$out/test.log" 2>&1
code=$?
kill -INT $launch; wait $launch 2>/dev/null
rm -rf "$ROS_LOG_DIR"
grep -E "^(ok|FAIL|PASSED|FAILED)" "$out/test.log" | cut -c1-200
exit $code
