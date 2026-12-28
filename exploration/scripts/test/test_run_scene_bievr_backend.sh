#!/bin/bash
# Runs run_scene.sh's odometry backend check alone (no ROS, no ports) for SKID_R2_LIO_BACKEND=bievr: refused (exit 2)
# for another robot, as a fleet-wide value, without the built node or without its config files; accepted with all of
# them; the other values are untouched by it.
H=$(cd "$(dirname "$0")/.." && pwd)
bash -n "$H/run_scene.sh" || { echo "FAIL: run_scene.sh syntax"; exit 1; }
BLOCK=$(sed -n '/^# >>> odometry backend check/,/^# <<< odometry backend check/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: block not found"; exit 1; }
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
mkdir -p "$T/ws/devel/lib/bievr_lio_ros1" "$T/ws/devel/lib/fast_lio" "$T/ws_empty" "$T/cfg"
printf '#!/bin/sh\n' > "$T/ws/devel/lib/bievr_lio_ros1/process_topics"; chmod +x "$T/ws/devel/lib/bievr_lio_ros1/process_topics"
printf '#!/bin/sh\n' > "$T/ws/devel/lib/fast_lio/fastlio_mapping"; chmod +x "$T/ws/devel/lib/fast_lio/fastlio_mapping"
printf 'topics: {}\n' > "$T/cfg/sensor.yaml"; printf 'max_num_threads: 2\n' > "$T/cfg/params.yaml"
fail=0
check() {  # expected-rc expected-stderr-pattern env...
  local want=$1 pattern=$2; shift 2
  local err; err=$(cd "$H/.." && env -i PATH="$PATH" SKID_SOLO= "$@" bash -c "$BLOCK" 2>&1 >/dev/null); local rc=$?
  if [ "$rc" != "$want" ] || { [ -n "$pattern" ] && ! grep -q "$pattern" <<< "$err"; }; then
    echo "FAIL: $* -> rc $rc, want $want ($pattern): $err"; fail=1
  else echo "ok: $* -> $rc"; fi
}
AVIA="SKID_R2_PLATFORM=anymal_c SKID_R2_LIDAR=avia"
check 0 ""
check 0 "" SKID_LIO_BACKEND=gt SKID_R2_LIO_BACKEND=gt
check 2 "must be gt, fastlio, kissicp or kissimu (an ANYmal C also bievr)" SKID_R2_LIO_BACKEND=bievrx
check 2 "SKID_R1_LIO_BACKEND must be gt, fastlio, kissicp or kissimu\.$" SKID_R1_LIO_BACKEND=bievrx
check 2 "an ANYmal C only" SKID_R1_LIO_BACKEND=bievr
check 2 "an ANYmal C only" SKID_R3_LIO_BACKEND=bievr
check 2 "SKID_R1_LIO_BACKEND=bievr: .*an ANYmal C only" SKID_LIO_BACKEND=bievr   # never a fleet-wide value
check 2 "no BIEVR-LIO node" SKID_R2_LIO_BACKEND=bievr $AVIA SKID_WS="$T/ws_empty"
check 2 "setup_bievr_lio.sh, then catkin build bievr_lio_ros1" SKID_R2_LIO_BACKEND=bievr $AVIA SKID_WS="$T/ws_empty"
# the default workspace: refused where it has no BIEVR-LIO node, accepted where it has one (the full image)
if [ -x /skidpp_ws/devel/lib/bievr_lio_ros1/process_topics ]; then
  check 0 "" SKID_R2_LIO_BACKEND=bievr $AVIA SKID_WS=
else
  check 2 "no BIEVR-LIO node (/skidpp_ws/devel/lib/bievr_lio_ros1/process_topics)" SKID_R2_LIO_BACKEND=bievr $AVIA SKID_WS=
fi
check 2 "no BIEVR-LIO sensor config for the os1 LiDAR" SKID_R2_LIO_BACKEND=bievr SKID_R2_PLATFORM=anymal_c SKID_R2_LIDAR=os1 SKID_WS="$T/ws"
check 2 "no BIEVR-LIO sensor config for the avia LiDAR ($T/none.yaml" SKID_R2_LIO_BACKEND=bievr $AVIA SKID_WS="$T/ws" SKID_BIEVR_SENSOR_CONFIG="$T/none.yaml"
check 2 "no BIEVR-LIO parameter file at SKID_BIEVR_PARAMS=$T/none.yaml" SKID_R2_LIO_BACKEND=bievr $AVIA SKID_WS="$T/ws" SKID_BIEVR_PARAMS="$T/none.yaml"
check 0 "" SKID_R2_LIO_BACKEND=bievr $AVIA SKID_WS="$T/ws"
check 0 "" SKID_R2_LIO_BACKEND=bievr $AVIA SKID_WS="$T/ws" SKID_BIEVR_SENSOR_CONFIG="$T/cfg/sensor.yaml" SKID_BIEVR_PARAMS="$T/cfg/params.yaml"
check 0 "" SKID_R1_LIO_BACKEND=gt SKID_R2_LIO_BACKEND=bievr SKID_R3_LIO_BACKEND=gt $AVIA SKID_WS="$T/ws" SKID_R2_RELEVEL=on
# the default mix is untouched: fastlio on robot2 needs only FAST-LIO
check 0 "" SKID_R2_LIO_BACKEND=fastlio $AVIA SKID_WS="$T/ws"
check 2 "no FAST-LIO build" SKID_R2_LIO_BACKEND=fastlio $AVIA SKID_WS="$T/ws_empty"
# a robot that is not launched is not checked for its backend's files (as the other backends)
check 0 "" SKID_R2_LIO_BACKEND=bievr SKID_ROBOT_COUNT=1 SKID_WS="$T/ws_empty"
# a fleet of four (n_robots from the scene profile): robot4 is checked by its platform like the others
FOUR="n_robots=4 SKID_ROBOT_COUNT=4 $AVIA SKID_R4_PLATFORM=scout SKID_R4_LIDAR=os1"
check 0 "" $FOUR SKID_R4_LIO_BACKEND=fastlio SKID_WS="$T/ws"
check 2 "SKID_R4_LIO_BACKEND=fastlio: no FAST-LIO build" $FOUR SKID_R4_LIO_BACKEND=fastlio SKID_WS="$T/ws_empty"
check 2 "an ANYmal C only (robot4: scout)" $FOUR SKID_R4_LIO_BACKEND=bievr SKID_WS="$T/ws"
exit $fail
