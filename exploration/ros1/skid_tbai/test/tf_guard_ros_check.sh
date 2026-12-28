#!/bin/bash
# SKID_TBAI_RESTART_TF_GUARD on a ROS master of its own (port 11399; no simulator, no tbai): run inside a container
# with the built workspace (/skidpp_ws), e.g. docker exec <container> bash <this file> [off|guard|source].
#   1. robot2's robot_state_publisher (tf_prefix robot2) on robot2's URDF (anymal_c.urdf.xacro, controller tbai)
#   2. a listener (as art_height_mapping) that runs throughout
#   3. tbai's fixed transforms, started twice (start, then a restart): robot_state_publisher without a prefix on
#      /robot_description, which is what tbai's QuadrupedTfPublisher publishes (publishFixedTransforms("", true));
#      /robot_description is robot2's URDF (off, guard) or the URDF the supervisor gives tbai with the switch on
#      (source: tbai_supervisor.tbai_urdf)
#   4. guard: the supervisor's TfGuardNode (the backstop)
# Checks at the end: the running listener resolves robot2/base_link -> robot2/velodyne (off: it must not, which is
# the GY0ilI failure), and a new /tf_static subscriber sees exactly one parent per robot2 frame (source; off: it
# must see robot2/velodyne under two parents, as in smoke12).
mode=${1:-source}
HERE=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/noetic/setup.bash
source /skidpp_ws/devel/setup.bash
set -u
export ROS_MASTER_URI=http://localhost:11399 ROS_LOG_DIR=$(mktemp -d)
roscore -p 11399 >/dev/null 2>&1 &
trap 'kill $(jobs -p) 2>/dev/null; wait 2>/dev/null; rm -rf "$ROS_LOG_DIR"' EXIT
sleep 4
urdf=$(mktemp) tbai=$(mktemp) out=$(mktemp)
xacro "$(rospack find skid_hardware)/urdf/anymal_c.urdf.xacro" controller:=tbai scout_wheels:=false sensor_namespace:=robot2 \
  lidar_hz:=10 lidar_samples:=512 lidar_type:=avia lidar_lasers:=64 lidar_vfov_deg:=22.5 enable_lio_imu:=True >"$urdf"
if [ "$mode" = source ]; then python3 "$HERE/tf_guard_ros_check.py" tbai_urdf "$urdf" >"$tbai"; else cp "$urdf" "$tbai"; fi
rosparam set /robot2/robot_description -t "$urdf"
rosparam set /robot_description -t "$tbai"
ROS_NAMESPACE=robot2 rosrun robot_state_publisher robot_state_publisher _tf_prefix:=robot2 >/dev/null 2>&1 &
sleep 2
python3 "$HERE/tf_guard_ros_check.py" listen 14 | tee "$out" &
lis=$!
[ "$mode" = guard ] && { python3 "$HERE/tf_guard_ros_check.py" guard 14 & }
sleep 3
echo "-- tbai start: fixed transforms without a prefix"
rosrun robot_state_publisher robot_state_publisher __name:=tbai_stand_in >/dev/null 2>&1 & t1=$!
sleep 3
kill -INT $t1; wait $t1 2>/dev/null
echo "-- tbai restart"
rosrun robot_state_publisher robot_state_publisher __name:=tbai_stand_in >/dev/null 2>&1 &
wait $lis
last=$(tail -1 "$out")
r=0
if [ "$mode" = off ]; then [[ $last == *resolves=0 ]] || r=1; else [[ $last == *resolves=1 ]] || r=1; fi
if [ "$mode" = source ]; then python3 "$HERE/tf_guard_ros_check.py" parents || r=1; fi
if [ "$mode" = off ]; then python3 "$HERE/tf_guard_ros_check.py" parents && r=1; fi   # the double parent itself
rm -f "$out" "$urdf" "$tbai"
echo "mode=$mode last: $last -> $([ $r = 0 ] && echo PASS || echo FAIL)"
exit $r
