#!/bin/bash
# SKID_TBAI_RESTART_TF_GUARD on a ROS master of its own (port 11399; no simulator, no tbai): run inside a container
# with the built workspace (/sspp_ws), e.g. docker exec <container> bash <this file>.
#   1. robot2's robot_state_publisher (tf_prefix robot2) on robot2's URDF (anymal_c.urdf.xacro, controller tbai)
#   2. a listener (as art_height_mapping) that runs throughout
#   3. tbai's fixed transforms: robot_state_publisher without a prefix on the same URDF as /robot_description,
#      which is what tbai's QuadrupedTfPublisher publishes (publishFixedTransforms("", true))
#   4. (with "guard") the supervisor's TfGuardNode
# Prints the listener's view each second; expect resolves=0 after step 3, and resolves=1 again once the guard acts.
# Exit 0 when the listener resolves at the end (with guard) or does not (without), 1 otherwise.
mode=${1:-guard}
HERE=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/noetic/setup.bash
source /sspp_ws/devel/setup.bash
set -u
export ROS_MASTER_URI=http://localhost:11399 ROS_LOG_DIR=$(mktemp -d)
roscore -p 11399 >/dev/null 2>&1 & core=$!
trap 'kill $(jobs -p) 2>/dev/null; wait 2>/dev/null; rm -rf "$ROS_LOG_DIR"' EXIT
sleep 4
urdf=$(mktemp)
xacro "$(rospack find skid_hardware)/urdf/anymal_c.urdf.xacro" controller:=tbai scout_wheels:=false sensor_namespace:=robot2 \
  lidar_hz:=10 lidar_samples:=512 lidar_type:=avia lidar_lasers:=64 lidar_vfov_deg:=22.5 enable_lio_imu:=True >"$urdf"
rosparam set /robot2/robot_description -t "$urdf"
rosparam set /robot_description -t "$urdf"
ROS_NAMESPACE=robot2 rosrun robot_state_publisher robot_state_publisher _tf_prefix:=robot2 >/dev/null 2>&1 &
sleep 2
out=$(mktemp)
python3 "$HERE/tf_guard_ros_check.py" listen 12 | tee "$out" &
lis=$!
[ "$mode" = guard ] && { python3 "$HERE/tf_guard_ros_check.py" guard 12 & }
sleep 4
echo "-- tbai (re)start: fixed transforms without a prefix"
rosrun robot_state_publisher robot_state_publisher __name:=tbai_stand_in >/dev/null 2>&1 &
wait $lis
last=$(tail -1 "$out")
rm -f "$out" "$urdf"
if [ "$mode" = guard ]; then [[ $last == *resolves=1 ]]; else [[ $last == *resolves=0 ]]; fi
r=$?
echo "mode=$mode last: $last -> $([ $r = 0 ] && echo PASS || echo FAIL)"
exit $r
