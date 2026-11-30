#!/usr/bin/env bash
# Offline odometry check: replay a MarsLab bag (IMU, FAST-LIO-format LiDAR, /gt_odom, /clock) into SOLiD's
# FAST-LIO SLAM (FAST-LIO + solid_node, skid_ws) and KISS-ICP and compare FAST-LIO, the loop-closed SOLiD pose and
# KISS-ICP with ground truth (tools/odometry/odom_eval.py).
# Usage (host): tools/odometry/replay.sh TAG [BAG] [FASTLIO_YAML] [KISS_YAML] [RATE]
# Record the bag with: ros2 bag record /rover/imu /rover/lidar/points_rt /gt_odom /clock /tf_static
# while nodes/lidar_rt.py runs. Results: runs/lio_eval/TAG_{fastlio,kiss}.txt
set -uo pipefail
source "$(dirname "$0")/../../scripts/env.sh"; cd "$WS"
TAG=$1; BAG=${2:-/ws/exploration/envs/isaac_sim/marslab/runs/lio_bag}; FY=${3:-/ws/exploration/envs/isaac_sim/marslab/config/fastlio/fast_lio_marslab.yaml}
KY=${4:-/ws/exploration/envs/isaac_sim/marslab/config/odometry/kiss_marslab.yaml}; RATE=${5:-3}
E="export ROS_DOMAIN_ID=77; source /opt/ros/jazzy/setup.bash; source /ws/exploration/envs/isaac_sim/marslab/odom_ws/install/setup.bash; source /ws/exploration/envs/isaac_sim/marslab/skid_ws/install/setup.bash"
kill_replay() { docker exec "$JAZZY_CT" bash -c 'for p in fastlio_mapping solid_node imu_reliable.py kiss_icp_node odom_eval.py "ros2 bag play" static_transform_publisher; do pkill -9 -f "$p"; done' >/dev/null 2>&1; }
kill_replay; docker exec "$JAZZY_CT" mkdir -p /ws/exploration/envs/isaac_sim/marslab/runs/lio_eval
docker exec -d "$JAZZY_CT" bash -c "$E; ros2 run tf2_ros static_transform_publisher --x 0.45 --y 0.25 --z 2.2 --frame-id Body_Chassis --child-frame-id lidar_link --ros-args -p use_sim_time:=true > /dev/null 2>&1"
docker exec -d "$JAZZY_CT" bash -c "$E; python3 /ws/exploration/envs/isaac_sim/marslab/nodes/imu_reliable.py --ros-args -p use_sim_time:=true > /dev/null 2>&1"   # FAST-LIO wants a reliable IMU
docker exec -d "$JAZZY_CT" bash -c "$E; ros2 run fast_lio fastlio_mapping --ros-args --params-file $FY -p use_sim_time:=true -p common.lid_topic:=/rover/lidar/points_rt -p common.imu_topic:=/rover/imu_reliable -r /Odometry:=/fastlio/odometry > /ws/exploration/envs/isaac_sim/marslab/runs/lio_eval/${TAG}_fastlio.log 2>&1"
docker exec -d "$JAZZY_CT" bash -c "$E; ros2 run solid_ros solid_node --ros-args -p use_sim_time:=true -p config:=/ws/exploration/envs/isaac_sim/marslab/config/fastlio/solid_marslab.yaml -r cloud:=/rover/lidar/points_rt -r odom:=/fastlio/odometry > /ws/exploration/envs/isaac_sim/marslab/runs/lio_eval/${TAG}_solid.log 2>&1"
docker exec -d "$JAZZY_CT" bash -c "$E; ros2 run kiss_icp kiss_icp_node --ros-args --params-file $KY -p use_sim_time:=true -r pointcloud_topic:=/rover/lidar/points_rt > /ws/exploration/envs/isaac_sim/marslab/runs/lio_eval/${TAG}_kiss.log 2>&1"
for s in fastlio solid kiss; do
  docker exec -d "$JAZZY_CT" bash -c "$E; python3 /ws/exploration/envs/isaac_sim/marslab/tools/odometry/odom_eval.py /$s/odometry /ws/exploration/envs/isaac_sim/marslab/runs/lio_eval/${TAG}_$s.txt"
done
sleep 8
timeout 3600 docker exec "$JAZZY_CT" bash -c "$E; ros2 bag play $BAG -r $RATE --topics /rover/imu /rover/lidar/points_rt /gt_odom /clock > /dev/null 2>&1"
sleep 5
docker exec "$JAZZY_CT" pkill -INT -f odom_eval.py; sleep 2; kill_replay
for s in fastlio solid kiss; do echo "== $TAG $s"; tail -2 "runs/lio_eval/${TAG}_$s.txt"; done
