#!/usr/bin/env bash
# One closed-loop trial: fresh MarsLab, planner stack (ros1 = original via relay, ros2 = port), 250 sim s.
# Usage: tests/closed_loop.sh <ros1|ros2> <tag>
set -u
V=$1; TAG=$2; DUR=${DUR:-250}
cd "$(dirname "$0")/.."; source scripts/env.sh
OUT=runs/cl_${V}_${TAG}; mkdir -p $OUT
bash legacy_ros1/stop_ros1.sh >/dev/null 2>&1; bash scripts/stop.sh >/dev/null 2>&1
docker exec -i "$ISAAC_CT" bash -s <<'IN' >/dev/null 2>&1
for p in marslab/main.py ros2_side.py; do pkill -9 -f "$p"; done
IN
docker exec -i "$JAZZY_CT" bash -s <<'IN' >/dev/null 2>&1
for p in "ros2 launch" gbplanner_node pci_general_ros_node nodes/marslab_adapter.py nodes/elevation_map.py nodes/follower.py nodes/lidar_rt.py cl_metrics; do pkill -9 -f "$p"; done
IN
sleep 5; rm -f runs/marslab.log
if [ "$V" = ros1 ]; then
  bash legacy_ros1/run_ros1.sh > $OUT/run.log 2>&1
else
  docker exec -d "$ISAAC_CT" bash -lc "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; cd /ws/marslab/thirdparty/MarsLab && ISAAC_SIM_PATH=/isaac-sim marslab/isaac_python.sh marslab/main.py --config configs/config_headless.yaml > /ws/marslab/runs/marslab.log 2>&1"
  until grep -q "Wheel parking brake engaged" runs/marslab.log 2>/dev/null; do sleep 5; done
  docker exec -d "$JAZZY_CT" bash -lc "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source /opt/ros/jazzy/setup.bash; source /ws/marslab/port_ws/install/setup.bash; ros2 launch /ws/marslab/launch/gbplanner_marslab.launch.py 2>&1 | head -c 200000000 > /ws/marslab/$OUT/gbplanner.log"
  sleep 30
  docker exec "$JAZZY_CT" bash -lc "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source /opt/ros/jazzy/setup.bash; source /ws/marslab/port_ws/install/setup.bash; ros2 service call /planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger" > $OUT/run.log 2>&1
fi
docker exec "$JAZZY_CT" bash -lc "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source /opt/ros/jazzy/setup.bash; python3 /ws/marslab/tests/closed_loop_metrics.py $DUR /ws/marslab/$OUT/metrics.json" | tee -a $OUT/run.log
if [ "$V" = ros1 ]; then
  cp runs/gbplanner.log $OUT/gbplanner.log
  docker exec "$NOETIC_CT" bash -lc "$ROS1_ENV; rosservice call /gbplanner_node/save_map \"file_path: /ws/marslab/$OUT/map.vxblx\"" >/dev/null
else
  docker exec "$JAZZY_CT" bash -lc "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source /opt/ros/jazzy/setup.bash; source /ws/marslab/port_ws/install/setup.bash; ros2 service call /gbplanner_node/save_map voxblox_msgs/srv/FilePath \"{file_path: /ws/marslab/$OUT/map.vxblx}\"" >/dev/null
fi
sleep 3
OBS=$(docker exec "$JAZZY_CT" bash -lc "/opt/rbenv/bin/python /ws/marslab/tests/compare_vxblx.py /ws/marslab/$OUT/map.vxblx /ws/marslab/$OUT/map.vxblx" | grep observed | awk '{print $5}')
echo "$V $TAG observed_voxels $OBS plans $(grep -c 'Best path:  size' $OUT/gbplanner.log) no_feasible $(grep -c 'No feasible' $OUT/gbplanner.log)" | tee -a $OUT/run.log
