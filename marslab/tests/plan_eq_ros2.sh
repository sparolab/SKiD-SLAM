# ROS 2 GBPlanner port, fixed seed: load map, fixed inputs, 3 planner calls.
export ROS_DOMAIN_ID=78 GBPLANNER_SEED=${SEED:-7}
source /opt/ros/jazzy/setup.bash; source /ws/marslab/port_ws/install/setup.bash
CFG=/ws/marslab/config/gbplanner_ros2
ros2 run gbplanner gbplanner_node --ros-args -r __node:=gbplanner_node \
  --params-file $CFG/gbplanner_config.yaml --params-file $CFG/voxblox_config.yaml -p behavior_tree_path:=$CFG/main_tree.xml \
  -r odometry:=/gt_odom -r pointcloud:=/input_pointcloud > /ws/marslab/runs/pe_r2.log 2>&1 &
python3 /ws/marslab/tests/plan_inputs_ros2.py /ws/marslab/runs/eq_elev.npz > /ws/marslab/runs/pe_r2_in.log 2>&1 &
sleep 12
ros2 service call /gbplanner_node/load_map voxblox_msgs/srv/FilePath "{file_path: '/ws/marslab/runs/map_ros1.vxblx'}"
sleep 15
python3 /ws/marslab/tests/plan_call.py ros2 /ws/marslab/runs/plan_ros2_s${SEED:-7}.json 3
ros2 service call /gbplanner_node/save_map voxblox_msgs/srv/FilePath "{file_path: /ws/marslab/runs/map_after_ros2.vxblx}"
pkill -f plan_inputs; pkill -f gbplanner_node
