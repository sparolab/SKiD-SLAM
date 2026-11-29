# ROS 1 GBPlanner, fixed seed: load map, fixed inputs, 3 planner calls.
export ROS_MASTER_URI=http://127.0.0.1:11612 ROS_IP=127.0.0.1 GBPLANNER_SEED=${SEED:-7}
source /ws/marslab/catkin_ws/devel/setup.bash
roscore -p 11612 > /ws/marslab/runs/pe_r1_core.log 2>&1 & sleep 5
rosparam load /ws/marslab/legacy_ros1/config/gbplanner/gbplanner_config.yaml /gbplanner_node
rosparam load /ws/marslab/legacy_ros1/config/gbplanner/voxblox_sim_config.yaml /gbplanner_node
rosparam set /gbplanner_node/behavior_tree_path /ws/marslab/legacy_ros1/config/gbplanner/main_tree.xml
rosrun gbplanner gbplanner_node odometry:=/gt_odom /pointcloud:=/input_pointcloud __name:=gbplanner_node > /ws/marslab/runs/pe_r1.log 2>&1 &
python3 /ws/marslab/tests/plan_inputs_ros1.py /ws/marslab/runs/eq_elev.npz > /ws/marslab/runs/pe_r1_in.log 2>&1 &
sleep 12
rosservice call /gbplanner_node/load_map "file_path: '/ws/marslab/runs/map_ros1.vxblx'"
sleep 15
python3 /ws/marslab/tests/plan_call.py ros1 /ws/marslab/runs/plan_ros1_s${SEED:-7}.json 3
rosservice call /gbplanner_node/save_map "file_path: /ws/marslab/runs/map_after_ros1.vxblx"
for p in plan_inputs gbplanner_node rosmaster; do pkill -f $p; done
