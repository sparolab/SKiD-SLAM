#!/usr/bin/env bash
# test_drone_lines.sh REFERENCE_BRIDGE OUT   needs the built workspace, no simulator: the stand-in flies the drone along a fixed path twice,
#   1. 40 lines, the bridge and the input gate exactly as in the odometry tests (REFERENCE_BRIDGE: that bridge's folder with scripts/ and src/)
#   2. 70 lines, the launch of the runs with the drone's whole stack
# and compare_drone_lines.py compares what odometry and registration got.
set -u
HERC=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd); REF=$(readlink -f "$1"); mkdir -p "$2"; OUT=$(cd "$2" && pwd); SECONDS_REC=${SECONDS_REC:-20}
export ROS_IP=127.0.0.1 ROS_LOG_DIR=$OUT/ros_logs PYTHONDONTWRITEBYTECODE=1 HERCULES_PORT=41461; pids=()
end() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 3; for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null; done; pids=(); }
trap end EXIT
stand_in() { python3 "$HERC/test/stand_in_simulator.py" --map "$HERC/maps/wiring.json" --port $HERCULES_PORT --rtf "${RTF:-0.5}" --scripted --drone-channels "$1" > "$OUT/stand_in_$1.log" 2>&1 & pids+=($!); sleep 2; }
# 1. reference
export ROS_MASTER_URI=http://127.0.0.1:11731
roscore -p 11731 > "$OUT/core.log" 2>&1 & pids+=($!); sleep 3; rosparam set use_sim_time true; rosparam set /sequential_scout_spawner/robot3_ready true
python3 "$HERC/test/drone_input_recorder.py" "$OUT/reference.json" "$SECONDS_REC" /robot3/velodyne_points /robot3/fastlio/points /robot3/fastlio/imu & R=$!
rosrun skid_exploration fastlio_cloud_filter __name:=fastlio_cloud_filter __ns:=/robot3 _input_topic:=/robot3/velodyne_points _output_topic:=/robot3/fastlio/points \
  _input_imu_topic:=/robot3/imu/data _output_imu_topic:=/robot3/fastlio/imu _spawn_ready_param:=/sequential_scout_spawner/robot3_ready _minimum_spawn_settle_duration_s:=3.0 \
  _initial_stationary_duration_s:=1.0 _initial_acceleration_tolerance_mps2:=0.5 _initial_angular_speed_max_radps:=0.05 _startup_min_specific_force_mps2:=1.0 \
  _stationary_check:=variation _maximum_initial_imu_gap_s:=0.05 _maximum_source_age_s:=0.5 _self_filter_radius_m:=0.8 _mount_roll_rad:=0.0 _require_beam_status:=true \
  _output_frame:=robot3/velodyne > "$OUT/reference_gate.log" 2>&1 & pids+=($!)
sleep 1; stand_in 40
PYTHONPATH="$REF/src:$PYTHONPATH" python3 "$REF/scripts/hercules_bridge_node.py" __name:=hercules_bridge _port:=$HERCULES_PORT > "$OUT/reference_bridge.log" 2>&1 & pids+=($!)
wait $R; end
# 2. the launch of the runs
export ROS_MASTER_URI=http://127.0.0.1:11732 SKID_SOLO=robot3
ROOT=$(cd "$HERC/../../.." && pwd); source "$HERC/settings.sh"; hercules_settings || exit 2
stand_in 70; mkdir -p "$OUT/run"
roslaunch --port=11732 hercules_bridge hercules_three.launch log_dir:="$OUT/run" task_time_limit_s:=10000 task_distance_limit_m:=10000 > "$OUT/launch.log" 2>&1 & pids+=($!)
for _ in $(seq 30); do sleep 1; rosparam get /use_sim_time > /dev/null 2>&1 && break; done
python3 "$HERC/test/drone_input_recorder.py" "$OUT/wide.json" "$SECONDS_REC" --chain /robot3/odometry_lidar/points /robot3/fastlio/points /robot3/fastlio/imu
end
python3 "$HERC/test/compare_drone_lines.py" "$OUT/reference.json" "$OUT/wide.json"
