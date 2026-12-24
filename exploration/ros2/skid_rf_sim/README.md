# skid_rf_sim (ROS 2)

ROS 2 Jazzy port of `exploration/envs/common/ros1/skid_rf_sim`: the optional RF observer that turns simulated model
poses into directed link observations (distance-only free-space path loss by default, Sionna RT opt-in). The ROS 1
README describes the model, the worker protocol and the checks; they are unchanged here.

## What is shared with ROS 1

Installed from the ROS 1 directory, not copied:

- the ROS-free Python modules `skid_rf_sim.ipc_contract`, `scene_contract`, `gazebo_maps_contract`, ... (installed
  into the same Python package as the generated `skid_rf_sim.msg`);
- the worker `sionna_rt_worker.py` (a plain subprocess, no ROS);
- `config/*.yaml` (plain YAML, not `ros__parameters` files).

Own to this package: the two messages, `scripts/sionna_observation_node.py` (native rclpy),
`launch/observation.launch.py` and the tests.

## Run

```bash
ros2 launch skid_rf_sim observation.launch.py config:=$(ros2 pkg prefix skid_rf_sim)/share/skid_rf_sim/config/campus_fixed_anchor_three.yaml scenario:=campus
```

Arguments are those of `observation.launch` (`robot_count`, `solo`, `config`, `log_dir`, `scenario`,
`enable_test_controls`, `propagation_model` (default `$SKID_RF_MODEL` or `distance_only`), `distance_min_m`) plus
`model_poses_topic` and `model_poses_type`. Simulated time: set `use_sim_time` from the including launch file
(`SetParameter(name='use_sim_time', value=True)`).

## Differences from ROS 1

| ROS 1 | ROS 2 | Why |
| --- | --- | --- |
| Poses from `/gazebo/model_states` (`gazebo_msgs/ModelStates`) | `model_poses_type` `tf2_msgs/msg/TFMessage` (default) on `model_poses_topic` (default `/skid/model_poses`): one world-frame transform per model, `child_frame_id` = model name. `gazebo_msgs/msg/ModelStates` (default topic `/gazebo/model_states`) is still accepted when `gazebo_msgs` is installed. | Jazzy has no Gazebo Classic. `ros_gz_bridge` gives a gz world's `pose/info` as `TFMessage`. The input is adapted to the `.name`/`.pose` shape that `ipc_contract` already reads, so the contract code is unchanged. |
| Pose subscriber `queue_size=1` | depth 1, best effort | Matches reliable and best-effort publishers. |
| `rospy.get_param("~")` nested dict | Parameters declared from overrides; dotted names (`radios.robot1.model_name`) rebuilt into the same nested dict | ROS 2 has no parameter tree. |
| `rosparam load` of the config | The launch file loads the plain YAML, applies the same overrides and passes one `ros__parameters` file | Keeps the ROS 1 configs as they are; a parameter file keeps quoted strings as strings. |
| Latched status / markers | `transient_local`, reliable, depth 2 / 1 | ROS 2 equivalent of latching. |
| `time` fields | `builtin_interfaces/Time` | ROS 2 message type. |
| `rosnode` liveness check in the fault test | Node graph names | ROS 2 equivalent. |

Behaviour otherwise follows ROS 1: the same topics, node name, logs, counters, worker protocol, `SKID_SIONNA_BACKEND`
handling, and the derived `propagation_model`, `backend`, `worker_python`, `scene_id`, `config_id` set back as node
parameters. A configuration error is logged and the node keeps spinning so a broken optional observer does not stop
the simulation stack.

## Tests

`colcon test --packages-select skid_rf_sim` runs the ROS 1 package's ROS-free tests (`test_ipc_contract.py`,
`test_campus_scene.py`, `test_distance_only_worker.py`) in place, the node contract test with fake rclpy modules,
and two launch tests that start the real node and worker with synthetic poses and `/clock`. Run them on a
`ROS_DOMAIN_ID` that no simulation uses.
