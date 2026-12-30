# skid_rerun (ROS 2)

ROS 2 Jazzy port of `exploration/ros1/skid_rerun`: the live [Rerun](https://rerun.io) visualizer of an
exploration run (`SKID_RERUN=true`). Display only: it subscribes and publishes nothing. It logs on the timeline `sim`
(simulated time) to `<run folder>/skid.rrd` and, with `SKID_RERUN_CONNECT`, to a running viewer. The ROS 1 README
describes the layout, the views, the mesh cache and the viewer; all of that is unchanged here (the same entity paths,
blueprint and recording).

## What is shared with ROS 1

One copy for both, in `exploration/common/skid_rerun`: the ROS-free Python package `skid_rerun` (`frames`, `colors`,
`models`, `grids`, `markers`, `team`, `tf_tree`, `layout`) and its tests. Here it is installed with
`ament_python_install_package(... PACKAGE_DIR <common>/python/skid_rerun)`; the ROS 1 package has a link `python/` to the same folder. This package has no messages, so nothing else installs a Python package of the same
name (`skid_rf_sim` installs its modules with `install(DIRECTORY ...)` because rosidl already owns its package name).

Own to this package: `scripts/skid_rerun_logger.py` (native rclpy port of the ROS 1 script), `launch/rerun.launch.py`
and the tests.

## Run

```bash
SKID_RERUN_PYTHON=<env>/bin/python \
  ros2 launch skid_rerun rerun.launch.py scenario:=campus robot_count:=3 log_dir:=<run folder>
```

Arguments: `scenario` (required) and, as in `rerun.launch`, `robot_count` (3), `log_dir` (''), `scene_mesh` and
`scene_pose`. In ROS 1 the scene's own launch file gives the last two; ROS 2 has none, so here they default to `auto`,
worked out from `scenario` when the launch file runs: `$SKID_RERUN_SCENE_MESH`, else for `campus`, `tunnel` and `indoor` the AEDE mesh
`<vehicle_simulator share>/mesh/<scenario>/meshes/<scenario>.dae` (none if `vehicle_simulator` is not installed), else
none; the pose `[0, 0, 1]` for campus, `[-22, 92.5, 0]` for tunnel, else `[0, 0, 0]`. `scene_mesh:=''` means no
scene mesh, as in ROS 1. The environment defaults are the ROS 1 ones: `SKID_RERUN_PYTHON`
(`/opt/skid_rerun/bin/python`), `SKID_RERUN_CONNECT`, `STOP`, `SKID_RERUN_TEAM_ESTIMATE`, `SKID_RERUN_LAYOUT`,
`SKID_RERUN_CACHE` (`/skidpp_outputs/rerun_cache`), `SKID_R<n>_PLATFORM`, `SKID_R<n>_PLANNER` / `SKID_PLANNER`,
`SKID_R<n>_NAV` / `SKID_NAV`; `robot_count:=4` needs `SKID_R4_PLATFORM`.

Simulated time: set `use_sim_time` from the including launch file
(`SetParameter(name='use_sim_time', value=True)`).

### Environment

The logger needs rerun-sdk (0.46.1, the version of the viewer that opens the recordings), numpy, trimesh and
pycollada (meshes), and rclpy with the message packages. Jazzy's Python is 3.12, which rerun-sdk supports, so one
interpreter can have both: a virtual environment made with `--system-site-packages` from the system Python 3.12, with
`rerun-sdk==0.46.1 trimesh pycollada` installed and `/opt/ros/jazzy/setup.bash` and the workspace sourced. Keep the
system numpy (`python3-numpy`, 1.x) in that environment: the message packages' C extensions are built against it, so
numpy 2 (the ROS 1 `requirements.txt` pins 2.5.5 for the separate ROS 1 environment) must not shadow it. The ROS 1
requirements for `rospy` (rospkg, catkin-pkg, netifaces, ...) are not needed.

## Differences from ROS 1

| ROS 1 | ROS 2 | Why |
| --- | --- | --- |
| `rospy` node `skid_rerun_logger`, the same script on ROS 1 and ROS 2 through a rospy-like shim (ROS 1 README) | Native rclpy script `scripts/skid_rerun_logger.py`, node `skid_rerun_logger`; the callbacks run in a `SingleThreadedExecutor` thread, the logging loop in the main thread | No compatibility shim. The logging loop and every entity path, archetype and rate limit are the ROS 1 code. |
| Private parameters `~robots`, `~chase/ground`, `~platforms/robot1`, `~traversability/robot1`, ... | `robots`, `chase.ground`, `platforms.robot1`, `traversability.robot1`, ... (the same names, `/` as `.`) | ROS 2 has no parameter tree. Unset parameters are declared with the ROS 1 defaults. |
| `rerun.launch` (XML with `$(eval ...)` and `$(optenv ...)`) | `rerun.launch.py`: the same environment defaults, the arguments [above](#run); the parameters go to the node in one `ros__parameters` file; the interpreter is the node's `prefix` | `scene_mesh`/`scene_pose` defaults depend on `scenario`, so they are `auto` and resolved in an `OpaqueFunction`. A parameter file keeps an empty string a string. |
| URDF from the parameter `/<robot>/robot_description` | From the topic `/<robot>/robot_description` (`std_msgs/String`, transient_local, depth 1) | Where `robot_state_publisher` puts it in ROS 2. |
| Start poses in the world from `/gazebo/model_states` (`gazebo_msgs/ModelStates`), unsubscribed when every robot is placed | `model_poses_type` `tf2_msgs/msg/TFMessage` (default) on `model_poses_topic` (default `/skid/model_poses`): one world-frame transform per model, `child_frame_id` = model name. `gazebo_msgs/msg/ModelStates` (default topic `/gazebo/model_states`) when `gazebo_msgs` is installed. Depth 1, best effort. Unsubscribed in the same way. | Jazzy has no Gazebo Classic; the convention of `skid_rf_sim` (a gz world's `pose/info` through `ros_gz_bridge` is a `TFMessage`). The input is adapted to the `.name`/`.pose` shape the ROS 1 code reads. Display only: the chase views; the Team and robot maps never use it. |
| Latched topics: `/<robot>/coop/joined`, `/<robot>/gradient_only_premerge_active`, `/<robot>/rf_arrival_hold`, `/<robot>/skid/map_merge/state`, `/tf_static` | Subscribed transient_local (reliable) | ROS 2 equivalent of latching: the logger gets the last value when it starts late. Their ROS 2 publishers must be transient_local too (a transient_local subscription does not match a volatile publisher). |
| `queue_size=N` | QoS depth N, reliable, volatile | ROS 2 equivalent. |
| `buff_size=1 << 24` on the large topics | Nothing | No ROS 2 equivalent (the DDS layer sizes its buffers). |
| `header.stamp.to_sec()` | `sec + 1e-9 * nanosec` | `builtin_interfaces/Time`. |
| `rospy.get_time()` | The node clock in seconds (`use_sim_time` for simulated time) | ROS 2 equivalent. |
| `grid_map_msgs/GridMap`: `msg.info.header.frame_id` | `msg.header.frame_id` | The ROS 2 message moved the header. `grid_map_msgs` is optional: without it, `cute`/`art` traversability views are left out with a warning. |
| `package://` meshes resolved with `rospkg` (the package directory) | `ament_index_python` (the package's share directory) | ROS 2 resolves `package://` to the share directory. |
| `rospy.on_shutdown` writes the end marker | `main()` writes it after the loop ends (Ctrl-C or the context shuts down) | ROS 2 has no `on_shutdown` hook on a node; the node clock's last value is used if it can no longer be read. |
| `rospy.logwarn_throttle(30, ...)` | `logger.warning(..., throttle_duration_sec=30.0)` | rclpy logging. |

## Not ported

- `test/smoke/run_smoke.sh` and `test/smoke/synth_pub.py` (catkin, `roscore`): replaced by the launch test
  `test/test_smoke_launch.py`, which has the same synthetic publishers (STOP at 6 s of simulated time instead of
  30 s).
- `test/test_layout.py` is not run by `colcon test`: without rerun-sdk its module-level skip makes pytest exit with
  code 5 (no tests collected), which ctest counts as a failure. Run it in place with an interpreter that has rerun-sdk:
  `<env>/bin/python -m pytest -p no:cacheprovider exploration/common/skid_rerun/test/test_layout.py`.
- `requirements.txt` and the Rerun environment setup script: the ROS 1 environment is a separate CPython that reads
  rospy from the Noetic `PYTHONPATH`; on Jazzy see Environment above.

## Tests

`colcon test --packages-select skid_rerun` runs:

| Test | Needs | What |
| --- | --- | --- |
| `test_colors`, `test_frames`, `test_grids`, `test_markers`, `test_models`, `test_team` | numpy | The ROS 1 package's ROS-free tests, run in place (no bytecode, pytest cache in the build directory). |
| `test_logger_contract` | numpy | The ROS 2 logger with fake rclpy, message and rerun modules: topics, types, QoS depth and durability against ROS 1, parameter names, and the message-to-entity conversion (flags, RSSI, merge states and the Team map placement, odometry and URDF to the pose, chase and model entities, model poses, TF, map updates to voxel batches, planned path, GBPlanner markers and clearing, grid maps, occupancy clouds, inlet log, scan health, the end marker). |
| `test_rerun_launch_parameters` | yaml (launch for two of its tests) | The launch file's parameters for the ROS 1 arguments and environment defaults, the parameter file and the node. |
| `test_smoke_launch` (launch test) | rerun-sdk | The real logger through `rerun.launch.py` with synthetic publishers: it logs its end marker at STOP and leaves a non-empty `skid.rrd`. Skipped, with the reason printed, when neither `$SKID_RERUN_PYTHON` nor the test's Python imports `rerun`, `rclpy` and `skid_rerun`. |

Run the launch test on a `ROS_DOMAIN_ID` that no simulation uses.
