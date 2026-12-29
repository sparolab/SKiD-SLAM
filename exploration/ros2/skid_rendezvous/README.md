# skid_rendezvous (ROS 2)

ROS 2 Jazzy port of `exploration/ros1/skid_rendezvous`: RSSI-gradient exploration before the maps are
merged. It has the same library and nodes with the same names, topics, parameters and logs:

| Target | What it is |
| --- | --- |
| `rssi_gradient_policy` (library) | RSSI gradient estimation, the RSSI grid, local gradient paths, the active-merge policy |
| `rssi_gradient_exploration_node` (node `rssi_gradient_exploration`) | The C++ policy owner: one robot (`robot_id`), the fleet (`robot_ids`) or the independent mission (`independent_rssi`) |
| `rssi_planner_inlet_node` (node `rssi_planner_inlet`) | RSSI inlet of a GBPlanner 3 / CUTE robot: the cue contract, TARE's arrival judge, the return to the arrival point, the whole-team hold and wait |

The ROS 1 README and header comments describe the behaviour. It is unchanged here.

## What is shared with ROS 1

These files are one copy for ROS 1 and ROS 2 in `exploration/common/skid_rendezvous` (`SKID_COMMON` in
`CMakeLists.txt`), compiled from there by both packages:

- `src/rssi_gradient.cpp`, `src/rssi_grid.cpp`, `src/gradient_paths.cpp` (ROS-free);
- every header in its `include/skid_rendezvous/` (the ROS 1 package keeps `active_merge_policy.hpp`,
  `own_merge_check.hpp` and `fleet_merge_evidence.hpp`; the last is read in place from there);
- the ROS-free gtests `test_rssi_gradient`, `test_rssi_grid`, `test_rssi_viewpoint_cue`, `test_gradient_paths`,
  `test_experiment_controls`, `test_controller_log_guard`, `test_rssi_anchor_fit`, `test_whole_team_hold`,
  `test_wait_excursion`.

TARE's `rf_arrival_state.h` and `rssi_viewpoint_scoring.h` are read from `exploration/common/skid_rendezvous/include`,
the same path the ROS 1 package uses.

This package has its own ROS 2 copies of the files that use ROS 1 messages or `ros::Time`:

| ROS 2 file | ROS 1 file | Change |
| --- | --- | --- |
| `include/skid_rendezvous/active_merge_policy.hpp` | same name | Uses the ROS 2 `skid_msgs::msg` messages. It keeps the ROS 1 name on purpose: the ROS 1 `fleet_merge_evidence.hpp`, read in place, includes it, and this package's `include/` comes first in the include path (`BEFORE`). |
| `src/active_merge_policy.cpp` | same name | ROS 2 messages; `toSec`, `isZero`, `<` and `>` on stamps use `stamp.hpp` |
| `include/skid_rendezvous/own_merge_check.hpp` | same name | ROS 2 `CommergeMapMergeState`; `toSec` uses `stamp.hpp` |
| `include/skid_rendezvous/stamp.hpp` | (new) | The `ros::Time` operations on `builtin_interfaces/Time`, with ROS 1 arithmetic |
| `src/rssi_gradient_exploration_node.cpp` | same name | Native rclcpp node. The header comment lists the differences. |
| `src/rssi_planner_inlet_node.cpp` | same name | Native rclcpp node. The header comment lists the differences. |
| `test/test_active_merge_policy.cpp` | same name | The same tests on ROS 2 messages; `ros::Time` is replaced by `stamp.hpp` |

## Differences from ROS 1

| ROS 1 | ROS 2 | Why |
| --- | --- | --- |
| Latched publishers (`advertise(..., queue, true)`): `rssi_gradient/status`, `start_exploration`, `final_stop`, `rssi_gradient/<robot>/markers`, `rssi_gradient/selected_path`, `rssi_viewpoint_cue`, `rssi_anchor_estimate`, `gradient_only_premerge_active`, `/fleet/map_merge/registration_locked`, `/fleet/mtare/gradient_retired`; inlet: `gbplanner/rssi_cue`, `rssi_guidance_active`, `rf_arrival_hold`, `rssi_post_join_guidance` | QoS `transient_local`, depth = ROS 1 queue size, reliable | ROS 2 has no latching. A late subscriber gets the last value only if it also asks for `transient_local`. |
| Queue sizes of `advertise` / `subscribe` | QoS depth (keep last), reliable, volatile | ROS 2 equivalent |
| Private parameters `~name` | Node parameters `name` | Every name is the same. ROS 1 used no `a/b` private names here. |
| Parameters of other nodes read by `rssi_gradient_exploration`: `/official_commerge_server/minimum_kiss_inliers`, `/<robot>/aerial_mode`, `/<robot>/pathFollower/sensorOffsetX`, `.../sensorOffsetY`, `.../observationEnabled`, `/run_id` | Parameters of this node: `official_commerge_server.minimum_kiss_inliers`, `<robot>.aerial_mode`, `<robot>.pathFollower.sensorOffsetX`, `<robot>.pathFollower.sensorOffsetY`, `<robot>.pathFollower.observationEnabled`, `run_id` (string) | ROS 2 has no global parameter server. A launch file passes the same values to this node. The defaults are unchanged. |
| `touch_dbm` (gradient node); `rf_arrival_hold_dbm`, `rf_arrival_touch_dbm` (inlet): read as a string (empty = off), or as a number | Declared with dynamic typing: a string (empty = off) or a number | Keeps both ROS 1 forms in one ROS 2 parameter |
| A double parameter given as an integer (YAML `5`) | Accepted (dynamic typing, converted to double) | ROS 1 accepted it. A plain ROS 2 double parameter would reject it. |
| `ros::Time::now().toSec()`, `stamp.toSec()` | `sec + 1e-9 * nsec` of the node clock or the stamp (`rosSec`, `stampSec`) | Same arithmetic as ROS 1, so every time comparison falls as in ROS 1. rclcpp's `seconds()` computes `1e-9 * ns`, which can differ in the last bit. |
| `stamp.fromSec(x)`, `ros::Time(x)`; `isZero()`, `<`, `>` on stamps | `stampFromSec(x)` (floor of the seconds, rounded nanoseconds, throws on a negative value as ROS 1 does); `stampIsZero`, `stampBefore` | No `ros::Time` on ROS 2 messages (`builtin_interfaces/Time`) |
| `ros::Duration(.6)` (marker lifetime) | `rclcpp::Duration::from_seconds(.6)` | ROS 2 type |
| `ros::WallTime` (`computation_wall_s`) | `std::chrono::system_clock` | Wall clock as in ROS 1. The value is only logged. |
| `n_.createTimer(0.2 s / 0.1 s)` on ROS time | `rclcpp::create_timer` on the node clock | Follows `/clock` with `use_sim_time`, as ROS 1 timers followed sim time |
| `ros::spin()` (one thread) | `rclcpp::spin()` (single-threaded executor) | Same threading. Neither node used an `AsyncSpinner`. |
| `publish()` on a publisher the node never advertised (for example `gradient_nominal_waypoint` in independent mode, `premerge_active_publisher` outside gradient-only mode): no effect | `send()` skips a null publisher | Same behaviour. Calling `publish` through a null `shared_ptr` would crash. |
| `ros::TransportHints().tcpNoDelay()` on the inlet's `state_estimation` | Not set | No ROS 2 equivalent. The DDS default is used. |
| `ROS_WARN`, `ROS_WARN_STREAM`, `ROS_WARN_THROTTLE(30, ...)` | `RCLCPP_WARN`, `RCLCPP_WARN_STREAM`, `RCLCPP_WARN_THROTTLE(logger, clock, 30000, ...)` | ROS 2 logging. The throttle uses the node clock. |
| Exception in the constructor (for example `enabled` false, `log_dir` empty): `ROS_FATAL`, exit code 1 | `RCLCPP_FATAL`, exit code 1 | Same behaviour |
| `skid_msgs/Commerge*`, `skid_msgs/PoseReferenceStatus`, `skid_rf_sim/SionnaLinkObservation`, `skid_aerial_navigation/AerialStatus` (ROS 1) | The ROS 2 messages of `skid_msgs`, `skid_rf_sim` and `skid_aerial_navigation` (`exploration/ros2/`) | The same messages. `time` is `builtin_interfaces/Time`. `skid_aerial_navigation` (ROS 2) contains only the messages. |
| `install(DIRECTORY include/...)` | Headers not installed | There is no ROS 2 consumer yet. `skid_coop` reads `wait_excursion.hpp` from the common directory. |

## Not ported

| ROS 1 part | Why it is not here |
| --- | --- |
| `test/test_own_merge_check.cpp` | It builds the merge state with `skid_slam/merge_state.hpp` (`ros1/include/skid_slam`). That header is ROS 1 code (`ros::Time`, ROS 1 messages) and has no ROS 2 twin yet. The check itself (`own_merge_check.hpp`) is ported and is used by the node. |
| `test/test_rssi_viewpoint_cue_ros.py`, `test_gradient_only_premerge_ros.py`, `test_registration_motion_ros.py` | They start a private `roscore` and replay recorded fixtures (`--rf-fixture`, saved runs) into the node. `test/test_rssi_gradient_exploration_launch.py` covers the node's RF admission, arrival sample, release and source-contract failure on synthetic inputs. Porting the fixture replays needs the recorded fixtures and is left for later. |
| `test/rssi_planner_inlet_offline.py` | It uses `rospy`, a private `roscore` and `gbplanner_robot_bridge.py` (ROS 1, `skid_exploration`). `test/test_rssi_planner_inlet_launch.py` covers its first part: cue forwarding, the hold and the end of the pre-merge phase. The bridge, team and whole-team cases wait for the ROS 2 bridge. |
| Launch files | The ROS 1 package has none. The nodes are started by `skid_exploration` (`rssi_gradient_exploration.launch`, `gbplanner_rssi.launch`), which is not ported yet. |

## Tests

```bash
colcon build --packages-up-to skid_rendezvous
colcon test --packages-select skid_aerial_navigation skid_rendezvous && colcon test-result --verbose
```

| Test | What it checks |
| --- | --- |
| 9 common gtests | As in ROS 1: gradient estimation, the RSSI grid, the viewpoint cue, gradient paths, experiment controls, the controller log guard, the anchor fit, the whole-team hold, the wait excursion |
| `test_active_merge_policy` (ROS 2 copy) | The ROS 1 tests of the active-merge policy and the fleet merge evidence on ROS 2 messages. The two recorded-run replays are skipped unless `ACTIVE_MERGE_REPLAY_ROOT` / `ACTIVE_MERGE_CAMPUS_REPLAY_RUN` are set, as in ROS 1. |
| `test_rssi_gradient_exploration_launch.py` | Independent mission of `robot1` with anchor `anchor_1`, using a synthetic origin, odometry and link observations. Checks: `controller_started` in the log; an admitted RF record (`actual_directed_RF`, `history_admitted`); `rf_arrival_sample`; `start_exploration` true; and, after a record with the wrong source type, `RF_source_contract_failed` with `start_exploration` false. |
| `test_rssi_planner_inlet_launch.py` | Inlet of `robot1` in fleet mode. Checks: a usable cue is forwarded as `gbplanner/rssi_cue` (direction × confidence, z = progress reference, RF stamp) with `rssi_guidance_active` true; three samples above `rf_arrival_hold_dbm` give `rf_arrival_hold` true and a `hold ON` transition in the log; `gradient_only_premerge_active` false withdraws the cue and releases the hold. |
