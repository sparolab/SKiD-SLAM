# after_cute, ROS 2

Sixteen of the nineteen patches of `../after_cute/` for the ROS 2 Jazzy tree of GBPlanner 3 / CUTE-Planner: the same names,
the same order (`gbplanner_ros`, `gbplanner_ros_aerial`, `adaptive_obb_min_points`, `geofence_root_exit`, `rssi_release`,
`coop_gate_fallback`, `coop_target_strict`, `coop_team_new_only`, `coop_target_local`, `coop_cbba_gate`, `local_nav_log`,
`coop_reassign_clear`, `coop_target_no_frontier`, `coop_keep_homing`, `route_recheck`, and last `pci_cam_pitch_init`), the
same parameters, topics, log lines and tests. What each one does is in `../README.md`.
`../../scripts/setup/setup_planner_ros2.sh <workspace>` applies them on top of CUTE's own ROS 2 patch (`--until <patch>` stops after
one).

Pinned: CUTE-Planner `90b2b31`, the commit of the repository's submodule (`exploration/thirdparty/CUTE-Planner`), which the
ROS 1 side uses too; its `ros1/` and `ros2/` both use sparolab/gbplanner_ros `4cd6776`.

Until 2026-12-28 the script asked for `16144a6`, the submodule's commit before 2026-12-27, and refused the submodule itself.
For the ROS 2 tree the two commits differ in six files of `height_mapping` and `terrain_travel` only (a scan is placed
with the pose of its own time, waiting up to `node.pose_timeout` = 0.5 s for it; `heuristic_travel` no longer reads beyond
the map's edge). CUTE's `ros2/patches/`, gbplanner_ros and mav_comm are the same commits, so the tree under
`skid_planner/gbplanner_ros` and `mav_msgs` is identical file for file (compared), and the series applies unchanged.
The planner replay (`../../ros2/skid_exploration/test/planner_replay/`, made with `16144a6`) starts `gbplanner_node` only
and feeds it an elevation map made by the ROS 1 terrain nodes, so none of the six files takes part in it; it was not
run again (its recorded input is not on this machine).

## Not here yet

Three patches of `../after_cute/` have no ROS 2 version yet: `edge_ends_on_map`, `local_nav_follow_path`, `route_no_way`. In
ROS 1 they come between `route_recheck` and `pci_cam_pitch_init`. Until then `SKID_GB_EDGE_ENDS_ON_MAP`,
`SKID_LOCAL_NAV_FOLLOW_PATH` and `SKID_ROUTE_NO_WAY_AT_ONCE` do nothing in the ROS 2 planner.

`pci_cam_pitch_init` (2026-12-28): `current_cam_pitch_` of `pci_general` starts at 0, as in ROS 1. The ROS 2 header had the
same member without a value, and `pci_general.cpp` compares the steps of a path with it in the same way. The series with it
applies to the pinned tree; `pci_general` was not compiled with it, and the fault was seen in ROS 1 only (there is no ROS 2
run).

## What differs from the ROS 1 patches

Message and service types and their headers, and the test registration (`ament_add_gtest`). With these names normalised, the
ROS 1 and the ROS 2 trees differ after the first twelve patches in exactly the lines they differed in before them (compared
when ROS 1 had these twelve; `pci_cam_pitch_init` is the same one line in both), except:

- **Subscriptions** (`gbplanner/reliable_subscribe.h`, `gbplanner_ros` and later patches). The tree's own
  `NodeHandle::subscribe` is best effort and volatile. Our inputs are reliable with the ROS 1 queue as depth, and
  transient_local where the publisher is latched: `rf_arrival_hold`, `gbplanner/coop_target`, `gbplanner/coop_assign`,
  `gbplanner/coop/cbba_enabled`, `coop/assigned`, the RSSI cue and `rssi_post_join_guidance` (`exploration/ros2/QOS.md`).
- **`pathFollower/twoWayDrive`** (`gbplanner_ros`, turn cost), see "Required parameter".
- `ros::Time(msg.header.stamp).toSec()` where ROS 1 has `msg.header.stamp.toSec()`.

The patches from `coop_target_no_frontier` on were made from the ROS 1 patches themselves and differ from them in line
numbers and in `route_recheck` only: the test is registered with `ament_add_gtest`, and `std_msgs::msg::Bool` stands for
`std_msgs::Bool` (three times). `gbplanner/no_route` is published through the tree's `nh_.advertise` like the other
outputs: reliable, volatile, depth 5.

## Required parameter

**`gbplanner_node` needs `pathFollower/twoWayDrive` (bool; in a parameter file `pathFollower: {twoWayDrive: ...}`) with the
path follower's own value.** In ROS 1 the planner reads that node's parameter, `<ns>/pathFollower/twoWayDrive`; a ROS 2
parameter belongs to one node. The launch file has to give both nodes the same value. Without it a ground robot is taken for
one that turns to face its path (as in ROS 1 when the parameter is missing), which changes the turn cost, and the planner
warns.

## Use of `ros1_compat`

`ros1_compat` is upstream's own ROS 1 API layer in this tree; our patches do not extend it, and nothing
under `exploration/ros2/` includes or links it: it stays inside this tree. Our subscriptions use rclcpp.
The rest of our code in `rrg.cpp` / `rrg.h` is written in the style of these files and uses the layer for: parameters
(`ros::param::get`), time (`ros::Time::now`, stamp to seconds), logging (`ROS_INFO`, `ROS_WARN` and variants), publishers
(`nh_.advertise`: reliable, volatile, the ROS 1 queue as depth), the announcement timer (`nh_.createTimer`) and the handle
types `ros::Publisher`, `ros::Subscriber`, `ros::Timer`. `adaptive_obb.cpp` and `params.cpp` use its logging and parameters.
The logic headers (`coop_team.h`, `rssi_guidance.h`, `turn_cost.h`, `local_nav.h`) use neither ROS nor the layer.

## Differences that are not ours

Between CUTE-Planner's ROS 1 and ROS 2 trees at these commits, before our patches:

| Where | ROS 2 tree | Effect |
| --- | --- | --- |
| all packages | ROS 1 API kept through the tree's own `ros1_compat` layer (parameters, time, logging, NodeHandle) | upstream's choice; what our patches use of it is listed above |
| `ros1_compat`, voxblox | every subscription best effort (`SensorDataQoS`, ROS 1 depth), latched publishers transient_local | a cloud or a command can be dropped under load; a latched input of upstream's own is missed by a late subscriber |
| `ros1_compat` | `spinOnce()` inside a callback does nothing | ROS 1 would run queued callbacks there |
| `gbplanner.cpp` | the state of a pose callback starts at zero; ROS 1 leaves the pitch uninitialised | same unless the pitch is read |
| `random_sampler.cpp` | `GBPLANNER_SEED` fixes the sampler's seed (default: random, as ROS 1) | for tests only: x, y, z and heading get the same seed, all samples lie on one line and the graph hardly grows |
| `gbplanner_ros_node.cpp` | gflags are not parsed | none used |
| `graph_manager.cpp` | graphs are saved in the ROS 2 serialisation | files of the two versions are not interchangeable |
| voxblox `transformer` | static transforms from parameters (`T_B_D`, `T_B_C`) not supported | TF or the transform topic only; ours uses TF |
| messages | constants `kName` are `K_NAME`; `header.seq` is gone | no effect on planning |
| `planner_control_interface` | tf2 instead of tf | same transform (latest) |
| `height_mapping`, `terrain_travel` | nodes rewritten on rclcpp, the shared core unchanged | parameters under `frame_id.`, `height_mapper.`, `global_mapper.` |

CUTE's own patch is the same in both trees (one line differs, by the parameter call).
