# Patches

[← exploration README](../README.md)

Our changes to the projects in `../thirdparty/`. The submodules stay at their upstream commits, and the image build applies the patches with `../scripts/setup/setup_workspace.sh --env campus-ros1`.
A second run changes nothing; a tree that has another version of a patch goes back to the pinned commit first. Never commit inside a submodule.

A patch stays under the licence of the project it changes ([list](../docs/GUIDE_install.md#third-party-parts)). "Default off" means that the code does what upstream does until the setting is on; `configs/flow.env` switches most of them on.

## Robots, sensors, local planners

| Patch | Project | What it changes |
|---|---|---|
| `aede.patch` | AEDE | Local planner and path follower. Optional smallest speed while following an aligned path. Three checks with the outline of the robot, all default off: `SKID_SCOUT_BODY_CHECK_M` takes a path only when the body stays that far from obstacles while it turns to the path and drives its first metre; `SKID_SCOUT_BODY_ROOM_M` prefers paths with more room and slows down in narrow ones; `SKID_SCOUT_MATE_AHEAD_S` takes no path that meets a walking teammate within that time |
| `art_planner.patch` | ART Planner | Builds with Noetic's OMPL 1.6 and without the learned motion cost; slope limits for each motion. A log line says why a goal is invalid (`~log_goal_check`). The service `~valid_goal` returns the nearest goal that ART accepts, without planning (used with `SKID_ART_GOAL_FIX=on`) |
| `champ.patch` | CHAMP | Joint trajectories without a time stamp, so that a simulation slower than real time does not drop them |
| `husky.patch` | Husky | VLP-16, IMU, GPS and RealSense are off by default; optional dependencies only on request |
| `livox_laser_simulation.patch` | Livox simulation | A scanner that reports every beam, for the drone. The normal scanner adds the minimum range that was missing (ranges were 0.1 m short) and drops points nearer than 0.3 m, which lie inside the robot |
| `ugv_gazebo_sim.patch` | Scout simulation | Gazebo plugin and controller for the Scout's skid steering |

## GBPlanner 3

The patches in `after_cute/` go onto the `gbplanner_ros/ros1` tree of CUTE-Planner, after CUTE's own patch, **in this order**:

| Patch | Setting | What it changes |
|---|---|---|
| `gbplanner_ros` | `SKID_RSSI_*`, `SKID_GB_COOP`, `SKID_WHOLE_TEAM_RENDEZVOUS` | Guidance by the radio level of the anchor, and the cooperative stage (`gbplanner/coop_team.h`): teammates' maps, regions as targets. With the whole-team rendezvous a robot whose team is still incomplete goes on toward the anchor |
| `gbplanner_ros_aerial` | the same | The part of the radio guidance for the drone |
| `adaptive_obb_min_points` | always on | With fewer than three surface points near the robot the planner keeps the configured box; without the patch every planner call fails |
| `geofence_root_exit` | `SKID_GEOFENCE_CLEAR_START`, default off | An edge that starts at the robot is not checked against a forbidden area that the robot already stands in, so that it can leave |
| `rssi_release` | `SKID_RSSI_RELEASE_FIX`, default off | When the team is whole, the planner drops the radio guidance at once, also a path under way that came from it |
| `coop_gate_fallback` | `SKID_COOP_GATE_FALLBACK`, default off | When the way to a region is refused, the next global step goes to the known frontier nearest to that region |
| `coop_target_strict` | `SKID_COOP_TARGET_STRICT`, default off | Every refused or outdated region target is logged, and a refusal by the length of the way falls back to the straight distance |
| `coop_team_new_only` | `SKID_COOP_OWN_MAP_FALLBACK=off` | No global step while no stored frontier is new to the team |
| `coop_target_local` | `SKID_COOP_TARGET_LOCAL`, default off | The local step goes toward the assigned region too |
| `coop_cbba_gate` | always on | `coop_node` switches the region agreement of the planner on after the first fusion |
| `local_nav_log` | always on, log only | Lines `local_nav` and `local_nav_end`: the goal, who set it, and the way toward it ([fields](../docs/GUIDE_outputs.md#local-navigation-of-gbplanner)) |
| `coop_reassign_clear` | `SKID_COOP_REASSIGN_CLEAR`, default off | Another region ends the goal that was chosen for the one before. Unit tests only, not tried in a simulation |
| `coop_target_no_frontier` | always on | The step toward an assigned region needs no frontier in the robot's own map |
| `coop_keep_homing` | `SKID_COOP_KEEP_HOMING`, default off | Switching the region agreement on does not end the way home |
| `route_recheck` | `SKID_ROUTE_RECHECK`, default off | The global graph checks an edge only when it is made. With this, a goal without progress has the edges of its route checked on the present map; blocked ones are left out for a while. Without a way left, the region goes back |
| `edge_ends_on_map` | `SKID_GB_EDGE_ENDS_ON_MAP`, default off | Both ends of a ground edge are judged at the height of the map. Without it most edges between the robot's own track and other ways count as too steep |
| `local_nav_follow_path` | `SKID_LOCAL_NAV_FOLLOW_PATH`, default off | When the robot's own place is the nearest one to the next local target, it follows the global path itself instead of standing |
| `route_no_way` | `SKID_ROUTE_NO_WAY_AT_ONCE`, default off | The region goes back at the first check that finds no way, not only when the robot is stuck again at the same place |
| `pci_cam_pitch_init` | always on | The camera pitch that the planner's interface compares with starts at 0. Upstream never sets it, and with a random value the robot stands after its first path |
| `rssi_adaptive` | `SKID_RSSI_ADAPTIVE`, default off, on in `configs/flow.env` | The weights of exploration and radio guidance follow what the guidance has achieved ([rule](../docs/GUIDE_config.md)) |

`after_cute_ros2/` holds the same patches for the ROS 2 tree, without `rssi_adaptive` ([details](after_cute_ros2/README.md)).

## ROS 2 odometry

`../scripts/setup/setup_odometry_ros2.sh` applies the first one, `../ros2/bievr_lio_ros2` the second one while it is configured, to copies in the workspace.

| Patch | Applied to | What it changes |
|---|---|---|
| `fast_lio_ros2.patch` | `hku-mars/FAST_LIO`, branch ROS2, `cc3c9e8` | Reads scans taken at one instant, as simulators give them, as `lidar_type: 104` (the handler of the ROS 1 branch); other types are unchanged. Queue sizes `common.lid_queue_size` and `common.imu_queue_size` (0: as upstream). The end time of the last scan starts at 0 |
| `bievr_lio_ros2.patch` | `ethz-asl/BIEVR-LIO` `c604b70`, `interfaces/ros2` | The node finds its cloud topic also when it is remapped; queue sizes `lid_queue_size` and `imu_queue_size`; publishers keep 10 messages. The library is unchanged |
