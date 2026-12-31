# skid_mgg: MGGPlanner as a distributed baseline (ROS 1)

[MGGPlanner](https://github.com/MISTLab/MGGPlanner) (MISTLab; gbplanner2 + voxblox, BSD-3 by its `LICENSE`) runs one
planner per robot and shares graphs between robots, with no central server. Here it plans the ground robots whose
planner is `mgg` (`SKID_R<n>_PLANNER=mgg`; robot1 Scout, robot2 ANYmal) in GBPlanner 3's place; the drone keeps
GBPlanner 3 aerial. Everything below the planner is this stack's: robots, sensors, odometry, navigation, the waypoint
chain, the link, the scene fence. Options: the top of `exploration/scripts/run_scene.sh` (`SKID_MGG_*`); the campus
profile: `exploration/configs/campus_mgg.env`.

```
skid_mgg/
  thirdparty/MGGPlanner     clone, main e571ad8 (the ROS 1 planner; its ros2 branch is another planner)
  thirdparty/pci_general    clone, ntnu-arl/pci_general 152eb2d (main; MGGPlanner's rosinstall takes main)
  thirdparty/adaptive_obb_ros  clone, ntnu-arl/adaptive_obb_ros 7dc24c9 (master; the rosinstall gives no version,
                            the only later commit is its gbplanner3 branch, written against GBPlanner 3's map_manager)
                            (thirdparty/ is not in the repository: exploration/baselines/setup_baselines.sh mgg
                            fetches the three at these commits, applies the patches and links the workspace)
  patches/MGGPlanner.patch  the whole change to MGGPlanner (nothing committed inside)
  patches/pci_general.patch the whole change to pci_general (the rename only)
  patches/adaptive_obb_ros.patch  the whole change to adaptive_obb_ros (the rename; the < 3 points guard)
  patches/rename_packages.sh  the rename part of the patches, from the pinned commits
  launch/mgg.launch         one robot (included by skid_exploration/launch/include/robot.launch)
  config/                   mggplanner_config.yaml (MGGPlanner's mgg_simple.yaml with "changed:" changes); per robot, with the
                            values of our GBPlanner 3 configuration of the platform: scout.yaml, anymal_c.yaml,
                            hercules_husky.yaml, hercules_go2.yaml
  scripts/                  mgg_frames_bridge.py + mgg_frames.py (teammate transforms), mgg_graph_relay.py +
                            mgg_link.py (graph delivery)
```

## In this stack

| | How MGGPlanner gets it | Same as our planners? |
|---|---|---|
| Odometry, scans | `gbplanner_robot_bridge.py` (unchanged) from `/<robot>/state_estimation`, `sensor_scan` | yes: the robot's own odometry backend |
| Goals | the bridge follows MGG's path into `/<robot>/way_point_raw_frame_raw`; AEDE local planner (Scout) or ART (ANYmal) | yes |
| Speed | `SKID_R<n>_MAX_SPEED` sets `v_max`, as for GBPlanner 3 | yes |
| Global box | `SKID_GB_BOUND_XY/Z` | yes |
| Scene fence | `SKID_SCENE_FENCE=on`: the scene's `scene_fence.py` node and polygon file, into MGG's own geofence areas (`PlanningParams/geofence_before_first_plan`, patch) | same node and file; MGG keeps the areas with its own geofence check, without GBPlanner 3's rule for a robot that already stands in the margin (`geofence_root_exit.patch`) |
| Teammate graphs | `SKID_MGG_LINK=relay` (default): outbox `/<robot>/skid/out/mgg_graph`, carried by `skid_link_relay` (`SKID_RELAY_EXTRA_BROADCAST`), delivered on `/<robot>/skid/link/<mate>/mgg_graph`; bytes in `link_log.csv` | the same link rule. `ideal`: every graph arrives (upstream's assumption), not through the relay |
| Teammate frames | `SKID_MGG_FRAMES=merge` (default): the robot's own `/<robot>/skid/map_merge/state`. `gt`: fitted once to the simulator at the start; the fitted transform of a teammate is read from that teammate's latched topic (given knowledge of the start, not a message of the run) | merge: the same per-robot merging |
| Not used | our cooperative stage (`coop_node`), RSSI guidance, region agreement: `run_scene.sh` refuses them beside a baseline | - |

The numbers in the notes further down were measured where the changes to MGGPlanner were first made, before this
repository (ground-truth odometry, an ideal link). Runs here: `../README.md`.

## What runs per robot

| Node | Package | Role |
|---|---|---|
| `mggplanner_node` | `mggplanner` | the planner with its voxblox map, in `<robot>/map`; gets odometry and the scan pose from the bridge, as GBPlanner 3 does |
| `pci_general_ros_node` | `mgg_pci_general` | MGGPlanner's control interface; topic output (`gbplanner/trajectory`) |
| `gbplanner_robot_bridge` | `skid_exploration` | unchanged: follows the path with the AEDE local planner (Scout) or ART (ANYmal C); its untraversable reports are off (no such hook in MGGPlanner) |
| `mgg_frames_bridge` | here | `SKID_MGG_FRAMES=gt|merge`: T_self_from_mate per teammate on `/<robot>/mgg/teammate_transforms` |
| `mgg_graph_relay` | here | teammates' `neighbour_graph_out` -> this robot's `neighbour_graph_in` (`SKID_MGG_LINK`), in place of upstream's `topic_tools relay` |

## Changes to MGGPlanner (`patches/MGGPlanner.patch`)

- **Renamed packages** (one workspace with GBPlanner 3, and with colcon later): `kdtree`, `planner_common`,
  `planner_msgs`, `planner_semantic_msgs`, `planner_control_interface`, `adaptive_obb` -> `mgg_*` (package names,
  include folders, `#include`, C++ message namespaces; topic and service names unchanged). Same names are not the
  same messages: MGG's `planner_msgs/Vertex` has a `robot_id`; GBPlanner 3's `adaptive_obb` includes its own
  `planner_common` and clashes with MGG's. pci_general -> `mgg_pci_general` against them. Not built (`CATKIN_IGNORE`
  from `exploration/baselines/setup_baselines.sh`): `local_planner`, `visualization_tools`, `smb_*`, `planner_gazebo_sim`, `mggplanner_ui`,
  `mggplanner_ros`. Shared with GBPlanner 3: voxblox, mav_comm, the catkin helpers.
- **Robot geometry and the ground under the robot**: MGG uses the same robot and sensor geometry as the other
  planners: `config/<platform>.yaml` and the "changed: was" lines of `mggplanner_config.yaml` take GBPlanner 3's
  values for the platform (box size, `bound_mode` kExtendedBound, `robot_height` = LiDAR
  height, `max_inclination` 25 deg, the LiDAR model). A ground robot projects every sample and edge point down to the
  voxel map, and an edge point whose five rays all end in unknown space is "hanging" (inadmissible). The LiDAR never
  sees the ground near the robot (Scout OS1 +-22.5 deg at 0.75 m: nearer than 1.8 m), so no edge could leave the root
  and the robot never moved (one-robot check: a graph of 1 vertex, 0 edges at every call). GBPlanner 3 here
  has the same blind spot and gets the ground there from its elevation map, where never-measured cells within
  `footprint_radius_m` of the robot get the ground height at the robot (`gbplanner_elevation_map.py`).
  `PlanningParams/footprint_ground_radius` (MGGPlanner.patch, `mgg_planner_common/footprint_ground.h`; upstream 0 =
  off) is the same rule in MGG's projection: where all five rays are unknown, a point within the radius of a place the
  robot has stood on gets that place's ground height (odometry height - `robot_height`). Set to GBPlanner 3's
  `footprint_radius_m` (Scout 1.5 m, ANYmal C 1.8 m); gtest `test_footprint_ground`. The elevation map then runs
  `fill_holes` (3 passes on its 0.4 m cells: an empty cell with at least two non-empty 8-neighbours gets their
  mean), which closes the ring between the footprint and the first measured ground (Scout OS1: 1.5 m to 1.81 m).
  `mgg_planner_common/ground_hole_fill.h` is the same second step for MGG, on by the same parameter: where all five
  rays are unknown and the footprint has no ground, the 0.4 m cell's ground after the same 3 passes over the
  measured ground (the first occupied voxel straight down from the sample, within 5 m) and the footprint ground
  (`Rrg::filledGroundAt`). This is GBPlanner 3's ground completion, unchanged, for both planners. It also fills up
  to 3 cells (1.2 m) at the edge of other unmeasured ground. gtest `test_ground_hole_fill`: the same cells
  and heights as a transcription of the script's `fill_holes`, passes and cell size read from the script and
  `skid_bridge.yaml`, an edge from the root across 1.5-1.9 m has ground at every point, a 9-cell hole at 3.2 m
  keeps its inside empty. The ring was not the main cause of the Scout's late start: before this step its first
  non-zero path came at 50.7 s and at about 60 s of simulation in two starts and not by 101 s in a third; with it,
  still 52.3 s, against 17.6-19.0 s for GBPlanner 3. The main cause was `max_ground_height` (below) and the side-ray
  fix (Fixes to upstream). The ANYmal's Avia (0.88 m, -38.6 deg: ground from 1.10 m) has no ring. Paper: "MGG uses
  the same robot and sensor geometry and the same unseen-ground rule as GBPlanner 3 (footprint fill and hole
  filling of the elevation map)."
  `SKID_MGG_FILL_START_ONLY` (default `scout`; `off` = all of the above all run long;
  or the robots it holds for, by comma, e.g. `robot1`) ends this filling for a Scout after the first 2 m it drives
  (`PlanningParams/footprint_ground_start_m`): from then on only ground its body has stood on is filled
  (`footprint_body_length` x `_width`), neither the radius nor the `fill_holes` step. The filling and this limit are both
  this repository's, not upstream's: upstream has no filling at all. Reason: MGG has no second map that would stop a way
  over filled ground, and the Scout's local planner takes unseen ground as free (`SKID_TERRAIN_NO_DATA_OBSTACLE=false`);
  at the edge of a ditch that ground is not there. An ANYmal keeps the filling all run long. So the sentence for the paper
  above holds for the ANYmal, and for the Scout in its first 2 m. gtest `test_footprint_ground`. It has run on an
  earlier version of this code: two short starts of 400 s, one on the campus and one in the mine.

  | MGG parameter (ours) | MGG upstream (SMB) | Value here (Scout / ANYmal C) | GBPlanner 3 source |
  |---|---|---|---|
  | `RobotParams/size` | 0.8 x 0.8 x 0.2 | 0.93 / 1.30 square, z 0.2 | `RobotParams/size` |
  | `RobotParams/size_extension`, `_min`, `center_offset`, `relax_ratio`, `safety_extension` | same | same | `RobotParams/*` (equal) |
  | `PlanningParams/bound_mode` | kExtremeBound | kExtendedBound | `PlanningParams/bound_mode` |
  | `PlanningParams/max_ground_height` | 0.8 | 0.8 (MGG's own) | not taken: GBPlanner 3 uses 0.6 |
  | `PlanningParams/robot_height` | 0.6 | 0.75 / 0.88 | `PlanningParams/robot_height` (`sensor_height_m`) |
  | `PlanningParams/max_inclination` | 95 deg | 25 deg | `PlanningParams/max_inclination` |
  | `PlanningParams/interpolate_projection_distance` | false | false | same |
  | `PlanningParams/footprint_ground_radius` | 0 (no such rule) | 1.5 / 1.8 | `footprint_radius_m` of `skid_bridge.yaml` (`gbplanner_elevation_map.py`) |
  | `SensorParams` (OS1 / AVIA model, `frontier_percentage_threshold`) | VLP16 | OS1 360 x 45 deg / AVIA 70.4 x 77.2 deg | `SensorParams/OS1`, `AVIA` |

  LiDAR: the ANYmal's looks only forward (the AVIA row above), the same for every method; upstream's looks all round. MGG
  does not take unseen ground as free: an edge over it is inadmissible (above), but for the filled ground round the robot.

  Start: the bridge and its `skid_bridge.yaml` are GBPlanner 3's for the platform, so MGG gets the same start
  procedure (`start_forward_m` Scout 0 / ANYmal C 3 m; the ANYmal look-around `SKID_ANYMAL_START_LOOK_AROUND`, off by
  default, comes from `robot.launch` for any planner). Nothing is added for MGG. Upstream's own start does not
  carry its robots over the blind zone either: its simulation's PCI config (`planner_control_interface_sim_config.yaml`)
  has `init_motion_enable: false` (x_forward 7.5 m unused). Upstream's SMB instead maps a second, front LiDAR
  (`lidar_front_points`, relayed into the planner's cloud beside the VLP-16 in `3smb_sim_mgg.launch`; a VLP-16 alone,
  +-15 deg at about 0.6 m, sees ground from about 2.2 m). None of our conditions has a front LiDAR; the unseen
  ground is filled as for GBPlanner 3 (above).
  The footprint height (odometry z - 0.75) is 2-3 cm below the measured ground at the Scout's start (plane fit of the
  LiDAR points 1.5-4 m around it: -0.23 m vs -0.26 m in the map frame), not a frame or height error; the many
  `edge_steep` rejections come from rough measured ground, not from the footprint-to-measured boundary.
- **Adaptive box with < 3 points** (`adaptive_obb_ros.patch`, the same guard as GBPlanner 3's
  `exploration/patches/after_cute/adaptive_obb_min_points.patch`): MGG's config plans with `kAdaptiveExploration` and
  `AdaptiveObbParams/type: kPca`, so every iteration fits a PCA box to the voxel-filtered local cloud. `pcl::PCA`
  throws below 3 points (uncaught: it would end `mggplanner_node`), and the variance divides by n - 1. With fewer
  than 3 filtered points the configured local box is kept, unrotated (`AdaptiveObb::constructBoundingBoxFromCloud`,
  warning `[AdaptiveObb] ... keeping the configured bounding box`); with 3 or more points the box is unchanged
  (gtest `test_adaptive_obb`, 4 tests). Upstream 7dc24c9 implements only `kPca`: with `kMvbb` / `kAabb` the frame
  stays uninitialised for 3 or more points (not used here).
- **`max_ground_height` is MGG's own 0.8** (upstream `mgg_simple.yaml` at e571ad8): MGG moves every projected sample
  and edge point to the ground + `max_ground_height` and checks the robot box (0.2 m tall) there, so the box covers
  0.7-0.9 m above the ground; lower obstacles are left to the local planners (the Scout's and ANYmal's path following).
  With 0.6, GBPlanner 3's value, the box sat in one voxblox voxel layer, 0.46-0.66 m
  above the ground at the Campus start, which the Scout's single OS1-64 leaves unknown from 0.8 m outwards over about
  half of the azimuths (voxel dump of one start); every edge leaving the robot in those directions failed in its
  first metre, MGG's fallback path was a vertical step (0 m), and the Scout did not move for 50 s or more.
  GBPlanner 3 meets the same 1-vertex graphs at the start but leaves them with short horizontal fallback moves.
  With 0.8 (and the fix below) the Scout's first path is 2.2 m at sim 10.7 s and it has moved 0.5 m by 13.4 s
  (Scout alone), against 17.6-19.0 s for GBPlanner 3.
  In two 900 s runs made before this repository (ground-truth odometry, given start poses, an ideal link) the ANYmal gave up
  goals at one place and recovered (2 and 3 goals, standing 46 s and 47 s); runs with GBPlanner 3 under the same
  conditions showed none. That `max_ground_height` causes this is not shown: there is no long MGG run at another
  value. Largest tilt 18 / 14 deg (Scout) and 13 / 7 deg (ANYmal), no fall of the ANYmal, the Scout never still for
  30 s.
- **Fix to upstream: projectSample's side rays** (`mggplanner/src/rrg.cpp`, `Rrg::projectSample`): four of the five
  ground rays start 0.5 m above the sample, but the ground distance was returned from that raised start, and the
  callers subtract it from the sample's own height: every side-ray projection landed 0.5 m under the ground (steep
  segments h+0.2 m -> h-0.3..-0.5 m in the Scout's grid graph). Now the distance from the sample
  (`mgg_planner_common/projection_ray.h`); gtest `test_projection_ray`: side and central rays land on the same ground.
- **Fix to upstream: getScanStatus's ray start grid** (`planner_common/src/voxblox/voxblox_alt_impl.cpp`,
  `MapManagerVoxblox::getScanStatus` and `getScanStatusIterative`, `RAY_CAST_METHOD` 1 as upstream builds it): the
  grid was allocated `(height, width)` but indexed `(x, y)`, with writes to `x + 1`. Now `(width + 1) x height`
  (`mgg_planner_common/ray_start_grid.h`). With the ANYmal's Avia (15 x 16 rays) the writes went past the matrix and
  `mggplanner_node` aborted ("double free or corruption" in `computeVolumetricGainRayModel`, 31 s into
  a run). With the Scout's OS1 (73 x 9) they stayed in the storage but used other cells, so
  the Scout's gain now reads the intended cells. MGG's own ray
  caster is kept (GBPlanner 3 builds `RAY_CAST_METHOD` 0). gtest `test_ray_start_grid` (Eigen bounds assertions on;
  OS1, Avia, Mid-360 pair).
- **Teammate frames** (`PlanningParams/teammate_frames`: `offsets` = upstream, `transforms`): upstream adds a fixed
  x/y offset per robot id (`init_offsets_`, real robots only; in simulation zeros, i.e. one shared world frame, and at
  most 3 robots). With `transforms` a teammate's vertex is placed with the full SE(3) transform of the teammate's
  frame (`teammate_transforms`, `tf2_msgs/TFMessage`, child frame `robot<id>/map`): p' = R p + t, the heading
  rotated by R (`mgg_planner_common/teammate_frames.h`). A graph from a teammate without a transform is dropped.
  When a teammate's transform moves by more than `teammate_replace_m` (0.05 m) or `teammate_replace_deg` (0.5 deg),
  its vertices are placed again from their received poses and the kd-tree is rebuilt (`GraphManager::rebuildKdTree`;
  upstream never moves a placed vertex). Unchanged: the 5 m + free-edge test that attaches a teammate's graph, the
  permanent `merged_graphs_`, the gains recomputed in the receiver's map, the 0.001 penalty on a teammate's frontier.
  Not updated on a re-placement: the weight of the edge that attached the graph.
- **Seeds** (`PlanningParams/seed`, -1 = upstream): every sampler reset (`random_sampler.cpp`, upstream
  `std::random_device`) takes its seed from one generator seeded with (seed, robot id); `rand()` (global graph
  expansion) is seeded from it too.

## Configuration (`config/`)

`mggplanner_config.yaml` is MGGPlanner's `mgg_simple.yaml` (SMB, grid local graph on) with the SMB start's
no-gain zone and geofence areas removed (they are places of their tunnel scene, around their start; in our robot
frames they would remove half the scene). `<platform>.yaml` sets the robot box, the sensor model (OS1 / Avia,
20 m, the frontier threshold), `v_max` and `robot_height` to the values of our GBPlanner 3 configuration of that
platform; voxblox and the control interface load that configuration's files. The Global box is the scene's
(±460 m on Campus), as for GBPlanner 3. No traversability layer (MGGPlanner has none).

## Not done yet

- Which conditions a comparison uses (frames given or merged, the link, the odometry) is not decided here:
  `configs/campus_mgg.env` holds one choice of them; the others are options.
- `SKID_MGG_PLANNER_STATUS` (default off): the bridge does not hear the control interface's planning result
  (`mggplanner_status`); on connects it.
- MGGPlanner still drops geofence areas a robot already stands in differently from GBPlanner 3 (see the table).
