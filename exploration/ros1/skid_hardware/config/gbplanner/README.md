# GBPlanner 3 / CUTE configuration per platform

`SKID_PLANNER=gbplanner|cute` (or `SKID_R<n>_PLANNER`) runs GBPlanner 3 on a ground robot
(`skid_exploration/launch/include/gbplanner.launch`); for a drone see "Drone" below.
TARE, named here and there below, is an exploration planner with the same interface that is not in this repository.
The launch file loads one folder:

```
config/gbplanner/<platform>/<variant>/      platform: scout | husky | anymal_c | hercules_husky | hercules_go2
                                            variant:  gbplanner3 (cute_enable: false) | cute (cute_enable: true)
  gbplanner_config.yaml                     gbplanner_node: robot, sensor, bounds, planning (and cute_*) parameters
  voxblox_config.yaml                       gbplanner_node: the TSDF map inside it
  planner_control_interface_config.yaml     pci_general_ros_node
  skid_bridge.yaml                          gbplanner_robot_bridge.py, gbplanner_elevation_map.py, gbplanner_travel_fill.py
  height_mapping.yaml                       cute only: CUTE's height_mapping_node
  heuristic_travel.yaml                     cute only: CUTE's heuristic_travel
```

The planner files are CUTE-Planner's paper configuration (`gbplanner/config/ugv/cute_smb`, Super Mega Bot with a
VLP-16) with the changes below; each changed line carries a `skid:` comment, so
`diff <CUTE-Planner>/.../ugv/cute_smb/gbplanner_config.yaml <platform>/cute/gbplanner_config.yaml` shows all of
them. The two variants of a platform differ in `cute_enable` only. The behaviour tree is CUTE's
(`gbplanner/config/ugv/cute_smb/main_tree.xml`), used in place.

The two robots of the HERCULES simulator have one variant each: `hercules_husky/cute` (the values of `scout/cute`) and
`hercules_go2/gbplanner3` (the values of `scout/gbplanner3`), with their own values marked `hercules:`. `hercules_go2/cute`
holds only the `height_mapping.yaml` that ART Planner's height map uses (`skid_exploration/launch/include/art_nav.launch`).

## Changed per platform

| Parameter | cute_smb | scout | husky | anymal_c | Why |
|---|---|---|---|---|---|
| `RobotParams/size` | 0.8, 0.8, 0.2 | 0.93, 0.93, 0.2 | 0.99, 0.99, 0.2 | 1.30, 1.30, 0.2 | vehicle length (`config/navigation/<platform>.yaml`); the collision box has no yaw, so it is square like SMB's |
| `SensorParams/sensor_list`, `PlanningParams/exp_sensor_list` | VLP16 | OS1 | AVIA | AVIA | the platform's LiDAR |
| sensor `fov` (horizontal, vertical) | 360, 30 deg | 360, 45 deg | 70.4, 77.2 deg | 70.4, 77.2 deg | OS1-64 as simulated (+-22.5 deg); Livox Avia as simulated (`livox_sim.urdf.xacro`), mounted forward without pitch |
| sensor `max_range`, `resolution` | 20 m, 5 deg | same | same | same | the range the gain is evaluated over, not the LiDAR's range |
| sensor `frontier_percentage_threshold` | 0.05 | 0.005 | 0.015 | 0.015 | 65 m of unknown ray length for either sensor model; see "Frontier threshold" below |
| `PlanningParams/v_max` | 1.0 | 0.5 | 0.5 | 0.3 | AEDE `maxSpeed` of the platform |
| `PlanningParams/v_homing_max` | 0.9 | 0.5 | 0.5 | 0.3 | as `v_max` |
| `PlanningParams/robot_height` | 0.5 | 0.75 | 0.62 | 0.88 | height of the odometry frame (the LiDAR) above the ground, `-terrainUnderVehicle` |
| `PlanningParams/cute_footprint_length`, `_width` | 0.605, 0.41 | 0.925, 0.700 | 0.987, 0.685 | 1.300, 0.900 | vehicle length and width |
| `start_forward_m` (`skid_bridge.yaml`) | - | 0 | 3.0 | 3.0 | see "Forward-only LiDAR" below |

## Changed for every platform

| Parameter | cute_smb | here | Why |
|---|---|---|---|
| PCI `run_mode` | kSim | kReal | kSim calls the global `/gazebo/unpause_physics` when planning starts |
| PCI `path_end_dist_thr` | 0.5 (default) | 1.0 | the AEDE local planner drives, PCI only watches the odometry: a path counts as finished 1 m before its end, so the next plan arrives while the robot still moves |
| PCI `path_progression_dist_thr`, `_min` | 0.5 (default) | 1000, 1000 | switched off, see "PCI path progress" below |
| PCI `interpolate_traj` | true (default) | false | PCI executes the planner's own vertices, see "PCI path progress" below |
| PCI `path_progression_yaw_thr`, `_min`, `path_progression_pitch_thr` | 0.5, 0.5, 0.1 rad (defaults) | 3.4 | AEDE chooses the heading (a Scout may also reverse); the planned yaw must not gate progress |
| PCI `reconnect_path` | true (default) | false | no extra segment from the robot to the path; the adapter follows the path from the nearest point |
| PCI `RobotDynamics/v_max`, `v_homing_max`, `yaw_rate_max` | 1.0, 0.3, 0.5 | 2.5 | they only time-stamp PCI's trajectory (the bridge ignores the stamps); with `interpolate_traj: true` they also set the speed of PCI's path index and must be above every speed the stack drives at (the planner's own speed is `PlanningParams/v_max`) |
| voxblox `use_tf_transforms` | True | False | the LiDAR pose of each scan comes on the `transform` topic (from `state_estimation_at_scan`), exact and without global TF frames |
| voxblox `max_ray_length_m` | 50 m | 20 m | equal to the sensor model's `max_range`, see "Map range and gain range" below |
| height mapping `map_publish_rate` | 15 Hz | 5 Hz | three robots; every map passes a Python node |
| traversability `detrend`, `slope_crit_deg`, `slope_weight` (all), `roughness_crit`, `roughness_weight`, `step_crit` (Scout, Husky) | false, 20 deg, 0.5, 0.15, 0.7, 0.2 | true, 30 deg, 0.4, 0.2, 0.6, 0.3 | see "heuristic_travel.yaml" below |

## Set by gbplanner.launch (they depend on the robot name or are settings)

| Parameter | cute_smb | Launch value |
|---|---|---|
| `PlanningParams/global_frame_id`, voxblox `world_frame`, PCI `world_frame_id` | world | `<robot>/map` |
| `PlanningParams/cute_travel_map_topic` | /travel_map | `/<robot>/gbplanner/travel_map` |
| `BoundedSpaceParams/Global` | +-1000, +-1000, +-30 m | `SKID_GB_BOUND_XY`, `SKID_GB_BOUND_Z`: a scene gives its own numbers in `skid_exploration/config/scenes/<scene>.yaml` (campus 460, 65; mine 335, 20) or its run profile; without them unchanged |
| voxblox `update_mesh_every_n_sec` | 0.5 | 0 (the planner launch's `visualize` argument is false: runs are headless); the mesh is only drawn |
| height mapping topics and frames | /velodyne_points, base_link, odom | `/<robot>/fastlio/points`, `<robot>/base_link`, `<robot>/map` |

The Global box is centred on the robot's start in its own frame, whose position and heading in the scene the
robot does not know, so a scene's numbers are its diagonal (campus model 336 x 311 x 62 m, mine
295 x 150 x 17 m): it holds the whole scene from any start. CUTE does not test this box (it samples on the
travel map); plain GBPlanner 3 does.

Kept from the paper configuration although they shape a run: `time_budget_limit: 2400` with
`auto_homing_enable: true` (the robot drives home after 40 simulated minutes) and
`go_home_if_fully_explored: true`; `cute_edge_sweep: false`.

## PCI path progress

PCI (`pci_general`) keeps an index into the path it executes and steps it only while the robot is within a
threshold of the indexed point. It never searches forward: a robot that has passed the indexed point at a larger
distance stays "on the path" for ever and PCI never asks for the next path (the bridge's 40 s stall timer then
restarts it). The threshold is `path_progression_dist_thr`, but `path_end_dist_thr` at the last point and at
every point that is followed by a point at the same place. PCI's interpolation (steps of `dt * v_max`) repeats
the planner's vertex whenever a segment is a multiple of the step, which the planner's 0.5 m segments are:
6 to 10 repeated points in a 7 m path. The robot then has to pass within 1 m of each of them, and does not when
AEDE swings out or when the robot is already past them (the next path is requested 1 m before the end of the
current one and planned from the pose at that moment; at 2 m/s the robot is 2 m further when it arrives).

Therefore `interpolate_traj: false` (PCI executes the planner's vertices, no repeated points; the bridge
interpolates the trajectory to `path_step_m` = 0.1 m for its look-ahead point) and the progression thresholds are
switched off (1000 m). PCI's index then runs through the path at once and the path is finished when the robot is
within `path_end_dist_thr` (1 m) of its end. Measured with one Scout in the mine at up to 2 m/s: 3 and 4 stall restarts
in 300 and 500 s with PCI's interpolation, none in 600 s with these settings.

## Map range and gain range

GBPlanner scores a vertex by the unknown voxels on the rays of the sensor model (`SensorParams/<sensor>`,
`max_range` 20 m) and calls it a frontier when the unknown ray length is at least
`frontier_percentage_threshold` (5 %) of all rays. `cute_smb` integrates the LiDAR into voxblox up to 50 m
(`max_ray_length_m`). With the LiDARs used here (OS1 130 m, Avia 200 m in the simulation) everything a vertex can see
within 20 m is then already known: gains are close to zero, hardly any vertex is a frontier, the global planner
has no frontier to go back to ("No frontier exists", "Global planner failed") and a robot in a dead end stays
there. `max_ray_length_m` is therefore 20 m, equal to `max_range`; change the two together. Measured with one
Scout in the mine: "No positive gain" in 44 of 116 planning rounds and no path after 268 s with 50 m; 7 of 91 rounds and
258 m in 600 s with 20 m.

## Frontier threshold

When the local graph has no gain left three times in a row, GBPlanner goes to a frontier stored in its global
graph. A vertex is stored as a frontier when the unknown part of its sensor rays is at least
`frontier_percentage_threshold` of the model's total ray length (`fov / resolution * max_range`: 12 960 m for the
OS1 model, 4 350 m for the Avia model). `cute_smb`'s 0.05 is 648 m for the OS1 model; a 5 m wide tunnel seen from
10-20 m offers an estimated 60-150 m. One Scout in the mine from the default start (GBPlanner 3):

| threshold | "No frontier found in this round" | global planner calls | result |
|---|---|---|---|
| 0.05 | 73 rounds | 24, all "No frontier exists" | 157 m, then at the end of the main tunnel from 390 s to 600 s |
| 0.005 | 23 rounds | 7, all "Calculated Global Path Successfully" | 359 m in 800 s, back from the tunnel end into the side tunnels |

0.005 (OS1) and 0.015 (Avia) are both 65 m of unknown ray length.

## Height map buffer (cute)

CUTE's `heuristic_travel` builds each cell's 7x7 neighbourhood by adding offsets to the storage index of the
height map, which is a circular buffer that moves with the robot. That is only right while the buffer starts at
(0, 0); afterwards the cells along the storage seam (a line fixed in the world, every 20 m) get a wrong slope,
roughness and step, and the travel map has a line of high cost there. In open terrain it is a thin blob, in a
tunnel it is a wall: with one Scout in the mine the planning graph never crossed x = 9.4 m (seam at 10.5 m) and
the robot stayed within 10 m of its start. `gbplanner_travel_fill.py` therefore rolls the height map to start
index (0, 0) before `heuristic_travel` reads it (`gbplanner/height_map` -> `gbplanner/height_map_unwrapped`).
A fix in CUTE itself would make the roll unnecessary; it is not in this repository.

## heuristic_travel.yaml (cute)

CUTE's cost is `slope_weight * min(1, slope / slope_crit_deg) + roughness_weight * min(1, roughness / roughness_crit)
+ step_weight * min(1, step / step_crit)`; the planner rejects a sample above `cute_sample_max_cost` (0.4; 0.3 for
the adaptive sampler used here) and an edge above `cute_edge_max_cost` (0.3). With the node's defaults (CUTE's
lunar values, `detrend: false`) roughness and step are height differences to the 7x7 neighbours, so a smooth
slope is counted three times, 0.067 per degree: edges stop at 4.5 deg and every sample at 6 deg. On the campus that
closed a 20 m2 pocket around the Scout (6-11 deg banks of the swale it starts into) and the planner reported
"No positive gain" / "Local Exp Exhausted" / "No frontier exists" from then on.

| Parameter | CUTE | here | Effect |
|---|---|---|---|
| `detrend` | false | true | roughness and step are measured from the local 7x7 plane: a slope counts once, through the slope term |
| `slope_crit_deg`, `slope_weight` | 20, 0.5 | 30, 0.4 | a smooth slope costs 0.3 at 22.5 deg (edges, adaptive samples) and 0.4 at 30 deg (every sample) |
| `roughness_crit`, `roughness_weight`, `step_crit` | 0.15, 0.7, 0.2 | Scout, Husky: 0.2, 0.6, 0.3; ANYmal C: same as CUTE | a kerb of height H costs about 2.1 H next to it (CUTE: 2.9 H): edges and adaptive samples stop at 0.15 m (0.11 m), every sample at 0.20 m (0.15 m). The edge limit is the height the AEDE local planner treats as an obstacle on the platform (`obstacleHeightThre`: 0.15 m, ANYmal C 0.10 m). With CUTE's scales the rough floor of the mine (height noise of 0.05 m costs 0.33) closed a 2 m gap between a rock and the tunnel wall for the Scout |
| `step_weight` | 0.25 | same | |

GBPlanner's own `max_inclination` (25 deg, on the elevation map) is unchanged and applies with and without CUTE.

## Forward-only LiDAR (husky, anymal_c)

GBPlanner accepts an edge only where the whole robot box (`RobotParams/size` plus `size_extension`, 0.99 to 1.39 m
square for the Husky) is known to be free. It clears that box at the robot's own position, nothing more. The
Livox Avia sees a 70 deg wedge ahead, which is narrower than the box for the first 1.2 m, so at the start no edge
leaves the root vertex: "Formed a graph with [1] vertices and [0] edges", "No feasible path was found", and PCI
asks again at once (1085 planning calls in the first 55 s of a Husky run in the mine, 0 m travelled).

`start_forward_m` (bridge) sends the robot that far straight ahead through the AEDE local planner before the first
planning request (`start_forward_timeout_s` ends it when the way is blocked). 3 m ahead the robot stands inside
the wedge it saw from the start, and from then on it drives through space it has seen from behind. With it the
same Husky gets its first path 0.3 s after the request.

## skid_bridge.yaml

`sensor_height_m` is the platform's LiDAR height above the ground (0.75 / 0.62 / 0.88 m). The elevation map and
the travel map are filled under the robot within `footprint_radius_m` / `travel_fill_radius_m` (1.5 m; ANYmal C
1.8 m): the LiDAR never sees that ground, and GBPlanner cannot leave a root vertex without it. The travel map
(`cute`) gets this circle only until the robot has driven `travel_fill_start_m` (2 m) by its odometry; afterwards
only ground on which its body has stood is filled, and everything else that was never seen stays blocked. A
circle filled all run long would open ground that the LiDAR cannot see, such as a ditch. The elevation map's circle is unchanged; it
gives heights, and `cute` blocks unseen ground by the travel map, `gbplanner3` does not. The other keys
are explained in the file. `path_step_m` is the spacing the bridge interpolates PCI's vertex path to.

## Drone (GBPlanner 3 in its aerial mode)

`SKID_R<n>_PLANNER=gbplanner` named for a drone that flies (`SKID_DRONE_MODE=aerial`) runs GBPlanner 3 with
`RobotParams/type: kAerialRobot` (`skid_exploration/launch/include/gbplanner_aerial.launch`).
Only the robot's own variable does this: `SKID_PLANNER` means the ground robots only, and
`cute` (traversability of the ground) is rejected for a drone. The folder is `config/gbplanner/drone/gbplanner3/`
(no `cute` variant, no `height_mapping.yaml` / `heuristic_travel.yaml`).

The planner files are GBPlanner 3's own aerial configuration (`gbplanner/config/uav/gzc/cave_exploration`, RMF with
an OS0-64) with the changes below; each changed line carries a `skid:` comment. The behaviour tree is that
configuration's (`gbplanner/config/uav/gzc/cave_exploration/main_tree.xml`), used in place.

| Parameter | cave_exploration | drone | Why |
|---|---|---|---|
| `RobotParams/size`, `center_offset` | 0.4, 0.4, 0.4; -0.1, 0, 0 | 1.1, 1.1, 0.54; 0, 0, 0 | the body envelope of the flight backend (`skid_aerial_navigation`: cylinder of radius 0.55 m and half-height 0.27 m); the odometry is the body centre |
| `SensorParams/sensor_list`, `PlanningParams/exp_sensor_list` | OS064 (+ Cam) | MID360x2 | the two Mid-360 as one sensor at the body centre |
| sensor `fov`, `resolution` | 360 x 90 deg, 10 deg | 360 x 104.4 deg, 5 deg | elevation -52.2 .. +52.2 deg of the two sensors together; ray spacing as on the ground platforms |
| sensor `max_range`, voxblox `max_ray_length_m` | 15 m, 20 m | 16 m, 16 m | the range the flight backend maps to (`aerial.yaml`, `max_ray_length`): planner and backend then know the same space |
| sensor `frontier_percentage_threshold` | 0.1 | 0.0027 | 65 m of unknown ray length, as on the ground platforms ("Frontier threshold") |
| `BoundedSpaceParams/Local` | +-15 m | +-12, +-12, +-1.5 m | inside the mapped range; small steps in height, see "Height" below |
| `BoundedSpaceParams/Global` | -1 .. 1000 m in x, +-1000 m | settings of the scene | horizontal as for the ground robots; height `SKID_GB_AERIAL_Z_MIN` / `_MAX`, m in `<robot>/map`, whose origin is the body centre at start (campus -6 .. +8 m, mine +-20 m in the same scene files; without them +-10 m) |
| `PlanningParams/v_max`, `v_homing_max`, `yaw_rate_max` | 2.0, 2.0, 0.8 | 0.6, 0.6, 0.6 | the drone's limits (`skid_aerial_control/config/tracker.yaml`, `aerial.yaml`) |
| `PlanningParams/traverse_length_max` | 12 m | 6 m | chosen for hop flight (a stop at each goal, about 0.25 m/s on average: 6 m is 20 to 30 s between two planning steps); kept for continuous flight, where a path lasts about 10 s ("Flight mode") |
| `geofence_checking_enable` | true | false | no geofence |
| voxblox `tsdf_voxel_size`, `truncation_distance` | 0.4, 0.8 m | 0.2, 0.6 m | the backend's map resolution |
| voxblox `use_tf_transforms`, `use_freespace_pointcloud`, `pointcloud_queue_size` | True, True, 5 | False, False, 20 | the ray origin of each scan comes on the `transform` topic; rays without a return come inside the point cloud (below); two sensors |
| PCI `path_end_dist_thr`, `path_progression_*`, `interpolate_traj`, `planner_trigger_lead_time`, `RobotDynamics` | 2.4 m, 13.2 m, true, 1.3 s, 1.8 m/s | 2.0 m (2.4 m with continuous flight, set by the launch file), 1000 m, false, 0, 0.6 m/s | as on the ground platforms ("PCI path progress"): the bridge follows the path, PCI only asks for the next one near its end |

### What flies

GBPlanner plans a 3D path of body positions; the drone's own flight backend flies (`skid_aerial_navigation`: one
body goal on `/<robot>/way_point`, its own route through the space it has observed free, the height band
`SKID_DRONE_MIN_AGL` .. `SKID_DRONE_MAX_AGL` above measured ground, trajectory, tracker), as it does for TARE.
`gbplanner_aerial_bridge.py` stands between them and differs from the ground bridge in these points:

- odometry: the body centre (`/<robot>/aerial/body_odometry`), no LiDAR offset; all distances in 3D;
- one goal at a time, never a look-ahead point that slides while the robot moves. `SKID_DRONE_FLIGHT=hop`: the
  backend ignores every waypoint while it flies, so the bridge chooses the next goal only when the backend is
  not flying: `hop_m` (3 m) along the path from the nearest path point. `continuous`: the goal is the end of the
  straight stretch ahead and the next one is handed over in flight ("Flight mode" below);
- the goal is checked first: `aerial_navigation/query_state` says whether the backend has observed the body volume
  at the goal free and inside the height band. Outside the band over measured ground the goal's height is moved
  into it (with `SKID_DRONE_NEARBY_GROUND=on` the answer itself gives the heights allowed at each place, also over a car or a
  container: `goal_heights`); in unobserved space a nearer path point is taken (`hop_m` / 2, / 4); if no point can be flown for
  `reject_restart_s` the path is given back to the planner (PCI stop + automatic planning);
- the same restart at the end of a path whose end was moved in height (`end_wait_s`), after `stall_s` without motion
  and `planner_retry_s` after a failed planning call;
- start: the simulated drone is spawned hovering (`SKID_DRONE_ALT`) and holds; there is no take-off from the ground.
  Planning is requested when the fleet controller has released the robot, the backend reports its map ready and
  the body in observed free space (with `SKID_DRONE_NEARBY_GROUND=on` also while only its height is wrong), and `start_delay_s` has passed. PCI's own take-off motion (`init_motion_enable`)
  is off;
- the waypoint goes out where TARE's aerial waypoint does (`/<robot>/way_point_raw`, frame `<robot>/map`, body
  centre), so the mux, the stop arbitration and the guard in front of `/<robot>/way_point` stay in the chain.

### Flight mode (`SKID_DRONE_FLIGHT`)

`continuous` is the default; `hop` is selected with `SKID_DRONE_FLIGHT=hop`. The setting acts only on a drone
with GBPlanner 3; it has no effect on a drone with TARE.

`hop`: the backend plans every flight from rest to rest and gives a piece of length d the time
`max(0.8 s, 2 d / max_speed, sqrt(6 d / max_acceleration))`. The mean speed of a flight is then at most half of
`max_speed` (0.3 m/s) whatever its length, and a waypoint that arrives during a flight is ignored, so the bridge sends
goals `hop_m` apart and the drone stops at each: 25 m per 100 s alone on the campus.

`continuous` changes three things and no limit:

- time allocation in the backend (`flight_mode: continuous`, `cruise_profile.h`): the speed along the route rises to
  `max_speed`, is held, and falls to zero at the goal. A change of speed dv takes 1.5 |dv| / `max_acceleration`
  (a smooth step whose peak acceleration is the limit): 1.8 s and 0.54 m from rest to 0.6 m/s. The polynomial through
  the points of this profile is checked like every trajectory (speed and acceleration peaks, the body volume in
  observed free space, the height band); if its peaks pass a limit the profile is made again with lower ones; if
  no trajectory results, the rest-to-rest times are used. 6 m take 11.9 s instead of 20 s;
- a goal that arrives during a flight (`retargetGoal`): the new trajectory starts from the state the flown one will
  have `retarget_lead` (1.0 s) later, with position, velocity, acceleration and yaw continuous, and replaces it at
  that instant. A turn is a blend from the flown velocity to the new direction over 1.5 |dv| / `max_acceleration`
  (a right angle at 0.6 m/s: 2.5 s), so how far a turn slows the drone follows from the acceleration limit. The
  new trajectory passes the same checks, on the planning snapshot and on the newest map. If it does not, or is not
  ready in time, the flown trajectory stays: it ends at rest at its own goal, inside space that was checked, and
  the new goal is then taken from there;
- the bridge (`flight_mode`): the goal is the end of the straight stretch of the path ahead (no path point farther
  than `chord_tolerance_m` from the chord; default the backend's `body_radius`, 0.55 m). The next stretch is sent
  when the body is within 0.75 v^2 / a + v (`retarget_lead` + two bridge periods) = 1.38 m of the goal, which is the
  braking distance of the profile plus the way flown until the hand-over; a new path is sent at once. A flight the
  backend stops for a reason that is not the goal (a late scan, the measured state of the body while it brakes) is
  continued with the same goal (`goal_resumed`) instead of a shorter one. The return to the arrival point of the
  RSSI hold is sent during the flight too;
- PCI asks for the next path 2.4 m before the end of the path in hand (GBPlanner 3's own value; 2.0 m with `hop`):
  planning takes about 1.3 simulated s and the hand-over 1.3 s, 1.5 m of flight at 0.6 m/s, and the braking for the path
  end starts 0.54 m before it.

Obstacles and unmeasured ground are handled the same way in both modes: every trajectory, also one taken in flight, is refused
unless the whole body volume along it is observed free and inside the height band, the flown trajectory is checked
again with every scan, and a trajectory always ends at rest.

Measured with the drone alone on the campus, 400 s, same start:

| | `hop` | `continuous` |
|---|---|---|
| travel per 100 s | 25.3 m | 49.3 m |
| farthest from the start | 77.7 m | 126.6 m |
| mean speed over 2 s windows (median) | 0.26 (0.24) m/s | 0.50 (0.56) m/s |
| stops at a goal | 30 | 0 (37 trajectories taken in flight) |
| stalls of 30 s | 0 | 0 |
| tracking error, set-point to body: mean, largest | 0.016 m, 0.062 m | 0.027 m, 0.068 m |
| height above measured ground (band 0.8 .. 5.0 m) | 0.83 .. 2.89 m | 1.50 .. 4.04 m |
| nearest LiDAR hit to the body centre | 0.94 m | 0.54 m (0.42 m to the side, at least 0.33 m above or below: outside the body volume) |

With RSSI guidance (one drone from 28 m, `continuous`): hold level after 122 s (`hop`: 170 s), HOLD at the arrival
point after 182 s (195 s), hover without drift; the return to the arrival point is taken in flight 2 s after the
request (`hop`: 5 s, after the hop in flight). Near the anchor the planner's paths are shorter than
`path_end_dist_thr`, so a new path comes every 2.6 s and is taken at once: the approach from the hold level to the
touch level follows every change of the planner's choice (51 s; `hop` 11 s).

The speed limit is 0.6 m/s in both modes (in the planner, the backend, the tracker and the model). For a flight
without stops the next path has to be in flight before the braking for the present path's end begins:
0.75 v^2 / a + v x 2.6 s <= 2.4 m gives 0.67 m/s at a = 0.5 m/s^2, and 0.59 m/s with the 3.2 s measured on a
loaded machine. A higher limit needs a longer `path_end_dist_thr` first (4 m: 0.93 m/s).

### The planner's map

`gbplanner_aerial_scan.py` gives voxblox both Mid-360 (`/<robot>/velodyne_points`, `/<robot>/mid360_top/points`):
`sensor_scan` holds the lower one only, which never sees the space above the body, and the planner accepts an edge
only where the whole body box is known free. A ray without a return (`beam_status` 2) is sent as a point 20 m away,
beyond `max_ray_length_m`, so voxblox clears along it up to 16 m and adds no surface (the backend clears such rays
too). Returns from the drone itself are removed. Each scan goes out relative to its ray origin in the axes of
`<robot>/map`, with that origin on `gbplanner/sensor_transform` (interpolated estimator pose).

### Height

GBPlanner's aerial mode has no notion of height above ground: a vertex is valid where the body box is free and
inside the Global box, and unknown space inside that box counts as gain. The backend refuses a goal outside its
height band. Three things keep the two together: the Global box is a height band per scene, not the sky; the Local
box lets the height change by 1.5 m per planning step; the bridge moves a goal outside the backend's band into it.
A planner-side test of the height above ground (in `Rrg::sampleVertex`, from the elevation of the voxblox map)
would remove the mismatch at its source; it is not done here (it is a planner patch, see `exploration/patches/`).

### RSSI guidance, arrival and hold (`SKID_RSSI_GBPLANNER=true`)

The same switches as for a ground robot (`SKID_RSSI_GBPLANNER`, `SKID_RSSI_ANCHOR_ESTIMATE`); off, the drone runs as
described above. The guidance itself is the planner's (`gbplanner/rssi_guidance.h`); what a flying robot adds:

| what | where | why |
|---|---|---|
| horizontal path length in the RSSI metrics | planner, `PlanningParams/rssi_planar_length`, default by `RobotParams/type` (`exploration/patches/after_cute/gbplanner_ros_aerial.patch`) | the cue and the progress along it are horizontal; with the 3D length a path that climbs is ranked down for its climb. Height stays the planner's and the flight backend's |
| the planner's `rssi_*` parameters and `rssi_planner_inlet_node` | `launch/include/gbplanner_rssi.launch`, included by `gbplanner_aerial.launch` | the same parameters and node `gbplanner.launch` sets for a ground robot |
| the judge reads the body centre | remap of `/<robot>/state_estimation` to `/<robot>/aerial/body_odometry` for the inlet | the arrival point is flown back to as a body position (the LiDAR pose is 0.2 m lower) |
| arrival level referred to the ground robots' antenna height | `rssi_aerial_arrival_level.py`, `skid_rssi.yaml`; the inlet reads `/<robot>/rf_arrival_sample_level` | a level is a 3D distance. `SKID_ARRIVAL_DBM` / `SKID_TOUCH_DBM` are two horizontal distances for a robot on the ground (campus: 3.78 m and 1.64 m); the drone gets the level a ground robot's antenna would read at its horizontal position, from its own level and its height above ground, so it arrives at the same two distances at any flight height |
| hold = hover | `gbplanner_aerial_bridge.py`, `stop_planner_when_held` | the flight backend hovers on `final_stop`; the adapter stops PCI so that no path waits behind the hold |
| return to the arrival point | `gbplanner_aerial_bridge.py`, `/<robot>/rf_arrival_retreat` | flown as a body goal, asked of the backend like any goal (observed free, inside the height band); a hop in flight is finished first |

Values `rssi_aerial_arrival_level.py` uses: transmit power, frequency, the anchor antenna's mounting height and the
robot's antenna offset from the RF configuration (`/sionna_observation/...`); `reference_antenna_height_m` 0.90
(`skid_rssi.yaml`). It does not read the anchor's position.

### Merge verification drive (`SKID_MERGE_VERIFY=on`)

A merge server can send the drone along another robot's track to verify a merge. No such server is in this repository
(`exploration/configs/skidpp.env` sets `SKID_MERGE_VERIFY=off`); this section describes the drone's side. `gbplanner_aerial_bridge.py` flies the
track (`~merge_verification`, set by `gbplanner_aerial.launch` when `SKID_MERGE_VERIFY=on` and
`SKID_MERGE_SERVER=commergepp_inlier`), and `robot.launch`
leaves the drone's waypoint mux on the bridge's waypoint: the server's own goal is a point up to 4 m ahead at the
height of the LiDAR, which the flight backend would fly to in a straight line.

| what | rule | why |
|---|---|---|
| when | `active` true and goals no older than 1 s (`VerificationDrive` of `gbplanner_robot_bridge.py`) | one rule for every bridge |
| planner | PCI stopped once and its path dropped; afterwards a drone that was held is held again, any other plans again | as in the hold: no path may wait behind the drive |
| where | along the server's `path` (x and y), never farther along it than the server's `goal`. A goal is the farthest point of the path to which the straight line from the body leaves no point of the path in between more than `chord_tolerance_m` aside (0.55 m, the backend's body radius); `hop`: at most `hop_m` ahead | the merge server looks for the same places on both tracks (within about 2 m); the server's goal alone cuts a right-angled corner by up to 1.4 m and a U-turn by 2 m |
| height | the height of the body when the drive took it (its hover height), moved only where the backend's height band over measured ground asks for it | the heights of the path are those of the robot that drove it |
| in flight (`continuous`) | within 1.38 m of the goal in flight the next goal is handed over, chosen by the same rule from where the body is; where the path turns too sharply for that the flight ends at its goal | no stop at every goal; the corner is not cut by more than the same 0.55 m |
| `unreachable` | no goal flown for `reject_restart_s` (6 s): no point of the stretch observed free at that height, or the backend refused the flight; once per goal | the server ends the drive and does not try the stretch again |
| `final_stop` set | nothing is sent and nothing is reported | the backend takes no goal; the server ends a drive without progress itself (45 s) |
| after the drive | a drone that hovered in a hold flies back to its hover point (one goal, given up when not flown for 6 s) | the server's return leg ends within its reach radius (1.5 m) of that point |

The return to the RSSI arrival point (`/<robot>/rf_arrival_retreat`) comes before a drive, as in the ground bridge.

Measured offline (the bridge, the server's own path follower, a
backend that flies straight; a track with a right angle and a U-turn of 1.5 m radius, the drone 2.6 m above it): body
at most 0.41 m from the path in both flight modes, height unchanged, back at the hover point and held. Measured in the simulator
(drone alone on the campus, continuous, a stand-in for the server with the server's follower; 20.5 m back along the
drone's own track and the same way again, taken while it explored at 1.95 m above ground): all 29 goals taken in
flight, 20.5 m in 41.8 s and in 38.8 s (0.49 and 0.53 m/s), body at most 0.29 m from the path (mean 0.04 m) once it
had turned round, height above ground 1.74 to 2.20 m, tracking error at most 0.05 m, planning again 1.2 s after the
release. A drone that is taken in forward flight first flies on (here 1.6 m beyond the start of the path, about 10 s
until it was back on it). Not simulated: the drive of a drone taken from its hover hold, and the server itself.

Two things the server decides: its look-ahead is measured in 3-D from the LiDAR pose, so for a drone 2.6 m above the
track's heights the goal is 2 to 3.5 m ahead instead of 4 m (flown without a stop all the same); and it judges
progress from `/<robot>/state_estimation` (the LiDAR pose), whose distance from the path differed from the body's by at
most 0.06 m.
