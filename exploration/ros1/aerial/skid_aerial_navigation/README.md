# skid_aerial_navigation

The drone's flight layer: a map of what its two LiDARs have observed, and a planner that flies one body goal at a time through
space observed free. It does not choose where to explore. The goal comes from the exploration planner (for GBPlanner 3 through
`gbplanner_aerial_bridge.py` of `skid_exploration`); the set-points go to `skid_aerial_control`.

| Part | File |
|---|---|
| node `aerial_navigation` | `src/aerial_navigation_node.cpp` |
| map library `libskid_aerial_map` | `src/observed_map.cpp`, `src/nearby_ground.cpp`, `include/skid_aerial_navigation/` |
| path search and polynomials | `vendor/fuel/`, a subset of FUEL with local changes ([README](vendor/fuel/README.md)) |
| launch, parameters | `launch/navigation.launch` (arguments `robot`, `log_dir`, `use_gt_odometry_twist`, `flight_mode`), `config/aerial.yaml` |

## Interface

All names are under `/<robot>`, all positions are of the **body** origin in `<robot>/map`.

| | Name | |
|---|---|---|
| in | `way_point` (`PointStamped`) or `aerial/goal` (`PoseStamped`) | the goal |
| in | `state_estimation` | pose of the level sensor frame `<robot>/velodyne`; the body is (0, 0, +0.20) m from it |
| in | `velodyne_points`, `mid360_top/points` | raw points of the lower and the upper sensor |
| in | `aerial/origin` | origin of the robot's map; a new one clears the map |
| in | `final_stop` | any level but 0 holds the drone |
| out | `aerial/setpoint` | 50 Hz, one point: body position, velocity, acceleration, yaw with rate and acceleration |
| out | `aerial/body_odometry`, `aerial/status`, `aerial/events` | body state, `AerialStatus`, JSON events (also in `<log_dir>/<robot>_aerial_events.jsonl`) |
| out | `aerial/{occupied,free,ground,frontier}_cloud`, `aerial/planned_{path,trajectory}` | the map and the plan. Frontier: observed-free cells beside unknown ones |
| out | `aerial/planning_scan`, `aerial/planning_scan_origin` | the hits of both sensors in `<robot>/map` with their own times and `lidar_id` (0 lower, 1 upper), for a planner that uses both; not for localization or the joint map |
| service | `aerial_navigation/query_state` | per position: free, occupied, unknown or outside the height range, and the ground there |
| service | `aerial_navigation/query_paths` | checked paths between pairs of positions |

After a change of a message or service, build this package together with its users (`skid_exploration`, `skid_rendezvous`);
otherwise ROS refuses the connection because the MD5 sums differ. The ROS 2 package `exploration/ros2/skid_aerial_navigation` has a copy
of `AerialStatus.msg` that must stay the same.

## Sensors and the observed map

The sensors and their mounting are described in the [README of skid_aerial_control](../skid_aerial_control/README.md). Only the
lower sensor feeds localization, keyframes and the joint map; this package uses both for planning.

- A lower scan needs an estimated pose with exactly its own time stamp. An upper scan is placed by interpolation between two poses at
  most 0.15 s apart, never by extrapolation. Each sensor has a queue of at most four scans, from which the newest one with a valid pose
  is taken: a queue of one would starve a sensor whose scans are always slightly newer than the latest pose. Scans older than 0.5 s are
  dropped.
- `beam_status` tells hits from completed rays without a hit. A completed ray clears its measured length, at most 16 m. Invalid
  rays and points without the field clear nothing. A ray that ends abnormally in the traversal is dropped whole.
- Returns from the drone's own sensor housings are left out, with 1 cm of tolerance.
- The voxels are 0.20 m. The body is a cylinder of 0.55 m radius and 0.27 m half-height, which covers rotor guard, sensors and
  tracking error. Every voxel it touches must be **observed free**; unknown space blocks, also above the body.
- Estimator input, mapping, queries and the 50 Hz commands have separate callback queues, so that map work never delays the hover.
- Speed and acceleration of the body come from the odometry's twist (ground-truth odometry) or from a robust quadratic fit over at
  most 2.5 s of poses. The fit needs 0.6 s of poses without a gap of 0.25 s; until then no goal is accepted. It smooths, so it can
  lag behind quick changes. Poses are never filtered.

## Ground and height

Ground is a measured lower surface under the body; the LiDAR hits are its only source.

- Each fine cell keeps at most nine recent per-scan minimum returns and stands for their lower quartile, so that one low outlier does
  not stay for ever. Returns expire after 3 s.
- Planes are fitted with RANSAC: inliers within 0.075 m, RMS residual at most 0.05625 m, slope at most 0.58, at least 12 inliers,
  confidence at least 0.60. The fit radius is 1.6 m, then 1.2 m and 0.8 m where the ground is curved. With too few points a ring of 3 m is
  used.
- A plane holds only inside the hull of its own inliers. Neighbouring patches join the ground under the body when step and slope
  allow it.
- A correction of more than 0.25 m needs a surrounding ring (1.6 to 3 m) that agrees with it; without one the ground is unknown.
  So an isolated top is not taken for ground when the floor around it is seen. A platform larger than everything observed cannot be told from
  ground ("Heights over objects" below adds a memory of the ground around the drone).

During planning the body must be `min_agl` to `max_agl` (0.8 to 5 m) above measured ground; 2 m is preferred. The same variables
(`SKID_DRONE_MIN_AGL`, `SKID_DRONE_MAX_AGL`) set the limits of the exploration planner.

Where no ground is measured, `allow_unknown_ground: true` lets the drone fly by its own height instead: the reference is the body
height of the planning snapshot, and with `allow_unknown_ground_vertical_motion: true` a path may leave it by at most
`unknown_ground_max_vertical_change` (5 m); otherwise by `current_height_tolerance`. This says nothing about the distance to the
ground: `ground_known` stays false, `ground_height` and `agl` stay NaN, and every body volume must still be observed free.
`height_mode` tells which reference is used (0 none, 1 measured ground, 2 body height). With `allow_unknown_ground: false` such places
are refused.

## Planning and flight

1. The route follows the measured surface, or the requested heights where the ground is unknown. If that is not free, a 3-D A* searches a way
   around. A goal that cannot be reached is refused; it is never moved.
2. FUEL's minimum-jerk polynomial smooths the route, starting from the present velocity and acceleration and ending at rest. If it cuts a
   corner into something, segments that stop at the corners are used.
3. The whole trajectory is checked for the body volume, height, speed (0.6 m/s) and acceleration (0.5 m/s²), on the planning snapshot
   and again on the newest map just before it starts.
4. In flight every new scan rechecks the rest of the trajectory for the body volume, and for the height range with
   `SKID_AERIAL_INFLIGHT_HEIGHT` or `SKID_DRONE_NEARBY_GROUND`.
5. The goal is reached when the trajectory has ended and the measured body is within 0.20 m of it, slower than 0.12 m/s. A later scan
   counts as the observation from there. A planned goal is never reported as visited.

When a flight stops, the drone holds the position it has at that moment. Further refused goals or stops do not move that position.

`flight_mode` sets how the time along a route is allotted (`navigation.launch`, default `hop`; `robot.launch` sets `continuous`
through `SKID_DRONE_FLIGHT`):

- `hop`: every flight goes from rest to rest. A piece of length d gets `max(0.8 s, 2 d / max_speed, sqrt(6 d / max_acceleration))`, so the
  mean speed is at most half of `max_speed`. A goal that arrives during a flight waits for its end.
- `continuous`: a speed profile along the route (`cruise_profile.h`) goes up to `max_speed`, holds it and comes down to zero at the
  goal. A change of speed dv takes 1.5 |dv| / `max_acceleration`, which keeps the peak acceleration at the limit. A different goal that arrives
  during a flight is planned from the state the flown trajectory will have `retarget_lead` (1.0 s) later and taken over at that
  instant, with position, velocity, acceleration and yaw continuous. If that is refused or not ready in time, the flown trajectory
  stays and the new goal is taken from rest. If the cruise polynomial of a goal from rest is refused, the times of `hop` are used
  (`time_allocation` event). Events: `retarget_planned`, `trajectory_retargeted`, `retarget_refused`.

## Planning snapshots and the map store

The observed map (`include/skid_aerial_navigation/observed_map.h`, `ObservedMap`) keeps its voxels in a
`BlockVoxels` store: blocks of 16^3 voxels shared between the live map and its planning snapshots. A snapshot
copies only the block table; a scan that writes into a block a snapshot still holds clones that block first (copy
on write). Copies and writes happen under the live map's lock, and scan integration waits for them. Cloning the whole
map instead takes up to 1.3 s of wall time over open ground: scans go stale (`stale_mid360_scan` holds) and the drone stalls.

A planning cycle works on one snapshot: `snapshot_id=0` in a query asks for the current map, the answer names the
snapshot, and later queries send that id. Four snapshots are kept, for at most 120 s of wall time. An expired id or one from
before a new origin gives no answer.

| Parameter (`aerial_navigation`) | Default | Meaning |
|---|---|---|
| `snapshot_period` | 0.5 s (simulated) | a timer clones the map this often when it changed, so queries find a fresh snapshot; 0 = clone only on demand |
| `snapshot_max_lag` | 1.0 s (simulated) | an unpinned query (`snapshot_id=0`) reuses the newest snapshot while its map is at most this old; 0 = a clone whenever the map changed |

One clone runs at a time. A clone over 0.25 s of wall time is logged as the event `snapshot_clone_slow`
(`wall_s_<seconds>`) in `<robot>_aerial_events.jsonl`. The accepted trajectory
is always checked against the live map.

**After a change of `observed_map.h`, rebuild every package that includes it or links `libskid_aerial_map`.** The header
defines the class layout. A program built with the old one reads the map as unknown everywhere, and the drone never moves.

## Heights over objects (`SKID_DRONE_NEARBY_GROUND`)

`nearby_ground` (default false; then nothing of this section acts) makes one function, `ObservedMap::heightRange(p)`, the only
source of the heights that a body may have at a place. The start check, the choice and the check of goals, the A* nodes, the
trajectory, its recheck in flight, `QueryState` and `AerialStatus` use it, and through these two the GBPlanner bridge and the radio arrival.

**Two heights.** `ground(p)` is the surface straight below, a roof included. `NearbyGround` (`nearby_ground.cpp`) remembers
beside it the ground around the drone: 0.6 m places with their fitted planes.

- A surface joins it when it is measured straight below the body and is not higher than what is remembered (the ring check of
  the ground fit still decides whether it is a surface at all), or when it continues what is remembered: its own place within
  0.25 m, or a neighbouring one within the step that the slope limit allows (0.35 m). So a ramp leads up to a floor, and the
  ground beside a car is known before the drone comes down there. What stands higher is remembered as a *top*.
- A place without returns keeps its last value while it lies within 6 m of the body (`NearbyGround::kRange`). A fitted plane is extended by
  at most 3 m. Where nothing was ever measured, the nearest remembered ground within 6 m stands in.
- These places do not make one surface: where the nearest one changes, the height can jump by a metre. They shape a path only while it stays inside the
  gradient that holds over unknown ground (0.65). A steeper one is shaped as without the switch, but over a top it still counts from the ground beside it. The range holds for both.
- When no ground is left within 6 m, the surface straight below becomes the ground: a terrace, or a very wide roof.
- Work per scan: at most 20 fits (`kNearbyFits`), and the search goes on at the next scan where this one stopped. The number is fixed,
  not a time, so a replay gives the same map on every machine. A place is measured again at most once a second.

**The range.** `lowest = max(ground, top) + min_agl`, `highest = ground + max_agl`. The upper limit never moves: over a top so high that
`lowest > highest` no height is allowed, so there is no goal and no path. Where neither ground nor surface is known the rule for unknown ground above holds.

**Outside the range.** A drone at rest with a free body volume is asked once a second (`height_watch.h`), without any goal, not before its
first goal has come, and never during an external stop or a radio arrival hold:

1. too low: straight up into the range, 0.25 m inside it, at most `below_band_climb_maximum_deficit` (default the larger of 0.6 m and
   `min_agl` - 0.25 m); too high: straight down, the same way, without a greatest length. The whole column must have been observed free
   (`agl_recovery.h`). It is planned from rest, and an attempt that failed only because the drone still moved is repeated at the next tick;
2. neither is offered: a goal may be flown along a path that is nowhere farther outside the range than the body is (`PathHeights`,
   3 cm of tolerance, and at most 5 cm below a body that is too low or above one that is too high). Every other check stays.

A range narrower than 0.5 m (a top 2.8 to 3.3 m high with 1.7 and 5.0 m) is entered to its middle. The recheck in flight always looks at the range as well.

**What the messages say.** `AerialStatus`: `nearby_ground` (the switch), `range_known`, `range_ground`, `lowest_body_height`,
`highest_body_height`, `over_top`, `body_volume_state` (the body volume without the height rule). `QueryState`: the same per position, `surface_measured`,
`free_below` (observed free down to `min_agl` below) and `height_exception` (case 2 is in force). With the switch off they are empty or false.
`ground_known`, `ground_height` and `agl` keep their meaning; the states and the reference height follow the range when the switch is on.

**Limits that are known.** The rule knows heights, not things.

- An edge higher than `max_agl` - `min_agl` cannot be flown up unless measured ground leads up to it, and out of a pit deeper than that
  the drone does not come by itself.
- Beside a lower yard the ordinary ground can count as a top for the last 6 m: the lowest height is then the same, the highest one counts from the yard.
- A step down of more than 0.35 m (the edge of a very wide roof, of a road above a yard) is noticed only when the lower ground is measured straight below, which
  takes a body no higher than about 3.7 m above it (3.3 m in the HERCULES simulator). A drone that leaves the edge higher up has its limits counted from the upper level for 6 m, and
  then no range is known and the rule for unknown ground holds, as without the switch: there is no upper limit until it comes lower by itself, although the ground beside it
  is measured, because a new ground only begins straight below. Calculated: 5.1 m above the road behind a plate of 22 x 8 m, 2.8 m high, and
  5.1 m above a yard 1.5 m lower than the road behind a van, for as long as the paths kept that height. In a simulated campus run, after 11 m over
  rock up to 3.2 m higher than the ground before it: no range for 127 s, for 93.5 s of them more than 5.0 m above the terrain, 6.4 m at most. `ground_measured_now` in
  `*_rf_arrival_level.jsonl` is false at such times.
- A crest is such an edge too: behind it the ground is remembered from its side. In another campus run (1000 s) the drone was more than 5.0 m above the terrain
  straight below it for 20.5 s, at most 5.8 m where its own count said 5.3 m, and still 5.2 m after it had come down by itself (true poses over the triangles of the scene;
  without the switch: 83 s, at most 7.1 m).
- Remembered ground is right in the median and wrong beside edges. Replayed over the terrain of the campus with the true poses of three flights, that below the body was within
  0.02 m in the median, but 7 to 15 % of it more than 0.3 m off, 3.9 m at most (of measured ground up to 2 %). In the two runs above 19 heights were refused, 5 of them rightly
  (5.0 to 6.1 m above the terrain) and 14 wrongly (0.8 to 4.8 m); the drone then stops and plans again. Once the ground counted 2.1 m too low, the goal was put 1.7 m lower for it, and
  the way over the rough ground there cost about 30 s.
- In a narrow gap between two tops of the same height the tops count, although the ground in it is measured straight below, because the plane fitted to one roof reaches over
  to the other. Calculated for two objects 2.4 m high (limits 1.7 to 5.0 m), flown between at 2.9 m: refused in 39 of 48 scans in a gap of 1.6 m, in 23 of 48 at 2.0 m, in none
  from 2.4 m on; without the switch in none. The lowest height is then that above the tops, so there is no way through such a gap where they are higher than `max_agl` - `min_agl`.
- A top stays where nothing is seen any more. Calculated: under a drone that hovers 3.5 or 4.7 m high, the roof of a car or a van that has driven away counts for as long as
  it hovers there (30 s); where it sees the road, the top is gone after 1.2 to 2.4 s. An ANYmal (0.9 m high) and a Scout, below or beside it, never counted as a top.
- A map that is started anew (a new `aerial/origin`) above a roof knows no other ground: the roof is the ground until the road is measured straight below.

## Settings

| Variable | Parameter | Meaning |
|---|---|---|
| `SKID_DRONE_MIN_AGL`, `SKID_DRONE_MAX_AGL` | `min_agl`, `max_agl` | height band of the body above measured ground, m (default 0.8 / 5.0) |
| `SKID_AERIAL_PLANNING_CLEARANCE_MARGIN` | `planning_clearance_margin` | extra body clearance in planning only, m (default 0) |
| `SKID_AERIAL_MIN_AGL_RECOVERY` | `min_agl_recovery_enabled` | when the planner reports a hover because it has no observed route (`sensor_coverage_planner/rssi_viewpoint_events`), a drone below its minimum height by at most `min_agl_recovery_maximum_deficit` (0.10 m) climbs back with `min_agl_recovery_clearance` (0.25 m); not during a radio arrival hold (default `false`; `configs/skidpp.env` sets `true`) |
| `SKID_DRONE_NEARBY_GROUND` | `nearby_ground` | `on`: heights over objects as above (default `off`: heights count from the surface straight below) |
| `SKID_AERIAL_BODY_RADIUS_M` | `body_radius` | radius of the body cylinder, m (default 0.55); a square body needs half its diagonal |
| `SKID_AERIAL_BELOW_BAND_CLIMB` | `below_band_climb_enabled` | `on`: a goal refused because the body rests below the height range starts a checked climb back into it (default `off`) |
| `SKID_AERIAL_INFLIGHT_HEIGHT` | `inflight_height_check_enabled` | `on`: the recheck in flight also applies the height range (default `off`) |
| `SKID_AERIAL_RIM_ESCAPE` | `rim_escape_enabled` | `on`: a drone that touches a blocked voxel at the rim of its body volume flies a short way out (default `off`; `rim_escape.h`) |
| `SKID_AERIAL_RIM_ESCAPE_MAX_DEPTH` | `rim_escape_maximum_depth` | no way out is offered from a voxel deeper in the body than this, m (default 0.15) |
| `SKID_AERIAL_ESCAPE_BY_TIME` | `escape_by_time_enabled` | `on`: the way out is asked for once a second as well, and after 10 s without one the drone reports `aerial/stuck` (default `off`; needs the rim escape) |
| `SKID_DRONE_LOCAL_TIMING` | `local_timing` | `on`: a trajectory slows down only where a limit is exceeded, not over its whole length (default `off`) |
| `SKID_AERIAL_BELOW_BAND_MAX_DEFICIT` | `below_band_climb_maximum_deficit` | the largest climb back into the band, m (default empty: 0.6, with `nearby_ground` the larger of 0.6 and `min_agl` - 0.25) |
| `SKID_DRONE_FLIGHT` | `flight_mode` | `hop` or `continuous`, above (`robot.launch`, default `continuous`) |

## Tests

In the exploration container; the first command builds the tests:

```bash
(cd /skidpp_ws && catkin build skid_aerial_navigation --no-deps --catkin-make-args all tests)
for t in /skidpp_ws/devel/lib/skid_aerial_navigation/aerial_*_test; do $t || break; done
python3 exploration/ros1/aerial/skid_aerial_navigation/test/nearby_ground_node_test.py     # the built node above a made van, about three minutes
python3 exploration/ros1/aerial/skid_aerial_navigation/test/escape_by_time_node_test.py    # the built node beside a pole, about two minutes
```

The two Python tests start their own roscore and need the workspace sourced. `aerial_raycast_regression_test` also replays
captured rays from the file named by `SKID_RAY_CAPTURE_PATH` (six numbers per ray: start, end); without it that case is skipped.
