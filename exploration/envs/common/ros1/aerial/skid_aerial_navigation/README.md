# TARE aerial flight backend

This package accepts only TARE/arbitration-selected BODY goals. It does not choose
exploration destinations. `QueryState` and `QueryPaths` share the map used to
validate every trajectory. All queries and outputs use `<robot>/map`, with the
current `aerial/origin` epoch and original estimator timestamps retained.

Aerial mode has a lower inverted MID360 at BODY `(0,0,-0.20)` m, optical roll π,
and an upright upper MID360 at `(0,0,+0.20)` m. **Only the lower sensor** feeds
localization, `registered_scan`, Commerge keyframes and the joint map.
The raw topic `velodyne_points` uses `<robot>/mid360_optical` axes. The filter
rotates physical hits once into the co-located level `<robot>/velodyne` IMU
reference for odometry and registration. Its zero-translation optical-to-IMU
extrinsic is Rx(π); the processed scan/IMU extrinsic is identity.

With `SKID_LIO_BACKEND=gt`, a C++ adapter interpolates source-stamped Gazebo
BODY poses at each original scan timestamp (real brackets, gap <=0.03 s),
applies the -0.20 m mount, and expresses the pose in its initial sensor frame.
`state_estimation` is the level sensor pose; adding the rotated `(0,0,+0.20)`
vector gives BODY. The tracker never applies this offset a second time.

The **planning occupancy map** consumes both raw streams. Lower acquisitions
require an **exact** matching estimator stamp. Upper `mid360_top/points`
acquisitions use their original times and real estimator brackets (gap <=0.15 s),
with linear position interpolation and quaternion slerp; no extrapolation.
The upper optical-to-lower-reference translation is `(0,0,+0.40)` m, rotation
identity. Each stream has an independent bounded pending queue.
Physical hits and completed
no-hit rays are distinguished by the vendor `beam_status` field. A genuine
miss clears only its bounded measured ray; invalid or missing metadata clears
nothing. Registration receives only hits, so misses do not create artificial
surfaces at maximum range. `aerial/planning_scan` interleaves both transformed
HIT-only acquisitions in `<robot>/map`, retaining each source timestamp and
`lidar_id` (0 lower, 1 upper). The existing TARE input gate forwards this topic
to `registered_scan_tare`. It never feeds the localization/registration chain.
TARE uses both sensors' origins, FOVs and separate occlusion range images.
The planning mapper applies each raw optical rotation before integrating rays.
The housing self-return mask follows both native housings, including
1 cm tolerance. The removed side sensor's former position is not self-masked.

At nominal BODY AGL 2 m the optical origin is 1.8 m above ground. The actual
CSV band (-52.164..+7.2123° elevation, 360° azimuth) observes flat ground from
about 1.40 m horizontal distance. The upper sensor observes -7.2123..+52.164°
from its own origin. Zenith/nadir blind cones remain; UNKNOWN is still blocked.
Both streams must be fresh for planning and post-arrival observation. Status
reports each scan stamp/count; `last_scan_stamp` is the older of the two latest
integrated acquisitions. A delayed scan cannot move the current-height reference
back to an older BODY pose. Verification is recorded in
the handoff notes of the earlier exploration code (not in this repository).

Body envelope is a cylinder radius 0.55 m, half-height 0.27 m, covering the actual
rotor guard/body, both sensors and tracking allowance. Every voxel intersected by that volume
must be observed free. During planning, measured ground constrains segment and
smooth-trajectory BODY AGL to [0.8,5] m; nominal AGL is 2 m. Resolution is 0.20 m.
The scene launch applies the same limits to TARE and the flight backend;
`SKID_DRONE_MIN_AGL` and `SKID_DRONE_MAX_AGL` override both together.
Unknown is blocked, including above-body/ceiling regions outside measured rays.

`allow_unknown_ground: true` relaxes only the terrain requirement. At an
unknown-ground location, the immutable map snapshot's BODY Z is a height
reference, not a ground measurement. With
`allow_unknown_ground_vertical_motion: true`, candidate layers and checked
paths may change height up to `unknown_ground_max_vertical_change` from that
reference. Every body volume and connecting segment must still be observed free.
`ground_known` remains false and `ground_height`/`agl` remain NaN; this policy
does not certify ground clearance or substitute an assumed floor. `height_mode`
is 0 (unavailable), 1 (measured ground), or 2 (current BODY height), and
`reference_height` exposes the chosen planning height in QueryState and status.
`QueryState.current_body_height` always supplies the snapshot BODY Z. A candidate
over measured ground uses its terrain-relative height; an unsupported column
uses the BODY reference plus the selected height offset. Routes interpolate
the requested heights in unknown-ground sections and blend near measured ground,
keeping the requested endpoints unchanged.
If an endpoint or blended segment cannot satisfy the planning constraints, the
request is rejected for replanning instead of changing its goal height.

3-D A* can detour around observed obstacles in a wholly unsupported area.
When the vertical option is disabled, `current_height_tolerance` retains the
legacy current-height constraint. During following, obstacle/unknown occupancy and stale sensor
checks still stop an unsafe trajectory, but terrain support and the AGL band are
not rechecked against a different ground estimate. New plans use current ground
and BODY measurements. No unknown occupancy is marked free.
Route events report `observed_free_3d_with_unknown_ground` for the new policy,
and `current_height_fallback` when the legacy height hold is used.
Setting `allow_unknown_ground: false` restores strict ground support.
Changes to QueryState/AerialStatus require rebuilding and restarting their clients.
In particular, `skid_msgs/rssi_gradient_exploration_node`
subscribes to `AerialStatus`. Rebuilding only `skid_aerial_navigation` leaves that
client with the old message MD5 and ROS rejects the connection. After message or
service changes, build the producer and consumers together:

```bash
catkin build skid_aerial_navigation tare_planner skid_msgs -j2 -p1
```

The same holds after a change of `nearby_ground` and the range fields of these two (the consumers are the GBPlanner
bridge and `rssi_aerial_arrival_level.py` in `skid_exploration`, `skid_rendezvous`, TARE and `skid_tare`; on ROS 2
`ros2/skid_aerial_navigation/msg/AerialStatus.msg` is a copy that must stay the same).

Nominal AGL is a soft route preference. TARE first checks the measured ground
plus 2 m surface (one XY ground query and one nominal-height state batch).
Columns without a usable surface route, or whose nominal view is already
visited, expand to the other observed height layers with a one-column overlap
for climbs/descents. A swept 3-D graph/A* connection remains available when
surface routes cannot connect the goal. Polynomial waypoints follow the measured
surface or interpolate the requested heights where ground is unknown. A change of more than
15 cm relative to a measured terrain preference is **not** an execution stop.
Live full-body collision and observed-space checks still stop invalid trajectories.
Short aerial tours also retain their selected observation viewpoints instead of
being discarded by the ground planner's 3 m global / 5 m local length cutoff.
This permits small safe steps to acquire the next terrain patch; the actual-body
connection is still checked before waypoint publication and again by the backend.

Each planning cycle pins an immutable map snapshot. `snapshot_id=0` on either
query service requests the current observed map; a successful response returns
`snapshot_id` and `snapshot_valid`. All subsequent candidate, graph and global
connection queries in that cycle send the same ID. Four snapshots are retained,
with a 120 wall-second maximum age; expired IDs and origin resets fail closed.
Only the snapshot copy needs the live map lock. State/connection calculations
run outside it, with exact directed endpoint/mode caches scoped to the snapshot.
Global neighboring-cell links and TSP connection costs are prefetched in batches
and reused for route construction. Accepting a goal and revalidating execution
always use the latest live map, so cached planning results cannot bypass safety.

Ground is a geometrically supported lower surface from actual measured hits.
Each fine XY cell keeps at most nine recent per-scan minimum returns; its lower
quartile is an actual retained hit, replacing the previous lifetime minimum.
Support expires after 3 s of sensor acquisition time. Plane fits retain the
oldest inlier timestamp and an immutable convex hull; every query checks both
freshness and whether its XY lies inside that measured hull. Cached cell planes
cannot extrapolate beyond support. RANSAC uses a 0.075 m per-point inlier bound;
the fitted plane requires RMS residual <=0.05625 m (0.75 times that bound),
slope <=0.58, >=12 inliers, spatial spread, sufficient inlier fraction,
and confidence >=0.60. Ground estimation accepts supported surfaces below the
physical body envelope; the configured [0.8,5] m operational AGL test applies afterward in
`bodyState`, so a measured floor can reveal an actual low-AGL violation.

The actual body patch is refitted first. A correction over 0.25 m invalidates the
old connected ground component and additionally requires fresh surrounding
annular support (1.6–3 m) agreeing with the local plane. Missing or conflicting
surrounding evidence leaves ground unknown; a retained continuity reference
prevents repeated scans from bypassing this check by reinitializing. Other
patches grow through the unchanged bounded elevation/connectivity checks.
Fits first use a 1.6 m radius, then retry 1.2 m and 0.8 m patches when curvature
prevents a valid larger plane. Every radius retains the same inlier, residual,
slope, confidence and enclosing-hull checks. Insufficient sample count/spatial
support can use a fresh 3 m measured support ring; an actually one-sided scan
still fails the hull test. Cache cells index overlapping measured patches:
when the indexed patch is unavailable or does not enclose a queried XY, the
nearest fresh adjacent patch may supply ground only inside its actual inlier
hull. No cache cell or plane extends beyond measured support. This avoids false
UNKNOWN seams where an actual-body fit covers only part of its cache cell.
Isolated elevated tops with observed conflicting surrounding floor
are rejected. A platform larger than all observed support remains geometrically
ambiguous; this is not semantic ground classification ("Heights over objects" below
adds a memory of the ground around the drone to it). No intensity field,
fixed zero-height, spawn coordinate or Gazebo truth supplies terrain. The
unknown-ground flight-height fallback is separate from this ground estimator.

The fifth slope fixture reached its first goal with real uphill flight, but
later failed the full-run AGL audit because the old lifetime-minimum cache kept
a biased low floor. That failure is retained as evidence; fresh-support recovery,
expiry, low-AGL reporting and isolated-top rejection have separate regressions.

The backend uses original FUEL A* and minimum-jerk polynomials; see
`vendor/fuel/README.md` for the pinned provenance and small patches. The selected
geometric route is smoothed with initial measured velocity/acceleration and
terminal zero derivatives, then the entire result is checked for occupancy, AGL,
velocity and acceleration. A stop-at-corner C2 fallback is checked if global
smoothing clips an obstacle. Yaw uses bounded quintic interpolation. No generated
z coordinate is overwritten. Map updates revalidate the remaining swept body
against observed occupancy, without applying a new terrain-height reference.

Estimator input and BODY odometry publication have a separate callback queue
from mapping and service queries. Mapping retains at most four original scans
and selects the newest scan with an available valid estimator pose.
This prevents a slightly newer scan from repeatedly overwriting one waiting for
its real right interpolation bracket. Raw scans require an exact
pose timestamp from the same acquisition used by registration.
Scans older than 0.5 s are dropped without changing their timestamps.
The 50 Hz command timer has another independent queue. Expensive map work thus
cannot block estimator publication or continuous hover commands; dropped scans
leave unobserved space unknown. Repeated rays ending in one voxel are traced
once. Traversal uses a hard endpoint-cell Manhattan bound and commits its free
cells only after reaching the measured endpoint, so a numeric fault cannot
clear a partial invalid ray or grow memory without bound. Spatial hashes mix all
coordinates, and ground fitting searches its local
measurement neighborhood instead of scanning the whole retained map.

Commands are stamped `trajectory_msgs/MultiDOFJointTrajectory` messages with one
current sample at 50 Hz (`time_from_start=0`), BODY p/v/a and yaw/rate/acceleration.
HOLD continuously commands the held pose with zero derivatives. Events distinguish
goal receipt, accepted path/trajectory, actual estimator arrival and a later new
Mid360 scan; a planned goal is never reported as an observed visit. The tracker
and force-based Gazebo actuator live in `skid_aerial_control`; launch/model wiring
lives in the bringup package. Arrival requires the certified polynomial to have
finished before the stationary endpoint replaces its p/v/a commands. Map checks
continue to validate the terminal state while waiting for measured arrival.
HOLD captures its reference once when active flight stops; repeated rejected
goals or repeated stop messages preserve that reference. They cannot make a
noisy estimator pose move the hover target each cycle.
Requested and selected goal positions remain identical; an unsupported goal
outside the current-height band is rejected rather than silently projected.

Measured BODY velocity/acceleration use a causal robust quadratic least-squares
fit over at most 2.5 s of original estimator positions/timestamps. There is no
dynamic-limit clipping or zero-acceleration prior. The fit is evaluated at the
latest acquisition time, but smoothing can delay response to changing dynamics.
At least 0.6 s of support is required; gaps over 0.25 s invalidate the history.
Until support returns, no BODY odometry with a fabricated zero twist is published
and no flight goal is accepted. Position, orientation and timestamps are never
filtered or overwritten by this derivative calculation. The failed fourth
fixture run exposed repeated-HOLD drift and amplified derivative noise; its
evidence is retained separately from subsequent validation.

`flight_mode` (`navigation.launch`, default `hop`): with `hop` every flight is planned from rest to rest (a piece
of length d gets `max(0.8 s, 2 d / max_speed, sqrt(6 d / max_acceleration))`, so the mean speed of a flight is at
most half of `max_speed`) and a goal that arrives during a flight waits for its end. With `continuous` the times
come from a speed profile along the route (`cruise_profile.h`: up to `max_speed`, held, down to zero at the goal;
a change of speed dv takes 1.5 |dv| / `max_acceleration`, which keeps the peak acceleration at the limit), and a
different goal that arrives during a flight is planned from the state the flown trajectory will have
`retarget_lead` (1.0 s) later and taken over at that instant, with position, velocity, acceleration and yaw
continuous. Route, body volume, height band and dynamic limits are checked as for every trajectory, on the
planning snapshot and again on the newest map. If there is no such trajectory, or it is not ready in time, the
flown trajectory stays; it ends at rest at its own goal, and the new goal is then taken from rest. If the cruise
polynomial of a goal from rest is refused, the rest-to-rest times are used (`time_allocation` event). Events:
`retarget_planned`, `trajectory_retargeted`, `retarget_refused`. `aerial_cruise_profile_test` covers the profile.
Only the GBPlanner 3 bridge sets `continuous` (`SKID_DRONE_FLIGHT`); TARE's aerial waypoints are flown as before.

## Planning snapshots and the map store

The observed map (`include/skid_aerial_navigation/observed_map.h`, `ObservedMap`) keeps its voxels in a
`BlockVoxels` store: blocks of 16^3 voxels shared between the live map and its planning snapshots. A snapshot
copies only the block table; a scan that writes into a block a snapshot still holds clones that block first (copy
on write). Copies and writes happen under the live map's lock. Before, every snapshot cloned the whole local map
under that lock; over open ground a clone took up to 1.3 s of wall time, scan integration waited for it, scans went
stale (`stale_mid360_scan` holds) and the drone stalled. Pruning keeps the per-voxel rule.

| Parameter (`aerial_navigation`) | Default | Meaning |
|---|---|---|
| `snapshot_period` | 0.5 s (simulated) | a timer clones the map this often when it changed, so queries find a fresh snapshot; 0 = clone only on demand |
| `snapshot_max_lag` | 1.0 s (simulated) | an unpinned query (`snapshot_id=0`) reuses the newest snapshot while its map is at most this old; 0 = a clone whenever the map changed (the behaviour before) |

One clone runs at a time. A clone over 0.25 s of wall time is logged as the event `snapshot_clone_slow`
(`wall_s_<seconds>`) in `<robot>_aerial_events.jsonl`. Pinned queries (a given `snapshot_id`) are unchanged; the
accepted trajectory is still checked against the live map.

**Rebuild the whole workspace after a change of `observed_map.h`.** The header defines the class layout, and
`tare_planner`, `skid_tare` and `skid_rendezvous` include it and link `libskid_aerial_map`. A
partial build (only this package) left them with the old layout: the drone's map read UNKNOWN everywhere and the
drone never moved. Build this package and those three together (on ROS 2 the same packages, `ros2/README.md`).

## Heights over objects (`SKID_DRONE_NEARBY_GROUND`)

`nearby_ground` (default false; then nothing of this section acts) makes one function, `ObservedMap::heightRange(p)`, the only
source of the heights that a body may have at a place. The start check, the choice and the check of goals, the A* nodes, the
trajectory, its recheck in flight, `QueryState` and `AerialStatus` use it, and through these two the GBPlanner bridge and the radio arrival.

**Two heights.** `ground(p)` is as before the surface straight below, a roof included. `NearbyGround` (`nearby_ground.cpp`) remembers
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
  takes a body no higher than about 3.7 m above it (3.3 m in HERCULES). A drone that leaves the edge higher up has its limits counted from the upper level for 6 m, and
  then no range is known and the rule for unknown ground holds, as without the switch: there is no upper limit until it comes lower by itself, although the ground beside it
  is measured, because a new ground only begins straight below. Calculated: 5.1 m above the road behind a plate of 22 x 8 m, 2.8 m high, and
  5.1 m above a yard 1.5 m lower than the road behind a van, for as long as the paths kept that height. In a run on the campus (seed 701), after 11 m over
  rock up to 3.2 m higher than the ground before it: no range for 127 s, for 93.5 s of them more than 5.0 m above the terrain, 6.4 m at most. The radio record shows such times
  (`ground_measured_now` false in `*_rf_arrival_level.jsonl`).
- A crest is such an edge too: behind it the ground is remembered from its side. In another run on the campus (1000 s, same seed) the drone was more than 5.0 m above the terrain
  straight below it for 20.5 s, at most 5.8 m where its own count said 5.3 m, and still 5.2 m after it had come down by itself (true poses over the triangles of the scene;
  without the switch, same seed: 83 s, at most 7.1 m).
- Remembered ground is right in the median and wrong beside edges. Replayed over the terrain of the campus with the true poses of three flights, that below the body was within
  0.02 m in the median, but 7 to 15 % of it more than 0.3 m off, 3.9 m at most (of measured ground up to 2 %). In the two runs named above 19 heights were refused, 5 of them rightly
  (5.0 to 6.1 m above the terrain) and 14 wrongly (0.8 to 4.8 m); the drone then stops and plans again. Once the ground counted 2.1 m too low, the goal was put 1.7 m lower for it, and
  what followed (another stop over the rough ground there and one very slow flight) cost about 25 s.
- In a narrow gap between two tops of the same height the tops count, although the ground in it is measured straight below, because the plane fitted to one roof reaches over
  to the other. Calculated for two objects 2.4 m high (limits 1.7 to 5.0 m), flown between at 2.9 m: refused in 39 of 48 scans in a gap of 1.6 m, in 23 of 48 at 2.0 m, in none
  from 2.4 m on; without the switch in none. The lowest height is then that above the tops, so there is no way through such a gap where they are higher than `max_agl` - `min_agl`.
- A top stays where nothing is seen any more. Calculated: under a drone that hovers 3.5 or 4.7 m high, the roof of a car or a van that has driven away counts for as long as
  it hovers there (30 s); where it sees the road, the top is gone after 1.2 to 2.4 s. An ANYmal (0.9 m high) and a Scout, below or beside it, never counted as a top.
- A map that is started anew (a new `aerial/origin`) above a roof knows no other ground: the roof is the ground until the road is measured straight below.

Tests: `aerial_nearby_ground_test`, `aerial_height_watch_test` (gtest), `test/nearby_ground_node_test.py` (the built node above a made van).

## Settings

| Variable | Parameter | Meaning |
|---|---|---|
| `SKID_DRONE_MIN_AGL`, `SKID_DRONE_MAX_AGL` | `min_agl`, `max_agl` | height band of the body above measured ground, m (default 0.8 / 5.0) |
| `SKID_AERIAL_PLANNING_CLEARANCE_MARGIN` | `planning_clearance_margin` | extra body clearance in planning only, m (default 0 = as before) |
| `SKID_AERIAL_MIN_AGL_RECOVERY` | `min_agl_recovery_enabled` | when TARE publishes a hover because it has no observed route, a drone below its minimum height by at most `min_agl_recovery_maximum_deficit` (0.10 m) climbs back with `min_agl_recovery_clearance` (0.25 m); not during an RF arrival hold (default `false`; the Campus reference condition `true`) |
| `SKID_DRONE_NEARBY_GROUND` | `nearby_ground` | `on`: heights over objects as above (default `off` = as before) |
| `SKID_AERIAL_BELOW_BAND_MAX_DEFICIT` | `below_band_climb_maximum_deficit` | the largest climb back into the band, m (default empty: 0.6, with `nearby_ground` the larger of 0.6 and `min_agl` - 0.25) |
| `SKID_DRONE_FLIGHT` | `flight_mode` | `hop` or `continuous`, above (set by `robot.launch` for the drone on GBPlanner 3) |

Test variable: `SKID_RAY_CAPTURE_PATH`, a file of captured rays (six numbers per ray: start, end) that
`aerial_raycast_regression_test` replays (`CapturedCampusRaysAreBoundedWhenProvided`; skipped without it).

Services: `/<robot>/aerial_navigation/query_state` and `query_paths`.
Goals: `/<robot>/way_point` (`PointStamped`) or `/aerial/goal` (`PoseStamped`).
Public observations: `/aerial/body_odometry`, `/aerial/status`, `/aerial/events`,
`/aerial/{occupied,free,ground,frontier}_cloud`, `/aerial/planned_{path,trajectory}`.
The frontier cloud is geometry only (observed-free cells adjacent to unknown).
TARE clusters this bounded local cloud and evaluates views with the primary
Mid360 FOV. Aerial components may contain more than 10,000 points; they are not
discarded by the ground planner's cluster-size cap. Candidate gain thresholds,
observed-free connectivity and swept-body collision checks still apply.

TARE publication also samples a dedicated latest-only BODY/origin callback queue
immediately before sending an aerial waypoint. Long planning callbacks keep
their original snapshot, but a hold command uses the fresh measured BODY position.
Missing, older-than-0.5 s, future/zero-stamped, wrong-frame/child, invalid-pose or
changed-origin input suppresses publication; it is never restamped as a fresh
hold target. A temporarily empty candidate batch retains an already accepted
pending target until observation or backend rejection. These branches apply
only to aerial mode; the backend still revalidates every flying trajectory.
