# Configuration guide (SKiD-SLAM++ exploration)

[← exploration README](../README.md)

Paths without a prefix are relative to `exploration/`.

## Profiles

A run is defined by a **run profile**, a file in `configs/`:

| Profile | Scene | What it is |
|---|---|---|
| `campus` (default; called `campus_flow` before) | campus | the cooperative flow in use |
| `mine` | [mine](../envs/gazebo/mine/ros1/README.md) | the same flow, robots and RF anchor far apart |
| `indoor`, `tunnel` | [indoor](../envs/gazebo/indoor/ros1/README.md), [tunnel](../envs/gazebo/tunnel/ros1/README.md) | the same flow in the AEDE corridors; start checked, full run not yet verified |
| `campus_basic` | campus | the older flow, without release on arrival and proximity meetings, kept for comparison (called `campus` until 2026-12-27) |
| `town`, `city` | HERCULES | Husky, Go2, drone; on the host `bash docker/run.sh town` starts the simulator too ([guide](GUIDE_run_all.md#hercules)) |
| `envs/hercules/ros1/config/run.env` | [HERCULES simulator](../envs/hercules/ros1/README.md) | the same flow with a Husky, a Go2 and a drone |

Every setting that is the same in all scenes, above all which functions act, is in one place, **`configs/flow.env`**; a profile names it (`PROFILE_BASE=flow`) and holds only
what belongs to its place or simulator ([what, and why](#what-stays-different-and-why)). Its own lines win over the base. Below both lies the
**base condition**, `configs/skidpp.env` (planners, start poses, merge), for what neither sets. `NAME=VALUE` is fixed and
`NAME?=VALUE` is a default that the calling environment overrides. To change a fixed value, copy the profile to
`configs/<name>.env`, set the value there and pass `config:=<name>`. The copy also takes what is new in `flow.env`: a copy of `campus_basic` made before
30 December 2026 needs its last block (the functions of single robots, off), else it runs with them. `scripts/test_flow_profile.sh` checks that no common setting is
written in a scene file.

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus
roslaunch skid_slam run.launch mode:=exploration config:=mine
SKID_MATCHER=inlier roslaunch skid_slam run.launch mode:=exploration config:=campus   # one override
```

The launch arguments (`stop`, `seed`, `output_dir`, `rerun`) are in the [launch guide](../../ros1/launch/GUIDE.md).

## The flow

1. **RSSI rendezvous at the anchor.** The robots do not know each other's poses. Each one explores with its own
   planner while the signal strength of a fixed RF anchor guides it toward the anchor, where it holds.
2. **Map fusion.** Robots that come close register their maps (SOLiD proposes the places, KISS-Matcher aligns the scans, then the dense check,
   level gate and PCM; `SKID_MATCHER=inlier`: InLiER descriptors and Commerge++) and each robot's SKiD-SLAM back end optimises the robot-frame graph. Every robot keeps its own estimate
   of its teammates' frames.
3. **First CBBA auction.** Once the whole team is fused, the robots divide the unexplored regions of the fused map by
   a consensus-based bundle auction.
4. **Travel** to the assigned region.
5. **Release on arrival.** On arrival the robot drops its assignment and
6. **explores freely** with its own planner.
7. **Proximity meeting.** When two joined robots come close again, they register once, optimise, exchange the
   corrected poses and hold one auction. A stall or exhausted frontiers also start an auction.

Stages 5-7 are behind switches: on in `flow.env`, off in the profile `campus_basic`, in which a robot keeps its region until the next auction.

| Switch | `flow.env` | `campus_basic` | Meaning |
|---|---|---|---|
| `SKID_COOP_RELEASE_ON_ARRIVAL` | `on` | `off` | drop the assigned region on arrival and explore freely |
| `SKID_COOP_KEEP_TARGET` | `on` | `off` | a travelling robot keeps its region through a round it did not start |
| `SKID_COOP_FREE_LOCAL` | `on` | `off` | a freely exploring robot bids only on nearby regions in a round it did not start |
| `SKID_COOP_IDLE_GAP` | `on` | `off` | idle rounds also keep the smallest time between auctions |
| `SKID_COOP_AUCTION_MIN_GAP_S` | `60` | `0` | smallest time between two auctions, s |
| `SKID_COOP_TARGET_LOCAL` | `on` | `off` | the planner's local step goes toward the assigned region |
| `SKID_COOP_TARGET_STRICT` | `on` | `off` | the planner takes a region target only when it is set and fresh |
| `SKID_MEET_MATE_PROXIMITY_M` | `30` | `0` | proximity meeting: joined robots closer than this, m |
| `SKID_MEET_MATE_REGISTER` | `on` | `off` | the proximity meeting registers first, then holds its auction |
| `SKID_INTRA_NATURAL` | `on` | `off` | intra-robot loop closing also at meetings that were not planned |
| `SKID_INTRA_ODOM_CONSISTENCY` | `on` | `off` | intra-robot loops must agree with the odometry's relative pose |
| `SKID_COOP_FIRST_AUCTION_WHOLE_TEAM`, `SKID_WHOLE_TEAM_MAX_WAIT_S` | `on`, `10000` | `off`, `200` | the first auction waits for the whole team, at the anchor as long as it takes, s |
| `SKID_COOP_GIVEBACK_ZONE`, `SKID_COOP_MEETING_JOIN`, `SKID_COOP_TARGET_SPACING`, `SKID_COOP_HEARD_ONLY`, `SKID_COOP_CONSUMED_SEEN` | `on` | `off` | details of the region agreement ([switches](#switches)) |
| `SKID_MEET_MATE_REGISTER_AT` | `distance` | `closest` | when a proximity meeting registers |
| `SKID_AERIAL_BELOW_BAND_CLIMB`, `SKID_AERIAL_INFLIGHT_HEIGHT`, `SKID_DRONE_GROUND_CAP_STALE` | `on` | `off` | drone: recovery when its body is below the height band |
| the thirteen of [Functions of single robots](#functions-of-single-robots) | on | `off` | what one robot sees, looks at and drives |

Every other common setting is the same in all profiles, and each of these is still overridable from the environment.

### Settings adopted for all scenes

Script default = what `run_scene.sh` uses without a profile; the earlier behaviour stays available with it.

| Setting | Script default | `flow.env` (all profiles) | Meaning |
|---|---|---|---|
| `SKID_MATCHER` | `inlier` | `solid` | what finds and registers places between robots |
| `SKID_JOIN_CLOSE` | `off` | `on` | a pair joins only while it is near by its radio level |
| `SKID_CROSS_CONTRADICTION` | `off` | `on` | what decides on a registration between two robots: the share of points that it puts where the other robot looked through, instead of the limit on the GICP error ([how](#how-a-registration-between-robots-is-judged)) |
| `SKID_MEET_BEFORE_JOIN` (`_DBM`, `_HOLD_S`, `_RETRY_S`) | `off` | `on` (-48, 3, 30) | unjoined robots that come close try at once |
| `SKID_INTRA_DESCRIPTOR` | `inlier` | `solid` | what finds a robot's own loops: SOLiD, or InLiER |
| `SKID_INTRA_KEYFRAME_S` | `0` | `1` | with SOLiD: a keyframe every so many seconds; 0 = every 1 m or 10 deg |
| `SKID_INTRA_REGISTRATION` | `gicp` | `kiss` | what registers them: KISS-Matcher and small_gicp with the two-way check, as between robots, or `gicp` between submaps |
| `SKID_INTRA_OWN_THREAD` | `off` | `on` | they are registered in a thread of their own, so that odometry and scans do not wait; of the keyframes that wait only the newest one with a candidate is registered |
| `SKID_INTRA_ODOM_EDGE` | `plain` | `cauchy` | `cauchy`: the robot's own path graph may give way at one step of its odometry (a slip) |
| `SKID_INTRA_ODOM_SIGMA_M`, `_DEG` | `0.1`, `1.0` | `0.01`, `0.02` | noise of the odometry per keyframe in that graph, m and deg; see [a robot's own loops](#a-robots-own-loops) |
| `SKID_R2_ROBOT` | `anymal_c` | `auto` | ANYmal D; without its files the run does not start ([how to get them](GUIDE_install.md#anymal-d)) |
| `SKID_R2_LIO_BACKEND` | `gt` (oracle, for tests) | `bievr` | ANYmal odometry |
| `SKID_IMU_MODEL` | `velocities` | `pose_steps` | what the simulated IMU measures from (Gazebo) |
| `SKID_COOP_NO_MOTION_GIVEBACK` | `off` | `on` | a region is given back after 60 s without 1 m of motion |
| `SKID_ROUTE_RECHECK` | `off` | `on` | blocked edges of a route without progress are left out; no way left: the region goes back |
| `SKID_ROUTE_NO_WAY_AT_ONCE` | `off` | `on` | "no way left" is told at the first check that finds none |
| `SKID_COOP_IGNORE_EMPTY_OK` | `off` | `on` | an "ok" without a path does not end the planner's time without one |
| `SKID_MASK_TEAMMATES_HEIGHT` | `off` | `on` | teammates are cut out of the scan of CUTE's height map |
| `SKID_AERIAL_RIM_ESCAPE`, `SKID_AERIAL_RETREAT_OWN_WAY` | `off` | `on` | drone: way out of a blocked hover, return over its own way |
| `SKID_GB_TIME_BUDGET_S` | planner's own | `4800` | no way home inside a run |
| `SKID_COOP_LOG_DROPPED` | `off` | `on` | log only |
| `SKID_LIO_FORCE_LOG` | `off` | `on` | log only |

### Functions of single robots

On in every scene since 29 December 2026, in `flow.env`. Each one asks what a robot is (its LiDAR looks forward only, it walks with ART, it drives the local planner's path), not which scene it is in or what it is called, and does nothing on
a robot that it is not for. **Bold**: newly on there. In mine, tunnel and indoor only `SKID_ART_KEEP_WAY` and the last three are new.

| Function | campus | mine, tunnel, indoor | town, city | In recordings before (mostly older versions) |
|---|---|---|---|---|
| `SKID_ART_LIVE_OBSTACLES`: the robot that walks with ART goes round what its live scan shows | **ANYmal** | ANYmal | **Go2** | on in 50 runs of mine, tunnel and indoor; it marked something in 14 of them, 287 times, and stopped the ANYmal 8 times |
| `SKID_ART_LOOK_FIRST`: it looks along a path before it walks on it | **ANYmal** | ANYmal | nothing: the Go2's LiDAR sees all round | two runs of 1007 s in the mine: 55 and 58 looks, 108 and 126 s together, the longest 9.6 s, no path given up; three of 100 s there: 3, 5 and 4 looks; one of 100 s on the campus: 7 looks, 6.9 s together; one of 1007 s there: 64 looks, 127 s together, the longest 9.2 s. With `SKID_ART_KEEP_WAY`, 1007 s in the mine: 41 looks, 104 s together, the longest 9.2 s. On the campus it may make the ANYmal stand too long without `SKID_ART_KEEP_WAY` ([known issues](KNOWN_ISSUES.md)) |
| `SKID_ART_KEEP_WAY`: it stays on the way it has while that is good ([rule](#when-a-robot-that-art-guides-changes-its-way)) | **ANYmal** | **ANYmal** | **Go2** | seven runs of 1007 s (campus three, mine two, city one, town one) and two starts of 100 s (campus, mine) |
| `SKID_ANYMAL_START_LOOK_AROUND`: it turns once before the planners start | **ANYmal** | ANYmal | nothing, as above | 35 turns of 17 to 19 s, one of them on the campus |
| `SKID_GB_EDGE_ENDS_ON_MAP`: both ends of an edge are judged on the map | **Scout, ANYmal** | Scout, ANYmal | **Husky, Go2** | the line "Newly modified path is not collision-free" in `launch.log`, written once for every piece of a path that the planner had moved away from obstacles and that failed its second check (the path is then used unmoved), came 3 times in the town run and once in the city run with it, 744 to 1,022 times in the long runs there without it (in town 961 and 1,022 lines from 125 and 130 plannings; campus 0 to 4 with it and 911 without; mine 117 to 141 with it). Replayed in the mine: of 552 edges beside a robot's own track 315 instead of 5 are admitted |
| `SKID_LOCAL_NAV_FOLLOW_PATH`: robot1 goes along the global path itself | **Scout** | Scout | **Husky** | on in 5 runs, acted three times in two of them (mine) |
| `SKID_SCOUT_BODY_CHECK_M`, `SKID_SCOUT_BODY_ROOM_M`: its body, not a circle, clears what the scan shows | **Scout** | Scout | **Husky** | on in 8 and 7 runs; the logs do not tell where it decided |
| `SKID_SCOUT_MATE_AHEAD_S`: it does not drive into the way of a walking teammate | **Scout** | Scout | **Husky** | on in 5 runs; the logs do not tell where it decided |
| `SKID_MEET_DIRECT_RETRY_S`: a pair that did not join registers again without having moved | **all** | all | **all** | on in 53 runs, 11 of them with a registration at a meeting; repeated in 3, no join came of it. `SKID_MEET_BEFORE_JOIN` repeats every 30 s as well, once one of the two has moved 2 m |
| `SKID_AERIAL_ESCAPE_BY_TIME`: the drone asks for its way out by time too, and a stuck drone gives its region back and bids on nothing | **drone** | **drone** | drone | on in 15 runs of town and city; a way out was tried in 5. In seven Gazebo runs of 528 to 1007 s with the ordinary way out (`SKID_AERIAL_RIM_ESCAPE`) the drone never tried one |
| `SKID_AERIAL_COMMAND_LOG`: a log, no robot does anything else | **drone** | **drone** | drone | on in the same 15 runs |
| `SKID_DRONE_NEARBY_GROUND`: over a car, a container or a roof its heights count from the ground that the object stands on ([how](#heights-of-the-drone-over-objects)) | **drone** | **drone** | **drone** | campus, three runs of 1007 s: two climbs and one descent back into its heights; mine, two: none; city, one: it crossed ten vehicles and other things up to 2.37 m high and came down behind each; town, one: its middle was never above an object |

**Where a function is bold, three runs of 1000 s on the campus, two in the mine, one in city and one in town are judged, and the first 100 s of one more start on the campus and in the mine, with all of them on; in tunnel and indoor it has not run;** that they reach the robots named here is checked by comparing all node parameters of the start scripts, without a simulation. What a run shows of them is in
`robot2_art_nav.jsonl` (events `live_*`, `look_*`; `why` of each `plan`), `robot2_start_look_around.jsonl`, `coop_status_robot1.jsonl` (`follow`), `skid_merge/events_robot<n>.jsonl` (`retries`) and `robot3_aerial_events.jsonl` (`rim_escape_*`, `nearby_ground_on`, `below_band_climb_*`, `above_band_descent_*`).

To run without one, give it as `off` from outside, for example `SKID_LOCAL_NAV_FOLLOW_PATH=off bash docker/run.sh campus`. Four need another one, so that one cannot go off alone and the start is refused:
`SKID_ART_LOOK_FIRST` and `SKID_ART_KEEP_WAY` need `SKID_ART_LIVE_OBSTACLES`, `SKID_SCOUT_BODY_ROOM_M` needs `SKID_SCOUT_BODY_CHECK_M`, `SKID_AERIAL_ESCAPE_BY_TIME` needs `SKID_AERIAL_RIM_ESCAPE`.

### What stays different, and why

| Setting | campus | mine | tunnel | indoor | town, city | Why |
|---|---|---|---|---|---|---|
| start poses, anchor, `SKID_GB_BOUND_XY`, `_Z`, `SKID_GB_AERIAL_Z_MIN`, `_MAX` | 150 m, 65, -6 .. 8 | 335, 20, -20 .. 20 | 325, 30, -10 .. 0.9 | 135, 30, -10 .. 1 | 205 and 265, 30, -1 .. 6 | size and shape of the place ([mission box](#mission-box)) |
| the radio's anchor and antennas (the file `rf_config` of the scene's launch file) | anchor at its place; antennas 0.80 m above each robot's base | same | same | same | anchor at its place; antennas of both ground robots 0.90 m above the ground | the model, the power (12 dBm) and the anchor's 2 m above the ground are the same everywhere. Husky and Go2 have bases of other heights; with the height of the campus Scout's antenna the arrival levels mean the same distances |
| `SKID_SCENE_FENCE`, `SKID_COOP_REGION_FENCE` | `on` | `off` | `off` | `off` | city `on`, town `off` | the campus ends in the open and the city's border is only 1 m high: these two have a border file. Walls close the others |
| `SKID_DRONE_ALT`, `SKID_DRONE_MAX_AGL` | 2 m, 5 m | 2, 5 | 1.5, 2.4 | 2, 3 | climbs to 2.1, 5 | tunnel and indoor have walls of 2.55 and 3.79 m and no ceiling: the drone stays below their top |
| `SKID_DRONE_MIN_AGL` | 0.8 m | 0.8 | 0.8 | 0.8 | 1.7 | 1.7 m keeps the drone's body out of the Go2's ground map ([why](../envs/hercules/ros1/README.md)). Goals stay 0.3 m inside both limits, so in the tunnel they would fit only between 2.0 and 2.1 m, indoor between 2.0 and 2.7 m; and without `SKID_DRONE_NEARBY_GROUND` the drone hung above a car or a roof with it ([known issues](KNOWN_ISSUES.md)) |
| `SKID_DRONE_FLOOR_RANGE_M` | 6 m | 6 | 6 | 6 | 10 | right on level ground only: over ground that falls or rises a goal would be kept at a wrong height |
| `SKID_R2_MAX_SPEED` with `SKID_ART_SLOPE_ALONG_DEG`, `_CROSS_DEG` | 0.5 m/s with 12, 10 deg | 0.3 with 14, 12 | 0.3 with 12, 10 | 0.3 with 12, 10 | Go2: 0.5 with 12, 10 of its own file | a slope limit holds for the speed at which it was walked. The mine's 14 and 12 deg: two runs of 1007 s at 0.3 m/s without a fall; with 15 and 15 it fell. At 0.5 m/s only 10 deg across has been walked, by the ANYmal C; nobody has measured the D on slopes at that speed |
| `SKID_R2_ART_SLOPE_FIT` | `all` | `all` | `all` | `all` | town `footprint`, city `all` | between town's walls one plane over all points around the body comes out tilted. Known fault of `footprint`: some ground that is too steep passes (0.25 % of the campus' cells above 10 deg) |
| `SKID_AERIAL_EARLY_BRAKING` | `off` | `off` | `off` | `off` | `on` | only this simulator's drone follows its command 0.7 to 0.8 s late, sideways (in height within 0.1 s). Refused in Gazebo |
| `HERCULES_DRONE_REGISTRATION_FULL_VIEW` | - | - | - | - | `on` | its LiDAR sits on top of the drone: the 40 rings of the odometry see little ground, which the place descriptor needs; so the maps are registered with all 70. `docker/run.sh` hands on only settings named `SKID_...`, so `off` in front of it does not reach the run; give it to `run_hercules.sh` inside the container |
| `SKID_AERIAL_BODY_RADIUS_M` | 0.55 m | 0.55 | 0.55 | 0.55 | 0.70 | the body of the drone |
| robots, LiDARs and their extrinsics | Scout, ANYmal D, drone | same | same | same | Husky, Go2, drone | the simulators have other robots; more in [their README](../envs/hercules/ros1/README.md) |
| `SKID_SIM_RTF_MAX`, `SKID_RERUN` | 0.2, `true` | same | same | same | 0, `false` | HERCULES limits its own speed |

A scene file that names one of the common settings instead fails `scripts/test_flow_profile.sh`; so does a new function in `flow.env` that `campus_basic.env` does not switch off or the start check does not ask for.

## Robots and odometry

| Robot | Platform | LiDAR | Odometry | Planner | Navigation / control |
|---|---|---|---|---|---|
| `robot1` | Scout | OS1-64 | FAST-LIO | GBPlanner 3 + CUTE | AEDE local planner |
| `robot2` | ANYmal D | Livox Avia | BIEVR-LIO (default) or FAST-LIO | GBPlanner 3 | ART Planner, tbai controller |
| `robot3` | Drone | Livox Mid-360 | KISS-IMU | GBPlanner 3 aerial | aerial flight backend |

**Four robots.** `SKID_FLEET=heterogeneous_four` adds a second Scout as `robot4` to a campus profile (one campus
simulation so far, with earlier settings):

```bash
SKID_FLEET=heterogeneous_four roslaunch skid_slam run.launch mode:=exploration config:=campus
```

A fleet file (`config/fleets/<fleet>.yaml`, start poses of the added robots in `<fleet>_<scene>.yaml`) gives the team:
one `SKID_R<n>_PLATFORM` per robot. `robot4` has no defaults in the launch files; a missing setting or a platform
without planner and cooperation files stops the run. `campus_three.launch` launches at most four robots.

Ground truth from the simulator is logged for evaluation only and is not an input of any robot.

**ANYmal backend.** `SKID_R2_LIO_BACKEND=bievr` (default) or `fastlio`:

```bash
SKID_R2_LIO_BACKEND=fastlio roslaunch skid_slam run.launch mode:=exploration config:=campus
```

**ANYmal re-level.** `SKID_R2_RELEVEL=on` corrects the roll and pitch of the ANYmal's odometry frame from the mean
accelerometer reading over `SKID_R2_RELEVEL_TAU_S` seconds (default 20). It uses the IMU acceleration and the
backend's own odometry only, works with either backend, and writes `<run folder>/robot2_relevel_status.jsonl`.

## Switches

Every option is documented at the top of `scripts/run_scene.sh`; `configs/known_options.txt` lists every known
name, and a run warns about any `SKID_*` variable that is not in it. The switches a user is most likely to touch
(value in the profile `campus`; "env" = overridable from the environment, "profile" = fixed, change it in a copy):

| Option | `campus` value | Set from | Meaning |
|---|---|---|---|
| `SKID_R2_LIO_BACKEND` | `bievr` | env | ANYmal odometry: `fastlio` or `bievr` |
| `SKID_R2_RELEVEL` | `off` | env | ANYmal re-level (roll / pitch from the accelerometer) |
| `SKID_R2_RELEVEL_TAU_S` | `20` | env | averaging time of the re-level, s |
| `SKID_R2_MAX_SPEED` | `0.5` | env | ANYmal speed, m/s (empty: the platform's 0.3) |
| `SKID_R1_LIO_BACKEND`, `SKID_R3_LIO_BACKEND` | `fastlio`, `kissimu` | profile | Scout and drone odometry |
| `SKID_ANYMAL_CONTROLLER` | `tbai` | env | ANYmal locomotion controller: `tbai` or `champ` |
| `SKID_R1_PLANNER`, `SKID_R2_PLANNER`, `SKID_R3_PLANNER` | `cute`, `gbplanner`, `gbplanner` | env | exploration planner per robot |
| `SKID_ART_LIVE_OBSTACLES` | `on` | env | the robot that walks with ART (ANYmal, Go2): what the scans of the last second show on ground that the averaged height map has as free, such as a teammate, is closed for ART, and the robot stops when it stands in the next metre of its path. Each robot leaves its own body out of the scans (`live_own_half_length`, `live_own_half_width` in `skid_hardware/config`: `art/hercules_go2/adapter.yaml`, `anymal_d/geometry.yaml`) |
| `SKID_ART_LOOK_FIRST` | `on` | env | ANYmal with the forward Avia: after ART has a path the robot stands and turns its body until the LiDAR has looked along it, and walks only as far as it has looked; a path it cannot look at (nothing seen, or something in front) is closed for 20 s and ART plans again. What stopped the robot is remembered for 20 s, or until its ground is seen free. Needs `SKID_ART_LIVE_OBSTACLES=on` |
| `SKID_ANYMAL_START_LOOK_AROUND` | `on` | env | a walking robot with the forward Avia turns once in place (17 to 19 s) before its planners start |
| `SKID_SCOUT_BODY_CHECK_M` | `0.10` | env | the robot that drives the local planner's path (Scout, Husky; not one with ART, not the drone): a path is taken only when the body itself (length x width of `skid_hardware/config/navigation/<platform>.yaml`: Scout 0.925 x 0.70 m, Husky of HERCULES 0.99 x 0.67 m), turned in place to it and moved along its first metre, stays this far (m, 0 to 0.3) from everything the live scan shows; without it a corner may touch a robot that stands in a gallery of 2.4 m |
| `SKID_SCOUT_BODY_ROOM_M` | `0.3` | env | the same robot, needs the option above: a path that leaves less room (m) counts less, and below half of it the robot drives more slowly. A run that switches the check above off has to switch this one off too, else it does not start |
| `SKID_SCOUT_MATE_AHEAD_S` | `4` | env | the same robot, after the join: a path is not taken when it would meet a walking teammate within this time (s, at most 10); the teammate's motion comes from its announced poses (every 2 s) and from the robot's own scans |
| `SKID_ART_SLOPE_CROSS_DEG`, `SKID_ART_SLOPE_ALONG_DEG` | empty (10, 12) | env | the ANYmal, with ART: the steepest ground it walks, across and along its way, deg (empty: 10 and 12, the measured limits of its controller). They act on the ANYmal only, like `SKID_ART_SLOPE_FIT_RADIUS_M` and `SKID_ART_SLOPE_START_FREE_MAX_DEG`; the Go2 has its own in `skid_hardware/config/art/hercules_go2/art_planner.yaml`, and a run of town or city that is given one of the four does not start |
| `SKID_ANYMAL_TILT_RELEASE` | `on` | env | an ANYmal still tilted above 20 deg after its 5 s stop moves at half speed; `off`: it stands until it is level, possibly for ever |
| `SKID_ART_KEEP_WAY` | `on` | env | ANYmal, Go2: the robot stays on the way it has while that is good, and changes to another one only if it arrives sooner there, turning included; off, it takes almost every answer of ART, one a second ([rule](#when-a-robot-that-art-guides-changes-its-way)). Needs `SKID_ART_LIVE_OBSTACLES=on` |
| `SKID_MASK_TEAMMATES_HEIGHT` | `on` | env | with `SKID_MASK_TEAMMATES`: teammates are also cut out of the scan that CUTE's height map reads |
| `SKID_ROUTE_RECHECK` | `on` | env | GBPlanner: when a goal makes no progress, the edges of its route are checked on the present map; blocked ones are left out until the map shows them free, and a region without any way left is given back |
| `SKID_COOP_IGNORE_EMPTY_OK` | `on` | env | the time a planner has had no path ends only when a path arrives, not with an "ok" that brings none; then a free robot without a frontier asks for an auction after 20 s |
| `SKID_ROUTE_NO_WAY_AT_ONCE` | `on` | env | with `SKID_ROUTE_RECHECK`: no way left toward the region gives it back at once, not only when the robot is stuck a second time at the place |
| `SKID_GB_EDGE_ENDS_ON_MAP` | `on` | env | GBPlanner, ground robots: the slope check takes both ends of an edge at the height of the map; off, the robot's own track gets no edge to the ways beside it (a goal 1 m off was 111 m away on the graph) |
| `SKID_LOCAL_NAV_FOLLOW_PATH` | `robot1` | env | GBPlanner: robots (`off`, `on` = all, or a comma list) that go along the global path itself when their own place is the nearest one to the target ahead; off, such a robot stands until the goal is given up |
| `SKID_COOP_NO_MOTION_GIVEBACK` | `on` | env | a robot that stands still for 60 s on the way to its region gives it back |
| `SKID_COOP_ASK_MISSING` | `off` | env | map and ground announcements carry numbers; what a link lost while it was down is asked for when it is up again, and comes in small pieces. It repairs what a later contact of the same two robots allows, no more: without one, or with one that is too short, the parts stay missing |
| `SKID_COOP_LOG_DROPPED` | `on` | env | log only: per auction the frontier groups left out before it, and why (`coop_cbba_robot<n>.jsonl`) |
| `SKID_LIO_FORCE_LOG` | `on` | env | log only: per odometry pose the mean accelerometer reading and the attitude (`robot<n>_lio_force.jsonl`) |
| `SKID_IMU_MODEL` | `pose_steps` | env | what the simulated LIO IMU measures from: the engine's `velocities`, or `pose_steps`, the pose at every physics step (no false rotation at wheel contact) |
| `SKID_BATTERY` | `off` | env | the Scout's battery model: return to the start at a low charge (provisional values) |
| `SKID_FLEET` | `heterogeneous` | env | the team: `heterogeneous`, `scouts` or `heterogeneous_four` |
| `SKID_SOLO` | empty | env | `robot1` / `robot2` / `robot3`: launch only that robot |
| `SKID_GB_BOUND_XY`, `SKID_GB_BOUND_Z` | `150`, `65` | env | mission box: half extents of GBPlanner's global box around each robot's start, m ([where a scene's numbers are](#mission-box)) |
| `SKID_SCENE_FENCE` | `on` | env | [simulation geofence](#simulation-geofence): the planners keep the robots on the terrain mesh |
| `SKID_COOP_REGION_FENCE` | `on` | env | needs `SKID_SCENE_FENCE=on`: the region agreement makes no region and counts no gain outside that area |
| `SKID_R2_ROBOT` | `auto` | env | the quadruped: `anymal_d`, `anymal_c`, or `auto` = the D, and a stop before the start without its files ([ANYmal D](GUIDE_install.md#anymal-d)) |
| `SKID_GB_AERIAL_Z_MIN`, `SKID_GB_AERIAL_Z_MAX` | `-6`, `8` | env | drone: height limits of that box, m in the drone's map frame |
| `SKID_DRONE_MIN_AGL`, `SKID_DRONE_MAX_AGL` | `0.8`, `5.0`; `1.7`, `5.0` in town and city | env | drone: height of its body frame above observed ground, m. In town and city it stays above what the Go2's ground map takes in near the Go2 (up to 1.3 m above the ground when the Go2 stands level): lower, its body stays in that map as a hill that is not there ([why 1.7 m](../envs/hercules/ros1/README.md)) |
| `SKID_DRONE_FLOOR_RANGE_M` | empty; `10` in town and city | env | drone: over ground that was not measured, a goal is kept above the lower limit up to this far from the last measured ground, m (empty: 6). Acts with the radio guidance (`SKID_RSSI_GBPLANNER`, on in every profile). Meant for level ground: over ground that falls the goal ends up higher than needed, over ground that rises it can still be too low. With `SKID_DRONE_NEARBY_GROUND=on` it acts only where the drone's map knows no ground within 6 m of the goal |
| `SKID_RELAY_LINK_MODE` | `rssi` | profile | robot-to-robot link: `rssi` (up while the RSSI is above `SKID_RELAY_THRESHOLD_DBM`, default -70 dBm) or `ideal` (every message delivered) |
| `SKID_WHOLE_TEAM_RENDEZVOUS` | `true` | profile | a robot keeps the anchor guidance until its merge holds the whole team |
| `SKID_WHOLE_TEAM_MAX_WAIT_S` | `10000` | env | longest wait for the whole team at the anchor, s |
| `SKID_RSSI_ADAPTIVE` | `off` | env | GBPlanner 3 / CUTE: on the first way to the anchor the weights of exploration and radio guidance follow [what the guidance has achieved](#weights-that-follow-what-the-radio-guidance-achieves). Needs `SKID_RSSI_GBPLANNER=true` and `SKID_RSSI_ANCHOR_ESTIMATE=true` (both on in every profile) and is refused without them |
| `SKID_RSSI_ADAPTIVE_WEIGHTS` | empty | env | its weights, four numbers from 0 to 1 with commas between them (empty: `0.3,0.4,0.5,0.1`) |
| `SKID_MEET_DIRECT` | `on` | profile | registration at a meeting on the last keyframes of the arriving robot |
| `SKID_CROSS_LEVEL_GATE` | `on` | profile | drop a registration whose transform tilts more than 1 deg |
| `SKID_INTRA_LOOP` | `on` | profile | intra-robot loop closing |
| `SKID_INTRA_ODOM_CONSISTENCY` | `on` | env | intra-robot loops must agree with the odometry's relative pose |
| `SKID_INTRA_4DOF` | `robot2` | profile | robots (`off`, `on` = all, or a comma list) whose intra-robot loops correct x, y, z and yaw only; roll and pitch stay the odometry's; see [4-DoF intra-robot loops](#4-dof-intra-robot-loops) |
| `SKID_GB_COOP`, `SKID_COOP_CBBA` | `on`, `on` | profile | cooperative stage after the fusion, with CBBA auctions |
| `SKID_COOP_RELEASE_ON_ARRIVAL` | `on` | env | drop the assigned region on arrival and explore freely |
| `SKID_COOP_FREE_EXPLORE_S` | `0` | env | with release on arrival: auction after this long in free exploration, s (0 = no timer) |
| `SKID_COOP_KEEP_TARGET` | `on` | env | a travelling robot keeps its region through a round it did not start |
| `SKID_COOP_FREE_LOCAL` | `on` | env | a freely exploring robot bids only on regions within 10 m in a round it did not start |
| `SKID_COOP_REASSIGN_CLEAR` | `off` | env | a new assignment or a withdrawn region target ends the goal the planner is walking to; `off`: held until reached or stuck. Needs `SKID_COOP_AGREED_REGION=on`. Not checked in a run yet |
| `SKID_COOP_KEEP_HOMING` | `off` | env | switching the region agreement on does not end the way home of a robot its planner has sent home; `off`: that goal is cleared too and the robot stands |
| `SKID_GB_TIME_BUDGET_S` | `4800` | env | time after which GBPlanner sends a robot home for good (s); empty: `time_budget_limit` of its configuration (2400, aerial 4800). It also changes the exploration: in the planner's own global step a frontier's score is multiplied by the time left minus the time from there to home, so with a larger budget being near home counts for less. Region targets are not affected |
| `SKID_COOP_FIRST_AUCTION_WHOLE_TEAM` | `on` | env | no auction before a robot's own merge holds the whole team |
| `SKID_MEET_APPROACH` | `off` | env | the two robots of a proximity meeting drive to one point both can reach, then register at about 5 m; needs `SKID_MEET_MATE_REGISTER_AT=distance` or `rssi`. Not working yet: [known issues](KNOWN_ISSUES.md) |
| `SKID_COOP_GIVEBACK_ZONE` | `on` | env | a region not reached in time is left out of the robot's own bids for 300 s, 15 m around; without a region left it explores freely |
| `SKID_COOP_MEETING_JOIN` | `on` | env | one auction per meeting also when the partner closes the meeting first |
| `SKID_COOP_TARGET_SPACING` | `on` | env | no region within 15 m of one a teammate holds with a higher bid |
| `SKID_COOP_HEARD_ONLY` | `on` | env | the agreement waits only for teammates heard within 3 s |
| `SKID_COOP_CONSUMED_SEEN` | `on` | env | a region of which nothing was seen is not given back as consumed |
| `SKID_COOP_AUCTION_MIN_GAP_S` | `60` | env | smallest time between two auctions, s (0 = off) |
| `SKID_MEET_MATE_PROXIMITY_M` | `30` | env | proximity meeting: joined robots closer than this, m (0 = off) |
| `SKID_MEET_MATE_REGISTER` | `on` | env | the proximity meeting registers first, then holds its auction |
| `SKID_MEET_MATE_REGISTER_TIMEOUT_S` | `60` | env | the auction comes at the latest this long after the meeting opened, s |
| `SKID_MEET_MATE_REGISTER_AT` | `distance` | env | when the meeting asks for its one registration: `closest` (at the closest approach), `distance` (within `SKID_MEET_MATE_REGISTER_M`) or `rssi` (the robot's own radio level of the teammate at `SKID_MEET_MATE_REGISTER_DBM` or above); with `distance` / `rssi` otherwise when the pair parts again or after `SKID_MEET_MATE_REGISTER_MAX_WAIT_S`, and the auction comes at the latest that wait plus half of `SKID_MEET_MATE_REGISTER_TIMEOUT_S` after the opening |
| `SKID_MEET_MATE_REGISTER_M` | `5` | env | `distance`: the registration is asked for within this distance, m |
| `SKID_MEET_MATE_REGISTER_DBM` | `-40` | env | `rssi`: the registration is asked for at this level or above, dBm (-40 dBm is 3.9 m in free space) |
| `SKID_MEET_MATE_REGISTER_MAX_WAIT_S` | `120` | env | `distance` / `rssi`: the registration is asked for at the latest this long after the meeting opened, s |
| `SKID_JOIN_CLOSE` | `on` | env | before a join, a registration counts only with a teammate near by its radio level |
| `SKID_MATCHER` | `solid` | env | what finds and registers places between robots; `solid`: SOLiD finds them, KISS-Matcher + small_gicp register the scans, no InLiER tokens; the later checks are the same |
| `SKID_MEET_BEFORE_JOIN` | `on` | env | a teammate not in the map yet and close by its radio level (`SKID_MEET_BEFORE_JOIN_DBM`, -48 dBm) gets a direct registration every 30 s until it is joined; checks unchanged |
| `SKID_MEET_DIRECT_RETRY_S` | `30` | env | retry the meeting registration of an unjoined pair after this long, s (`0` or `off`: no retry) |
| `SKID_DRONE_GROUND_CAP` | `on` | profile | drone goals no higher than the ground its LiDAR can still measure |
| `SKID_AERIAL_BELOW_BAND_CLIMB`, `SKID_AERIAL_INFLIGHT_HEIGHT` | `on`, `on` | env | drone: climb back into the height band; recheck the band in flight. Not asked while `SKID_DRONE_NEARBY_GROUND=on` (every profile but `campus_basic`): both then always act |
| `SKID_AERIAL_BELOW_BAND_MAX_DEFICIT` | empty | env | drone: a climb back into the band is offered only when at most this much height is missing (m); empty: 0.6, with `SKID_DRONE_NEARBY_GROUND=on` the larger of 0.6 and `SKID_DRONE_MIN_AGL` - 0.25. Without that switch it depends on how still the drone hangs whether an offered climb starts, and with the 1.7 m of town and city the drone can [stay above a car](KNOWN_ISSUES.md) |
| `SKID_DRONE_NEARBY_GROUND` | `on` | env | drone: over a car, a container or a roof its heights count from the ground that the object stands on, which the map remembers around the drone, and its lower limit also holds above the top; at rest outside its height range it goes back by itself ([how](#heights-of-the-drone-over-objects)). Calculated with the real programs; judged in seven runs of 1000 s ([what was shown](#heights-of-the-drone-over-objects)) |
| `SKID_AERIAL_RIM_ESCAPE`, `SKID_AERIAL_RIM_ESCAPE_MAX_DEPTH` | `on`, `0.15` | env | drone: a short flight away from an occupied or unseen voxel at the rim of the hovering body, which would refuse every start; not offered when the voxel is deeper in the body than this (m) |
| `SKID_AERIAL_ESCAPE_BY_TIME` | `on` | env | drone: that way out is also asked for once per second while it rests beside a wall, not only after a refused goal. Refused for 10 s, the drone is stuck: it gives its region back and bids on nothing until its body volume has been free for 1 s; the end of the run names every such time |
| `SKID_AERIAL_COMMAND_LOG` | `on` | env | log only: every set-point and command of the drone (`robot3_aerial_commands.jsonl`; HERCULES also `drone_command_sent.jsonl`) |
| `SKID_AERIAL_EARLY_BRAKING` | `off`; `on` in town and city | env | HERCULES only, refused in Gazebo: that simulator's drone answers a command about 0.7 s late and runs past the end of its paths; the command makes up for it with the path's acceleration, inside the same limits of 0.6 m/s and 0.8 m/s2 |
| `SKID_AERIAL_BODY_RADIUS_M` | empty | env | drone: radius of the cylinder the flight layer keeps free (m); empty: 0.55. A square body needs half its diagonal |
| `SKID_AERIAL_RETREAT_OWN_WAY` | `on` | env | drone: a return point that is not flyable any more is replaced by the nearest flyable point of its own flown way |
| `SKID_SIM_RTF_MAX` | `0.2` | env | cap of the simulation speed, x real time (0 = none) |
| `SKID_SLOT` | `43` | env | port slot, to run beside another run (Gazebo port 14612 + 10 x slot) |
| `SKID_GAZEBO_SEED` | `103` | env or `seed:=` | Gazebo seed |
| `SKID_RERUN` | `true` | env or `rerun:=` | record `skid.rrd` |
| `SKID_R2_SENSOR_BAG_S` | `0` | env | log only, Gazebo: until this simulated time (s) the ANYmal's raw sensors, what its odometry was given and gave, and the Scout's drive commands go to `robot2_sensors.bag`; about 3 MB per simulated second |
| `SKID_OUTPUTS` | `/skidpp_outputs` | env or `output_dir:=` | where run folders go |

### Weights that follow what the radio guidance achieves

The guidance toward the anchor knows no walls. Behind a building it keeps a robot where the signal is strongest, and the ordinary rule can give exploration no weight at all there.
With `SKID_RSSI_ADAPTIVE=on` (default off, on in no profile) a robot on its first way to the anchor ranks its local paths and the goals of its global step by

```
U = w_E * exploration + (1 - w_E) * expected level - w_C * travel
```

- exploration: the planner's own gain, divided by the largest one among the candidates;
- expected level: 1 for the rise of a straight drive to the anchor, 0.5 for none, 0 for a drive straight away from it. In a local step its weight is (1 - w_E) x `signal`, how certain and fresh the cue is, and exploration has the rest: the formula is exact when `signal` is 1, as it is after the first minute or so;
- travel: for a local path the time it takes, for the ground robots with the turn before it; for a goal of the global step the way along the graph. Both divided by the longest one among the candidates.

Not ranked by U: the last metres at a strong signal, a step in which no path reaches a frontier, the go-to of the whole-team rule while the level rises, a region target, and a global step without a certain estimate of the anchor.

`w_E` is chosen anew at every local step from the last 12 m driven (two steps of the planner). `effect` is how far the best level of these 12 m lies above the best one before them, divided by the rise that
12 m straight to the anchor would have brought. `repeat` is the share of these 12 m that lies within 3 m of the robot's own earlier way.

| State | When | `w_E` |
|---|---|---|
| rising | `effect` at least 0.5; also until the first judgement, which needs 12 m driven and a certain estimate of the anchor (the log then says `unknown`) | 0.3 |
| stalled | `effect` below 0.5, `repeat` below 0.5 | 0.4 |
| repeating | `effect` below 0.5, `repeat` at least 0.5 | 0.5, and the next step is a global one among all stored frontiers, also those farther from the anchor; places tried since the last rise come last |

`w_C` is 0.1. `SKID_RSSI_ADAPTIVE_WEIGHTS=<rising>,<stalled>,<repeating>,<w_C>` sets other values. While this acts, `SKID_RSSI_GB_WEIGHT_MAX` does nothing, and `SKID_RSSI_GB_FRONTIER_LAMBDA` weighs the goals of a global step only as long as
there is no certain estimate of the anchor. The ordinary rule that sends a robot to a known place nearer to the anchor after 96 s (drone: 80 s) without 6 m of progress does not act; only while nothing can be judged such a wait calls the global step above.
So a robot that is held at one place after at least 12 m of ordinary driving gets no global step from it, however long it stands: the same last 12 m are judged again at every step (calculated with the planner's own functions: none in 1200 s, 12 without the option; in the six runs of HERCULES with it the longest such wait was 18 s).
While only a part of the team has joined, a global step is also called when no path leads toward the anchor and the graph knows a place at least 6 m nearer to it than the robot is, with this option: than the robot has ever been.
It ends for good when the robot has reached the hold level of the anchor (`SKID_ARRIVAL_DBM`) once. Every judgement is in [`robot<n>_rssi_inlet.jsonl`](GUIDE_outputs.md#weights-of-the-radio-guidance).

**Corrected on 30 December 2026.** Before, the places tried were forgotten at every step while the last judgement was "rising", also when nothing new had been judged; and the rule for a part of the team also counted places where the robot had been. Each can send a robot from frontier to frontier without end.
Shown with the planner's own functions in a made world with a dead end: the way out was never tried in 3120 s and is now after 734 s, and the anchor was not reached in 3050 s and is now after 758 s. In the simulation below it never came up by itself: the 720 maps and 360 runs on maps of town and city go exactly as before, so the numbers stand.
Still open: for the rule for a part of the team a known place nearer to the anchor is enough, also where the robot cannot get to it. With one 20 m from the anchor in that world it goes from frontier to frontier again, and had not arrived after 3056 s (51 global steps, all called by this rule, no local step).
Not seen in a run. The six runs of HERCULES with the option named below were made before the correction, the two in the Gazebo scenes (campus and mine, `9380bc3`) and the series in city that is going on with it.

**Where the values come from.** From a simulation in 2D with one robot that follows the planner's rules; it is not the planner itself, and like the simulators here it has no walls in the radio.
26 sets of weights were tried on 720 made maps, and the chosen one was then compared on 720 others (limit 1500 s; a run that did not arrive counts 1500 s):

| Did not arrive, mean time | never sent away | sent after 96 s | global step when repeating |
|---|---|---|---|
| weights as with the option off | 31.7 %, 862 s | **34.7 %, 885 s** (option off) | 16.0 %, 778 s |
| `w_E` always 0.4 | 33.1 %, 874 s | 35.7 %, 899 s | 18.2 %, 808 s |
| `w_E` 0.3, 0.5, 0.8 | not run | not run | 24.0 %, 859 s |
| `w_E` 0.3, 0.4, 0.5 (default) | 26.5 %, 828 s | 29.4 %, 862 s | **15.0 %, 774 s** (option on) |

Most of it comes from the global step, not from the weights: added to that step they change 16.0 to 15.0 %, a difference that chance gives as well. And a lower maximum does as much as weights that follow the state: with the option off and `SKID_RSSI_GB_WEIGHT_MAX` 0.85 or 0.7 instead of the 1.0 of all profiles 31.9 % and 29.7 % did not arrive (865 and 869 s), against 29.4 % for the weights without the global step. No setting switches the two parts one by one.
**Taken apart once more on 30 December 2026,** because the option also leaves out the ordinary rule after 96 s. The Husky on the map of city, 120 random seeds for each variant, mean time until it arrived, 1500 s where it did not arrive (43 of 120 with the option off, 21 with only that rule left out): option off 1048 s; only that rule left out 891 s; that and the global step 730 s; that and the weights 694 s; all of it, the option, 630 s. On 720 maps that nobody had used before 31.9 % did not arrive with the option off, 16.2 % with the global step and the old weights, 15.6 % with the option. So on the map of city each part helps. In town the weights bring nothing (491 s with the option, 489 s with the global step and the old weights, 518 s with it off), and on 2,160 made maps 11 s in the mean (95 % interval 1 to 20 s); that more robots arrive with them is not shown (p = 0.14). The option as it is is the one to test. Close to the anchor the old weights gain a little more per step where the straight line to it is free (recorded steps: 5.2 against 5.0 m on the ground, 5.7 against 5.1 m for the drone); an option that keeps them there is not built. On the maps of town and city (60 runs per robot) the Husky in city arrived in all
60 runs instead of 44, after 630 s on average instead of 984 s; the other five were between 59 s faster and 19 s slower. All robots were computed with the Husky's speed and sensor range (0.46 m/s, 20 m), so those are not times of a Go2 or a drone. The gain is in arriving at all: on the maps where both rules arrive they are equally fast (538 and 548 s).
The simulation is mostly slower than HERCULES (its median is 1 to 45 % above eight of nine recorded arrivals and 4 % below the ninth), and it holds the Husky of city up beside the building for more than 200 s in 42 of 60 runs, HERCULES did in five of seven; so it shows which rule is better, not by how much. The weights were picked with an earlier version of that program; the comparison above is made with the last one. The program and its results are not in the repository.
In HERCULES it was on in six runs. City, 1000 s, seed 921: the team was whole at 423 s and, with the drone's lower limit at 1.7 m, at 486 s; with the option off and the same seed at 825 s and, with 1.7 m, not within 1007 s. City, seed 922, with 1.7 m: 465 s; with the option off the drone hung above a container in one run, so that only the Husky can be compared there (within 20 m of the anchor at 438 s with the option, at 607 s without), and with the present programs the team was whole at 656 s. Town, 1000 s, seed 911: 299 s instead of 411 s with the option off, but every judged step was `rising`, so `w_E` stayed at 0.3 and this run shows nothing of its change. Town, stopped at 463 s for another reason: the Husky arrived at 324 instead of 314 s, the Go2 at 458 instead of 395 s. City, 100 s: a start only.
The global step, which does most in the simulation, has acted in HERCULES only once, in the second of these city runs: 15 m from the anchor it picked a place 5 m away, and nothing shows that it helped.
In the Gazebo scenes one run of 1000 s each is judged, seed 701, no judged line failed. The team was whole at 200 s on the campus (266 s in the run without it) and at 255 s in the mine (263 and 276 s in the two runs without it). **That the option had a part in this is not shown** ([what was traced](../CLAUDE.md#the-team-meets-late-city-town)), and its global step acted in none of the 91 steps in which the option was in force. So few runs prove nothing in either direction.

### When a robot that ART guides changes its way

ART is asked once a second and answers each time with another way, because it plans with random samples. As a rule the adapter takes each of them that is not the same route (0.15 m); a robot then may turn towards a way
that is replaced before it has walked on it. With `SKID_ART_KEEP_WAY=on` (so in every scene; needs `SKID_ART_LIVE_OBSTACLES=on`, a start without it is refused) a robot that has a way stays on it while it is good. The rule is the same for the ANYmal and the Go2.
What comes first is as without the option: the stop for something in the next metre, an answer with something in its next metre (it counts as "no way"), and a look that has begun (`SKID_ART_LOOK_FIRST`). Then, with each answer:

| Checked in this order | The robot |
|---|---|
| the way was planned for a goal more than 1 m from the present one | takes the new way |
| the robot is farther beside the way than the room to the side (below): it slipped, was pushed, or its pose jumped | takes the new way |
| the ground within 0.35 m of the rest of the way: where it is measured, more than 0.10 m off what ART was given when it planned; or measured then and not any longer | takes the new way |
| the live scans show something on the rest of the way, on all of it, not only on its next metre | takes the new way (*) |
| the way is older than 10 s, or less than 1.35 m of it are left | takes the new way (*) |
| the robot arrives sooner on the new way | takes the new way (*) |
| none of these | stays |

(*) unless the live scans show something on the new way, farther ahead: then it stays, until 0.35 m are left. A robot without a way starts as without the option. An answer that is not taken is no failure: no nearer target is tried and the goal does not become unreachable.
The rules for a stuck robot and for a new goal and the published status look at the way that the robot follows.

- **Room.** "On the way" is 0.6 m ahead of and behind the body centre and to the side as much as ART itself keeps from such a place with a new way: the foot's distance from the middle + the 0.4 m that are closed around the place - half the reach that ART allows a foot.
  That is 0.49 m for the Go2 and 0.60 m for the ANYmal, from ART's own parameters of the robot (`robot/feet`). With the body alone, which is narrower, a robot goes round something too late.
  Of a new way only the body's own box has to be free, as on its next metre: ART has kept that room itself.
- **Beside the way.** The path follower leads a robot straight back to the nearest point of its way. Within the room to the side ART has kept free what the live scans show; an edge or a bar of its height map may lie nearer, 0.2 to 0.4 m beside the way (measured with ART itself). Nobody has planned over what lies farther off, so from there the new way is taken, which begins at the robot. Until that answer, up to a second or two, it walks towards the old way, as without the option.
  Calculated with the adapter itself, made ground and made answers of ART: a robot that slips 0.9 to 1.4 m sideways, past a step or a bar 0.35 m high that the map has had all the time, walked back over it in 24 of 24 cases without this check; with it, and with the option off, in none of 24.
  It will seldom act: at 2165 answers of ART in closed loops of the robot's own nodes the robot was at most 0.32 m beside its way, and in 52 of 61 recorded runs with ART it was never moved more than 0.2 m to the side within 2 s (in the other nine, of 13 to 17 December, up to 1 m; the three farthest were falls). The five judged runs with the present programs had this check, and it never acted there (no `off_way` in `robot2_art_nav.jsonl`); nor would it have acted in the mine run of 1000 s made without it (calculated from its records).
- **Ground.** What the scans show and the height map has too is left to the map, so a kept way has to be compared with the map. What ART only assumed (holes, the ground under the robot) is compared once it is measured, because something may stand there; what is only assumed now says nothing.
  Ground that ART did not know at all is not compared ([KNOWN_ISSUES](KNOWN_ISSUES.md)).
- **Arriving sooner.** Both ways are stepped with the law and the parameters of the path follower (look-ahead, turning in place, yaw rate, speed up to the slower of `maxSpeed` and `autonomySpeed`). There is no least gain, so the number of changes says little; `deviation_m` in the log tells another route from a slightly better line.
- **From the end of a way to the goal.** ART is asked for a point at most 5 m ahead, so most ways end short of the goal. The straight piece from there counts only where the map shows neither closed ground nor a wall or an edge on it; ground that nobody has measured counts as free. A way whose piece is not free does not lead to the goal and is slower than any that does.
  Two ways of which neither leads there are not compared, and the robot stays; two that end within 0.5 m of each other have the same piece before them and are compared whatever lies there.
- **The same goal.** The goal may creep on, about half a metre at a time; up to 1 m from the one that the way was planned for it counts as the same. One that crept on farther ends the way with the next answer; until then the robot walks on.

Every decision and its reason is in [`robot2_art_nav.jsonl`](GUIDE_outputs.md#answers-of-art).

**What was shown, and what not.** In a simulator three runs of 1000 s on the campus and two in the mine are judged, and the first 100 s of one more in each (Gazebo, the ANYmal D): the right values reached the node, nothing in the scans stopped the robot, and it did not get stuck. In the last run of each, both with `SKID_RSSI_ADAPTIVE=on`, it stood for 0 s with a region, and its outline came as near as 0.23 m (campus, turning in a dead end) and 0.16 m (mine) to a wall. Before them: in the long runs on the campus it stood for 2 and 0 s with a region (limit 20 s), and its outline came no nearer than 0.40 and 0.63 m to a wall or an object; in the one in the mine for 15 s, which come from the bridge above it ([sent back to where it was stopped](KNOWN_ISSUES.md)), and 0.25 m, where it turned at its goal, not on a kept way. There it turned by 90 deg or more on the spot 9 times instead of 12 without the option (first run on the campus 9 instead of 18), and of 348 changes for a sooner way 329 led along nearly the same line (0.15 m). So few runs: that it helps there is not shown.

In city (the Go2, one run of 1000 s, seed 922) it never took a way that pointed more than 100 deg away from the one before for the same goal; in the five earlier city runs that came 2 to 9 times. Of ART's 760 answers 171 were left for the way it had, and 403 were taken because they were sooner, by 0.0 s in the median and by more than 1 s in 22. In town (seed 911) such ways came 4 times (12 and 2 in the two runs before); 200 of 1,002 answers were left and 570 taken as sooner, by more than 1 s in 18. No teammate stood in its way in either run.
What follows are closed loops of the robot's own nodes (adapter, ART, path follower) with made scans, a made gait and a made scene, the same seeds with the option off and on, `SKID_ART_LIVE_OBSTACLES` on in both. Seeds, counts and limits were fixed before. They were made before the correction of 30 December 2026, by which ART's first answer after the last closed cell is no longer lost (it was in about half the cases, with the option as often as without):

| Calculation (seeds) | Option | Contacts | Smallest gap (median) | Stands over 5 s (the longest) | At the goal (mean) |
|---|---|---|---|---|---|
| the Go2 crosses a Husky that drives as in a recorded run and does not see it (15) | off | 2 | 0.62 m | 0 (4.6 s) | 22.9 s; 14 of 15 within 30 s |
| | on | 1 | 0.61 m | **2** (7.3 s) | 20.3 s; all |
| the Husky stands (8) | off | 0 | 0.63 m | 0 (4.0 s) | 20.0 s; all |
| | on | 0 | 0.75 m | 0 (3.6 s) | 18.6 s; all |
| a bar 0.6 m high on the way, which the map learns of when the Go2 is within 3 m (4) | off | 0 | 0.08 m | 0 (2.6 s) | 21.4 s; all |
| | on | 0 | 0.05 m | 0 (2.7 s) | 20.7 s; all |
| a wall 4 m wide between the end of the first ways and the goal (4) | off | 0 | 0.28 m | 1 (16.9 s) | 46.1 s |
| | on | 0 | 0.14 m | 0 (4.7 s) | 35.6 s |
| the ANYmal D, looking first, in a gallery 2.5 m wide with a side gallery, a bend and two Scouts (10) | off | 0 | legs to a wall 0.19 m | 10 (35.7 s) | 88.4 s for five goals; looks 10.9 s |
| | on | **1**: legs at a wall's corner for 1.4 s, 0.02 m deep | 0.15 m | 8 (13.0 s) | 85.5 s; looks 10.7 s |

Two of the limits (contacts, long stands and arrivals not worse than off, in each row) were missed, the two in bold; each difference may as well be chance (48 % and 100 %). How they came about, and what else remains: [KNOWN_ISSUES](KNOWN_ISSUES.md). In the gallery all stands over 5 s but one are the turn out of the side gallery.

Other cases, four seeds each: a Husky that comes slowly from the side and stops on the way (it does not see the Go2: 1 contact in both; it waits for it: none), an odometry that jumps three times by 0.1 m beside a standing Husky (no contact), three goals to different sides (all reached), and a goal that creeps on
(the robot was never stopped for it; it was at the end after 31.5 s, one of the four 5.5 s later than without the option; without it 33.1 s, and one did not get there). In all 35 crossings with a Husky together the Go2 was at the goal after 19.8 instead of 22.8 s, sooner in 27 of them, which chance gives in 0.2 %; contacts (2, off 3) and stands over 5 s (2, off 2) were as frequent.

On the campus and in the mine noise in the height map would hardly end a way: on the maps that ART got there in one run of 1000 s each without the option, the ground within 0.35 m of where the ANYmal then walked was more than 0.10 m off
what it had been up to 10 s before in 1 of 7032 pairs of maps (calculated).

ART's answers came later than in a run (medians: 0.26 s, in the gallery 0.33 s; 0.14 s in 13 recorded runs of town and city). The rule itself, calculated before it was written into the adapter and with the ANYmal's larger body values, had 0 instead of 5 contacts in 30 crossings, 2 instead of 6 stands over 5 s, and was at the goal
after 19.1 instead of 22.6 s; the last can hardly be chance (0.2 %), the contacts could be (6 %). The robot did not change its way less often (11.8 instead of 9.3 times), but turned less in place (2.7 instead of 4.5 s).

### How a registration between robots is judged

`SKID_CROSS_CONTRADICTION` (`on` in `flow.env`, so in every scene; `off` by default without a profile) changes one test of the dense check. After GICP the two maps lie on
each other as registered. One robot's points that stand more than 0.3 m above the ground around them (one per cube of 0.4 m, from 3 m on from its own LiDAR) are looked up in each scan of the other robot that was used, 1 to 60 m from that LiDAR, and the other way round:

| The beams of that scan in that direction (1 deg, the cell and its eight neighbours) | The scan says |
|---|---|
| one of them ended within 0.5 m + 1 % of the range of the point | it agrees |
| all of them went farther than that | it **contradicts**: this place was seen empty |
| they ended before it, or fewer than four of the nine cells have one | nothing: hidden, or outside the field of view |

For each point the majority of the scans that say something counts, a tie as agreeing; a point about which none says anything is not compared.
The registration passes with **less than 5 % contradicting points in both directions**. With fewer than 500 compared points in one direction the earlier limit (GICP error per inlier at most 0.5 both ways) must hold as well.
The other tests stay as they are: convergence, 100 inliers, the two-way closure of 0.5 m and 0.1 rad, the level gate, the radio rule before a join, PCM. A robot's own loops are judged as before.

Why not the error: it is a mean, and a few points make it. Where one robot sees a surface that the other does not, its points are paired with another surface up to 2 m away. Right registrations were refused for that, and wrong ones can lie lower, so no value
of the limit parts them.

When no other test has refused the registration, `guided_registration` in `skid_merge/events_robot<n>.jsonl` also has `contradiction` (the two shares: the source's points in the target's scans, then the target's in the source's), `compared` (the points behind them) and `contradiction_seconds`; `reason` is `contradiction` when this test refused it.

**What was shown, and what not:** made registrations of 19 recordings, and 21 recordings of town, city, mine, large mine, tunnel and campus (one of campus) replayed through the robots' own merge code: more right ones pass, fewer wrong ones ([numbers](../CLAUDE.md#4-not-repaired-yet)). In a simulator seven runs of 1000 s and the first 100 s of an eighth are judged. In city (seed 922) it judged 51 and kept all, all of them right; the earlier limit would have refused 25. In town (seed 911) 34 were kept, all right (the limit would have refused 6), and 11 refused, 10 of them wrong by 8 to 52 m; the place of the last one is not shown. In the campus and the mine run with `SKID_RSSI_ADAPTIVE=on` it kept 54 of 54 right ones on the campus (the limit would have kept 45) and 71 of 72 in the mine (as the limit), and refused all 4 and all 22 wrong ones (by replay). Before them: on the campus it judged 44 and 77 registrations in the long runs and 16 in the short one, all accepted, none wrong (0.23 m at most); the earlier limit would have refused two of the 44 and 12 of the 77. In the mine it judged 83: of 49 right ones it kept 48 (the limit 47), and of 34 wrong ones it refused 32, as the limit does; the level gate stopped the other two, which were tilted by 20 deg.

What it cannot tell:
- two places that look alike but for something small (a made-up street with one crate of 3 x 2 x 2 m: 1.5 %);
- a teammate's body from a building: where the teammate stood, its own scans of another time see an empty place, and that counts as a contradiction although the registration is right. It matters in small rooms and narrow corridors: of 1009 right made registrations in two indoor recordings 787 pass, 859 with the earlier limit;
- a small error: of made registrations that are 0.5 to 2 m off more pass than with the earlier limit (40 instead of 15 of 68).

### Heights of the drone over objects

`SKID_DRONE_NEARBY_GROUND=on` (so in every scene) changes what the drone's heights count from. Without it that is the surface measured straight below, also the roof of a car: 0.7 m above a van the drone is then below its lower limit, every goal is refused, and it stays there.
With it the drone's map keeps two heights, the surface straight below and the ground around the drone. What is higher than that ground by more than 0.25 m and not joined to it by measured ground is a top.

| Below the drone | Lowest height of its body | Highest |
|---|---|---|
| ground | ground + `SKID_DRONE_MIN_AGL` | ground + `SKID_DRONE_MAX_AGL` |
| a top | top + `SKID_DRONE_MIN_AGL` | the ground it stands on + `SKID_DRONE_MAX_AGL` |
| a top higher than the difference of the two (3.3 m in town and city) | none: no goal and no path above it | |

- **The ground around** is taken from every scan and kept where no scan reaches it, up to 6 m from the drone. A ramp leads to a new ground, and so do 6 m without any sight of the old one (a terrace, a very wide roof).
- **Goals** keep 0.3 m to both ends of that range. Over a top that leaves less than 0.6 m (with 1.7 and 5.0 m: higher than 2.7 m) they lie in the middle of what is left, 4.75 m above the road over a van of 2.8 m. With `SKID_DRONE_GROUND_CAP` goals stay at most 3.0 m (HERCULES; 3.4 m in Gazebo) above the ground around, except over a top where the range begins higher: there they lie at its lower end (4.4 m over a container of 2.4 m). So behind an object the drone comes down again. Where such a goal is not free, `SKID_DRONE_GROUND_CAP_STALE` lifts it after 5 s or 5 m
  as before, but now no higher than 0.3 m below the upper limit, and only if the space below it was observed free. Where no ground is known, everything is as without the switch.
- **Outside the range** (at rest, body volume free) the drone goes back by itself, asked for once a second: straight up by at most `SKID_AERIAL_BELOW_BAND_MAX_DEFICIT`, or straight down, to 0.25 m inside the range, through space observed free. Where neither is free it may leave along a path that gets nowhere more than 3 cm farther outside, nor more than 5 cm lower (when it is too low) or higher (when it is too high).
  Its planner may start while only the height is wrong; without the switch a planner that was stopped above a car stays off.
- `SKID_AERIAL_BELOW_BAND_CLIMB` and `SKID_AERIAL_INFLIGHT_HEIGHT` are not asked while the switch is on: the way back and the check of the height in flight always act.

It is one rule for the flight layer, the GBPlanner bridge and the radio arrival ([where it is in the code](../envs/common/ros1/aerial/skid_aerial_navigation/README.md#heights-over-objects-skid_drone_nearby_ground)). All limits are the scene's own; nothing depends on the scene's name.

**What was shown, and what not.** In a simulator three runs of 1000 s on the campus, two in the mine, one in city and one in town are judged, and the first 100 s of one more on the campus and in the mine. In the mine the function never had to act. In the last run on the campus (with `SKID_RSSI_ADAPTIVE=on`) it stopped two flights at heights that were allowed in truth, refused four goals after the second and climbed 0.68 m by itself, 5 s in all; the drone was more than 5.0 m above the ground for 15.5 s. In the first long run on the campus the drone was outside its heights twice by its own measure, 0.17 m too low and 0.33 m too high, both times over ground, and went back by itself at the first try, within 3 s (by the true poses it was 1.5 m above the ground straight below, which is allowed, and 5.8 m, still 5.2 m after the descent); 26 goals were refused, for 2 s at most at a time. In the second one it never was; three goals were refused within 0.4 s, and three flights were stopped, all three wrongly by the true heights, one at a cost of about 25 s. For 94 s it was more than 5.0 m above the ground, 6.4 m at most, because it knew no ground there ([cause](../CLAUDE.md#4-not-repaired-yet); in the run without the switch 83 s and 7.1 m). In city (one run, seed 922) the drone crossed ten vehicles, piles of lumber and other things up to 2.37 m high and came down behind each, its middle at least 1.72 m above their tops (1.56 m for 0.2 s at one edge) and 1.91 to 4.60 m above the road; it stopped four times in front of something whose top it had just measured, 2.7 s in all, and knew the ground within 0.24 m of the truth. In town (one run, seed 911) its middle was never above an object. Over a container or a roof it has not been, and that the switch keeps it from hanging there is not shown. With the switch off the drone's map answers as before, bit by bit (made scans along the recorded poses of six flights, 16 to 32 s each), and so does the GBPlanner bridge (600 made scenarios of 90 s).
The drone's own flight node and bridge flew in a made world, each place once with the switch and some once without it. Made are the scans (from the boxes of a recorded or of an invented place, in the last row from the real shape of the scene), the error of the odometry (as recorded), the lag of the HERCULES drone and, in place of the planner, a path that always leads straight on:

| Place | What the drone did (its height above the ground straight below it) |
|---|---|
| the parked van of the town run, 2.8 m high | without the switch it hung 0.7 m above the roof to the end (32 s). With it: over the van at 4.75 m at most, 3.0 m behind it, and over the next object, 3.16 m high, at 4.92 m |
| the container of the city run, 2.4 m high | without the switch it hung 0.6 to 0.7 m above the roof to the end (41 and 45 s). With it: over the container at 4.43 m at most, 3.0 m behind it |
| begun 0.7 m above a van, above the first of three vans, and 0.9 m above that container | it climbed 1.0 to 1.2 m by itself, beginning after 1.2 to 1.9 s (at the two recorded places stopped once for tracking error and asked for again after 2 to 5 s), and flew on. So it did when its planner was started only there (without the switch the bridge does not start it above the van), when the van drove away below it and in wind (0.11 m/s with gusts of 0.10 m/s; with twice as much it needed four climbs, 25 s); below a canopy it left along a path |
| the same above a van, with a wall beside it | with the wall 1.05 m from its middle as before. **With the wall at 0.85 and 0.72 m it stayed there to the end** (60 and 45 s; at 0.72 m without the switch too): the wall reaches into its body volume |
| the map started anew above a van, and above a container | it left the van along a path, because the way up had not been observed yet; 3.0 m behind it. **Above the container it stayed to the end** (90 s): a part of its own body volume was never observed again ([this happens without any object too](KNOWN_ISSUES.md)) |
| a robot 0.6 or 0.4 m high where it comes down behind a van | 2.3 m above the ground there, no contact |
| kiosks 3.0, 3.2 and 3.6 m high | over the first two at 4.9 and 5.0 m, 0.11 m beside the second at the nearest; no goal above the third, no contact; it waited in front of it (53 s to the end) |
| a yard 1.5 m lower behind a van; a plate of 22 x 8 m and, between two walls, a truck 14 m long, both 2.8 m high; begun 2.7 m above the roof of a hall of that height | over all of them. Behind them it was 5.0 to 5.6 m above the lower ground, which its LiDAR cannot measure from more than 3.3 m: for 3 s behind the edge of the yard, to the end behind the others (46 to 105 s) |
| two steps up, 1.5 and 1.4 m (limits of campus); a tunnel (0.8 to 2.4 m) with rubble 0.9 m high across it and a wagon 1.9 m high on one side | up the steps; over the rubble and past the wagon, once for 2.5 s 0.02 m above its upper limit by its own count (2.39 m above the ground), then down by itself. Without the switch it stood in front of the second step and of the wagon to the end (50 to 57 and 60 s) |
| two steps down, 1.4 and 1.5 m; a slope of 0.3; level ground with two cars 1.5 m high (limits of campus) | as without the switch, but lower behind the steps (4.9 instead of 5.2 m above the lowest ground), and 3 s slower over the cars |
| 16 places of recorded flights on the campus and in the mine, over the real shape of the scene, 38 to 40 s each (limits 0.8 to 5.0 m) | no contact, 0.11 m to the nearest thing (0.14 m without the switch); 204 m forward in all (201 m), at single places up to 9 m more or 5 m less, by chance too (next paragraph). More than 5.0 m above the ground for 36 s, all of it at one place where no ground was known within 6 m; without the switch for 48 s at two places. One flight stood to the end, without the switch |

The real planner does not know these limits either, and it does not always lead straight on: that is the largest gap in this. The remembered ground costs up to 3.2 ms of CPU per scan in the median of a flight and 6.6 ms at most (measured in the node in these flights); a whole map update takes 78 to 384 ms with the clouds of campus, town and city, and 13 to 30 ms in the mine and the tunnel (medians of the flights on a machine shared with other programs), with the switch or without it. So with the clouds of campus, town and city the limit of 50 ms fixed beforehand is missed in nearly every scan, as it was before.

Flights planned along the recorded ways of campus and mine, over the real shape and with only the heights counting, take as long with the switch as without it (2,112 flights: 0.98 to 1.00 times). It also refuses goals and starts there: those that are truly more than 5.0 m above the ground, on the campus in four stretches of 6 to 15 s (up to 7.2 m), and for some seconds wrongly ([where](KNOWN_ISSUES.md)).

### A robot's own loops

SOLiD finds them, KISS-Matcher and small_gicp register them, with the checks used between robots; a loop must also agree with the odometry
(30 deg, 2 m, within 10 m). The noise values are what the odometries of recorded simulated runs showed away from slips. An odometry that
is noisier needs larger values, otherwise its own loops correct too little. The earlier way needs all of its values together:

```bash
SKID_INTRA_DESCRIPTOR=inlier SKID_INTRA_REGISTRATION=gicp SKID_INTRA_ODOM_EDGE=plain SKID_INTRA_ODOM_SIGMA_M=0.1 SKID_INTRA_ODOM_SIGMA_DEG=1.0 SKID_INTRA_OWN_THREAD=off bash docker/run.sh campus
```

It does not repair every slip of the odometry: see [KNOWN_ISSUES](KNOWN_ISSUES.md).

### 4-DoF intra-robot loops

For the robots named in `SKID_INTRA_4DOF` (in the campus profiles the ANYmal, `robot2`) a slightly tilted loop cannot
tilt the robot's map. In recorded runs this lowered the ANYmal's height error in all six and raised that of most Scout
and drone maps, so those keep six degrees of freedom. What it relies on and what it costs:

- It relies on gravity-levelled odometry. An odometry that is itself tilted is not repaired (seen once, about 1 deg on
  the ANYmal).
- It repairs less height drift. The 6-DoF graph also absorbs height drift by tilting keyframes a little; with four
  degrees of freedom the drift can only be spread over the odometry's height steps. Synthetic 80 m drive with one loop
  at its end, height error of the map (rms over the keyframes, m):

  | Height drift of the odometry | 0 | 0.2 | 0.4 | 0.8 |
  |---|---|---|---|---|
  | odometry | 0.00 | 0.12 | 0.23 | 0.46 |
  | correct loop, off (6-DoF) | 0.00 | 0.02 | 0.05 | 0.09 |
  | correct loop, on (4-DoF) | 0.00 | 0.03 | 0.07 | 0.15 |
  | loop tilted by 0.85 deg, off (6-DoF) | 0.11 | 0.12 | 0.14 | 0.18 |
  | loop tilted by 0.85 deg, on (4-DoF) | 0.00 | 0.04 | 0.07 | 0.15 |

  The error a tilted loop causes grows with the size of the map; this one is 20 m wide.
- The robot-to-robot frame transforms keep six degrees of freedom, so a teammate's map placed in this robot's frame can
  still tilt.

Horizontal position is corrected as well as with six degrees of freedom (within 5 mm rms on recorded runs, replayed
offline). It was on for the Go2 in the runs of 1000 s in town and city; no run compares it with six degrees of freedom.

## Mission box

GBPlanner explores inside a global box around each robot's own start pose. Shrink it to keep the robots, the drone
above all, over the area of interest (`campus` sets `SKID_GB_BOUND_XY` to 150):

```bash
SKID_GB_BOUND_XY=<m> SKID_GB_AERIAL_Z_MIN=<m> SKID_GB_AERIAL_Z_MAX=<m> \
  roslaunch skid_slam run.launch mode:=exploration config:=campus
```

A scene's numbers are in its files, not in the launch files: the run profile first, then the scene's presets (`skid_exploration/config/scenes/<scene>.yaml`: campus 460, 65, -6 .. 8 m; mine 335, 20, -20 .. 20 m), which
every start of the scene reads, also one without a profile. A scene that names none gets +-1000 m, +-30 m and -10 .. 10 m. town and city have all four numbers in `envs/hercules/ros1/config` (`run.env` and the map's file).

### Simulation geofence

The mission box is centred on each robot's start, so it does not follow the edge of the scene. The campus terrain is
a finite mesh (x -219 .. 132 m, y -181 .. 163 m in the Gazebo world frame, with the south-east corner cut off), and a
robot that leaves it has no ground under it and nothing for its LiDAR odometry to hold on to. `SKID_SCENE_FENCE=on`
(set by `campus`; script default `off`) keeps the robots on the mesh, and `SKID_COOP_REGION_FENCE=on` (the same) lets the region agreement know
that area, so that no region and no gain outside it is auctioned.

The scene file [`envs/gazebo/campus/ros1/config/scene_fence.yaml`](../envs/gazebo/campus/ros1/config/scene_fence.yaml)
holds one convex polygon in the world frame: the outline of the mesh, 10 m inward. The simulator turns it into each
robot's own frame with the pose it spawned that robot at, and gives the outside of the polygon to the robot's
exploration planner as areas it must not plan into (GBPlanner 3 and CUTE; a run with a TARE robot is refused). The
mission box still applies.

This is a boundary of the simulated test area, not something a robot knows about the world: the spawn pose is
simulator knowledge. Only the planners and, with its own switch, the region agreement receive the fence. Mapping, registration and fusion do not
see it, and the fence does not tell a robot where it or a teammate is. The planner still counts unknown space
beyond the fence as worth seeing, so a robot can stay near the fence looking outward; it does not cross it.

On the HERCULES simulator the same option works for a map with a `config/fence_<map>.yaml` (`city`, a map added per run, whose border
is 1 m high: the ground robots stop at it, a drone flies over it). There only the drone's planner gets the fence. A scene whose
edge has dents lists convex pieces that fill them in `keep_out`; its `fence_area`, the border itself, is what the region agreement gets there.

## Scene and environment files

The scene is `campus` (`envs/gazebo/campus/ros1`: world and `campus_three.launch`); its presets are
`envs/common/ros1/skid_exploration/config/scenes/campus.yaml` (planning box, range limits), the fleet `config/fleets/heterogeneous.yaml` there,
and the start poses are in `configs/skidpp.env`. No ROS 1 launch file decides anything by the name of the scene; its name stays in `run_scene.sh` where that picks the world, and the mesh of the live viewer stands beside
the world in the scene's own launch file.

The profile `mine` runs the flow in the mine
([README](../envs/gazebo/mine/ros1/README.md): map files, start poses, anchor), `indoor` and `tunnel` in the AEDE scenes
([indoor](../envs/gazebo/indoor/ros1/README.md), [tunnel](../envs/gazebo/tunnel/ros1/README.md)).

## Removed names

`SKID_HF_*` variables only give a warning; the backend value `fastlio_hf` and `SKID_INITIAL_MEETING=on` stop the run
with one line.
