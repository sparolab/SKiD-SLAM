# Configuration guide (SKiD-SLAM++ exploration)

[← exploration README](../README.md)

Paths without a prefix are relative to `exploration/`.

## Profiles

A run is defined by a **run profile**, a file in `configs/`:

| Profile | Scene | What it is |
|---|---|---|
| `campus` (default; called `campus_flow` before) | campus | the cooperative flow in use |
| `mine` | [mine](../envs/gazebo/ros1/docs/mine.md) | the same flow, robots and RF anchor far apart |
| `indoor`, `tunnel` | [indoor](../envs/gazebo/ros1/docs/indoor.md), [tunnel](../envs/gazebo/ros1/docs/tunnel.md) | the same flow in the AEDE corridors; start checked, full run not yet verified |
| `campus_basic` | campus | the older flow, without release on arrival and proximity meetings, kept for comparison (called `campus` until 2026-12-27) |
| `town`, `city` | HERCULES | Husky, Go2, drone; on the host `bash docker/run.sh town` starts the simulator too ([guide](GUIDE_run_all.md#hercules)) |
| `envs/hercules/ros1/config/run.env` | [HERCULES simulator](../envs/hercules/ros1/README.md) | the same flow with a Husky, a Go2 and a drone |

Every setting that is the same in all scenes is in one place, **`configs/flow.env`**; a profile names it (`PROFILE_BASE=flow`) and holds only
what belongs to its scene (start poses, mission box, fence, speeds, slope limits). Its own lines win over the base. Below both lies the
**base condition**, `configs/skidpp.env` (planners, start poses, merge), for what neither sets. `NAME=VALUE` is fixed and
`NAME?=VALUE` is a default that the calling environment overrides. To change a fixed value, copy the profile to
`configs/<name>.env`, set the value there and pass `config:=<name>`. `scripts/test/test_flow_profile.sh` checks that no common setting is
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

Every other common setting is the same in all profiles, and each of these is still overridable from the environment.

### Settings adopted for all scenes

Script default = what `run_scene.sh` uses without a profile; the earlier behaviour stays available with it.

| Setting | Script default | `flow.env` (all profiles) | Meaning |
|---|---|---|---|
| `SKID_MATCHER` | `inlier` | `solid` | what finds and registers places between robots |
| `SKID_JOIN_CLOSE` | `off` | `on` | a pair joins only while it is near by its radio level |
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

Per scene: `SKID_SCENE_FENCE` and `SKID_COOP_REGION_FENCE` (`campus`: on; the others are closed), `SKID_GB_BOUND_XY` (campus 150, mine 335, indoor 135, tunnel 325),
`SKID_R2_MAX_SPEED` (campus 0.5, others the platform's 0.3), `SKID_MEET_DIRECT_RETRY_S` (campus 0, others 30), `SKID_ART_LIVE_OBSTACLES`, `SKID_ART_LOOK_FIRST`, `SKID_SCOUT_BODY_CHECK_M` (0.10 m), `SKID_SCOUT_BODY_ROOM_M` (0.3 m), `SKID_SCOUT_MATE_AHEAD_S` (4 s), `SKID_GB_EDGE_ENDS_ON_MAP`, `SKID_LOCAL_NAV_FOLLOW_PATH` (robot1) and the ANYmal's look around
at the start (not campus), the ART slope limits (mine), the drone's height band (indoor, tunnel), the drone's body radius (HERCULES: 0.70 m).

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

An option that is not described here is described at the top of `scripts/run_scene.sh`; `configs/known_options.txt` lists every known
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
| `SKID_ART_LOOK_FIRST` | `off` | env | ANYmal with the forward Avia: after ART has a path the robot stands and turns its body until the LiDAR has looked along it, and walks only as far as it has looked; a path it cannot look at (nothing seen, or something in front) is closed for 20 s and ART plans again. What stopped the robot is remembered for 20 s, or until its ground is seen free. Needs `SKID_ART_LIVE_OBSTACLES=on`. On in the mine, indoor and tunnel |
| `SKID_SCOUT_BODY_CHECK_M` | empty (off) | env | Scout, local planner: a path is taken only when the body itself, turned in place to it and moved along its first metre, stays this far (m, 0 to 0.3) from everything the live scan shows; without it a corner may touch a robot that stands in a gallery of 2.4 m |
| `SKID_SCOUT_BODY_ROOM_M` | empty (off) | env | Scout, with the option above: a path that leaves less room (m) counts less, and below half of it the Scout drives more slowly |
| `SKID_SCOUT_MATE_AHEAD_S` | empty (off) | env | Scout, after the join: a path is not taken when it would meet a walking teammate within this time (s, at most 10); the teammate's motion comes from its announced poses (every 2 s) and from the Scout's own scans |
| `SKID_ANYMAL_TILT_RELEASE` | `on` | env | an ANYmal still tilted above 20 deg after its 5 s stop moves at half speed; `off`: it stands until it is level, possibly for ever |
| `SKID_MASK_TEAMMATES_HEIGHT` | `on` | env | with `SKID_MASK_TEAMMATES`: teammates are also cut out of the scan that CUTE's height map reads |
| `SKID_ROUTE_RECHECK` | `on` | env | GBPlanner: when a goal makes no progress, the edges of its route are checked on the present map; blocked ones are left out until the map shows them free, and a region without any way left is given back |
| `SKID_COOP_IGNORE_EMPTY_OK` | `on` | env | the time a planner has had no path ends only when a path arrives, not with an "ok" that brings none; then a free robot without a frontier asks for an auction after 20 s |
| `SKID_ROUTE_NO_WAY_AT_ONCE` | `on` | env | with `SKID_ROUTE_RECHECK`: no way left toward the region gives it back at once, not only when the robot is stuck a second time at the place |
| `SKID_GB_EDGE_ENDS_ON_MAP` | `off` | env | GBPlanner, ground robots: the slope check takes both ends of an edge at the height of the map; off, the robot's own track gets no edge to the ways beside it (a goal 1 m off was 111 m away on the graph) |
| `SKID_LOCAL_NAV_FOLLOW_PATH` | `off` | env | GBPlanner: robots (`off`, `on` = all, or a comma list) that go along the global path itself when their own place is the nearest one to the target ahead; off, such a robot stands until the goal is given up |
| `SKID_COOP_NO_MOTION_GIVEBACK` | `on` | env | a robot that stands still for 60 s on the way to its region gives it back |
| `SKID_COOP_ASK_MISSING` | `off` | env | map and ground announcements carry numbers; what a link lost while it was down is asked for when it is up again, and comes in small pieces. It repairs what a later contact of the same two robots allows, no more: without one, or with one that is too short, the parts stay missing |
| `SKID_COOP_LOG_DROPPED` | `on` | env | log only: per auction the frontier groups left out before it, and why (`coop_cbba_robot<n>.jsonl`) |
| `SKID_LIO_FORCE_LOG` | `on` | env | log only: per odometry pose the mean accelerometer reading and the attitude (`robot<n>_lio_force.jsonl`) |
| `SKID_IMU_MODEL` | `pose_steps` | env | what the simulated LIO IMU measures from: the engine's `velocities`, or `pose_steps`, the pose at every physics step (no false rotation at wheel contact) |
| `SKID_BATTERY` | `off` | env | the Scout's battery model: return to the start at a low charge (provisional values). `on` starts two nodes of the optional package `skid_energy_model`; the four gates of `skid_energy` (stop and speed arbiters, waypoint mux, input gate) run either way |
| `SKID_FLEET` | `heterogeneous` | env | the team: `heterogeneous`, `scouts` or `heterogeneous_four` |
| `SKID_SOLO` | empty | env | `robot1` / `robot2` / `robot3`: launch only that robot |
| `SKID_GB_BOUND_XY`, `SKID_GB_BOUND_Z` | `150`, `65` | env | mission box: half extents of GBPlanner's global box around each robot's start, m |
| `SKID_SCENE_FENCE` | `on` | env | [simulation geofence](#simulation-geofence): the planners keep the robots on the terrain mesh |
| `SKID_COOP_REGION_FENCE` | `on` | env | needs `SKID_SCENE_FENCE=on`: the region agreement makes no region and counts no gain outside that area |
| `SKID_R2_ROBOT` | `auto` | env | the quadruped: `anymal_d`, `anymal_c`, or `auto` = the D, and a stop before the start without its files ([ANYmal D](GUIDE_install.md#anymal-d)) |
| `SKID_GB_AERIAL_Z_MIN`, `SKID_GB_AERIAL_Z_MAX` | `-6`, `8` | env | drone: height limits of that box, m in the drone's map frame |
| `SKID_DRONE_MIN_AGL`, `SKID_DRONE_MAX_AGL` | `0.8`, `5.0` | env | drone: body height above observed ground, m |
| `SKID_RF_MODEL` | `distance_only` | env | the simulated radio model. `distance_only` (free-space loss over the 3D antenna distance) is the only one; any other value is refused before the start. The ray-tracing model `sionna_rt` was removed ([skid_rf_sim](../ros1/skid_rf_sim/README.md)) |
| `SKID_RELAY_LINK_MODE` | `rssi` | profile | robot-to-robot link: `rssi` (up while the RSSI is above `SKID_RELAY_THRESHOLD_DBM`, default -70 dBm) or `ideal` (every message delivered) |
| `SKID_WHOLE_TEAM_RENDEZVOUS` | `true` | profile | a robot keeps the anchor guidance until its merge holds the whole team |
| `SKID_WHOLE_TEAM_MAX_WAIT_S` | `10000` | env | longest wait for the whole team at the anchor, s |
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
| `SKID_MEET_DIRECT_RETRY_S` | `0` | env | retry the meeting registration of an unjoined pair after this long, s (0 = off) |
| `SKID_DRONE_GROUND_CAP` | `on` | profile | drone goals no higher than the ground its LiDAR can still measure |
| `SKID_AERIAL_BELOW_BAND_CLIMB`, `SKID_AERIAL_INFLIGHT_HEIGHT` | `on`, `on` | env | drone: climb back into the height band; recheck the band in flight |
| `SKID_AERIAL_RIM_ESCAPE`, `SKID_AERIAL_RIM_ESCAPE_MAX_DEPTH` | `on`, `0.15` | env | drone: a short flight away from an occupied or unseen voxel at the rim of the hovering body, which would refuse every start; not offered when the voxel is deeper in the body than this (m) |
| `SKID_AERIAL_ESCAPE_BY_TIME` | `off`; `on` in town and city | env | drone: that way out is also asked for once per second while it rests beside a wall, not only after a refused goal. Refused for 10 s, the drone is stuck: it gives its region back and bids on nothing until its body volume has been free for 1 s; the end of the run names every such time |
| `SKID_AERIAL_COMMAND_LOG` | `off`; `on` in town and city | env | log only: every set-point and command of the drone (`robot3_aerial_commands.jsonl`; HERCULES also `drone_command_sent.jsonl`) |
| `SKID_AERIAL_EARLY_BRAKING` | `off`; `on` in town and city | env | HERCULES only, refused in Gazebo: that simulator's drone answers a command about 0.7 s late and runs past the end of its paths; the command makes up for it with the path's acceleration, inside the same limits of 0.6 m/s and 0.8 m/s2 |
| `SKID_AERIAL_BODY_RADIUS_M` | empty | env | drone: radius of the cylinder the flight layer keeps free (m); empty: 0.55. A square body needs half its diagonal |
| `SKID_AERIAL_RETREAT_OWN_WAY` | `on` | env | drone: a return point that is not flyable any more is replaced by the nearest flyable point of its own flown way |
| `SKID_SIM_RTF_MAX` | `0.2` | env | cap of the simulation speed, x real time (0 = none) |
| `SKID_SLOT` | `43` | env | port slot, to run beside another run (Gazebo port 14612 + 10 x slot) |
| `SKID_GAZEBO_SEED` | `103` | env or `seed:=` | Gazebo seed |
| `SKID_RERUN` | `true` | env or `rerun:=` | record `skid.rrd` |
| `SKID_R2_SENSOR_BAG_S` | `0` | env | log only, Gazebo: until this simulated time (s) the ANYmal's raw sensors, what its odometry was given and gave, and the Scout's drive commands go to `robot2_sensors.bag`; about 3 MB per simulated second |
| `SKID_OUTPUTS` | `/skidpp_outputs` | env or `output_dir:=` | where run folders go |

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
offline). Not tested in a full run yet.

## Mission box

GBPlanner explores inside a global box around each robot's own start pose. Shrink it to keep the robots, the drone
above all, over the area of interest (`campus` sets `SKID_GB_BOUND_XY` to 150):

```bash
SKID_GB_BOUND_XY=<m> SKID_GB_AERIAL_Z_MIN=<m> SKID_GB_AERIAL_Z_MAX=<m> \
  roslaunch skid_slam run.launch mode:=exploration config:=campus
```

### Simulation geofence

The mission box is centred on each robot's start, so it does not follow the edge of the scene. The campus terrain is
a finite mesh (x -219 .. 132 m, y -181 .. 163 m in the Gazebo world frame, with the south-east corner cut off), and a
robot that leaves it has no ground under it and nothing for its LiDAR odometry to hold on to. `SKID_SCENE_FENCE=on`
(set by `campus`; script default `off`) keeps the robots on the mesh, and `SKID_COOP_REGION_FENCE=on` (the same) lets the region agreement know
that area, so that no region and no gain outside it is auctioned.

The scene file [`envs/gazebo/ros1/config/scene_fence.yaml`](../envs/gazebo/ros1/config/scene_fence.yaml)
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

The scene is `campus` (`envs/gazebo/ros1`: world and `campus_three.launch`); its scene profile is
`ros1/skid_exploration/config/scenes/campus.yaml`, the fleet `config/fleets/heterogeneous.yaml` there,
and the start poses are in `configs/skidpp.env`.

The profile `mine` runs the flow in the mine
([README](../envs/gazebo/ros1/docs/mine.md): map files, start poses, anchor), `indoor` and `tunnel` in the AEDE scenes
([indoor](../envs/gazebo/ros1/docs/indoor.md), [tunnel](../envs/gazebo/ros1/docs/tunnel.md)).

## Removed names

`SKID_HF_*` variables only give a warning; the backend value `fastlio_hf` and `SKID_INITIAL_MEETING=on` stop the run
with one line.
