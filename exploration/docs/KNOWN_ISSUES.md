# Known issues and limits (SKiD-SLAM++ exploration)

[← exploration README](../README.md)

- State of this version (28 December 2026): two lines of work were joined, the exploration's own and that of the ground robots which keep clear of what their LiDAR shows
  (`SKID_ART_LOOK_FIRST`, `SKID_SCOUT_*`, `SKID_GB_EDGE_ENDS_ON_MAP`, `SKID_LOCAL_NAV_FOLLOW_PATH`: on in the mine, indoor and tunnel).
  The exploration's part was built and tested as a whole before; of the joined version the parts that changed (GBPlanner, local planner, Livox plugin) are compiled and
  their unit tests pass. It has run once for 1000 s in town (every judged line met) and once in city (two lines say no: one missed, one by a fault of the judging program, see below), and has been started in campus and mine
  for 100 s each, without a fault before the stop; not yet for longer there, and not in indoor and tunnel. The Scout's body check (`SKID_SCOUT_*`) brings no unit test.
- town, the drone can stay beside a wall. In one run of 1500 s (a version before the lines above were joined) it ran 0.36 m past the end of a path, came within 0.08 m of a
  building and stood there from about 460 s to the end: its own body volume touched a blocked voxel 0.16 to 0.17 m deep, so every new flight was refused, and the way out
  (`SKID_AERIAL_RIM_ESCAPE`, at most 0.15 m) too. Meanwhile it went on winning regions. Two switches act on it, on in town and city since 28 December (off in the Gazebo
  scenes). In one run of 1000 s each in town and city the drone was never stuck, but no wall blocked its start either, so the way out is still not shown in flight:
  `SKID_AERIAL_EARLY_BRAKING` (HERCULES only) is meant to keep it from running past (city: 0.15 m at most at 21 path ends; town had too few to judge); `SKID_AERIAL_ESCAPE_BY_TIME` asks for the way out again after a while. At that depth it is
  still refused, but the drone then says that it is stuck and bids for no region.
- city, the team may meet late. In one run of 1500 s (a version before the lines above were joined) the Husky drove about 60 to 80 m away from the meeting point from about 120 to 800 s and
  reached it at 957 s; the first auction of all three came at 964 s. In the run of 1000 s of this version it reached it at 822 s, and the auction came at 826 s. A run of 1000 s may have hardly any auction, or none.
- city, the Go2 can stand on open road. In the run of 1000 s it stood for 30 s with a region beside the meeting point, more than the 20 s allowed: its local planner (ART) found no way to a point 1.5 m ahead.
  The cause is not known. Not repaired yet.
- city, the judging program can say that a robot is off the floor when it only passes below something, such as a billboard 13 m above the road: line 7 leaves out the height of a box.
  Look at the robot's height in `gt_lio_diag.jsonl` before you believe that line. Not repaired yet.
- Gazebo scenes: when a run is closed, `gzserver` can end with a segmentation fault some seconds after the stop, in about four of ten runs seen so far; the kernel log names it. In the
  one full-length run checked in detail, the records used for the evaluation were not affected. None was seen while a run was going on. The cause is not known. Not repaired yet.
- The settings in `configs/flow.env` were chosen in single simulated runs of parts of them. This version as a whole has finished a run of 1000 s
  in town and city only, one each; results of earlier runs are not comparable with it (other IMU model, matcher and quadruped).
- Standing on the way to a region. GBPlanner's global graph kept an edge that was passable when it was made, while the local graph, made anew on
  the current map, found no way along it: the Scout stood for up to 176 s of one run in the mine. Five settings in `flow.env` act on it:
  - `SKID_ROUTE_RECHECK`: the edges of a route without progress are checked on the present map; without a way left the region goes back.
    Replayed on three recorded runs of the mine, the Scout's standing with a region falls from 89 to 3 s, 176 to 19 s and 67 to 59 s.
  - `SKID_ROUTE_NO_WAY_AT_ONCE`: the region goes back at the first check that finds no way, not only when the robot is stuck again at the same
    place. Replayed on a fourth run, the standing falls from 46 to 6 s, on the three runs above 3 to 0 s and no change. In the replays no region given
    back this way was reached later.
  - `SKID_COOP_IGNORE_EMPTY_OK`: the planner also answers "ok" when it has no goal and no path; that no longer ends its time without a path, so a
    free robot asks for an auction earlier. Replayed on recorded runs, few of these auctions gave the robot a region.
  - `SKID_MASK_TEAMMATES_HEIGHT`: a teammate that walks by leaves no obstacle in CUTE's height map; one had closed a way for three minutes.
  - `SKID_COOP_NO_MOTION_GIVEBACK`: the region goes back after 60 s without 1 m of motion. It does not make the robot move.
  Seen live so far: 350 s in the mine. The mask cut the ANYmal and the drone out of the Scout's scan, and no robot stood with a region; the route
  recheck had nothing to do and no region went back for lack of motion. The effect of these two is shown by the replay only.
  Open: at one place of the mine the Scout's wheels are held although its way is free (the 59 s above); nothing here acts on that.
- A robot's own loops do not repair every slip of its odometry. A loop is taken only when it fits the path known at that moment to 2 m, so once a
  slip has moved the path further than that, right loops are refused too, and it stays. Replayed recordings, mean error after the slip:
  - Scout, mine, 3.6 deg in heading, 1.4 deg of tilt: 1.68 m without loops, 0.06 m with them. The robot kept meeting its old path before it was 2 m off.
  - Drone, mine, an artificial slip of 2.5 deg: SOLiD found the way back 54 times, right to 2 cm, when the path was already more than 2 m off. All were
    refused, and the teammates' maps have the drone 1.1 to 1.5 m off. InLiER with GICP found it earlier and left 0.6 to 1.0 m.
  - Scout, mine, about 14 deg, from the simulated IMU's fault described under `SKID_IMU_MODEL` below: 0.83 m without loops, 0.76 m with them. Here the loops
    are taken, but the path graph trusts the odometry too much to bend at so large a step. With looser weights the earlier, right part bent by up to 3 m.
- A small drift is corrected a little less than with the earlier own loops (InLiER, GICP, looser weights): the drone placed the quadruped 0.14 m off
  instead of 0.06 m in a recording of the mine, and 0.31 m instead of 0.25 m in one of the town. Of 30 such errors (three recordings, before and after a slip apart) two were
  larger than before by more than 0.05 m, 17 equal and 11 smaller; none was more than 0.05 m larger than without own loops.
- A pair of robots joins only while it is near by its radio level (`SKID_JOIN_CLOSE`, -57.6 dBm for 30 m in the open). The simulated radio has no
  shadowing or fading; with them the level says less about the distance.
- The battery model (`SKID_BATTERY=on`, default off, no profile sets it) is a package of its own, `ros1/skid_energy_model`: its values are provisional, it
  reads the simulator's state, it is for the Scout only, and it has never been part of a judged run. Its tests start no simulator. `skid_energy` holds
  what every run uses: the four gates between the planner and the path follower, and the energy messages.
- The simulated radio knows no walls: its only model is the free-space loss over the distance between two antennas (`SKID_RF_MODEL=distance_only`).
  The ray-tracing model (Sionna RT) that no scene could select was removed with its scene converters; the node, topics and messages keep
  their `sionna` names ([skid_rf_sim](../ros1/skid_rf_sim/README.md)). A level therefore points through a building as well as along a street.
- The ANYmal D's model and policy are not part of this repository; one command fetches them ([guide](GUIDE_run_all.md)). The Gazebo scenes do
  not start without them.
- The ANYmal C (`SKID_R2_ROBOT=anymal_c`, only when asked for) does not start reliably. It fell in 3 of 4 full runs of the mine, and in the tunnel
  it did not stand still in 3 of 3 starts: it crept 4 to 10 mm/s, with an accelerometer noise of 0.7 to 3.8 m/s^2 (the D: 0.0002). BIEVR-LIO's start check
  allows 1.5, so one of the three runs ended itself (`bievr_init_not_standstill`, `required ROS process died`). Seen with both values of
  `SKID_IMU_MODEL`; on the campus and in the mine it stood still in 24 of 25 earlier runs. The cause is not known.
- All profiles set `SKID_MEET=periodic` with `SKID_MEET_MAX_GAP_S=720`. The planned meeting serves only the first
  gathering: `coop_node` switches it off when the anchor hold or the post-join guidance is released after a join,
  or at the first fusion of a natural meeting (event `meet_disabled_after_first_release` in
  `coop_cbba_robot<n>.jsonl`). There is no second scheduled meeting, and `SKID_MEET_MAX_GAP_S` has no effect after
  that. Not verified by a run for the default profile.
- Without a [mission box](GUIDE_config.md#mission-box) nothing keeps a robot inside the area of interest. This
  matters most for the drone: over empty space its LiDAR odometry diverges. `campus` sets a 150 m box.
- Keyframes sent while a robot-to-robot link is down are held for 30 s and then dropped; the teammate never
  receives them.
- Without `SKID_IMU_MODEL=pose_steps` the simulated IMU of the LiDAR-inertial odometry reads the physics engine's velocities (Gazebo with ODE). At wheel contact they
  contain contact corrections that the body does not follow. Measured on the Scout, over 1 s: up to 33 deg of false rotation while it turns on
  uneven rock, 6 deg on level mine floor, 0.1 to 0.5 deg/s standing still. FAST-LIO can take over such a rotation and tilt for good (once 14 deg in a
  1700 s mine run). The ANYmal D on easy ground and the hovering drone showed less than 0.1 deg. `SKID_IMU_MODEL=pose_steps` (set in `flow.env`;
  script default `velocities`) measures from the link's poses instead; rate and noise are the same. Do not compare runs with different values.
- `SKID_IMU_FROM_POSE` must not be used. It returns exactly zero for every rotation slower than about 0.4 rad/s (at 200 Hz ignition's
  `ToAxis` takes the small turn between two samples for none) and smooths the accelerometer. It stays only so that old runs can be read.
- The simulated IMU is far quieter than a real one: white noise of 0.0002 rad/s and 0.0002 m/s² per sample at 200 Hz, no bias.
- CUTE's height map waits for the pose of each scan with a queue of one scan. In a synthetic test at 10 Hz it used 55 of 60 scans with poses
  0.02 s late and 28 of 60 with poses 0.25 s late; the map was right in both. Poses more than 0.5 s late give no map, with a warning.
  In a run of the mine the Scout's pose was 0.01 s late. Check the rate of the height map before using a slower odometry.
- An odometry divergence guard is not included yet: a diverged odometry is not detected or contained.
- The registration of an assigned region is a single attempt.
- A proximity-meeting registration rarely succeeds when the robots are more than about 20 m apart.
  `SKID_MEET_MATE_REGISTER_AT=distance|rssi` (`flow.env`: `distance`) delays the meeting's one request until the pair is
  close, parts again or a maximum wait has passed. In one staged campus simulation with `distance` one pair
  registered at about 5 m; the others parted before that and asked at parting, 14 to 35 m apart. `rssi` has only its unit tests; with
  it `coop_node` reads the simulated link observations (`/sionna_observation/links`), so `skid_coop` depends on
  `skid_rf_sim`.
- `SKID_MEET_APPROACH` (default off) has not yet brought two robots together in a simulation. In its first staged run every
  approach ended before the robots moved: the teammate found no way to any proposed point (it planned without the
  other's map, see above), or did not answer because its own meeting was already open with the third robot (a
  robot that joins an open meeting is not approached).
- From 2026-12-22 to 2026-12-24 the region agreement knew only the last 2 s of each teammate's map: regions that a
  teammate had mapped were auctioned again (in a campus run the ANYmal won three that were 96 to 100 % mapped by its
  teammates), and ways through ground that only a teammate had seen were missing. The whole map is kept now, as before.
  Auctions and explored areas of runs in between are not comparable with later ones. The fix has not been used in a
  simulation yet.
- Until 2026-12-25 a robot whose own map held no frontier stood still when it was given a region: the planner's global
  step ended before it looked for the way to the region, and the region was given back only after a minute or more. Seen
  for 328 s of a campus run with a small mission box and for 58 s in the mine, not in two campus runs with the 150 m
  box. The step no longer needs a frontier (`coop_target_no_frontier.patch`); not used in a simulation yet.
- A registration between two robots that are already joined is given to PCM only when Commerge++'s graph check accepts
  it (`cross_dropped` in `skid_merge/fusion_robot<n>.jsonl` lists the others). Before, a rejected one was used too, and
  two of them that agreed with each other could move a robot's frame by tens of metres. In six logged
  runs the check rejected 7 such registrations, all wrong by 215-223 m at the keyframe, and no correct one. A
  registration made before the join has no verdict when it is used; there PCM alone decides, as before.
- Before two robots are joined, two wrong registrations that agree with each other pass PCM and give a wrong first
  frame. The rotation limit of PCM (3.3 deg, `pcm_max_rotation_deg` in `skid_merge.launch`) splits a right and a wrong
  registration that differ in rotation; it does not stop wrong ones that agree. Waiting for Commerge++'s join verdict
  would stop them, but in one of 15 recorded runs the whole team would then not have joined, so it is not done.
- A robot publishes the frame of a teammate, and its own place in the first robot's map, only when registrations tie
  the two together, directly or through other robots. Before, with four robots or more that had joined as two
  separate pairs, each pair also published the other pair's frames, wrong by tens of metres, and the team counted as
  complete. Three robots are not affected. Unit tests with four robots: `core/test/test_merge_connected.cpp`; one
  campus simulation with four robots so far. What remains:
  - a group without the fleet's first robot has no frames while it receives no estimate that involves the first robot;
  - an estimate is sent once, when it is made: groups that joined out of range of each other learn each other's
    estimates only when a new registration renews them;
  - in the mapping nodes (`mapFusion`, ROS 1 and ROS 2) a robot that is not tied to the first one publishes no
    `trans_map`; its `map` -> `odom` transform stays the identity until then, as before its first join.
- `coop_node` may exit with a segmentation fault when the run shuts down; the outputs are not affected.
- One ANYmal per run (tbai). The Gazebo scenes are `campus`, `mine`, `indoor` and `tunnel`; other simulator: HERCULES.
- `indoor` and `tunnel`: only the start is checked, a full run is not yet verified.
- `indoor` and `tunnel`: the ANYmal's odometry (BIEVR-LIO) can jump along the corridor while the robot stands and makes its look-around turn at the start (about 22 to 39 s).
  Seen in all four indoor runs looked at, on three versions, at about 33 to 34.5 s, and in both tunnel runs at about 36 to 37 s:

  | Run | Version | Error that stayed |
  |---|---|---|
  | indoor, 27 December, seed 103 | before the restructuring | 0.65 m |
  | indoor, 29 December, seed 401 | `2adf684b` | 2.2 m |
  | indoor, 29 December, seed 401 | `a6b9e1f9` | 1.4 m |
  | indoor, 29 December, seed 401, again | `2adf684b` | 0.01 m |
  | tunnel, 29 December, seed 501 | `2adf684b` | about 2.4 m |
  | tunnel, 29 December, seed 501, again | `7e39663b` | 0.13 m; up to 0.65 m during the turn |

  The size differs from run to run, also with the same version and seed. Line 11 of the judging program allows 2 m, so a run can pass it with the jump in it: read the ANYmal's error itself.
  Campus and mine did not show it in two starts each (at most 0.05 m).
  Two indoor runs, one in the tunnel and one in the mine recorded the robot's raw sensors (`SKID_R2_SENSOR_BAG_S`). What their replay on 29 December shows:
  - BIEVR-LIO alone, given the recorded IMU and scans, gives in every repeat (ten for each recording, at two speeds) what it gave in the run, to about 2 cm. No other node and no load of the machine is needed.
  - The jumps go with scans in which no surface holds the position in one direction, along or across: the robot looks straight at a flat surface that fills the view. 27 of the 43 steps above 8 cm fall in the 73 scans with the least hold, among them the largest (0.67 m).
    In the mine no scan is that bare, and nothing jumps. The scans are not short of points (6,300 to 10,000) and have no gap in time.
  - FAST-LIO on the same input leaves 0.02 m or less in indoor and in the tunnel, but in the mine it drifts more than BIEVR-LIO (up to 0.37 m and 3.5 degrees during the turn; BIEVR-LIO 0.04 m). Neither is better everywhere.

  Open: the large jump in the tunnel, which comes at a part of the turn where the walls do hold the position; why one input leaves an offset and a like one does not; and what in BIEVR-LIO makes a jump of it. Four recordings are the whole basis.
- The normal Livox scanner of the simulation (the ANYmal's Avia; a Mid-360 without `raw_beam_status`) gave every range
  0.1 m short until 2026-12-24. Fitted to the campus mesh: ANYmal 0.094 m short, Scout 0.005 m, drone 0.000 m. The
  patch adds the missing minimum range. Numbers of the ANYmal from runs before and after must not be mixed.
- `SKID_ART_LOOK_FIRST` (the ANYmal looks along a path before it walks there; on in the mine, indoor and tunnel) has run in the simulator for 100 s only, in the mine: three looks of 0.7 to 1.2 s,
  the ANYmal walked on after each; no path was blocked.
  Checked so far: unit tests, recorded scans of three runs (it lets the robot walk in 95 to 99.7 % of the scans in which it did walk; the rest
  are turns), and closed loops of the real ART, adapter and path follower with made scans of flat ground. In front of a block that the height map
  does not have, the trunk touched it in 3 of 12 runs before (own body 0.60 x 0.35 m, no look) and in 0 of 16 with both changes. What remains:
  - the LiDAR sees nothing nearer than 0.6 m to the body centre, and the ground only from about 1.3 m on: what is low and that near is known from
    the map or not at all;
  - legs reach 0.34 m to the side, and ART and the follower pass corners closer than that: in 5 of the same 16 runs a leg would have touched;
  - a teammate that crosses in front and stops the robot leaves its place closed for up to 20 s where the ground is not in view again (10 to 20 s
    longer in a made crossing);
  - with every way closed by something the map never gets, the robot may turn to and fro between two ways, as without the option.
- Exploration is ROS 1 only.
- Not verified yet: the GPU build of KISS-IMU's torch.
