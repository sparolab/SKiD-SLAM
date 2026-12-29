# Known issues and limits (SKiD-SLAM++ exploration)

[← exploration README](../README.md)

- State of this version (29 December 2026): two lines of work were joined, the exploration's own and that of the ground robots which keep clear of what their LiDAR shows
  (`SKID_ART_LOOK_FIRST`, `SKID_SCOUT_*`, `SKID_GB_EDGE_ENDS_ON_MAP`, `SKID_LOCAL_NAV_FOLLOW_PATH`: until 29 December on in the mine, indoor and tunnel only).
  The exploration's part was built and tested as a whole before; of the joined version the parts that changed (GBPlanner, local planner, Livox plugin) are compiled and
  their unit tests pass. It has run twice for 1000 s in town (every judged line met) and six times in city with different settings (two runs met every judged line, in one the Go2 and in one the drone stood too long, in two the team never met, see below), and once
  for 1000 s each in campus and mine (seed 701, no judged line failed; in the mine two robots touched, see below), not in indoor and tunnel. All these runs were made before the next point.
- Since 29 December 2026 the same functions are on in every scene ([which one acts on which robot](GUIDE_config.md#functions-of-single-robots)). **None of them has run where it is new** (but for one start turn on the campus, with an older version): that is all eleven settings on the campus,
  seven in town and city (the look and the start turn do nothing on the Go2, the two of the drone were on there) and the two of the drone in mine, tunnel and indoor. Shown without a simulation: each reaches the robots it is for, and no other node parameter changed. Not shown:
  - `SKID_SCOUT_BODY_CHECK_M`, `_BODY_ROOM_M`, `_MATE_AHEAD_S` on the Husky. It gets its own body (0.99 x 0.67 m), and the calculation is tested with it (`scripts/test_body_check.sh`), but it has not driven with them. On the ways it drove without them in 13 recorded runs of town and city (4.0 km) its body was never nearer than 0.68 m to an object of the map (the Scout on the campus, 3 runs, 0.65 km: 0.47 m), and in one run, for 5.7 s, nearer than 0.3 m to the Go2 (calculated from the true poses), so they will seldom act there. Replayed on made scans of six whole recordings, and of the narrowest places of ten more, the real local planner refused nothing beside an object; the waiting for a teammate held the Husky three times in that one run, 3.6 s at most, each time before a Go2 that walked toward it. In closed loops of these three places (the Go2 goes its recorded way) the two touched in 6 of 9 without the options and in 2 of 9 with them; the longest stand was 10.6 s. The logs of a run do not tell how often they decided. Beside a wall, a car or a tree they were not looked at: no recording comes near enough.
  - `SKID_GB_EDGE_ENDS_ON_MAP` on the campus, in town and city. Calculated with the planner's own check of edges, on maps made from scans at the recorded true poses (in town and city the first 400 s, with drawn places, because no graph is recorded there): the robots' own track is joined with 95 to 100 % of the places within 5 m instead of none, the places of a path with 93 to 100 % instead of 62 to 93 %, and 39 edges in all are newly refused. Of 78 000 newly admitted edges looked at, 3 cross real ground steeper than 25 deg over 0.2 m without a wall or an object within half the robot's width: a step of 0.13 m on the campus, a kerb of 0.10 m in the city, and one 0.16 m beside an object there (17 of 158 000 admitted without the option do as well). Edges along or through an object are about as frequent among the new ones as among the old ones, except for some hundred pairs of one local graph in town and city (20 to 67 % of these): only the planner's check of occupied voxels stops them, which was not calculated. Nor were the routes and the planner's time with the larger graph. The logs of a run do not tell where it decided.
  - `SKID_ART_LOOK_FIRST` at the campus' 0.5 m/s: **a run there may miss the limit of 20 s of standing with a region.** In closed loops with made scans on the campus (the recorded goals of one run, 500 s, four seeds) the ANYmal stood for 36, 40, 40 and 39 s by the judging program's own rule (without the start: the program begins at the first auction), 29 to 39 s of it while it looked; without the look for 0 and 0 s, and for 36 s in a loop that had half the computing time for a while (it turned to and fro between two ways that ART gave in turn, one a second). The program leaves out a turn of 90 deg or more, one way, within 10 s, up to 360 deg at one place; what it counted were looks to and fro, up to six in a row at one place, when ART's path changed its side. In all it looked 41 to 48 times, for 151 to 170 s, 11.9 s at most at a time, and was at its 28th goal after 430 to more than 500 s instead of 367 to 403 s, the turn at the start (23 s) included. In two runs of 1000 s in the mine, at 0.3 m/s, it looked for 108 and 126 s and by that rule stood for 0 s (50 and 33 s with all turns counted). To run without it: `SKID_ART_LOOK_FIRST=off`.
  - `SKID_ART_LIVE_OBSTACLES` on the Go2. It was calculated only: with its own body box, on the true poses of two recordings, it would have stopped the Go2 five times in a city run, 9 s together, each time before the Husky that really stood or drove in its way, and never in a town run. With a teammate that reacts it was not looked at. Its scans have no point nearer than 0.8 m to its LiDAR (the filter of its own body): what comes nearer is remembered only, for 10 s if it stood, for 1 s if it moved. Its lowest ray meets the ground 3.8 m away: a place that a teammate has left can stay closed for 10 s.
  - `SKID_AERIAL_ESCAPE_BY_TIME` in narrow galleries. A drone that says it is stuck gives its region back and bids on nothing until it is free; what that does to the auctions of mine and tunnel was not looked at.
  - `SKID_MEET_DIRECT_RETRY_S` beside `SKID_MEET_BEFORE_JOIN`, which repeats every 30 s as well: whether both ask for the same registration was not looked at.
  - The one longer tunnel run with eight of the nine (541 s, an older version without the look, stopped by hand) missed four judged lines: the ANYmal took a wall for its own body and walked into it, and its position was 4 m off from then on. Its body box is smaller since; no run there since.
- town, the drone can stay beside a wall. In one run of 1500 s (a version before the lines above were joined) it ran 0.36 m past the end of a path, came within 0.08 m of a
  building and stood there from about 460 s to the end: its own body volume touched a blocked voxel 0.16 to 0.17 m deep, so every new flight was refused, and the way out
  (`SKID_AERIAL_RIM_ESCAPE`, at most 0.15 m) too. Meanwhile it went on winning regions. Two switches act on it, on in town and city since 28 December (the second one in the Gazebo
  scenes since 29 December):
  `SKID_AERIAL_EARLY_BRAKING` (HERCULES only) is meant to keep it from running past (five city runs: 0.15 m at most at 76 path ends; town had too few to judge); `SKID_AERIAL_ESCAPE_BY_TIME` asks for the way out again after a while. At that depth it is
  still refused, but the drone then says that it is stuck and bids for no region.
  In two runs of 1000 s in town and six in city no wall held the drone for good. A wall blocked its start in three of the city runs. In one, twice: once it flew on by itself (925.6 to 926.0 s), once a voxel 0.09 m deep was in the way and `SKID_AERIAL_RIM_ESCAPE` took it out (956.2 to 960.3 s, the way out itself 2.3 s). In the second the same way out, asked for by time, took it out at 106.7 to 108.5 s and at 768.0 to 770.2 s (voxels 0.07 and 0.02 m deep). In the third it flew on by itself (77.8 to 80.4 s). A deeper one has not come up in these runs.
- city, the team may meet late. In one run of 1500 s (a version before the lines above were joined) the Husky drove about 60 to 80 m away from the meeting point from about 120 to 800 s and
  reached it at 957 s; the first auction of all three came at 964 s. In three runs of 1000 s of this version with the ordinary weights it reached it at 822 s, with the auction at 826 s, and not at all (both with seed 921), and at 635 s (seed 922; no auction, because the drone hung above a container). A run of 1000 s may have hardly any auction, or none.
  The simulated radio knows no walls: beside a building the signal holds the robot where it is strongest. Also, the rule that sends a robot to a known place nearer to the anchor after 96 s without progress turned the Husky back four times on a road that leads out. `SKID_RSSI_ADAPTIVE=on` (default off) changes the weights and takes the place of that rule (two runs with that seed: auction at 425 and 487 s, one with seed 922: 467 s; in town one run with the auction at 303 instead of 413 s, and one, stopped at 463 s, without an earlier arrival), see [how](GUIDE_config.md#weights-that-follow-what-the-radio-guidance-achieves).
- city, the Go2 stood on open road. In the first city run of 1000 s of this version (the drone's lower limit was 0.8 m) it stood for 30 s with a region beside the meeting point, more than the 20 s allowed: its local planner (ART) found no way to a point 1.5 m ahead.
  The drone had flown beside it at 1.1 to 1.3 m, and by recomputation its body had stayed in the Go2's height map as a hill in the ring that the Go2's LiDAR does not see (for these 30 s strongly supported, not reproduced; for 684 to 697 s of the same run reproduced).
  In town and city the drone's lower limit is now 1.7 m above measured ground (`SKID_DRONE_MIN_AGL`); recomputed, no map of that run then has such a hill within 3 m of the Go2. In three runs of 1000 s in city with it the drone never flew low enough beside the Go2 to leave one. In the first no path request of the Go2 failed after the start, but the team never met; in the second the Go2 stood with a region for 3 s in all, and 16 of its 877 requests after the start failed, all between parked cars or beside a lamp, where the drone had never been; in the third 3 of 886, again where the drone had never been. A robot on the ground that passes close to the Go2 can still leave one, and so can the drone in the Gazebo scenes, where its limit is 0.8 m.
- town and city, the drone may stay where it is above a car or a roof. It measures that as ground, is then below its lower limit, and every goal is refused. A climb by itself is offered only when at most 0.6 m is missing (`SKID_AERIAL_BELOW_BAND_MAX_DEFICIT`), and an offered one is refused when the drone's measured movement would bend it by 1 cm or let it sink at first: of 17 offered in all recorded runs one was flown.
  Seen twice with the present limit of 1.7 m (in two other city runs goals were refused for 0.6 s and, on and off, for 6 s, and the drone flew on by itself). In town the drone hung from 94 s until the run was stopped at 463 s, about 0.7 m above the roof of a parked van 2.8 m high, with 0.92 to 0.98 m missing. After 30 s its planner is stopped and starts again only once the drone is inside its band; without the planner no goal comes, and without a goal the climb is not asked for again.
  In a city run with seed 922 and `SKID_RSSI_ADAPTIVE` off (not the third run named above) it hung from 92 s to the end at 1007 s, 0.9 m above a container 2.4 m high, with 0.78 to 0.80 m missing, in the same way.
  At the heights flown in eleven earlier runs nine such places lie below 1.7 m, six of them by more than 0.6 m. By recomputation a value of 1.5 m alone would have led to a climb at 4 of the 12 attempts above the van, the first about 15 s after the stop, and together with a climb planned from rest at 9 of them; above the container of the city run at 5 and 9 of 12 ([numbers](../CLAUDE.md#4-not-repaired-yet)). Neither is set or flown.
  `SKID_DRONE_NEARBY_GROUND=on` (default `off`) is written against it ([how](GUIDE_config.md#heights-of-the-drone-over-objects)): above a car the heights count from the road beside it, the drone climbs back into its range by itself, asked for by time, and its planner may start while only the height is wrong.
  In a calculation with the drone's own flight node and bridge in a made world it crossed the van and the container of these two runs, at most 4.75 and 4.43 m above the road, and came down to 3.0 m behind them; without the switch it hung there as in the runs. What is known to remain: behind a step down, such as a yard 1.5 m lower or the end of a wide roof, it cannot measure the lower ground from more than 3.3 m above it and keeps its height, in the calculation up to 5.15 m above that ground (the limit is 5.0 m; without the switch 5.2 m behind two steps down); and a flight close above its lower limit can be stopped when the measured top moves by a few millimetres, and goes on some seconds later. **No run with it has been made.** The limit of 1.7 m is in force by default in town and city, because a lower drone leaves a hill in the Go2's ground map (the point above); `SKID_DRONE_MIN_AGL=0.8 SKID_DRONE_FLOOR_RANGE_M=6` gives the earlier behaviour back.
  More that remains with the switch on, from further calculations of the same kind and over the real shape of campus and mine:
  - behind a plate 22 m long, a truck 14 m long between two walls and the end of a hall, all 2.8 m high, it stayed 5.1 to 5.6 m above the road to the end, because it could not measure the road;
  - at a crest the slope before it is taken to go on for up to 3 m past its edge, so goals behind it are refused for some seconds, and the drone can count as up to 1.4 m too low although it is 1.6 to 3.3 m above the ground (campus, 877 to 892 s of a recorded flight; two calculations begun there flew on, one of them about 2 s later than without the switch);
  - with a wall inside its body volume at the same time it stays above the car, as without the switch (in the calculation 45 and 60 s, to the end): the way back in height needs a free body volume, and the way out from a wall (`SKID_AERIAL_RIM_ESCAPE`) has to end at a height that is allowed.
- town and city, the drone may wait in front of something that it may not fly over. Its goals are kept at most 3.0 m above the measured ground (`SKID_DRONE_GROUND_CAP`; not over unmeasured ground more than 5 m from the last measured one), its planner does not know that and plans up to 6 m above the start; a path over a high object then has no point that can be flown to. Seen in three runs, with the lower limit at 0.8 m as well: 34 s in town, 35 s in town (when the limit no longer held, the drone was led above the van where it then hung), 72 s in city in front of two containers on top of each other, until it was given another region ([more](../CLAUDE.md#4-not-repaired-yet)).
  `SKID_DRONE_NEARBY_GROUND=on` (default `off`) opens the way over things up to 3.3 m high (in town and city, where the lower limit is 1.7 m and the upper one 5.0 m): a goal over them lies at least 1.7 m above them and at most 5.0 m above the road (4.7 m over a van of 2.8 m, 4.4 m over a container of 2.4 m). Over higher ones it allows no goal at all, and the planner still does not know that: in the calculation the drone waited in front of a kiosk 3.6 m high for as long as the planner led over it (53 s to the end). Not repaired.
- town and city, the Go2 does not see a teammate that has just come onto ground it has seen many times. ART plans on a height map averaged over all scans, and nothing else that steers the Go2 sees a teammate there (GBPlanner's scan has teammates cut out, `SKID_MASK_TEAMMATES`). `SKID_ART_LIVE_OBSTACLES` is meant for this; it is on in town and city since 29 December, after all runs named here. In one of nine long runs (city, seed 922) the Go2 walked for 3.3 s through the Husky, which had come toward it and just stopped; HERCULES lets robots pass through each other, and the judging program reports it without judging it.
  By calculation the option would lead the Go2 round a Husky that stands (closed loop of the robot's own nodes: contact in 0 of 15 with it, in 3 of 15 without), but it is no guarantee against one that drives and does not give way (5 of 30, without it 11 of 30), and the Go2 then stood for more than 5 s in 5 of 30. On the ways walked in the nine runs nothing but the Husky closes the way ([more](../CLAUDE.md#4-not-repaired-yet)). These numbers were made with the ANYmal's body box (what lies within 0.60 x 0.35 m of the middle is the robot itself); the Go2 has its own since (0.36 x 0.17 m), and with it they have to be made again. No run with it on the Go2 yet.
- mine, Scout and ANYmal can touch where they pass each other, also with every function of [this table](GUIDE_config.md#functions-of-single-robots) that is for them. In the run of 1000 s of 29 December the ANYmal walked at 0.3 m/s along the Scout, which had just turned and stopped beside its way, 2 to 3 cm from it, and then against it: the two outlines overlapped for 5 s, by 0.12 m at most (964.5 to 969.5 s, calculated from the true poses). Neither fell.
  The ANYmal's LiDAR looks 35 deg to either side, what still moves when it leaves that view is forgotten after 1 s, and ART knows no teammate's place. The Scout does see the ANYmal: replayed with made scans at the true poses (three seeds), its local planner gave no way in 82 to 84 of the 89 scans from 961.5 to 970.3 s, so it stood. At 964.8 to 965.0 s, with the ANYmal 8 to 10 cm inside its outline, it let turns in place pass, and in the run it turned then: of a robot that is closer than the margin already, `SKID_SCOUT_BODY_CHECK_M` asks only that it comes no nearer than it is. None of the judged lines looks at contacts between robots; the true poses are in `gt_lio_diag.jsonl`. Not repaired.
- all scenes, most of all city and campus: right registrations between robots were often refused by the limit of 0.5 on the mean GICP error per inlier, because a few points that are paired with another surface, 1.4 m away in the median, raise it. `SKID_CROSS_CONTRADICTION` (on in `configs/flow.env`) puts another test in the place of this limit: how many points one robot puts where the other one looked through ([rule](GUIDE_config.md#how-a-registration-between-robots-is-judged)). In replays of 21 recordings it refused no right one (the limit refused 206 of 962) and let no wrong one pass (neither did the limit); the team was whole up to 50 s earlier, and nowhere later because of it. **No run with it has been made.** What remains: registrations that are 0.5 to 2 m off pass more often than before; in small rooms a teammate's body in the scans counts against right ones; places that look alike but for something small still pass ([numbers](../CLAUDE.md#4-not-repaired-yet)).
- city, the judging program can say that a robot is off the floor when it only passes below something, such as a billboard 13 m above the road: line 7 leaves out the height of a box.
  Look at the robot's height in `gt_lio_diag.jsonl` before you believe that line. Not repaired yet.
- all scenes, the drone: a new goal that it takes while it flies can send it off its path in a curve, by more than 1 m in 3 of 100 flights planned along the recorded ways of campus and mine, and by 4.8 m at most (calculated; `SKID_DRONE_NEARBY_GROUND` changes nothing in it). Only slow flights do this, those whose times were stretched to keep a limit: below 0.15 m/s on average all of them, above 0.4 m/s none of 3,524.
  The volume along the curve is checked before it is flown, so it costs time and height, not safety. The turn out of the present velocity is stretched together with the rest (`MakeTrajectory` in `cruise_profile.h`; shown on made routes). Not repaired: with the turn at the full limits far fewer such flights can be planned.
- all scenes, the drone: if its map is started anew in the air (a new origin of its odometry), it may not fly again. The places right below its body are then never observed, its body volume does not count as free, and every start is refused: calculated over a plain road, at 15 of 20 positions at rest with the LiDAR of town and city, at 16 of 20 with the two of the Gazebo scenes.
  It has not been seen in a run: in 13 recorded ones of town and city the origin never changed after the start. Not repaired.
- Gazebo scenes: when a run is closed, `gzserver` can end with a segmentation fault some seconds after the stop, in about four of ten runs seen so far; the kernel log names it. In the
  one full-length run checked in detail, the records used for the evaluation were not affected. None was seen while a run was going on. The cause is not known. Not repaired yet.
- The settings in `configs/flow.env` were chosen in single simulated runs of parts of them. The version before 29 December has finished runs of 1000 s:
  two in town, six in city, one each on the campus and in the mine; results of earlier runs are not comparable with it (other IMU model, matcher and quadruped).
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
  Seen live: 350 s in the mine. The mask cut the ANYmal and the drone out of the Scout's scan, and no robot stood with a region. In the runs of 1000 s in town and city
  the route recheck acted twice, both times for the Go2 (city, 851 and 863 s): no way was left, and the region went back at once. No region went back for lack of motion in these runs;
  that one is shown by the replay only.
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
  that. Seen so for all three robots in the six runs of 1000 s in town and city in which the team met; not looked at in the Gazebo scenes.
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
  Auctions and explored areas of runs in between are not comparable with later ones. The fix is in every run since
  `a9171fa` (27 December).
- Until 2026-12-25 a robot whose own map held no frontier stood still when it was given a region: the planner's global
  step ended before it looked for the way to the region, and the region was given back only after a minute or more. Seen
  for 328 s of a campus run with a small mission box and for 58 s in the mine, not in two campus runs with the 150 m
  box. The step no longer needs a frontier (`coop_target_no_frontier.patch`). It is in every run since `a9171fa`; whether
  the case came up in them has not been looked at.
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
- `indoor` and `tunnel`: only the start is checked, and that with an earlier version than the present one; a full run is not yet verified.
- The normal Livox scanner of the simulation (the ANYmal's Avia; a Mid-360 without `raw_beam_status`) gave every range
  0.1 m short until 2026-12-24. Fitted to the campus mesh: ANYmal 0.094 m short, Scout 0.005 m, drone 0.000 m. The
  patch adds the missing minimum range. Numbers of the ANYmal from runs before and after must not be mixed.
- `SKID_ART_LOOK_FIRST` (the ANYmal looks along a path before it walks there; on in every scene) has run in the simulator in the mine only, at 0.3 m/s: an earlier version for 1007 s (55 looks,
  108 s in all, the longest 9.6 s) and the joined version for 1007 s (58 looks, 126 s, the longest 9.6 s) and twice for 100 s (three looks of 0.7 to 1.2 s, five of 1.9 s at most). No path was given up, and the ANYmal did not fall.
  Checked besides: unit tests, recorded scans of three runs (it lets the robot walk in 95 to 99.7 % of the scans in which it did walk; the rest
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
