# Known issues and limits

[← exploration README](../README.md)

Each issue says what you see, the cause as far as it is known, and what you can do. "Calculated" means shown with the
robots' own programs on recorded or made-up input, not in a simulator run. Settings go behind the scene, for example
`./skid run campus SKID_ART_LOOK_FIRST=off`; `./skid options NAME` explains one.

- [What has been run](#what-has-been-run)
- [Starting and ending a run](#starting-and-ending-a-run)
- [Odometry](#odometry)
- [Planning and task allocation](#planning-and-task-allocation)
- [Navigation of the ground robots](#navigation-of-the-ground-robots)
- [Navigation of the drone](#navigation-of-the-drone)
- [Merging, meetings and loops](#merging-meetings-and-loops)
- [HERCULES (town, city)](#hercules-town-city)
- [Methods to compare with](#methods-to-compare-with)
- [Recording and evaluation](#recording-and-evaluation)
- [ROS 2 port](#ros-2-port)

## What has been run

| Scene | State |
|---|---|
| campus, mine | runs of 1000 simulated seconds finished and judged, with all functions of single robots on |
| town, city | one run of 1000 s each with all functions on finished and judged, and 24 runs of up to 640 s in city; some functions [never had to act](#functions-that-never-had-to-act-in-town-and-city) |
| indoor, tunnel | only the start (100 s) is checked; the ANYmal's position can jump there, so do not count or compare runs of them ([more](#indoor-tunnel-the-anymals-position-jumps-during-its-turn-at-the-start)) |
| four robots (`SKID_FLEET=heterogeneous_four`) | one campus run, with other settings than the present ones |

All of them are from before the last changes of this branch: [runs and what they show](RUNS.md).

There are only a few runs of each scene, so but for the meeting in city nothing here says how often a run goes well. Two runs with the same scene
and seed are not identical. Do not conclude from one run that a setting is better.

## Starting and ending a run

### The Gazebo scenes do not start without the ANYmal D

Its model and its walking policy are not part of this repository. `./skid setup campus` fetches them, `./skid doctor`
says whether they are there.

### The ANYmal C does not start reliably

- **You see:** with `SKID_R2_ROBOT=anymal_c` the run ends itself (`bievr_init_not_standstill`, `required ROS process
  died`), or the robot falls. It fell in 3 of 4 full runs of the mine. In the tunnel it crept 4 to 10 mm/s in 3 of 3
  starts instead of standing.
- **Cause:** not known.
- **Do:** use the ANYmal D, which is the default.

### One ANYmal per run

The walking controller (tbai) supports one robot per ROS master.

### `./skid check` reports a setting that you changed yourself

It compares the run with the settings of the scene. Name each changed value:
`./skid check --require SKID_ART_LOOK_FIRST=off`. A fourth robot is not compared.

### `gzserver` or `coop_node` ends with a segmentation fault at the end of a run

- **You see:** the kernel log or the terminal names a crash some seconds after the stop. For `gzserver` this happens in
  about four of ten runs.
- **Cause:** not known. No such crash was seen while a run was going on.
- **Do:** nothing. In the runs that were looked at, the records for the evaluation were complete.

### The battery model is experimental

- `SKID_BATTERY=on` (default off, on in no scene) adds a battery to the Scout. Its values are placeholders, it reads the
  simulator's state, and no full run with it has been judged.
- The way back to the charger does not work: it needs a keypose graph on `sensor_coverage_planner/keypose_graph_edge_marker`,
  and no planner of this repository publishes one. See [skid_energy_model](../ros1/skid_energy_model/README.md).

### The GPU build of KISS-IMU's torch is not verified

The default image has the CPU build. KISS-IMU uses torch only when `SKID_KISSIMU_WARMSTART` is set.

## Odometry

### No robot notices that its odometry has diverged

There is no guard: a diverged odometry is neither detected nor contained. The drone is most at risk, because over empty
space its LiDAR has nothing to hold on to. Keep the robots over the area of interest with the mission box
(`SKID_GB_BOUND_XY`, [configuration guide](GUIDE_config.md)); campus uses 150 m.

### indoor, tunnel: the ANYmal's position jumps during its turn at the start

- **You see:** a jump of up to about 3 m along or across the corridor, between about 22 and 39 s, while the robot turns on the
  spot. In the tunnel most of it usually stays (2.7 m at most), in indoor sometimes (1.4 m). It differs between runs with the
  same seed. In the start turns recorded in the mine it did not happen.
- **Cause:** shown on recordings. A scan that sees one flat surface does not hold the position in one direction at all, and
  nothing in BIEVR-LIO holds it there either. The registration slips, and the map takes the shifted scans in.
- **Do:** do not use these two scenes for runs that you count or compare. Read the ANYmal's error in the result of
  `./skid eval`; its limit of 2 m can hide a jump. FAST-LIO (`SKID_R2_LIO_BACKEND=fastlio`) left 0.02 m or less after the
  turn on three of these recordings (two indoor, one tunnel), but was 0.18 to 0.30 m off during the turn in indoor, and it
  drifted more in the mine (0.37 m and 3.5 deg during the turn, BIEVR-LIO 0.04 m). No long run of these two scenes was made
  with it.
- **Tried, not in the code:** two repairs, offline on recordings with the fault. The limits were fixed before: at most 0.20 m in
  the turn and 0.10 m after it, no step of 0.15 m or more, heading at most 1 deg.
  - Keep the predicted position in every direction in which the scan's information is under a fixed limit: 5 of 7 recordings
    within the limits.
  - Add the IMU's prediction, weighted by its covariance, to the registration: 8 of 10 within the limits, tunnel 5 of 5 and
    indoor 3 of 5 (0.25 and 0.34 m during the turn, once with a step of 0.19 m). After the turn at most 0.02 m was left in all
    ten. Why indoor differs is not known.

### campus, mine: the ANYmal's odometry can tilt while it turns close to something

- **You see:** `EVENT odometry_tilt_over` in `launch.log`. Seen in 2 of 26 runs: up to 30 deg and 2 m off until the end of
  the run, and up to 15 deg and 1.6 m for 40 s.
- **Cause:** partly known. Shortly before, the stored scans have only 40 to 125 points, 2 to 3 m away. BIEVR-LIO does not
  check its attitude against the measured gravity.
- **Do:** do not use a run in which the tilt stays. The event does not report jumps of the position alone.

### town, city: the Go2's map is slightly tilted from its first steps

- **You see:** mostly 0.2 to 0.6 deg of tilt; 0.4 deg is 0.7 m of height over 100 m. In 2 of 24 runs in city it was 1.0 and 2.2 deg. Then
  the level gate (`SKID_CROSS_LEVEL_GATE`, 1 deg) refused all 543 registrations with the Go2, although every one was right by
  the true poses, and the team never became whole (`level_rejected` in `skid_merge/events_robot<n>.jsonl`).
- **Cause:** not known. The map is level while the robot stands; the tilt comes with the first steps (18 to 30 s) and stays.
- **Do:** nothing yet. Do not switch the gate off: it takes both maps for level, and only it stops some
  registrations that are tens of metres off.
- **Calculated, not in the code:** the robot can measure the tilt itself. The mean of its accelerometer over the last 60 s gave
  2.2 and 1.0 deg in these two runs. With the gate comparing the verticals that the two robots measure, at the same limit of
  1 deg, all 543 would have passed, the 1372 accepted registrations of 42 runs as well, and the two wrong ones that it had stopped
  would still be refused.

### The simulated IMU can report rotations that did not happen

- **You see:** with `SKID_IMU_MODEL=velocities` FAST-LIO can tilt for good (once by 14 deg in the mine).
- **Cause:** the physics engine's velocities contain corrections at wheel contact that the body does not follow: up to
  33 deg of false rotation within 1 s for a Scout that turns on rough rock.
- **Do:** keep `SKID_IMU_MODEL=pose_steps`, which all Gazebo scenes use, and do not compare runs with different values.
  Never set `SKID_IMU_FROM_POSE`: it returns zero for every rotation slower than about 0.4 rad/s.

The simulated IMU is also far quieter than a real one: white noise of 0.0002 rad/s and 0.0002 m/s² per sample at 200 Hz,
without a bias.

### Scans of the Scout's LiDAR can be missing

Its OS1 is the only LiDAR that is rendered, and Gazebo does not wait for it. 0 to 0.3 % of the scans were missing in most
runs, 3.6 % in one with other work on the machine; the Scout's position was as good. The cause is not shown.

## Planning and task allocation

### The team meets late or never

- **You see:** in city with `SKID_RSSI_ADAPTIVE=off` the whole team was joined within 600 s in 1 of 12 runs. The Husky goes to
  and fro beside a building and comes late or not at all.
- **Cause:** the simulated radio knows no walls (`SKID_RF_MODEL=distance_only`), so the signal points straight through the
  building. A rule that sends a robot back to a known place nearer to the anchor after 96 s without progress (drone: 80 s)
  can turn it around on a road that leads out.
- **State:** `SKID_RSSI_ADAPTIVE=on`, the default, changes the weights and replaces that rule. With it the team was joined within 600 s in 10 of
  12 runs, after 301 to 547 s ([comparison](RUNS.md#does-skid_rssi_adaptive-bring-the-team-together-city-24-runs)). The other two failed
  because of the [tilt of the Go2's map](#town-city-the-go2s-map-is-slightly-tilted-from-its-first-steps).

### On the way to the anchor a robot may wait or wander

With `SKID_RSSI_ADAPTIVE=on`, the default:

- A robot that is held at one place after at least 12 m of driving gets no global step from the rule, however long it stands.
- While only part of the team has joined, a robot can go from frontier to frontier when a known place nearer to the
  anchor cannot be reached.

Both are calculated in made-up worlds and were not seen in a run. In the Gazebo scenes the setting has had one run of
1000 s in the campus and one in the mine; no criterion failed.
`SKID_RSSI_ADAPTIVE=off` goes back to fixed weights.

### Two robots that are near each other join late

- **You see:** in town Go2 and drone were within 30 m of each other for about 35 s before the first right pair of places was proposed.
- **Cause:** the search tries one place for each new keyframe, and places of the robot's own map and old places of the teammate
  compete with the right ones. Direct registration of the last ways starts only at about 10 m.
- **Calculated, not in the code:** tried from 30 m on, direct registration would have given 141 right registrations in three town runs;
  218 wrong ones would all have been refused. Other scenes, where places look more alike, were not looked at.

### A robot that waits at the anchor hardly explores

Its trips led no farther than 13 m from the anchor in town and city, because the radio guidance turns it back. In one run Husky and drone waited
132 s each and were the first to see 193 and 23 m².

### The first auction comes up to 30 s late

- **You see:** `fusion_wait_timeout` in `coop_cbba_robot<n>.jsonl`. The team is whole, but the auction comes only 30 s later. On the campus this
  happened in one of four runs, and it also happens after a meeting.
- **Cause:** the robots wait for a correction of the poses that comes after the join. When the correction that made the join was the last one,
  only the time limit ends the wait.
- **Do:** nothing; not repaired.

### A robot wins a region and does not set out for it

- **You see:** it stays in the phase `auction_pending` without a target, and its claim keeps the region from the others. Seen three times, for 15,
  62 and 137 s. Once the Scout stood for 39.5 s of that; line 12 does not count it, because no target had been given.
- **Cause:** after a wait of more than about 3 s the robot's win is agreed in the same step in which the auction begins, and the robot
  takes it for the win of the round before.
- **Do:** nothing; the next auction or meeting ends it. Not repaired.

### A robot with a new region first finishes its way out from the anchor

- **You see:** it begins with its region 1 to 25 s after it was given.
- **Cause:** when the wait at the anchor ends, a robot is first sent to the farthest point of its trips, and the planner starts with the region
  only after that.
- **Do:** nothing; not repaired.

### A robot loses its region when a meeting ends

- **You see:** the robot stops on its way and gets a region again up to a minute later, sometimes the same one.
- **Cause:** the end of a meeting takes the region back at once, but the next auction waits until
  `SKID_COOP_AUCTION_MIN_GAP_S` (60 s) have passed since the last one.
- **Do:** nothing; the robot goes on by itself.

### A robot stands without a task

A robot with no place left worth going to asks for a region only after 20 s, and it may not get one. In one long run of
the mine the Scout had no task for 296 s. Whether the auction should have offered one is open.

### The ANYmal walks back to the place where it was stopped

- **You see:** after it gets a new region it goes on for a step, turns, walks back and turns again: 9 to 21 s. The Go2 does the same in
  town and city.
- **Cause:** the planner answers a stop with a path of length zero at the place of the stop, and
  `gbplanner_robot_bridge.py` follows it before the real path.
- **Do:** nothing; not repaired.

### The planned meeting serves only the first gathering

`SKID_MEET=periodic` with `SKID_MEET_MAX_GAP_S` sounds like repeated meetings. `coop_node` switches planned meetings off
after the first one (event `meet_disabled_after_first_release`). Later meetings happen when robots come close to each
other (`SKID_MEET_MATE_PROXIMITY_M`).

### One processor is busy when a robot has no frontier left

From the fourth failed global step on, GBPlanner answers with a path of one pose. Its interface takes that as success and
plans again at once: 63 times in one run of the mine, about 43 s of computing. No robot went wrong because of it.

### The Go2's planner keeps taking memory

- **You see:** 8 GB after 684 s, 14 and 19 GB after 1500 s. The drone's planner grows by about 0.3 GB per 100 s.
- **Cause:** not known.
- **Do:** watch the memory in runs much longer than 1000 s.

## Navigation of the ground robots

### The robot that walks with ART finds no way on open ground

- **You see:** the ANYmal or the Go2 stands, and ART answers `no_solution` for a point close ahead.
- **Cause:** something that moved through its height map, such as the drone or a teammate, stays there as a hill. The LiDAR does not
  see the ground close to the robot (3.8 m for the Go2), so no scan clears it.
- **Do:** town and city keep the drone at least 1.7 m above the ground for this reason (`SKID_DRONE_MIN_AGL`). In the Gazebo
  scenes the limit is 0.8 m, and a ground robot can leave a hill in every scene.

### Two robots touch when they pass or meet

- **You see:** in the mine the outlines of Scout and ANYmal overlapped once for 5 s, by 0.13 m at most, and came within 0.14 m in another
  run. In city the Go2 walked through the Husky, which had stopped in front of it; that run did not have `SKID_ART_LIVE_OBSTACLES` on.
- **Cause:** ART does not know where a teammate is. The ANYmal's LiDAR looks 35 deg to either side, and what still moves when it leaves
  that view is forgotten after 1 s.
- **Do:** keep `SKID_ART_LIVE_OBSTACLES`, `SKID_ART_KEEP_WAY`, `SKID_SCOUT_BODY_CHECK_M` and `SKID_SCOUT_MATE_AHEAD_S`
  on. They make contacts rarer in calculations but do not exclude them, least of all with a teammate that does not give way.
  `./skid eval` reports the smallest gaps and does not judge them.

### Two robots nose to nose hold each other

Calculated for Scout and ANYmal within about 0.2 m of each other in a gallery 3 m wide: each one closes the other's way.
A way back starts after 40 s without motion, and both were free after 11 and 50 s.

### The ANYmal stops often to look along its path

- **You see:** 55 and 58 looks in two runs of 1000 s in the mine, 108 and 126 s in all, 10 s at most at a time.
- **Cause:** `SKID_ART_LOOK_FIRST`. Its LiDAR looks forward only, so it turns before it walks where it has not looked. It
  keeps the direction of ART's first answer to the end of a look, even when later answers agree on a shorter way.
- **Do:** leave `SKID_ART_KEEP_WAY` on with it. Without it the ANYmal stood for 36 to 40 s on the campus (calculated), more than
  the 20 s that the evaluation allows. `SKID_ART_LOOK_FIRST=off` switches the looks off.

### The ANYmal turns beside a fence or a wall without room for its legs

- **You see:** once on the campus, with another method's planner (the ANYmal's way finding is the same for all): beside a wooden fence two
  turns to look along a path moved the fence up to 0.19 m into the box of the walking legs, and 25 s later the robot fell.
- **Cause:** a turn in place does not ask whether the legs have room. The robot cannot step back.
- **Do:** `SKID_ART_TURN_ROOM=on` (default off) refuses such a turn; the robot then stands until it gets another goal. It has not run in a
  simulator yet. In calculated galleries 1.0 and 1.2 m wide it also refused 4 of 21 free ways, in wider ones none.

### What is low and close to the ANYmal stays unseen

Its LiDAR sees nothing nearer than 0.6 m to the body centre, and the ground only from about 1.3 m on. Its legs reach 0.34 m to
the side, and ART and the path follower pass corners closer than that, so a leg can touch a corner.

### `SKID_ART_KEEP_WAY`: closer corners and turning back

- **Corners.** The robot keeps the fastest of ART's answers, and round a corner that is mostly the tightest. Calculated: the Go2 passed the
  end of a wall at 0.12 to 0.17 m, against 0.22 to 0.51 m without the option, and the ANYmal's legs touched a corner in 1 of 10 walks.
- **Turning back.** When a way ends, the first answer is taken however long it is, and any sooner one after it. A
  standing robot may therefore turn to and fro. Any gain of time counts, so the robot changes its line more often.
- **Do:** look at line 10 (contacts) of `./skid eval`. With more contacts than before, use `SKID_ART_KEEP_WAY=off`.

### A place stays closed after a teammate has left it

The live check forgets a place only when it sees the ground there again: up to 20 s for the ANYmal, 10 s for the Go2.

### A Scout that walks with ART has no body box of its own

With `SKID_FLEET=scouts`, robot2 uses the ANYmal's box in the live check. What stands up to 0.14 m ahead of its front counts as the
robot itself. Set `live_own_half_length` and `live_own_half_width` in `skid_hardware/config/art/scout/adapter.yaml`
before you rely on the check.

### `art_planner` crashes or stops answering

Seen rarely. The launch file starts it again, and the adapter ends a process that has not answered for 12 s. The robot stands
in the meantime.

### mine: the Scout's wheels are held although the way is free

Seen for 59 s at one place in one run. The cause is not known, and no function acts on it.

### CUTE can send a robot over an edge that it cannot see behind

- **You see:** once in the mine the Scout drove over the edge of a ditch 0.5 m deep and tilted by up to 66 deg.
- **Cause:** ground that was never seen counted as free within 1.5 m of the robot. Now it does so only until the robot has driven 2 m,
  afterwards only where its body has stood (unit tests; one run of 1000 s each in campus and mine went
  well with it, but the Scout never came within 20 m of the ditch, so its effect there is not shown).
- **Not covered:** the first 2 m, and an odometry that starts anew; the height map of `gbplanner_elevation_map.py`, which still fills a circle
  round the robot and is the only map of a robot with GBPlanner 3 alone; the local planner, which takes unseen ground as free
  (`SKID_TERRAIN_NO_DATA_OBSTACLE`, default false); the path follower, which goes on commanding a tilted robot.

### mine: the ANYmal can be sent with its front feet over the edge of a ditch

- **You see:** not seen in a run. Calculated with the real height mapping, adapter and ART on scans made from the scene's mesh, at
  a ditch 0.5 m deep: for a goal just over the edge, 104 of 225 paths had a foot over the ditch (12 of 45 from 0.8 m before the
  edge, 52 of 120 from 1.2 m, 40 of 60 from 2.9 m). In two of them the middle of the body was over it. A goal beyond the ditch
  was refused every time.
- **Cause:** the height map closes gaps up to 0.8 m wide with the mean of the cells around them (`condition_map` in
  `art_nav_core.py`). For a robot that looks along the ground a ditch is such a gap.
- **Tried, not in the code:** leave a gap empty when the measured cells within 0.6 m of it do not lie on one walkable plane. From
  0.8 and 1.2 m no path had a foot over the ditch any more; from 2.9 m it was still 40 of 60, because the ground beyond the gap
  is 0.8 to 1.0 m away from its near side, so beside the edge the rule sees level ground only. Not written: comparing the ground
  at both ends of the gap.

### CUTE's height map loses scans with a slow odometry

It waits for the pose of each scan with a queue of one. In a test at 10 Hz it used 55 of 60 scans with poses 0.02 s late, 28 of 60
with poses 0.25 s late, and none with poses more than 0.5 s late. Check its rate before you use a slower odometry.

## Navigation of the drone

### The drone stays beside a wall

- **You see:** it hovers and refuses every goal. In one run of town it did so from 460 s to the end.
- **Cause:** a blocked voxel lies inside its body volume. It flies out by itself only when no part of the voxel is deeper than 0.15 m
  (`SKID_AERIAL_RIM_ESCAPE_MAX_DEPTH`). It gets there because it may leave its path by 0.25 m, and the planning keeps no extra room for that.
- **Do:** with `SKID_AERIAL_ESCAPE_BY_TIME` (on in every scene) it reports itself as stuck after 10 s and bids for no region.
  The 0.15 m are a safety limit; do not raise them just to free it.

### The drone waits in front of something high

- **You see:** it hovers while one path after another comes (`no_flyable_point` in `robot3_gbplanner_waypoints.jsonl`), for
  34 to 72 s in three runs of town and city.
- **Cause:** the planner does not know the height limit of the flight layer and plans over things that it may not fly over. In
  town and city that is everything higher than 3.3 m.
- **Do:** nothing; it leaves when it gets another region.

### The drone hangs above a car, a container or a roof

- **You see:** all goals are refused (`goal_rejected` in `robot3_aerial_events.jsonl`) because the drone is too low above what it takes for the ground.
- **Cause:** without `SKID_DRONE_NEARBY_GROUND` its heights count from the roof below it.
- **Do:** keep `SKID_DRONE_NEARBY_GROUND=on` (on in every scene). It takes the drone over things up to 3.3 m high in
  calculations. In one city run the drone crossed ten cars and other things up to 2.4 m high and came down behind each; over a
  container or a roof it has not been seen in a simulator. It does not help while a wall touches the
  drone's body volume, or when its map was started anew above the object.

### The drone flies higher than its limit of 5 m

- **You see:** on the campus it was more than 5.0 m above the ground for 15 to 94 s of a run, 7.1 m at most.
- **Cause:** behind a rock, a crest or a wide roof it knows no ground, because its LiDAR measures the ground straight below only
  from less than about 3.7 m (3.3 m in HERCULES). Without a ground no upper limit holds.
- **Do:** check the heights yourself when they matter; no line of `./skid eval` looks at them.

### Flights over rough ground are stopped or refused although the height is fine

Beside edges the remembered ground can be wrong by metres. In two runs on the campus 14 of 19 refused heights were in fact allowed.
Most cost a few seconds, one cost 30 s. More about the rule: [skid_aerial_navigation](../ros1/aerial/skid_aerial_navigation/README.md).

### A new goal in flight can bend the drone's path

Calculated: more than 1 m off the straight path in 3 of 100 flights, 4.8 m at most, and only in slow flights. The curve is
checked for free space before it is flown, so it costs time, not safety.

### The drone stands for some seconds at the end of a path

When the last point of a path was lowered by more than 2.4 m, the planner does not see that the drone has arrived. The path is taken back
after 4 s and planned anew; it stands for about 6 s.

### The drone waits for a path because a planner that was computing is stopped

- **You see:** it stands for 8 to 9 s at the end of a path or with a new region. Two such stands made one run in city fail line 12
  (21 s, limit 20 s).
- **Cause:** 4 s after the end of a path, or at once for a new region, `gbplanner_aerial_bridge.py` restarts the planner. The planner
  answers the stop only when it is done, and the path that it has just found is thrown away.
- **Do:** nothing; not repaired.

### The drone may not fly again when its map is started anew in the air

The space right below its body is then never observed, and every start is refused. Calculated at 15 of 20 places; not seen in a run.

## Merging, meetings and loops

### Right registrations between robots are refused, or wrong ones accepted

- **Refused:** the check `SKID_CROSS_CONTRADICTION` counts points that one robot puts where the other one looked through. A
  teammate's body in the scans counts against a right registration, most of all in small rooms: 787 of 1009 right ones
  were accepted in indoor recordings, 859 with the plain error limit (`SKID_CROSS_CONTRADICTION=off`).
- **Accepted:** places that look alike but for something small still pass, and registrations that are 0.5 to 2 m off pass more often than
  with the plain limit.
- **Do:** keep `SKID_CROSS_LEVEL_GATE=on`. In the mine only this gate stopped two registrations that were 35 and 41 m off. The verdicts
  are in `skid_merge/events_robot<n>.jsonl` (`guided_registration`).

### The first join can be wrong

Before two robots are joined, two wrong registrations that agree with each other pass the consistency check (PCM) and give a wrong
first frame. After the join a second check stops them (`cross_dropped` in `skid_merge/fusion_robot<n>.jsonl`).
`SKID_JOIN_CLOSE=on` (on in every scene) lowers the risk: a pair joins only while its radio level says that it is within about 30 m.
The simulated radio has no shadowing or fading; with them the level says less about the distance.

### The time of the first join differs between runs

KISS-Matcher's first guess is not the same in every call on the same input. For two recorded pairs it was right in 16 and in 105 of 300 calls.

### A meeting does not register the two robots

- **Cause:** a meeting asks for one registration only: when the pair is within 5 m (`SKID_MEET_MATE_REGISTER_M`), when it parts
  again, or after a maximum wait. A pair that never came close asks while parting, and beyond about 20 m a registration
  rarely succeeds.
- **You see:** no other try, even when the two come close later. A new meeting needs them to have been 35 m apart first.
- `SKID_MEET_APPROACH=on` (default off) is meant to bring the two together. It has not worked in a simulation yet.

### Scans asked for at a meeting get lost

The queues between the keyframe node and the merge node hold 20 to 50 messages. When a meeting asks for many scans at once, some answers are
dropped, the meeting stays open for 15 s more, and registrations that need them fail. In 14 runs looked at, 13 answers were lost in three of
them, none in town or city.

### Old scans cannot be registered

A robot keeps its last 512 keyframes (`SKID_COMMERGE_CACHE_KEYFRAMES`, `SKID_COMMERGE_CACHE_MIB` in `configs/skidpp.env`).
Four pairs were lost this way in two runs of 1000 s in the mine.

### What is sent while a link is down is lost after 30 s

- **You see:** a robot explores ground that a teammate has mapped. By the end of runs of 1500 s, 8 % (mine) to 40 % (campus) of
  the announced map cells were lost.
- **Cause:** the link holds a message for 30 s, then drops it. Keyframes, map cells and ground announcements are sent once.
- **Do:** `SKID_COOP_ASK_MISSING=on` asks again for map cells and ground (not for keyframes) when the link is up. It is off
  by default because one piece can keep the planner busy for more than 50 ms with maps much larger than those of the scenes.

### Four robots or more: frames between groups

- A group that is not tied to robot1 has no frames until it receives an estimate that involves robot1.
- An estimate is sent once, when it is made. Groups that joined out of range of each other learn each other's estimates only
  when a new registration renews them.
- In mapping mode (`mapFusion`, ROS 1 and ROS 2) a robot that is not tied to the first one publishes no `trans_map`.

### A robot's own loops do not repair every slip of the odometry

- **You see:** the path stays wrong although the robot sees the old place again.
- **Cause:** a loop is taken only when it fits the known path to 2 m, a guard against places that look alike. Once a slip has moved
  the path further than that, right loops are refused too. After a sudden large turn (about 14 deg) loops are taken, but the path
  graph trusts the odometry too much to bend.
- **Do:** `SKID_INTRA_ODOM_CONSISTENCY=off` removes the guard, and with it the protection against false loops.

## HERCULES (town, city)

### Functions that never had to act in town and city

One run of 1000 s in each scene had all functions on. `SKID_LOCAL_NAV_FOLLOW_PATH` and `SKID_MEET_DIRECT_RETRY_S` never acted in them. The Husky came
no nearer than 1.0 m to an object and 4.7 m to the Go2, so `SKID_ART_LIVE_OBSTACLES`, `SKID_SCOUT_BODY_CHECK_M`,
`SKID_SCOUT_BODY_ROOM_M` and `SKID_SCOUT_MATE_AHEAD_S` had hardly an occasion either.

### The ground robots pass through each other

They do not collide with each other in this simulator, so a contact stops nobody. Read the line "robots" of `./skid eval`.

### The simulator does not wait for the robots' programs

- **You see:** `THIS MACHINE WAS TOO SLOW` at the end of a run.
- **Do:** do not use that run. Repeat it at a lower speed: `./skid run town HERCULES_MAX_RTF=0.1`.

### One simulator per machine

Its ports are fixed (41451 to 41453 and 12400). When one is running, a second start is refused.

### The drone runs past the end of its path

It follows a sideways command 0.7 to 0.8 s late. `SKID_AERIAL_EARLY_BRAKING` (on in town and city) keeps it to about 0.15 m past the end. It
also acts on the height, where there is no such lag, and lets the drone leave its path there by up to 0.24 m.

### The Husky does not avoid low steps

It climbs steps of 0.07 m, but its obstacle threshold (`obstacleHeightThre`) is 0.15 m. Both maps are flat. Lower the
threshold before you use a map with kerbs.

See also: [the Go2's tilted map](#town-city-the-go2s-map-is-slightly-tilted-from-its-first-steps),
[the memory of its planner](#the-go2s-planner-keeps-taking-memory) and [late meetings](#the-team-meets-late-or-never).

## Methods to compare with

### MUI-TARE with TARE's own end rule: the Scout stops after 5 s

- **You see:** with `SKID_TARE_END=upstream`, `exploration completed at t = 13.0 s` for robot1 in `launch.log`, and the Scout stays
  within a metre of its start for the rest of the run. On the campus this came in 8 of 11 starts (MUI-TARE 2 of 3, TARE alone 6
  of 8), each time in the first cycle 5 s after the planner's first odometry.
- **Cause:** partly known. TARE may end its exploration from 5 s after its start on, and never takes it back. In that cycle the
  planner reports nothing left to cover, though it did a second before. Why is not known.
- **Do:** nothing with the default. MUI-TARE's profiles set `SKID_TARE_END=guard`, the rule of M-TARE by the same authors as TARE:
  not before 300 s, and taken back. With it, one start of 400 s had no early end. Do not set `upstream` for a comparison.

## Recording and evaluation

### city: line 7 says that a robot is off the floor

- **Cause:** `./skid eval` compares positions seen from above and ignores the height of a box, so a robot that passes below a
  billboard 13 m above the road counts as off the floor.
- **Do:** look at the robot's height in `gt_lio_diag.jsonl` before you believe that line.

### What `./skid eval` does not judge

Contacts between robots are reported only, and the height of the drone is not looked at. Line 8 (delay) is not measured in Gazebo, and a
person has to read line 13. See the [evaluation README](../evaluation/README.md).

### mine: the recording for the viewer shows no mine

- **Cause:** `run_scene.sh` does not pass the folder of the mesh on, so the viewer looks for it in `/opt/gazebo_maps`.
- **Do (not tested):** start the run in the container, in `./skid shell`:
  `SKIDPP_GAZEBO_MAPS=/opt/skid_assets/gazebo_maps ./skid run mine`.

### `coop_status_robot<n>.jsonl` has lines that are not valid JSON

Lines with the event `coop_target_eval` can hold `nan`. Replace it with `null` before you parse the line; a reader that skips bad lines loses them.

## ROS 2 port

Exploration runs on ROS 1 only. No scene has been run with ROS 2, in no simulator.

- **Not ported:** the terrain and elevation-map nodes, the planner's launch files and robot bridge, the run scripts, the simulators,
  the ground-truth odometry, flight control and the battery model.
- **Planner:** compiled, and its unit tests pass. `SKID_RSSI_ADAPTIVE` is missing, and `SKID_ROUTE_RECHECK=on` has no effect unless
  you set the planner's parameter `PlanningParams/route_recheck` by hand.
- **Odometry:** FAST-LIO, BIEVR-LIO and KISS-IMU run on recorded input. FAST-LIO and BIEVR-LIO miss one or more of the limits set for agreement with ROS 1.

State of each package: [ros2/README.md](../ros2/README.md). The mapping part of SKiD-SLAM for ROS 2 is separate and does not have these limits.
