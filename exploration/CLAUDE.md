# SKiD-SLAM++ exploration: hand-over notes

> **Not the version for counted runs yet** (state: 29 December 2026). This branch, `skid-pp-refactoring`, is a restructuring of `skid-slam-pp` at 8ca989e. On it, campus, mine and tunnel were started twice and indoor three times, for 100 s each; with the code that ROS 1 and ROS 2 share in `common/`, once each in campus, mine and tunnel. What was changed since then concerns the mapping mode, the texts and one test; recorded registrations of exploration give the same result before and after. Town and city were not started, there is no longer run, and no image was built from it. Until then use `skid-slam-pp` for results.

For whoever goes on with this part, people and Claude alike. State: 29 December 2026. The map of the whole repository, its conventions and its rules are in [../CLAUDE.md](../CLAUDE.md);
this file says what was run, what is not repaired yet, and how a run is judged. It repeats no guide; it links them.

## 1. Where things are

| You want | Look at |
|---|---|
| run a scene | [docs/GUIDE_run_all.md](docs/GUIDE_run_all.md); town and city on a server: [step by step](docs/GUIDE_run_all.md#on-a-shared-server-from-the-clone-to-a-run) |
| a setting | [docs/GUIDE_config.md](docs/GUIDE_config.md). Common to all scenes: `configs/flow.env`; a scene: `configs/<scene>.env`; town and city also `envs/hercules/ros1/config/` |
| a file of a run | [docs/GUIDE_outputs.md](docs/GUIDE_outputs.md) |
| known limits | [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md) |
| region agreement, auctions | `../core/src/coop/`, node: `ros1/skid_coop/src/coop_node.cpp` |
| map fusion, registration between robots | `../core/src/merge/`, `../ros1/src/` |
| a robot's own loops | `../core/src/intra/`, `../ros1/src/skidIntraNode.cpp` |
| the drone's flight layer | `ros1/aerial/`; its lag in HERCULES: `envs/hercules/ros1/scripts/drone_command.py` |
| GBPlanner, local planner, Livox plugin | not in the repository: pinned sources plus `patches/` |

| Scene | Simulator | robot1 | robot2 | robot3 |
|---|---|---|---|---|
| mine, campus, indoor, tunnel | Gazebo | Scout, FAST-LIO | ANYmal D, BIEVR-LIO | drone, KISS-IMU |
| town, city | HERCULES | Husky, FAST-LIO | Go2, BIEVR-LIO | drone, KISS-IMU |

**Patches.** `scripts/setup.sh` puts them on in a fixed order; the 19 of `patches/after_cute/` go on top of each other. The last three are `local_nav_follow_path`, `route_no_way`, `pci_cam_pitch_init`. Two patches that
touch the same lines conflict without git saying so in a merge: after every change run `scripts/test/test_gbplanner_patches.sh` with a real checkout of the planner.

## 2. Run and check

```bash
bash docker/run.sh campus stop:=100        # any scene: campus mine indoor tunnel town city. First a short start ...
bash docker/run.sh campus                  # ... then the whole run, 1000 s simulated: 1.5 to 2 hours
bash exploration/scripts/check_start.sh    # Gazebo scenes, in the container, in the first minute: do the running nodes have the decided settings?
```

`check_start.sh` has no list for town and city. It does not ask the running nodes for `SKID_ART_LOOK_FIRST`, `SKID_SCOUT_*`, `SKID_GB_EDGE_ENDS_ON_MAP` and `SKID_LOCAL_NAV_FOLLOW_PATH`; for these it only sees that they are set.

## 3. What was run, and what that shows

One run each, so nothing here says how often it goes well. "Version" is the commit the run was made with. Only the last four are of the last version of `skid-slam-pp`: two short starts, and one run of 1000 s each in town and city.

| Scene, length | Version | Result |
|---|---|---|
| mine, 1500 s | `a9171fa` | every judged line met (section 5). The Scout had no task for 296 s |
| campus, 1500 s | `a9171fa` | every judged line met. The ANYmal went to and fro between two points for about 50 s |
| town, 1500 s | `a9171fa` | **missed**: the drone stood beside a building from about 460 s to the end. All other lines met |
| city, 1500 s | `a9171fa` | every judged line met, but the first auction came only at 964 s |
| campus, 1000 s, with `SKID_COOP_ASK_MISSING=on` | `5f53154` | every judged line met; 225,513 lost map cells came back, all of them |
| town, 1000 s planned, with the drone switches and `SKID_COOP_ASK_MISSING` on | `5f53154` | stopped by the team at 684 s, not judged. Until then the drone was never stuck; 1.31 stops for tracking error a minute (3.5 to 5.0 in earlier town runs); first auction at 372 s |
| campus, 100 s | `fab4e1f` | start check passed (147 points), no dead program, no fall, all three robots moved |
| mine, 100 s | `fab4e1f` | start check passed (155 points), no dead program, no fall, all three robots moved. The ANYmal looked along its path three times (0.7 to 1.2 s each) and walked on each time; the Scout drove 43 m with its body check on |
| town, 1000 s | `fab4e1f` with the change of `b526418` | every judged line met. First auction at 413 s. The drone was never stuck, but no wall blocked its start; 0.57 stops for tracking error a minute |
| city, 1000 s | `fab4e1f` with the change of `b526418` | **missed**: the Go2 stood for 30 s with a region (line 12, limit 20 s). Line 7 says no as well, by a fault of the judging program: the Go2 was on the ground (both in section 4). All other lines met. First auction only at 826 s |

**This branch (the restructured tree)**, 100 s each, 29 December 2026. In every start the start check passed, no program ended before the stop, `coop_node` lived to the stop on all three robots and no robot fell:

| Scene | Commit | Largest error of the ANYmal's odometry | What the judging program says |
|---|---|---|---|
| campus | `2adf684b` | 0.04 m | no line failed |
| mine | `2adf684b` | 0.03 m | no line failed |
| indoor | `2adf684b` | 2.18 m | **line 11 failed** (limit 2 m) |
| indoor | `a6b9e1f9` | 1.43 m | no line failed |
| indoor, again | `2adf684b` | jumped too, but came back: 0.01 m at the end | no line failed |
| tunnel | `2adf684b` | 2.43 m | **line 11 failed** |
| campus | `7e39663b` | 0.05 m | no line failed |
| mine | `7e39663b` | 0.03 m | no line failed |
| tunnel | `7e39663b` | 0.65 m during the turn, 0.13 m at the end | no line failed |

The jump in indoor and tunnel is not from the restructuring: see [KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md). A run of 100 s does not show most of the other lines.

The rest of this section is about `skid-slam-pp`.

**The last version of `skid-slam-pp` has run once for 1000 s in town and once in city; in campus and mine it has been started for 100 s each, never longer, and in indoor and tunnel not at all.** In the 100 s of campus and mine no team had joined and no auction had come; no path was blocked and no gallery was narrow, so the new options had nothing hard to decide. The version joins `5f53154` with the ground robots' look at their live scan (`1f0b9a7`). All packages are compiled, the unit tests of the changed parts pass, the settings of all scenes
resolve. Compared with the runs above:
- mine (also indoor, tunnel): the ANYmal turns and looks before it walks, the Scout checks its body and walking teammates, both ground planners judge edges differently. The mine run above does not speak for this;
- campus: points nearer than 0.3 m are dropped from the ANYmal's LiDAR, nothing else;
- town, city: the drone switches are on by default; nothing of the joined part is switched on.

So the next runs worth making: mine and campus for 1000 s; town and city again with other seeds.

## 4. Not repaired yet

"Shown" means seen in records or code; "guess" means it fits and is not proved.

### The drone stops beside a wall and does not leave (town, city)
- **Symptom:** at rest with a wall inside its body volume it refuses every goal. In a town run it hovered from 460 s to the end at 1507 s, 0.08 m from a building, and its bids went on winning regions.
- **Cause, shown:** it may leave by itself only when no part of the wall lies deeper than 0.15 m in its body volume. Of 19 such places computed from recordings (radius 0.70 m) 5 are deeper. It gets there because it may be 0.25 m off its path
  before it is stopped, and the planning keeps no extra room for that.
- **Place:** `ros1/aerial/skid_aerial_navigation/src/aerial_navigation_node.cpp` (`rim_escape_maximum_depth`, `PlanRimEscape`, `stuckTick`); the word to the auction: `coop_node.cpp` (`stuck_word`).
- **Tried:** `SKID_AERIAL_ESCAPE_BY_TIME` (on in town and city) asks for the way out once per second and after 10 s of refusals lets the drone say that it is stuck and stop bidding. It does NOT free a drone that is deeper than 0.15 m. In the three long runs with
  it (town 684 and 1000 s, city 1000 s) no start was blocked, so it is not shown in flight.
- **Next:** a run in which the drone does get blocked; then extra room in the planning, or goals farther from walls. The 0.15 m is a safety limit, not a number to raise until it passes.

### The simulated drone runs past the end of its path (town, city)
- **Symptom:** 0.25 to 0.39 m past the goal, and 4.1 to 11.5 stops a minute for being too far off its path (five runs).
- **Cause, shown by fits to recordings:** it follows a command 0.7 to 0.8 s late. The drone of the Gazebo scenes hardly does.
- **Place:** `envs/hercules/ros1/scripts/drone_command.py`, class `EarlyBraking`.
- **Tried:** `SKID_AERIAL_EARLY_BRAKING` (on in town and city; it does harm to a drone that follows at once, so Gazebo refuses it). Town, until 684 s: 1.31 such stops a minute (limit set beforehand 1.75), lag 0.80 s measured, no contact, smallest gap to a wall
  0.26 m. Whether it stops at the goal was not shown there: 6 path ends, 10 were needed. Town, 1000 s: 0.57 stops a minute; again too few path ends (3) and usable brakings (6).
  City, 1000 s: every limit met. 0.65 stops a minute, lag 0.75 s (26 brakings), 0.12 m past the goal in the median and 0.15 m at most (21 path ends, limit 0.16 m for the median).
- **Next:** a second run that has 10 path ends, with another seed. So far one run shows it.

### The team meets late (city)
- **Symptom:** in two of four runs the Husky reached the others late, at 957 and at 822 s (first auction at 964 and 826 s); in the other two the first auction came at 347 and 361 s.
- **Cause, shown for the run with 957 s:** at a fork at 155 s it took a dead end beside a building. The simulated radio knows no walls and kept pointing through the building (58 m straight, 108 m by the way round). When a robot comes no closer to the anchor for a while, a
  rule sends it to a known place that is closer in a straight line; twice (417 and 652 s) that was the same place in the dead end. It left after an ordinary global step at 735 s.
- **The run with 822 s (seed 921):** the same picture. From about 140 to 600 s the Husky went to and fro on the road beside the building, 67 to 71 m straight from the anchor at each of the three times the rule acted (238, 369 and 506 s); the last two times it was sent to the same place.
- **Place:** `Rrg::rssiPrepare` in `patches/after_cute/gbplanner_ros.patch`.
- **Next:** judge such a place by the way to it and on from it, not by the straight line. It changes every scene, so it needs runs in all of them.

### The Go2 finds no way on open road (city)
- **Symptom:** after the first auction (city, 1000 s, seed 921) it stood beside the anchor for 30 s with a region, between 831 and 870 s. From 835 to 848 s ART answered `no_solution` for a point 1.5 m ahead, and after 12 s the region's path was given up; the next paths were 0.3 to 0.9 m long,
  and it hardly moved until the way back began at 867 s. The same answer came in a row at 684 to 697 s, before the auction, where standing is not judged.
- **Cause: not shown.** The map of the scene has nothing but road within 4.7 m of the place, and the nearest teammate, the drone, was 4.85 m away. What ART's height map held there is not recorded.
- **Place:** `ros1/skid_exploration/scripts/art/art_nav_adapter.py`; the record is `robot2_art_nav.jsonl`.
- **Next:** record the height map when ART finds no way, then look at what closes it.

### Line 7 counts what hangs above a robot (city, judging program)
- **Symptom:** "Go2 off the floor 1.97 m" at 117 s of the same run. By the ground truth its body was at 0.31 m, tilted by less than 5 deg all the run, without a contact.
- **Cause, shown:** it walked below a billboard (`billboard_225_01`) whose lower edge is 13.09 m above the road. `off_floor` compares places seen from above only and leaves out the height of a box.
- **Place:** `evaluation/hercules/simulator.py`, `off_floor`. Not changed: the line was fixed before the run.
- **Next:** leave out boxes that begin above the robot, with a test for it, and judge the earlier city runs again.

### The Go2's map is tilted from its first steps (town, city)
- **Symptom:** 0.1 to 0.2 deg in town, 0.25 to 0.4 deg in city; 0.4 deg is 0.7 m of height per 100 m. In two city runs its height was 0.7 to 0.8 m off after 1500 s.
- **Cause: not shown.** The map is level to 0.03 deg while it stands. Within 0.2 s of the first movement the odometry puts the attitude back to the one at rest, although the body already leans by 0.3 to 0.5 deg, and a part of that stays.
- **Next:** a short start with `SKID_R2_SENSOR_BAG_S` (records what the odometry is given), then replay it through BIEVR-LIO alone.

### The Go2's planner keeps taking memory (town, city)
- **Symptom:** 8 GB after 684 s, 14 and 19 GB after 1500 s, still growing by 0.7 to 1.0 GB per 100 s. The drone's planner grows by about 0.3 GB per 100 s, the Husky's hardly.
- **Cause:** not looked into. **Next:** find what grows (graph, map or recorder) before runs much longer than 1500 s, and watch the memory of the machine until then.

### Map parts lost while a radio link is down (all scenes)
- **Symptom:** a robot takes ground for new that a teammate has mapped. Lost for good by the end of a 1500 s run, of all announced map cells: mine 8 %, town 30 %, city 33 %, campus 40 %.
- **Cause, shown:** the relay keeps a message for 30 s while the link is down (`max_queue_delay_s`, `../core/include/skid_slam/link/link_model.hpp`), then drops it; map and terrain announcements are not sent again.
- **Tried:** `SKID_COOP_ASK_MISSING=on` (default off; `common/skid_coop/python/skid_coop/coop_parts.py`): announcements carry numbers, and the receiver asks for missing ones in pieces of at most 4096 cells. Campus, 1000 s:
  all 225,513 lost cells came back. Town, until 684 s: 146,104 of 173,685; the rest could not have come yet, the link had not come up again for long enough.
- **Why it is off:** one limit set beforehand is missed. A piece must take at most 50 ms in the planner; it took 60 ms (campus) and 63 ms (city) in stress tests with copied, larger maps on a slow core. On the maps as recorded: 6 ms at most.
- **Cause of the 60 ms, shown:** the planner's table of a teammate's cells (`cells_` in GBPlanner's `coop_team.h`) grows from 1.4 to 2.9 million places at that moment, and every entry is moved. The largest table of a real run had about 355,000 cells.
- **Next:** reserve the table at the start (idea, not written; about 24 MB per teammate for 1.5 million cells by calculation), then the same stress test.

### Own loops are refused after a large slip of the odometry (all scenes)
- **Symptom:** the path stays wrong although the robot sees the old place again. In a recording of the mine with an artificial slip of 2.5 deg, 54 right loops of the drone were refused; its teammates had it 1.1 to 1.5 m off.
- **Cause, shown:** a loop is taken only if it agrees with the present path to 2 m (`max_trans_diff_m`, `../core/include/skid_slam/intra/odom_consistency.hpp`), and after the slip the path itself is further off. The guard is there because look-alike places were accepted without it.
- **Tried:** looser weights, for a slip of 14 deg: the earlier, right part of the path bent by up to 3 m.
- **Next, idea:** accept loops beyond 2 m when several independent ones agree. On recordings first, for false loops too.

### The Scout stands (mine)
- Its wheels were held for 59 s at one place although the way was free (replay of one recording). Cause not known; the route recheck does not act on it. See whether it still happens with the body check of the present version.
- In the 1500 s run it had no task for 296 s: for 263 s of these no place was left worth going to and no region was offered to it. Open: whether the auction should have offered one.

### gzserver crashes while a run is being closed (Gazebo)
- **Symptom:** segmentation fault 0.8 to 8 s after the stop, in 31 of 72 runs on one machine and 9 of 19 on another. None was seen before the stop.
- **Cause, guess:** a part of the simulator is called after it was unloaded. gzserver writes no record that the evaluation reads (read in the code).
- **Next:** a stack trace of one crash; then stop the plugins before the server.

### ANYmal C (only when asked for)
- It fell in 3 of 4 full runs of the mine and crept 4 to 10 mm/s in the tunnel instead of standing. Cause not known. The ANYmal D is the default for this reason; nothing is planned for the C.

### Options of the present version that have hardly driven yet (mine, indoor, tunnel)
- `SKID_ART_LOOK_FIRST`, `SKID_SCOUT_BODY_CHECK_M`, `SKID_SCOUT_BODY_ROOM_M`, `SKID_SCOUT_MATE_AHEAD_S`, `SKID_GB_EDGE_ENDS_ON_MAP`, `SKID_LOCAL_NAV_FOLLOW_PATH`. Unit tests, recorded scans, closed loops with made scans, and one start of 100 s in the mine, in which all of them had reached their nodes; what is known to
  remain is in [KNOWN_ISSUES](docs/KNOWN_ISSUES.md). The Scout's body check (`body_check.h` in `patches/aede.patch`) has no unit test in the repository.

### Map fusion, mapping mode only: two faults, repaired on 29 December 2026
Both were in `../core/src/map_fusion.cpp`, in every version before. Exploration was not affected: it stores its registrations the right way round, and its merge node does not pass these constraints on.
- **Direction.** A match that the fusion finds by its own search is stored as (teammate, own), while the consistency check (PCM) read it as (own, teammate) and threw out right matches. `ownAndOther()` now gives this robot's keyframe first for both kinds.
- **Constraints from refused matches.** A pair of matches went into the robot's own path graph without asking whether PCM accepted them. Now only matches that PCM holds at that moment are used, and no pair of keyframes is sent twice. A constraint stays in the path graph when PCM drops its match later.
- Tests: `../core/test/test_pcm_direction.cpp` (8), and the recorded reference `../core/test/data/default_pair_golden.txt`, which changed with the repair.

## 5. How a run was judged

**Corrected on 28 December 2026: an earlier version of this section, of the same day, named one set of lines for all scenes and was wrong for town and city.**

A run passes when every line is yes. The lines were fixed before the runs. Where the two simulators differ, the table says how; "same" means the words of the line, nothing more.

| | Line | Mine, campus (Gazebo) | Town, city (HERCULES) |
|---|---|---|---|
| 1 | Every pair of robots exchanged messages | same | same |
| 2 | Every robot reached the anchor, or the team was whole before | same | same |
| 3 | No registration between robots that is wrong by 2 m or more | among the accepted ones | in any robot's graph. Refused ones are only reported |
| 4 | At the first auction all three hold the same team, and every teammate's place in every robot's frame is wrong by less than 2 m | the first frame a robot held decides; the frame at the first auction is printed beside it | the frame at the first auction |
| 5 | One first auction of the whole team, with all three, less than 40 s after the last robot held the team. None by 1000 s is a no | same | same |
| 6 | No robot leaves the anchor for a region before the whole team is joined | same | same |
| 7 | No fall, no dead program | a fall is a tilt of 45 deg | and no lost simulator sample, and the ground truth read only by the allowed readers. City: no robot farther than 1 m off the floor |
| 8 | The stack is never 0.5 s (simulated) or more behind the simulator | not measured; the real-time factor is reported | judged. A delay caused from outside makes the run neither pass nor fail |
| 9 | From the first auction to the end every teammate's place in every robot's frame is wrong by less than 2 m | looked at twice only, the first and the last frame held | looked at every 10 s |
| 10 | No contact with a wall, rock, building, car or object. One contact fails the run | a surface point more than 2 cm inside the body's outline (truth at 2 Hz, interpolated). From 2 cm inside to 3 cm outside is not decidable: named, not judged. Feet, wheels and LiDAR mast are not measured | a gap of the body box of 5 mm or less at any of the 200 truth samples per second |
| 11 | Every robot's corrected position, as published at that time, is wrong by less than 2 m at all times | same | same |
| 12 | Standing: less than 20 s in all per robot, from the first auction to the end (definition below) | same | same |
| 13 | No robot stands for good before the end while it still has targets, and none is sent home by its planner (`HOMING ENGAGED` in the log): sent home is always a no, the rest is read by hand | same | same |
| 14 | The border | campus: every robot stays inside the fence | city: the drone never crosses it. The other two are not judged |

- **Standing** (line 12) is every second that lies in some 10 s in which the robot was never more than 0.25 m from its place at their start, while it holds a region, or while its start or target is refused by the drone's flight layer. The written waits do not count. A real turn is not standing:
  10 s with at least 90 deg net in one direction do not count, until the robot has turned more than 360 deg in sum at that place. A pass that comes only from this exemption is named.
- Contact between robots is reported, not judged, in all scenes.
- **Faults of a program:** before the recorded stop (`exit_reason.txt`) the run fails; while closing, after it, the fault is named and does not fail the run, when the records reach the stop and are not cut.
- **Seeds used so far:** mine 103 to 108, 117, 201, 202, 301; campus 1, 103, 218, 601, 602, 998; town 909, 910, 911 (short starts, then the run of 1000 s), 990, 991, 993, 994; city 920, 921, 930, 992. Some were short starts only, and the list may lack older ones. Use others for a run that shall count, or name the earlier use.
- **One command judges a run:** `python3 exploration/evaluation/judge_run.py <run folder>` prints the 14 lines with yes, no, not shown, by hand or not measured, and beside them the lost map parts and the drone's report ([how to read it](evaluation/README.md)).
  Its numbers were compared with those of the programs that judged the runs of section 3, and were the same. Line 13 is always left to a person. A crash while closing is not in it; the README says where to look.

## 6. What saved us time

- Nothing attaches to a run after its start check, and nothing is built into the workspace, container or source it uses. Read copies.
- A machine that is too slow makes a run worthless, not just late: look at the delay (town, city) or the real-time factor (Gazebo). No other heavy job beside it. CPU temperature belongs to the record of a long run.
- A fresh container for every run. A used one kept a display's lock file, and the next run did not start.
- A short start before every long run. On one day three faults of our own scripts showed only at a real start, none in their tests.
- Criteria before the run, no limit changed after a result, no repeat until it passes. Every run is listed, also the stopped ones.
- "Not shown" is not "passed": if the drone never came near a wall, the run says nothing about its way out.
- Compare only runs with the same IMU model, matcher, quadruped and speed cap.
- Ground truth is for the evaluation only.
