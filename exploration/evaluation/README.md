# Judging a run

[← exploration README](../README.md)

One command judges a finished run by 14 lines, from the files of its folder and the ground truth of the simulator:

```bash
./skid eval                                  # the newest run
./skid eval anchor_run_XXXXXX                # this run
```

The run must have ended: `exit_reason.txt`, written at the stop, must be there. Without it nothing is judged and the exit code is 2. The judge finds out the simulator and
the scene by itself and changes nothing in the run folder. It needs the exploration image, and no simulator and no ROS master. Campus and mine take some minutes, because the
mesh of the scene is compared with the bodies of the robots.

Two other programs measure something else about the same run: [the explored volume and the error of the merged map](#explored-volume-and-merged-map).

## The 14 lines

A run passes when every line that applies is yes. A value exactly at a limit is a NO. All times are simulated seconds, all places are ground truth unless the line says otherwise.

| | Line | Yes when | Where the simulators differ |
|---|---|---|---|
| 1 | Every pair of robots exchanged messages | see the right column | Gazebo: a keyframe was delivered in each direction of each pair (`link_log.csv`). HERCULES: the link of the pair was up (`link_state.csv`), and messages were delivered in both directions |
| 2 | Every robot reached the anchor, or the team was whole before | each robot was within 6 m of the anchor (horizontally), or logged its own arrival (`wait_start` or `whole_team_arrival`); or every robot held all its teammates in its map | - |
| 3 | No registration between robots is wrong by 2 m or more | for every registration that a robot's pose graph was given: the place of the source keyframe that follows from it lies less than 2 m from the true one. The odometries are laid on the ground truth at the start of the run | the words differ, the computation is the same. Refused registrations do not count |
| 4 | At the first auction all hold the same team, and every teammate's place in every robot's frame is wrong by less than 2 m | the 3D error is below 2 m for every ordered pair | Gazebo: the first frame that a robot published of each teammate decides; the frame at the first auction is printed beside it. HERCULES: the frame at the first auction decides, and a teammate missing in it is a NO |
| 5 | One first auction of the whole team, with all robots | all robots are in the same auction round, each entered it holding the whole team, and it came less than 40 s after the last robot held the team. An earlier auction of only some robots is a NO, and so is no auction until the end | - |
| 6 | No robot leaves the anchor for a region before the whole team is joined | no robot was released from the anchor (`whole_team_release`, `wait_release`) for another cause than `team_joined`. When the team was never whole and nobody left, the answer is yes, with a note | - |
| 7 | No fall, no dead program | roll and pitch of every robot stay below 45 deg, and `launch.log` has no `process has died` | Gazebo: the tilt counts from 5 s on, because the robots are dropped onto the ground. HERCULES: from the first sample; also no lost simulator sample, no reader of the ground truth that is not allowed, and in the city no robot more than 1 m off the floor |
| 8 | The stack is never 0.5 s or more behind the simulator | the largest delay in `launch.log` is below 0.5 s; the first report is left out | Gazebo: not measured, because the simulator waits; the real-time factor is printed |
| 9 | From the first auction to the end every teammate's place in every robot's frame is wrong by less than 2 m | the 3D error is below 2 m for every ordered pair | Gazebo: the first and the last frame that a robot held decide; a look every 10 s is printed beside it. HERCULES: a look every 10 s decides |
| 10 | No contact with a wall, rock, building, car or object | no robot touches anything but the ground, see [below](#line-10-contact) | the bodies and the shapes differ |
| 11 | Every robot's corrected position, as published at that time, is wrong by less than 2 m at all times | the odometry of the robot with its newest `intra_correction` of that moment, against the true LiDAR position, twice per simulated second | - |
| 12 | Standing with a region, or with a start or target refused: less than 20 s in all per robot | see [below](#line-12-standing) | - |
| 13 | No robot stands for good before the end while it still has targets, and none is sent home by its planner | `HOMING ENGAGED` in `launch.log` is always a NO. The rest is read by hand: the program prints whether a robot stands at the end | - |
| 14 | The border | see the right column | campus: every robot stays inside `keep_in` of [`scene_fence.yaml`](../envs/gazebo/ros1/config/scene_fence.yaml). City: the drone never crosses `fence_area` of [`fence_city.yaml`](../envs/hercules/ros1/config/fence_city.yaml). Other scenes: does not apply |

The words that the program prints are `LINES` in [`common/records.py`](common/records.py).

### Line 10: contact

- **Gazebo.** The true poses (2 per second, interpolated to 20) move a simple body along the mesh of the scene, which is sampled every 3 cm within 2.2 m of the robot. A point of the mesh more than 2 cm
  inside the body is a contact. From 2 cm inside to 3 cm outside is too close to decide: it is named and not judged.
  Bodies: a box of 0.925 x 0.70 m (Scout) or 1.25 x 0.90 m (ANYmal), a cylinder of 0.40 m radius (drone). Feet, wheels and the LiDAR mast are not part of them.
- **HERCULES.** The body box of the simulator against the boxes of the map, at 96 points round its sides, for each of the 200 true poses per second. A gap of 5 mm or less is a contact. Road, ramp and ground plane do not count.

### Line 12: standing

A second counts as standing when it lies in some 10 s in which the robot was never more than 0.25 m (horizontally) from its place at their start. It is counted from the robot's first auction to the end of the run,

- while the robot holds a region, or
- while its start or target was refused by the flight layer of the drone within the last 6 s (`backend_goal_rejected`, `goal_not_flown`, `start_blocked_body_state`).

Two things are left out: the waits that the robots agree on and log (the hold at the anchor, the wait phases of a meeting), and real turns. A turn is 10 s with at least 90 deg net in one direction; it stops being left out when the robot
has turned more than 360 deg in sum at that place. A line that is a yes only because of a turn says so.

### Whole runs

A run counts as whole when it lasted 1000 s after its start (1 s less is allowed). `./skid eval --length <s>` sets another length. A shorter run is judged too, but a line about the whole run is then "not shown", unless it has
failed already. For a short start leave the length at its default: with `--length 100` a run of 100 s counts as whole, and everything that has not happened yet, such as the meeting, becomes a NO.

A record that is written all the time must reach to within 10 s of the end; if it does not, its line is "not shown".

Faults of a program before the recorded stop fail the run. What happens while the run is being closed is not judged.

## What the answers mean

| Answer | Meaning |
|---|---|
| yes | the line is met |
| NO | the line failed |
| not shown | a record or the mesh is missing or empty, a record ends before the run does, or the run is too short. Never counted as yes. A fault that is in the records is a NO all the same |
| by hand | a person has to look; the facts are printed |
| not measured | this simulator does not give it |
| does not apply | the scene has no such line |

| Exit code | |
|---|---|
| 0 | no line failed, and none is left open for want of a record |
| 1 | a line failed |
| 2 | none failed, but something is not shown |

**Exit 0 does not mean that all 14 lines passed.** Line 13 is always read by hand, line 10 where only the box of the ANYmal D's legs was touched, and line 8 is not measured in Gazebo. The last line of the output names what was not decided, for example `no line failed; by hand: 13; not measured: 8`.

A delay of 0.5 s or more (line 8) makes the run worthless, whatever caused it: repeat it at a lower speed.

What is printed below the 14 lines is a report and does not change the exit code:

- **robots**: the smallest gap between each pair of robots, and for how long two of them overlapped. In Gazebo these are outlines seen from above, from true poses at 2 per second, so an overlap of a few centimetres may be a near miss or a touch.
  In HERCULES robots pass through each other, so read this part for every run.
- **lost map parts**: with `SKID_COOP_ASK_MISSING=on`, whether map and terrain that a radio link lost came back.
- **drone** (HERCULES): early braking, blocked starts, records.

## What it needs

- `./skid eval` runs in the exploration image, which has everything. By hand: Python 3.8 or later with NumPy, SciPy and PyYAML, and `python3 exploration/evaluation/judge_run.py <run folder>`.
- Line 10 in Gazebo needs the mesh of the scene. The campus is in the image; `./skid setup mine` fetches the mine. Without the mesh the line is "not shown".
- Town and city also need `map.json`, `truth.bin` (whole), `state_<robot>.csv` and `truth_subscribers.jsonl` in the run folder. The report about the drone also needs the logs that `SKID_AERIAL_COMMAND_LOG=on` writes, and `robot3_early_braking.jsonl`.
- `judge_run.py` also takes `--mesh`, `--map` and `--fence`, for a file that lies elsewhere. `./skid eval` does not pass them on; use it in `./skid shell`.

## What it does not see

- Contact of the ANYmal D's legs for certain (Gazebo). Line 10 is decided by its body, 0.894 x 0.34 m. A surface that is only inside the box its legs fill while it walks (0.576 m behind, 0.543 m ahead, 0.336 m to either side) is named with time and depth, and the line reads "by hand": a person has to look at those places.
  The ANYmal C is judged by one box, 1.25 x 0.90 m.
- Contact of feet, wheels and the LiDAR mast (Gazebo). Gaps from 2 cm inside to 3 cm outside the body are named and not judged.
- In town and city, what lies on top of a body or is thinner than the spacing of the 96 points can be missed. The smallest gap printed counts only boxes near a body.
- In the city, the height above the floor is compared from above only, so a robot under a billboard or another box counts the same as one beside it.
- In the mine, contact with the six wall blocks `w1` to `w6`: they stand in the world file beside the mesh.
- `indoor` and `tunnel` have no line 10, because no mesh is set for them ([`gazebo/mesh.py`](gazebo/mesh.py)); it is "not shown".
- A crash of a program while the run is being closed. To look for one, read the kernel log of that time (`journalctl -k`, words "segfault" or "invalid opcode") and compare its time with the file time of `exit_reason.txt`. Line 7 names a program that roslaunch reports as dead after it began to close, and does not count it.
- It is tested with runs of three robots only.

## Explored volume and merged map

Both need ground truth, like the judge, and touch no running simulation.

**Explored volume.** `./skid eval --volume` computes from the recorded keyframe scans how many 0.5 m voxels hold a return (`E_surf`) and how many the rays passed or hit (`E_known`), in m³, for each robot and for the team, up to 300, 600 and 900 s.
Only voxels inside a box round the campus count, so the numbers mean something **for the campus only**. Method and options: [explored_volume/README.md](explored_volume/README.md).

**Merged map.** [`merged_map/merge_eval.py`](merged_map/merge_eval.py) compares every join between two robots and the last frames that each robot held of its teammates with the ground truth, and prints a CSV: horizontal error, yaw error, 3D error and rotation error.
In `./skid shell`:

```bash
R=/skidpp_outputs/anchor_run_XXXXXX
python3 exploration/evaluation/merged_map/merge_eval.py $R --merge $R/skid_merge
```

## Files

| | |
|---|---|
| `judge_run.py` | the judge |
| `common/records.py` | reads the run folder; the interface of all programs stands at its top |
| `common/` | lines that both simulators answer from the same records: links, gathering and first auction, registrations, frames, corrected position, standing, falls, lost map parts |
| `gazebo/` | the mesh reader, contacts, the gaps between robots, and `judge.py`: which program answers which line |
| `hercules/` | delay, contacts with boxes, the border of the city, the report about the drone, and its `judge.py` |
| `explored_volume/`, `merged_map/` | the two programs above |
| `test/` | for each program one run that passes, one that fails its line and one with a record missing: `./skid test eval` |
