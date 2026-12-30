# Judging a run

[← exploration README](../README.md)

One command judges a finished run by 14 lines, from the files of its folder and the ground truth:

```bash
python3 exploration/evaluation/judge_run.py <run folder>
```

| Line | What it asks |
|---|---|
| 1 | Every pair of robots exchanged messages |
| 2 | Every robot reached the anchor, or the team was whole before |
| 3 | No registration between robots is wrong by 2 m or more |
| 4 | At the first auction all hold the same team, and every teammate's place in every robot's frame is wrong by less than 2 m |
| 5 | One first auction of the whole team, with all robots |
| 6 | No robot leaves the anchor for a region before the whole team is joined |
| 7 | No fall (45 deg), no dead program. HERCULES also: no lost simulator sample, ground truth read only by the allowed readers |
| 8 | The stack is never 0.5 s (simulated) or more behind the simulator |
| 9 | From the first auction to the end every teammate's place in every robot's frame is wrong by less than 2 m |
| 10 | No contact with a wall, rock, building, car or object |
| 11 | Every robot's corrected position, as published at that time, is wrong by less than 2 m at all times |
| 12 | Standing with a region, or with a start or target refused: less than 20 s in all per robot |
| 13 | No robot stands for good before the end while it still has targets, and none is sent home by its planner |
| 14 | Campus: every robot stays inside the fence. City: the drone never crosses the border |

The exact words are `LINES` in `common/records.py`.

Type it in the exploration container (a host may lack numpy or scipy), where the runs lie in `/skidpp_outputs`. After town or city, whose container is gone, `bash docker/run.sh --exploration` with the same `SKID_OUTPUTS` opens one.

It is for runs that have ended: `exit_reason.txt`, written at the stop, must be there. Without it nothing is judged, and the exit code is 2. A run that ended before 1000 s is judged, but a line about the whole run is then "not shown", unless it has failed already.

`--length` sets the seconds from which a run counts as whole. For a short start leave it at its default: with `--length 100` a run of 100 s counts as whole, and everything that has not happened yet, such as the meeting, becomes a NO.

It finds out the simulator and the scene by itself, changes nothing, and needs no simulator and no ROS. Campus and mine take some minutes, because the scene's mesh is compared with the robots' bodies.

## What the answers mean

| Answer | Meaning |
|---|---|
| yes | the line is met |
| NO | the line failed |
| not shown | a record or the mesh is missing or empty, a record ends before the run does, or the run is shorter than 1000 s (`--length`). Never counted as yes. A fault that is in the records is a NO all the same |
| by hand | a person has to look; the facts are printed |
| not measured | this simulator does not give it |
| does not apply | the scene has no such line |

| Exit code | |
|---|---|
| 0 | no line failed, and none is left open for want of a record |
| 1 | a line failed |
| 2 | none failed, but something is not shown |

**Exit 0 does not mean that all 14 lines passed.** Line 13 is always read by hand, and line 8 is not measured in Gazebo. The last line of the output names what was not decided, for example `no line failed; by hand: 13; not measured: 8`.

What stands below the 14 lines (robots, lost map parts, the drone) is a report and does not change the exit code.

**Contact between robots** is only reported, below the word "robots": the smallest gap of each pair, and for how long two robots overlapped. In Gazebo these are outlines seen from above (`gazebo/robots.py`, truth at 2 Hz); an overlap of a few centimetres may be a near miss or a touch.

## Limits that the lines do not spell out

- Line 3: only registrations that a robot's pose graph was given are counted.
- Line 5: the first auction must come less than 40 s after the last robot held the whole team, and no robot may enter an auction before that.
- Line 6 asks only whether a robot left early. When the team was never whole and nobody left, it is a yes that says so; lines 2 and 5 ask whether the team came together.
- Lines 3, 4, 9 and 11: exactly 2 m is a no; the same for 45 deg (line 7), 0.5 s (line 8) and 20 s (line 12).

## What it needs

- The libraries of the exploration image: Python 3.8, NumPy, SciPy and PyYAML. Nothing has to be added.
- Line 10 in Gazebo needs the scene's mesh. Without it the line is "not shown"; all others work.
  - campus: `exploration/scripts/setup/setup_workspace.sh` puts it into `thirdparty/aede`.
  - mine: `exploration/scripts/setup/fetch_assets.sh mine` puts it into `$SKID_ASSETS_DIR` (default `/opt/skid_assets`).
  - `--mesh <file>` names one that lies elsewhere.
- Town and city also need `map.json`, `truth.bin` (whole), `state_<robot>.csv` and `truth_subscribers.jsonl` in the run folder; the drone's report also the logs that `SKID_AERIAL_COMMAND_LOG=on` writes and `robot3_early_braking.jsonl`.

## Where the two simulators differ

| Line | Mine, campus (Gazebo) | Town, city (HERCULES) |
|---|---|---|
| 4 | the first frame a robot held of each teammate decides. The frame at the first auction is looked at beside it and decides nothing | the frame at the first auction |
| 7 | tilt counts from 5 s on: the robots are dropped onto the ground | tilt counts from the first sample. Also needed: no lost simulator sample, no reader of the ground truth that is not allowed, and in the city no robot more than 1 m off the floor |
| 8 | not measured; the real-time factor is printed. It is taken from `launch.log`, whose lines carry the real and the simulated time: from the first such line after the start of the run to the last | the delay behind the simulator. Whether it was caused from outside, a person decides |
| 9 | the first and the last frame a robot held decide. A look every 10 s is printed beside it and decides nothing | looked at every 10 s. The error seen from the robot itself is printed beside it, without a limit |
| 10 | the scene's mesh against the body's outline, truth at 2 Hz | the map's boxes against the body box, truth at 200 Hz: a gap of 5 mm or less is a contact |
| 14 | campus only, every robot | city only, the drone |

In mine and campus, the frames named in the table decide lines 4 and 9. When the look beside it disagrees, the line says so in words.

## What it does not see

- Contact of feet, wheels and the LiDAR mast. Gaps from 2 cm inside to 3 cm outside the body are named and not judged (Gazebo).
- In town and city the body box is compared at 96 points round its sides: what lies on top of a body, or is thinner than their spacing, can be missed. The smallest gap printed counts only boxes near a body.
- In the mine, contact with the six wall blocks `w1` to `w6`: they stand in the world file beside the mesh.
- `indoor` and `tunnel` have no line 10: no mesh is set for them (`gazebo/mesh.py`).
- A crash of a program while the run is being closed. To look for one, read the kernel log of that time (`journalctl -k`, words "segfault" or "invalid opcode") and compare its time with the file time of `exit_reason.txt`, which is written when the run is told to stop. `launch.log` names programs that died during the run.
- It is tested with runs of three robots only.

## Files

| | |
|---|---|
| `common/records.py` | reads the run folder; the interface of all programs stands at its top |
| `common/` | lines that both simulators answer from the same records: links, gathering and first auction, registrations, frames, corrected position, standing, falls, lost map parts |
| `gazebo/` | the mesh reader, contacts, the gaps between robots, and `judge.py`: which program answers which line |
| `hercules/` | delay, contacts with boxes, the city's border, the drone's report, and its `judge.py` |
| `test/` | one run that passes, one that fails its line and one with a record missing, for each program: `python3 -m pytest exploration/evaluation/test` |
