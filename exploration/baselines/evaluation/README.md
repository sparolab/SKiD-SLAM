# Results of a run, for every method

`baseline_results.py` reads one finished run (Gazebo, town or city), of our method or of a baseline planner, and prints its results
in the same way for all of them:

```bash
python3 exploration/baselines/evaluation/baseline_results.py <run folder> [--evaluation <exploration/evaluation>] [--mesh <file>] [--json <file>]
python3 exploration/evaluation/explored_volume/scan_volume.py <run folder> --times 300 600 900     # the explored space (E_surf), apart: minutes
```

The 14 pass lines of `exploration/evaluation` (`judge_run.py`) are the pass lines of our method. They are not the
comparison: a baseline run that does not meet one is neither left out nor run again. The output has three parts.

| Part | What | Decides |
|---|---|---|
| 1. Is the run valid? | how it ended, its length and speed, the start check, programs of the environment that died, what the folder says about the machine | a person; only machine and environment make a run invalid. A planner that died by itself is a result |
| 2. Results | distance, contacts, falls, standing, corrected position, registrations and frames between robots, when the robots held each other's frames, bytes over the link, the border and goals outside it | nothing: numbers, the same for every method |
| 3. Our method only | the gathering and the first auction (lines 2, 4, 5, 6) | not part of a comparison. `--lines` prints the 14 lines of a run of our method, by `judge_run.py`'s own functions |

Where a number has a line of the 14, it is computed by the function of `exploration/evaluation` that answers that
line (contacts, falls, dead programs, corrected position, registrations, the frame error, the border, the standing
seconds), so both programs give the same numbers. That folder is in the repository from 3929accd on, and the
answers of short runs and cut records are right from 26e8e000 on: use that or a later one. In an older tree name
it with `--evaluation` or `SKID_EVALUATION_DIR`.

What differs from the 14 lines, and why:

| | Here | Line of our method |
|---|---|---|
| Standing | from the robot's first goal to the end, split into "with a goal" (the newest goal is at most 5 s old and more than 0.5 m from the robot) and "without a goal". The sum does not depend on the two numbers. Our written waits are named beside it | 12: from the first auction, only with a region or after a refusal by the flight layer |
| Frames between robots | every 10 s from the first frame a robot held of a teammate to the end | 9: from the first auction |
| Exchange | ours: keyframes on every directed link. MGGPlanner: its graphs between every two robots it plans. HEHA: scans up and goals down between each robot and the server. M-TARE: exploration information and positions between every two robots it plans. MUI-TARE: each robot's state up to the server and the merge stage's word down (a plan follows only after two maps were merged). TARE alone, and an ideal link: nothing over the link | 1: keyframes |
| Frames given (`SKID_MGG_FRAMES` / `SKID_HEHA_FRAMES` = `gt`) | registrations and frames between robots do not apply; the corrected position is judged as always | - |

The two numbers of "a goal" (5 s, 0.5 m) were fixed on 28 December 2026, before any baseline was run in this stack,
and are not changed after results have been seen. The sum of both kinds is the number to compare; the split explains it.
Our method's written waits (the hold at the anchor) are part of the method: they are in the sum, and how many of the
seconds they are stands beside it.

The explored space is `E_surf` of `scan_volume.py`: m^3 of 0.5 m voxels that hold a return, each sensor's returns up
to its own maximum range, inside the campus box, per robot and as the team's union. Write the unit and these two
limits wherever the number stands, with the script's md5.

Goals are read from `<robot>_gbplanner_waypoints.jsonl` (our bridges, MGGPlanner behind the same bridge) or
`<robot>_heha_bridge.jsonl` (HEHA), and for TARE, M-TARE and MUI-TARE from `<robot>_lookahead.jsonl`: the planner's
own waypoint, x and y, at most one a second.

In town and city part 1 also has the delay of the stack behind the simulator (0.5 s or more: `NOT USABLE`), lost samples, the readers of the ground
truth and the distance from the floor; contacts are measured against the boxes of the map, and the border decides for the drone in the city.
These are the functions of `exploration/evaluation/hercules`.

Not here: the explored space (the tool above; it counts inside the campus' box and does not fit town and city), line 8 in
Gazebo (not measured there; the real-time factor is printed), and whether a planner sends its robot home at the end (read `launch.log`).

Tests: `SKID_EVALUATION_DIR=<exploration/evaluation> python3 -m pytest -p no:cacheprovider exploration/baselines/evaluation/test`
