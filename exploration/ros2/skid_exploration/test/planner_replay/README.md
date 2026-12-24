# Planner replay: gbplanner_node in ROS 1 and ROS 2 on the same recorded input

GBPlanner 3 / CUTE with our patches (`exploration/patches/after_cute/`, `after_cute_ros2/`), on robot2's recorded cloud and
poses, with the parameters of that run (all 370 parameters of the planner, the terrain nodes and the elevation-map node were
compared with the run's log: the same; 27 values are cut off in the log and were compared as far as it shows them). One scan
at a time; the planner service is called every 50 scans, at the pose the robot then has. The robot follows the recording, not
the plan.

**The elevation map is derived from the recorded cloud with the ROS 1 terrain nodes**, not recorded: AEDE `bf0cba7`
`terrainAnalysis` and `terrainAnalysisExt`, then `gbplanner_elevation_map.py`, run once (`make_elevation.py`); both planners
read the same file. 1173 maps at 2 Hz over 5864 scans, no scan without a terrain map; within 2 m of the robot every cell is
filled, within 10 m 97 %, within 20 m 82 % (medians).

**This tests the planner only.** The terrain nodes and `gbplanner_elevation_map.py` are not ported yet: the ROS 2 chain from
cloud to plan is untested. No message is fed to RSSI guidance or the cooperative stage. It says nothing about real-time use.

```bash
python3 ../replay/make_input.py <robot2_sensors.bag> <input>; python3 make_input.py <robot2_sensors.bag> <input>   # ROS 1
python3 make_elevation.py <input>                                     # ROS 1, with a roscore and the two terrain packages
python3 drive_ros1.py <input> <out1> --core 2                         # ROS 1, with a roscore
python3 drive_ros2.py <input> <out2> --core 2                         # ROS 2
python3 compare_planner.py <out1> <out2> --self <out1> <out1 again>
```

## The planner as committed, on Jazzy (590 s, 5864 scans, no seed)

It builds the map (1.985 million observed voxels; ROS 1 in the same mode, with a seed: 1.985 million), answers
`gbplanner_ros`, `gbplanner/set_global_bound`, `gbplanner/go_to_waypoint` and `publish_map`, and returns a path in 115 of 117
calls (ROS 1: 115 of 117). A call takes 0.79 s (median; largest 1.52 s) on one core; ROS 1 0.87 s (1.91 s). Status 0 in every
call.

## Comparison with a fixed seed

Two things stand in the way of a comparison, in both ROS versions:

- `GBPLANNER_SEED` of the ROS 2 tree gives the generators of x, y, z and heading the same seed: all samples lie on one line and
  the graph hardly grows (on a short recording 1, 1, 1, 5, 7 vertices in both ROS versions, about 30 without a seed).
- `Rrg::expandGlobalGraphTimerCallback` draws samples for 0.1 s of ROS time, so their number depends on the CPU, and with a
  clock that stands still it never returns.

So the comparison uses temporary builds of both planners, the same changes on both sides, **not committed**: the n-th seeding
uses `GBPLANNER_SEED + n` (ROS 1 also gets the seed option itself), and that loop runs 200 times instead of for 0.1 s; the
clock stands still while the node works (`--frozen`). The limits were written down before the runs: the larger of twice ROS 1's
difference S from itself and a floor.

| 117 planner calls, 5864 scans | S: ROS 1, two runs | limit | ROS 2 against the two ROS 1 runs | |
| --- | --- | --- | --- | --- |
| observed voxels only in one map | 0.012 % | 0.1 % | 0.015 %, 0.016 % | met |
| distance in the common voxels, 99.9th percentile | 2.0 mm | 3.9 mm | 1.6 mm, 1.7 mm | met |
| calls with another status | 0 | 0 | 0, 0 | met |
| calls with another path (pose count, or a pose > 0.01 m away) | 12.0 % | 23.9 % | 17.1 %, 21.4 % | met |
| announced cells (`gbplanner/coop/known`) only in one | 0.016 % | 0.1 % | 0.29 %, 0.29 % | **missed** |

ROS 2 against itself: 0.017 %, 1.4 mm, 0, 12.8 %, 0.032 %.

The missed limit (a diagnosis; the limit stays): the 2 s announcement timer has another phase. ROS 1 counts a timer's periods
from the first `/clock` message, rclcpp from time 0, so ROS 1's last announcement is at 599.0 s and ROS 2's at 600.0 s. Of the
81 cells that only ROS 2 announced, 76 are in that last message; the others and the 8 only in ROS 1 are 0.04 %.

Open: calls 3 and 4 (of 117) differ between ROS 1 and ROS 2 in both runs of each, while the first difference of ROS 1 from
itself is at call 25. The timer phase may explain that too; a run with equal phases has not been done yet. Also not done: the
same comparison with the original 0.1 s loop and a running clock.
