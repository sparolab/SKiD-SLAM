# Planner replay: gbplanner_node in ROS 1 and ROS 2 on the same recorded input

GBPlanner 3 / CUTE with the patches of this repository (`exploration/patches/after_cute/`, `after_cute_ros2/`), on the
recorded cloud and poses of robot2 (an ANYmal C on the simulated campus), with the parameters of that run. One scan at a
time; the planner service is called every 50 scans, at the pose the robot then has. The robot follows the recording, not
the plan.

**The elevation map is derived from the recorded cloud with the ROS 1 terrain nodes**, not recorded: AEDE `bf0cba7`
`terrainAnalysis` and `terrainAnalysisExt`, then `gbplanner_elevation_map.py`, run once (`make_elevation.py`); both planners
read the same file.

**This tests the planner only.** The terrain nodes and `gbplanner_elevation_map.py` are not ported yet: the ROS 2 chain from
cloud to plan is untested. No message is fed to RSSI guidance or the cooperative stage. It says nothing about real-time use.

```bash
python3 ../replay/make_input.py <robot2_sensors.bag> <input>; python3 make_input.py <robot2_sensors.bag> <input>   # ROS 1
python3 make_elevation.py <input>                                     # ROS 1, with a roscore and the two terrain packages
python3 drive_ros1.py <input> <out1> --core 2                         # ROS 1, with a roscore
python3 drive_ros2.py <input> <out2> --core 2                         # ROS 2
python3 compare_planner.py <out1> <out2> --self <out1> <out1 again>
```

The results below are for the first twelve patches of the series (up to `coop_reassign_clear`); the later ones have not
been replayed.

## Without a fixed seed (590 s, 5864 scans)

The ROS 2 planner builds the map (1.985 million observed voxels, as ROS 1), answers `gbplanner_ros`,
`gbplanner/set_global_bound`, `gbplanner/go_to_waypoint` and `publish_map`, and returns a path in 115 of 117 calls (ROS 1:
115 of 117). A call takes 0.79 s (median; largest 1.52 s) on one core; ROS 1 0.87 s (1.91 s).

## Comparison with a fixed seed

Two things stand in the way of a comparison, in both ROS versions:

- `GBPLANNER_SEED` of the ROS 2 tree gives the generators of x, y, z and heading the same seed: all samples lie on one line and
  the graph hardly grows.
- `Rrg::expandGlobalGraphTimerCallback` draws samples for 0.1 s of ROS time, so their number depends on the CPU, and with a
  clock that stands still it never returns.

So the comparison was made with temporary builds of both planners that are **not in this repository**: the n-th seeding
uses `GBPLANNER_SEED + n` (ROS 1 also gets the seed option itself), and that loop runs 200 times instead of for 0.1 s; the
clock stands still while the node works (`--frozen`). Each limit is the larger of a floor and twice ROS 1's difference S
from itself.

| 117 planner calls, 5864 scans | S: ROS 1, two runs | limit | ROS 2 against the two ROS 1 runs | |
| --- | --- | --- | --- | --- |
| observed voxels only in one map | 0.012 % | 0.1 % | 0.015 %, 0.016 % | met |
| distance in the common voxels, 99.9th percentile | 2.0 mm | 3.9 mm | 1.6 mm, 1.7 mm | met |
| calls with another status | 0 | 0 | 0, 0 | met |
| calls with another path (pose count, or a pose > 0.01 m away) | 12.0 % | 23.9 % | 17.1 %, 21.4 % | met |
| announced cells (`gbplanner/coop/known`) only in one | 0.016 % | 0.1 % | 0.29 %, 0.29 % | **missed** |

The missed limit comes from the phase of the 2 s announcement timer. ROS 1 counts a timer's periods from the first
`/clock` message, rclcpp from time 0, so the last announcement is at 599.0 s in ROS 1 and at 600.0 s in ROS 2, and 76 of
the 81 cells that only ROS 2 announced are in that last message.

Calls 3 and 4 differ between ROS 1 and ROS 2 in both runs of each, while ROS 1 first differs from itself at call 25. The
timer phase may explain that too; this has not been checked.
