# Launch guide — ROS 1 (Noetic)

## Quick start

```bash
roslaunch skid_slam run.launch config:=majang
rosbag play --clock majang.bag
```

Save everything to `~/results` without RViz:

```bash
roslaunch skid_slam run.launch config:=majang rviz:=false \
  save_poses:=true save_map:=true save_whole_map:=true save_dir:=$HOME/results
```

## Arguments

| Argument | Default | Description |
| --- | --- | --- |
| `mode` | `mapping` | `mapping`, or `exploration` (SKiD-SLAM++ in simulation, see [Modes](#modes)) |
| `config` | `majang` | Dataset config in [`config/params/`](../config/params): `majang`, `planetary_analog` |
| `rviz` | `true` | Open RViz |
| `use_sim_time` | `true` | Use the bag clock |
| `robot0` `robot1` `robot2` | `jackal0` `jackal1` `jackal2` | Robot namespaces; `robot0` anchors the global map |
| `save_poses` | `false` | Keyframe poses in the global frame |
| `save_map` | `false` | Downsampled feature map in the global frame |
| `save_whole_map` | `false` | Raw scans stacked at the global poses |
| `save_scans` | `false` | Raw keyframe scans in the body frame |
| `save_dir` | `/tmp/skid_slam` | Output directory |

## Modes

`mode:=mapping` (default) is everything above. `mode:=exploration` starts SKiD-SLAM++ exploration instead
(simulated robots; inside the `skid-slam:exploration` image, `bash docker/run.sh --exploration`):

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus
roslaunch skid_slam run.launch mode:=exploration config:=campus stop:=600 seed:=7 output_dir:=/skidpp_outputs/try1
```

| Argument | Default | Description (exploration) |
| --- | --- | --- |
| `config` | `majang` (pass `campus`) | Run profile [`exploration/configs/<config>.env`](../../exploration/configs): every `SKID_*` setting of the run |
| `stop` | empty | Stop this many simulated seconds after the start (empty: the profile's `SKID_STOP_S`, else 1000): when every robot is in the simulator and the ANYmal stands |
| `seed` | empty | Gazebo seed (empty: the profile's `SKID_SEED`, else `run_scene.sh`'s default, 103) |
| `output_dir` | empty | Where `anchor_run_XXXXXX/` goes (empty: `$SKID_OUTPUTS`, else `/skidpp_outputs`) |
| `rerun` | empty | `true` / `false`: record `<run directory>/skid.rrd` for the Rerun viewer (empty: the profile's setting, `true` for `campus`) |
| `rviz` | `false` | The run is headless; `rviz:=true` prints a note and the run continues without RViz |
| `exploration_dir` | empty | The repository's `exploration/` folder, when it is not next to this package |

None of the mapping parameters (`config/params/*.yaml`, `/use_sim_time`, the save switches) are loaded in this mode.
[`scripts/run_mode.py`](../scripts/run_mode.py) checks the installation and that the ROS master is fresh (only this
`roslaunch`'s own parameters and `/rosout`), then runs `exploration/scripts/run/run_profile.sh` on this `roslaunch`'s master:
`rostopic`, RViz or Rerun started beside it see the run. A profile's `NAME?=VALUE` settings can be overridden from
the environment (`SKID_RERUN=false roslaunch ...`); the others are fixed by the profile.

Ctrl-C stops the run through its own cleanup (logs are closed, `exit_reason.txt` is written) and stops nothing
else. The cleanup can take longer than roslaunch's 15 s patience; it then finishes by itself after `roslaunch` has
returned. To keep `roslaunch` in the foreground until it is done: `roslaunch --sigint-timeout 60 skid_slam run.launch ...`.

Any other `mode` prints one line naming the valid modes and stops; the line is repeated after roslaunch's own
shutdown messages, so it is the last thing on the screen (roslaunch itself still returns 0).

## Outputs

Written on shutdown (Ctrl-C) for each robot:

```
<save_dir>/<robot>/
├── <robot>_global_path.txt   # save_poses: TUM (time x y z qx qy qz qw), global frame
├── trajectory.pcd            # save_poses: keyframe positions, local odom frame
├── transformations.pcd       # save_poses: keyframe 6-DoF poses, local odom frame
├── <robot>_global_map.pcd    # save_map
├── <robot>_whole_map.pcd     # save_whole_map
└── scans/%06d.pcd            # save_scans, index matches the path file
```

## Your own robots

- Topics are namespaced per robot: `/<robot>/<pointCloudTopic>` and `/<robot>/<imuTopic>`.
- Robot names must end with a single digit (`jackal0`, `jackal1`, ...). The digit is the robot index, and robot `0` anchors the global map.
- Copy a file in [`ros1/config/params/`](../config/params), then set the topics, `sensor`, `N_SCAN`/`Horizon_SCAN`, and the IMU extrinsics. Map-fusion parameters live under `mapfusion:`.
