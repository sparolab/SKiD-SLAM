# Launch guide: ROS 1 (Noetic)

`run.launch` starts the mapping of three robots, or an exploration scene. On the host, `./skid run` starts it in a container; the lines with `roslaunch` are for a shell that has the workspace: `./skid shell mapping`, or [your own build](../../README.md#mapping-without-docker).

## Map a bag

```bash
./skid setup mapping                          # once: the image
xhost +local:docker                           # lets RViz in the container use your display
./skid run majang --bag /path/to/majang.bag
```

Arguments of the table below go at the end, for example `rviz:=false`.

**To keep the results**, use a shell. `./skid run` removes its container at the end, with everything saved in it.

```bash
SKID_DATA=/path/to/bags ./skid shell mapping  # an absolute path; it is /data in the container

# in the container
roslaunch skid_slam run.launch config:=majang save_poses:=true save_whole_map:=true save_dir:=/data/results &
rosbag play --clock /data/majang.bag          # when RViz is open
fg                                            # then Ctrl-C: the files are written; wait for the end
```

## Arguments

| Argument | Default | Description |
| --- | --- | --- |
| `mode` | `mapping` | `mapping`, or `exploration` ([below](#exploration)) |
| `config` | `majang` | Parameter file in [`config/params/`](../config/params): `majang`, `planetary_analog` or your own |
| `params` | the file of `config` | Path of a parameter file that lies elsewhere |
| `rviz` | `true` | Open RViz |
| `use_sim_time` | `true` | Use the clock of the bag; `false` on real robots |
| `robot0` `robot1` `robot2` | `jackal0` `jackal1` `jackal2` | Names of the robots; `robot0` anchors the global map |
| `save_poses` | `false` | Keyframe poses in the global frame |
| `save_map` | `false` | Downsampled feature map in the global frame |
| `save_whole_map` | `false` | Raw scans stacked at the global poses |
| `save_scans` | `false` | Raw keyframe scans in the body frame |
| `save_dir` | `/tmp/skid_slam` | Output directory |

## Outputs

Written for each robot when the launch is stopped with Ctrl-C:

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

1. Each robot publishes its scans on `/<robot>/<pointCloudTopic>` and its IMU on `/<robot>/<imuTopic>`.
2. Each robot name ends with one digit, different for each robot: `jackal0`, `jackal1`, ... The robot given as `robot0` anchors the global map.
3. Copy a file in [`config/params/`](../config/params) to `<name>.yaml` there and set the topics, `sensor`, `N_SCAN`, `Horizon_SCAN` and the IMU extrinsics ([all parameters](../config/GUIDE.md)).
4. Start it with `<name>` in place of `majang`. The image holds a copy of the parameter files: after a change, `./skid setup mapping --rebuild`.

`run.launch` starts exactly three robots. For another number, write a launch file like it: it loads the parameters and includes [`include/robot.launch`](include/robot.launch) once per robot, with the names of the others in `peers`.

## Exploration

```bash
./skid run campus                             # on the host: also mine, indoor, tunnel, town, city
./skid run campus --stop 600 --seed 7
```

In the exploration container (`./skid shell`) the same launch file starts the scenes of Gazebo:

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus stop:=600 seed:=7
```

`town` and `city` need the HERCULES simulator beside the container, so start them on the host.

| Argument | Default | Description |
| --- | --- | --- |
| `config` | none for this mode: name a scene | Run profile [`exploration/configs/<config>.env`](../../exploration/configs) |
| `stop` | `SKID_STOP_S` of the profile, else 1000 | Length of the run in simulated seconds |
| `seed` | `SKID_SEED` of the profile, else 103 | Seed of Gazebo |
| `output_dir` | `$SKID_OUTPUTS`, else `/skidpp_outputs` | Where the folder of the run is made |
| `rerun` | the profile's, `true` in the Gazebo scenes | Record `skid.rrd` in the folder of the run, for the Rerun viewer |
| `rviz` | `false` | Not available: `true` prints a note, and the run goes on without RViz |
| `exploration_dir` | next to this package | The repository's `exploration/` folder |

- The parameter files and the `save_*` arguments of the mapping have no effect here. The settings are `SKID_*` variables: `./skid options`, [configuration guide](../../exploration/docs/GUIDE_config.md).
- The run uses the ROS master of this `roslaunch`, which must be new and on this machine. `rostopic`, RViz or Rerun started beside it see the run.
- Ctrl-C ends the run and all it started, and writes the last files. That can take longer than the 15 s that `roslaunch` waits; it then finishes by itself. To wait for it, start with `roslaunch --sigint-timeout 60 skid_slam run.launch ...`.
- `roslaunch` returns 0 also when a run could not start. The reason is the last line on the screen.
