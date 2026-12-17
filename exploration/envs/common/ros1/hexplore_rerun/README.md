# hexplore_rerun

Live [Rerun](https://rerun.io) visualizer of a three-robot run, `HEX_RERUN=true`. One Python node,
`scripts/hexplore_rerun_logger.py`, the same file on ROS 1 and on ROS 2 (where `rospy` is `hexplore_rospy`). Display
only: it subscribes and publishes nothing. It logs on the timeline `sim` (simulated time) to
`<run folder>/hexplore.rrd` and, with `HEX_RERUN_CONNECT`, to a running viewer.

## Layout

| Where | View | What |
|---|---|---|
| left, large | Server map | what the merge server knows: each robot's map (`/fleet/commerge_official/map_updates`: the keyframe scans the server receives, voxelized to 0.4 m, new voxels every 2 s of simulated time) in that robot's own local frame, so at the start all maps sit at (0, 0, 0) on top of each other, one colour per robot (Scout orange, ANYmal C green, drone blue). When the map frame manager aligns a robot (`/fleet/map_merge/state`, `transforms_common_from_local`), its map, trail and marker move to the aligned pose in 1.5 s of simulated time (translation interpolated, rotation slerped, eased); the robot that is aligned first (the anchor, robot1) stays where it is. Once at least two robots are drawn at their aligned pose, their maps take one shared group colour (violet, unlike any robot's); robots not aligned yet keep their own. Labels, markers and trails keep the robot's colour. |
| right column | one chase view per robot | Gazebo's scene mesh (AEDE `campus`, `tunnel`, `indoor`; converted once, below), that robot's traversability (CUTE's `gbplanner/travel_map`: cost <= 0.3 green, <= 0.4 orange, above red; ART Planner's `art_planner/map`: >= 0.7 green, >= 0.3 orange; a drone: its own map from aerial navigation, occupied voxels red and observed ground green, `aerial/occupied_cloud` and `aerial/ground_cloud`), its planned path (GBPlanner 3's `gbplanner/planned_path`, the drone's `aerial/planned_path`; purple), its driven trail (light blue) and its URDF model, links posed from TF at about 14 Hz (the ANYmal's legs move; the drone's URDF is a box, so a quadrotor is drawn around it). The view looks through a camera entity `/world/<robot>/local/chase` that follows the robot: behind it along its heading (smoothed), above it and looking a little ahead of it (node parameters `~chase/ground` = [5, 3.5, 2] m behind, above, ahead; `~chase/drone` = [7, 5, 2]), raised above the highest part of the scene mesh near the camera so that it is never inside a wall or a roof. These views use the robot's start pose in the world (from Gazebo's model states, once), as a display; the server view never does. |
| bottom | plots | RSSI per robot (`<robot>/rf_arrival_sample`) with the -40 dBm hold level; events (guidance on/off from `<robot>/gradient_only_premerge_active`, hold on/off from `<robot>/rf_arrival_hold`, `joined_team` from `<robot>/coop/joined`, `post_join_guidance_ended` from `<run folder>/<robot>_rssi_inlet.jsonl`, merge accepted/rejected from `/fleet/commerge_transport/server/registration_results`, `verified_joint_map` from `/fleet/map_merge/registration_locked`), plotted one lane per kind (the legend names the lane) with the point in the robot's colour, and listed in the Event log view (`/events`); speed and distance per robot (its odometry); real-time factor (simulated over wall seconds, every 5 s of wall time) |

## Environment

rerun-sdk needs Python >= 3.10 (Noetic has 3.8). `ros1/tools/setup/setup_rerun.sh` makes a uv-managed CPython 3.10
environment with `requirements.txt` (rerun-sdk 0.46.1, all pinned); the same environment serves ROS 1 (rospy and the
messages come from the sourced workspace's `PYTHONPATH`) and ROS 2 (rclpy is a CPython 3.10 extension).

```bash
HEX_RERUN_ENV=/opt/hexplore_rerun ros1/setup.sh          # or: HEX_RERUN_ENV=<dir> bash ros1/tools/setup/setup_rerun.sh
HEX_RERUN=true HEX_RERUN_PYTHON=<dir>/bin/python HEX_CONFIG=ours STOP=400 ros1/tools/scene_runs/run_scene.sh
```

| Variable | Meaning |
|---|---|
| `HEX_RERUN` | `true` starts the logger with the run (default `false` = no logger) |
| `HEX_RERUN_PYTHON` | its interpreter (default `/opt/hexplore_rerun/bin/python`) |
| `HEX_RERUN_CONNECT` | also stream to this viewer, e.g. `rerun+http://127.0.0.1:9876/proxy` (default: the recording only) |
| `HEX_RERUN_CACHE` | converted meshes (default `/data/Hogyun/hexplore_outputs/rerun_cache`) |
| `HEX_RERUN_SCENE_MESH` | another scene mesh for the chase views (default the AEDE mesh of the scene, none elsewhere) |

Meshes: Rerun does not read COLLADA. Every mesh a URDF names is converted once with trimesh to `.glb` in
`HEX_RERUN_CACHE`, keyed by file name, size, modification time and scale (`python/hexplore_rerun/models.py`); later
runs read the cache. The scene mesh (Campus: a 400 MB `.dae`) is decimated by vertex clustering (0.6 m cells, no
textures) in a background thread: about 3 minutes and 20 GB of memory the first time (Campus, 0.76 M faces, 27 MB), then nothing.

## Viewer

The viewer must be the version of the SDK (0.46.1). On the desktop, in its own environment (not `~/.local`):

```bash
uv venv --python 3.12 ~/coauthor_ws/Hexplore/env/rerun_venv
uv pip install --python ~/coauthor_ws/Hexplore/env/rerun_venv/bin/python rerun-sdk==0.46.1
~/coauthor_ws/Hexplore/env/rerun_venv/bin/rerun <run folder>/hexplore.rrd      # a recording, finished or growing
~/coauthor_ws/Hexplore/env/rerun_venv/bin/rerun                                # live: listens on port 9876
```

Live: start the viewer first, then the run with `HEX_RERUN_CONNECT=rerun+http://<viewer host>:9876/proxy`. With
the containers on Docker's bridge network (the local machine), start a buffering server in the container instead
(`rerun --serve-grpc --bind 0.0.0.0 --port 9876`), stream to `rerun+http://127.0.0.1:9876/proxy`, and connect the
host viewer to `rerun+http://<container IP>:9876/proxy` (top-level README, Visualization). The layout comes with the recording; "Reset to default blueprint" in the viewer
brings it back.

In the viewer:

- A hidden view comes back from the Blueprint panel (`Ctrl+B`, or the first of the three panel buttons at the top
  right): the eye icon next to the view's name.
- A chase view stops following its robot after a manual zoom or rotation; double-click the view to follow again.
- The time line at the bottom scrubs the recording: the merges are where the Events plot shows `merge accepted`;
  play from a little before to see the maps move into their aligned pose.

The viewer must render on the GPU. Without GPU access it falls back to software rendering (llvmpipe), which takes
about 40 % of a core when idle and several cores with four live 3D views, and slows the simulation. Either open it on
the desktop (above), or headless inside a container that sees the GPU (the NVIDIA Vulkan driver renders into a
virtual display):

```bash
Xvfb :46 -screen 0 1920x1080x24 &
DISPLAY=:46 ~/coauthor_ws/Hexplore/env/rerun_ros/bin/rerun --port 9877 --memory-limit 8GB --window-size 1920x1080
nvidia-smi --query-compute-apps=pid,process_name --format=csv    # the rerun process must be listed
```

If `nvidia-smi` fails inside the container ("Failed to initialize NVML"), the container has lost its GPU devices
(Gazebo's GPU LiDAR then stalls too); restart the container. Experiments that are timed: leave `HEX_RERUN_CONNECT`
empty (the recording only) and open the `.rrd` afterwards. Rate limits that keep the simulation's speed (node parameters, `launch/rerun.launch`): maps every
`~map_period_s` (2 s), traversability every `~traversability_period_s` (1 s), robot pose every `~pose_period_s`
(0.1 s), link poses every `~link_period_s` (0.07 s), all of simulated time.

## Tests

The modules of `python/hexplore_rerun` need only numpy and run with the system Python:
`frames.py` (transforms, the merge animation), `colors.py` (robot and group colours), `models.py` (URDF, mesh cache,
decimation), `grids.py` (grid maps, voxels, point clouds), `tf_tree.py`.

```bash
catkin build hexplore_rerun --catkin-make-args run_tests && catkin_test_results build/hexplore_rerun   # ROS 1
colcon test --packages-select hexplore_rerun && colcon test-result --verbose                         # ROS 2
```
