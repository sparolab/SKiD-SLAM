# skid_rerun

Live [Rerun](https://rerun.io) visualizer of a three-robot run, `SKID_RERUN=true`. One Python node,
`scripts/skid_rerun_logger.py`, the same file on ROS 1 and on ROS 2 (where `rospy` is `skid_rospy`). Display
only: it subscribes and publishes nothing. It logs on the timeline `sim` (simulated time) to
`<run folder>/skid.rrd` and, with `SKID_RERUN_CONNECT`, to a running viewer.

## Layout

The layout is built in `layout.py` of the module (`exploration/common/skid_rerun/python/skid_rerun`). `~layout`
(`SKID_RERUN_LAYOUT`): `columns` (default) = Team map | robot1 / robot2 / robot3 maps stacked | chase views, plots
row below; `tabs` = Team map and robot maps as tabs on the left, chase views right.

| Where | View | What |
|---|---|---|
| left | Team map (`/server`) | every robot's own map (`/<robot>/skid/map_updates`, `~map_update_topic`: the keyframe adapter's local-frame map stream, voxelized to 0.4 m, new voxels every 2 s of simulated time) in that robot's own local frame, so at the start all maps sit at (0, 0, 0), one colour per robot (Scout orange, ANYmal C green, drone blue). The frames are placed by one robot's own merge (`~team_estimate`, `SKID_RERUN_TEAM_ESTIMATE`, default robot1): its `/<robot>/skid/map_merge/state` (`~merge_state_topic`; anchor = that robot, `transforms_common_from_local[i]` = T(robot/map <- aligned_robots[i]/map)). A teammate it holds moves to that pose in 1.5 s of simulated time (eased); the estimating robot stays; every later state with changed transforms (a re-optimisation of its frames) moves them again, and a teammate it no longer holds goes back to the origin (`python/skid_rerun/team.py`). Maps of placed robots take one group colour (violet). Trajectories (odometry trail, in the local frame) and the robot models 3x with their labels. No pose graph (no live source yet). |
| middle | robotN map (`/<robot>_map`) | robotN's own map only, in its own frame (no teammates), followed by a camera like the chase view but further back and higher (`~map_chase` = [16, 20, 4] m): its trajectory, its model 3x, GBPlanner 3's frontiers (the global graph's frontier vertices, red, no gain text), its planned path (`gbplanner/planned_path`) and goal (the path's end, white), and its GBPlanner markers live (`/<robot>/vis/...`, `~planner_ns`, every `~planner_period_s` = 1 s, at most `~planner_max_segments` = 4000 edges per namespace; `python/skid_rerun/markers.py`): `planning_graph` (local RRG), `planning_global_graph`, `best_planning_paths`, `planning_global_path`. Analysis layers, hidden at start (eye icon in the blueprint panel): graph vertices, volumetric gains, no-gain zones, planning failures, shortest paths, projected graph, frame axes. |
| right column | one chase view per robot | Gazebo's scene mesh (AEDE `campus`, `tunnel`, `indoor`, and `mine`; converted once, below), that robot's traversability (CUTE's `gbplanner/travel_map`: cost <= 0.3 green, <= 0.4 orange, above red; ART Planner's `art_planner/map`: >= 0.7 green, >= 0.3 orange; a drone: its own map from aerial navigation, occupied voxels red and observed ground green, `aerial/occupied_cloud` and `aerial/ground_cloud`), its planned path (GBPlanner 3's `gbplanner/planned_path`, the drone's `aerial/planned_path`; purple), its driven trail (light blue) and its URDF model, links posed from TF at about 14 Hz (the ANYmal's legs move; the drone's URDF is a box, so a quadrotor is drawn around it). The view looks through a camera entity `/world/<robot>/local/chase` that follows the robot: behind it along its heading (smoothed), above it and looking a little ahead of it (node parameters `~chase/ground` = [5, 3.5, 2] m behind, above, ahead; `~chase/drone` = [7, 5, 2]), raised above the highest part of the scene mesh near the camera so that it is never inside a wall or a roof. These views use the robot's start pose in the world (from Gazebo's model states, once), as a display; the Team and robot maps never do. |
| bottom | plots | RSSI per robot (`<robot>/rf_arrival_sample`) with the -40 dBm hold level; events (guidance on/off from `<robot>/gradient_only_premerge_active`, hold on/off from `<robot>/rf_arrival_hold`, `joined_team` from `<robot>/coop/joined`, `post_join_guidance_ended` from `<run folder>/<robot>_rssi_inlet.jsonl`; from every robot's merge state: `merge_accepted` when it first holds a frame for a teammate, `merge_rejected` when it drops one or its rejected-alignment count grows, `verified_joint_map` when the Team map's robot holds every teammate), plotted one lane per kind (the legend names the lane) with the point in the robot's colour, and listed in the Event log view (`/events`, also the Team map placements); speed and distance per robot (its odometry); real-time factor (simulated over wall seconds, every 5 s of wall time) |

## Environment

rerun-sdk needs Python >= 3.10 (Noetic has 3.8). `exploration/scripts/setup/setup_rerun.sh` makes a uv-managed CPython 3.12
environment with `requirements.txt` (rerun-sdk 0.46.1, all pinned); rospy and the messages come from the sourced
workspace's `PYTHONPATH`. The exploration image (`docker/run.sh --exploration`) has it at `/opt/skid_rerun`.

```bash
SKID_RERUN_ENV=/opt/skid_rerun bash exploration/scripts/setup/setup_rerun.sh
SKID_RERUN=true SKID_RERUN_PYTHON=/opt/skid_rerun/python SKID_CONFIG=skidpp STOP=400 exploration/scripts/run_scene.sh
```

| Variable | Meaning |
|---|---|
| `SKID_RERUN` | `true` starts the logger with the run (default `false` = no logger) |
| `SKID_RERUN_PYTHON` | its interpreter (default `/opt/skid_rerun/bin/python`) |
| `SKID_RERUN_CONNECT` | also stream to this viewer, e.g. `rerun+http://127.0.0.1:9876/proxy` (default: the recording only) |
| `SKID_RERUN_CACHE` | converted meshes (default `/skidpp_outputs/rerun_cache`) |
| `SKID_RERUN_SCENE_MESH` | another scene mesh for the chase views (default the scene's own, named beside its world in the scene's launch file: `campus`, `mine`, `indoor`, `tunnel`; none elsewhere) |

Meshes: Rerun does not read COLLADA. Every mesh a URDF names is converted once with trimesh to `.glb` in
`SKID_RERUN_CACHE`, keyed by file name, size, modification time and scale (`models.py` of the module); later
runs read the cache. The scene mesh (Campus: a 400 MB `.dae`) is decimated by vertex clustering (0.6 m cells, no
textures) in a background thread: about 3 minutes and 20 GB of memory the first time (Campus, 0.76 M faces, 27 MB), then nothing.
`mine` is closed, so its mesh is shown without the ceiling and with walls up to 2.5 m (`~scene_mesh_cut_m`;
0 = the whole mesh), in 0.3 m cells (`mine_three.launch`).

## Viewer

The viewer must be the version of the SDK (0.46.1). On the desktop, in its own environment `<venv>`:

```bash
uv venv --python 3.12 <venv>
uv pip install --python <venv>/bin/python rerun-sdk==0.46.1
<venv>/bin/rerun <run folder>/skid.rrd      # a recording, finished or growing
<venv>/bin/rerun                                # live: listens on port 9876
```

Live: start the viewer first, then the run with `SKID_RERUN_CONNECT=rerun+http://<viewer host>:9876/proxy`. With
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
DISPLAY=:46 <venv>/bin/rerun --port 9877 --memory-limit 8GB --window-size 1920x1080
nvidia-smi --query-compute-apps=pid,process_name --format=csv    # the rerun process must be listed
```

If `nvidia-smi` fails inside the container ("Failed to initialize NVML"), the container has lost its GPU devices
(Gazebo's GPU LiDAR then stalls too); restart the container. Experiments that are timed: leave `SKID_RERUN_CONNECT`
empty (the recording only) and open the `.rrd` afterwards. Rate limits that keep the simulation's speed (node parameters, `launch/rerun.launch`): maps every
`~map_period_s` (2 s), traversability every `~traversability_period_s` (1 s), robot pose every `~pose_period_s`
(0.1 s), link poses every `~link_period_s` (0.07 s), all of simulated time.

## Tests

The modules of `skid_rerun` are in `exploration/common/skid_rerun/python/skid_rerun`, one copy for ROS 1 and ROS 2,
with their tests in `exploration/common/skid_rerun/test`. They need only numpy and run with the system Python:
`frames.py` (transforms, the merge animation), `colors.py` (robot and group colours), `models.py` (URDF, mesh cache,
decimation), `grids.py` (grid maps, voxels, point clouds), `tf_tree.py`, `team.py` (Team map placement from one
robot's merge state, merge events), `markers.py` (GBPlanner MarkerArrays, frontiers). `test_layout.py` needs
rerun-sdk (skipped without it).

Smoke run without a simulation (synthetic publishers: three robots, map updates, robot1's merge state at 8, 12 and
20 s, GBPlanner markers; writes a `.rrd`, opens no viewer), in the exploration container with the Rerun
environment under `/skidpp_outputs/rerun_env`: `test/smoke/run_smoke.sh`.

```bash
catkin build skid_rerun --catkin-make-args run_tests && catkin_test_results build/skid_rerun   # ROS 1
colcon test --packages-select skid_rerun && colcon test-result --verbose                         # ROS 2
```
