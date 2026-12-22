# Campus (Gazebo, ROS 1 Noetic)

AEDE's outdoor campus with the source stack's heterogeneous fleet (Scout + CUTE, ANYmal C + GBPlanner 3 + ART under tbai,
drone + aerial GBPlanner 3), each robot with its own SKiD-SLAM map fusion and no central server.
**Status: sources and build only; no bringup yet** (TODO below).

## Build

```bash
# sources of this environment only: its submodules, its patch set, AEDE scenes (~1 GB once);
# a second run changes nothing
exploration/scripts/setup.sh --env campus-ros1
# image (Gazebo, the fleet's build dependencies, GTSAM 4.0)
docker build --target base -f exploration/docker/Dockerfile.noetic -t sspp-explore:noetic exploration/docker
# container: the repository at the same path (git worktrees and submodules keep working), workspace inside
docker run -d --name sspp-explore-dev --init --net=host -v "$PWD:$PWD" sspp-explore:noetic
docker exec sspp-explore-dev bash -c "SSPP_FETCH_ASSETS=0 SSPP_WS=/sspp_ws $PWD/exploration/scripts/setup.sh --env campus-ros1 && \
  cd /sspp_ws && nice -n 19 catkin build -j4 -p2"
# ANYmal C walking (tbai, conda, ~9 GB, 40-60 min), outside the catkin tree; then setup.sh links its messages
docker exec sspp-explore-dev bash -c "$PWD/exploration/scripts/setup_tbai.sh"
```

`--env` is required and has no default. `campus-ros1` uses: art_planner, aede, ugv_gazebo_sim,
livox_laser_simulation, champ, champ_robots, husky, yocs_velocity_smoother, CUTE-Planner; patch set
`patches/{aede,art_planner,champ,husky,livox_laser_simulation,ugv_gazebo_sim}.patch`, and on CUTE-Planner's
**ROS 1** GBPlanner 3 tree CUTE's own patch followed by `patches/after_cute/gbplanner_ros*.patch`. No other
environment's submodules or trees are touched: SKiD-SLAM#'s MarsLab (ROS 2) uses only CUTE-Planner's own ROS 2
patch and never gets `after_cute/`. A new environment adds its own case in `setup.sh`.

The workspace never links the repository root, and setup writes no marker files (CATKIN_IGNORE) into the
submodules. `SSPP_WS` gets links to exactly this environment's packages, so other branches' packages (e.g.
SKiD-SLAM#'s ament packages under `exploration/envs/`) never enter it:

| `src/` link | Source |
|---|---|
| `SKiD-SLAM/{ros1,core,thirdparty}` | SKiD-SLAM's ros1 package, with `core/` and the root `thirdparty/` beside it (ros1 reaches `../core`, core reaches `../thirdparty`; the root `thirdparty/` keeps its CATKIN_IGNORE) |
| `exploration/{aede,champ,champ_robots,livox_laser_simulation,ugv_gazebo_sim,yocs_velocity_smoother}` | the whole submodule |
| `exploration/husky_description` | only Husky's description |
| `exploration/{art_planner,art_planner_ros,art_planner_msgs,ode}` | ART Planner without the learned motion cost |
| `cute_planner` | `CUTE-Planner/ros1/src` (GBPlanner 3 + CUTE, as the source stack links it); CUTE-Planner's root gets no marker |
| `exploration/envs_common_ros1`, `exploration/campus_ros1` | our ROS 1 packages in `envs/common/ros1` (once it exists) and this folder |
| `tbai_ros_msgs` | tbai's messages, when `setup_tbai.sh` has been run |

Checked on a test workspace: 84 catkin packages, no duplicate names.

The Dockerfile lives in
`exploration/docker/`, not in the root `docker/`: everything exploration needs stays in `exploration/`, so the
merge into SKiD-SLAM `main` is one folder and the root stays as on `main`.

## TODO: ROS 1 bringup

1. Bring the robot-side the source stack packages over (table below) into `envs/common/ros1/`; the campus-specific files
   (world, scene and fleet YAML, spawn poses) into this folder. Keep the source stack's options and defaults.
2. `skid_hardware/generated`: the ANYmal C model generated from the source stack's assets (`setup_anymal_c.py`); add
   it to `setup.sh` behind a variable.
3. Per robot, one launch: Gazebo spawn → odometry (the source stack's FAST-LIO / PLIO adapters) → SKiD-SLAM `mapFusion`
   (M1: InLiER + Commerge registration) → planner (CUTE / GBPlanner 3 + ART / aerial GBPlanner 3) → local planner
   and path follower. One world launch for Gazebo and the RF link model.
4. Frames: each robot uses its own `mapFusion` transforms for teammates (no `transforms_common_from_local` from a
   frame manager); GT only for evaluation.
5. Cooperative stage: replace the central relay `gbplanner_coop_team.py` with a per-robot peer-to-peer exchange of
   known volume / pose / speed, limited by the link model (`skid_rf_sim` RSSI, range and byte budget); rule 2
   behind `envs/common/allocation/`.
6. RSSI rendezvous before the first alignment (`skid_rendezvous`, GBPlanner RSSI guidance), driven by the
   robot's own link estimates.
7. Image: VirtualGL (the source stack's `vglrun-env.sh`) for headless Gazebo; Rerun environment (`skid_rerun`
   requirements); a distinct ROS master port (not 11311) per run.
8. Check: three robots, seed 103, 900 s, no stall or fall; team volume vs the source stack ours (35.1k m³); join times.

## the source stack ROS 1 pieces → here

| the source stack (`ros1/`) | Decision |
|---|---|
| `robot/skid_hardware` (models, sensors, per-platform settings) | copy into envs/common |
| `robot/skid_tbai` (ANYmal C glue inside Gazebo) | copy into envs/common |
| `robot/aerial/skid_aerial_control`, `skid_aerial_navigation` | copy into envs/common |
| `robot/skid_energy` (Scout power / battery) | copy into envs/common (optional, later) |
| `server/skid_exploration` robot side: `launch/include/robot.launch`, `gbplanner*.launch`, `art_nav.launch`; GBPlanner / ART / aerial bridges, elevation map, travel fill, way back; odometry adapters (`fastlio_*`, `plio_*`, `odom_z_shift`, `gt_odom_bridge`), `twist_stamped_to_twist`, `finite_waypoint_guard`, `world_offset_adapter` | copy into envs/common (per-robot launch) |
| `server/skid_exploration` campus files: `worlds/campus*.world`, `config/scenes/campus.yaml`, `config/fleets/heterogeneous.yaml`, `spawn_three_official_scouts.py` | copy into envs/gazebo/campus/ros1 |
| `server/communication/skid_rf_sim` (free-space RSSI; Sionna RT optional) | copy into envs/common as the link model (RSSI per directed link); Sionna later |
| `server/communication/skid_rendezvous` (RSSI-gradient rendezvous, planner inlet) | copy into envs/common (runs per robot); its inlet takes `rf_arrival_state.h` / `rssi_viewpoint_scoring.h` from `envs/common/rendezvous` instead of a TARE tree |
| `server/skid_rerun` | copy into envs/common; add Team map / robot1..3 tabs with each robot's own view and frontiers |
| `server/merge/skid_keyframe` (keyframe adapter, Commerge++ server, verification) | replace by SKiD-SLAM mapFusion (per-robot InLiER + Commerge registration, M1) |
| `server/merge/skid_msgs` (map frame manager, fleet map accumulator) | replace by SKiD-SLAM mapFusion (its transforms and fused map) |
| `frame_contract_relay`, `pose_reference_transform`, `gravity_frame_transform` (frames from the central merge) | replace by SKiD-SLAM mapFusion frames |
| `kiss_odom.py` (server-side odometry for the merge) | replace by SKiD-SLAM mapFusion (per-robot keyframes) |
| `gbplanner_coop_team.py` (central relay of coop data) | drop (central server); new P2P exchange (TODO 5) |
| `experiment.launch`, `fixed_anchor_*_three.launch` (one central launch) | drop (central server); per-robot launches (TODO 3) |
| `server/allocation/*` (M-TARE / MUI-TARE, HEHA, TARE team planner, ground graph, `skid_msgs`) and the TARE / HEHA thirdparty with their patches | drop: baselines, they stay in the source stack for the comparison |
| visual helpers: `initial_gt_odom_visualizer`, `robot_name_labels`, `fixed_radio_display` | drop (central server); Rerun covers them |
| `tools/scene_runs` (`run_scene.sh`, configs, reports) | later: a run script here with the same option style |
