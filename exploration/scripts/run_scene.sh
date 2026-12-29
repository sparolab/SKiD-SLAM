#!/bin/bash
# One run of a scene (three robots; four with SKID_FLEET=heterogeneous_four) (ROS 1 Noetic), SKiD-SLAM++.
# Copied from the source stack (ros1/tools/scene_runs/run_scene.sh) with the same SKID_* variables, slots, STOP,
# gt_logger and Rerun. Changed: the launch (skidpp_campus campus_three.launch: no merge server, no coop relay, each
# robot's own RSSI controller), the paths of this repository (exploration/), the workspace (/skidpp_ws), the outputs
# (/skidpp_outputs) and the scenes (campus, mine, indoor, tunnel). No window is ever opened: the run is headless (X display :98).
#
#   SKID_CONFIG=skidpp T=10000 DLIM=10000 STOP=900 exploration/scripts/run_scene.sh
#
# SKID_WS       catkin workspace built by exploration/scripts/setup.sh (default /skidpp_ws)
# SKID_OUTPUTS  run directories (default /skidpp_outputs)
#
# Below: the source stack's list of options. Those of the merge server, the coop relay, HEHA, MUI-TARE, M-TARE and TARE
# have no effect here (their nodes are not launched).
#
# SKID_SCENE   campus | tunnel | indoor | mine | military_fortress | travel_hill | small_maze | forest | urban_street
# SKID_FLEET   heterogeneous (Mine: Scout/OS1, Husky/Avia, drone/Mid-360;
#             elsewhere ANYmal C/Avia instead of Husky) | scouts | heterogeneous_four (heterogeneous + a second
#             Scout/OS1 as robot4; campus). The fleet file gives the team size (SKID_ROBOT_COUNT) and each robot's type
# SKID_AFFINITY selected from platforms: heterogeneous=inlier, all Scout=solid
# T           task time limit passed to the controller, s (default 180)
# SKID_BATTERY=on|off  (default off) the Scout's battery model (skid_energy): return to the start at a low charge. Its values
#             are provisional and it reads the simulator's state
# STOP        optional automatic stop this many simulated seconds after the start of the run (default: disabled). The run
#             starts when every robot is in the simulator and the ANYmal stands (/skid_exploration/start_s)
# DLIM        task distance limit, m (scene profile, else 150)
# BAG=1       record a diagnostic rosbag of $BAG_ROBOT (default robot2)
# SKID_RERUN=true  live Rerun visualizer (default false = none; envs/common/ros1/skid_rerun/README.md): server map view
#             with the merge animation, a chase view per robot, RSSI and event plots; recording <run folder>/skid.rrd.
#             SKID_RERUN_PYTHON its interpreter (default /opt/skid_rerun/bin/python; scripts/setup_rerun.sh with
#             SKID_RERUN_ENV), SKID_RERUN_CONNECT a viewer to stream to (default none = record only;
#             the viewer needs the GPU), SKID_RERUN_CACHE converted
#             meshes (default /skidpp_outputs/rerun_cache)
# SKID_DISPLAY   explicit X display override (:98 for headless screenshots)
# SKID_VGL=0   render Gazebo sensors without VirtualGL
# SKID_IMU_MODEL=velocities|pose_steps  (default velocities = as before) what the simulated IMU of the LiDAR-inertial
#                odometry measures from. velocities: the physics engine's, which contain its contact corrections: a Scout
#                turning on uneven rock is shown up to 33 deg of rotation in 1 s that never happens. pose_steps: the
#                link's pose at every physics step (skid_hardware/imu_pose_model.h). Same rate, same noise, every robot.
#                Runs with different values are not comparable. SKID_IMU_FROM_POSE is another, faulty option (KNOWN_ISSUES)
# SKID_OS1_GPU=true  OS1 GPU ray sensor (default); Livox CSV sensors remain CPU
# SKID_SIM_RTF_MAX=F  cap the simulation at F x real time (Gazebo's max_update_rate; set_sim_rtf.py writes it when the
#                    simulator answers, reads it back and writes it again until it has held: one write at start-up
#                    can be undone. <run folder>/sim_rtf.log: every write and loss, and the line "in force";
#                    exit_reason.txt: the cap read back when the run ends. 0 = no cap). Default 0.2 for three robots that all carry the GPU OS1, otherwise 0. Reason: Gazebo
#                    does not wait for its GPU LiDARs. Three GPU OS1 robots alone ran at 0.58 x real time with LiDAR and
#                    odometry at 4 Hz of simulated time instead of 10 Hz, and the RSSI node then refuses nearly every
#                    RF sample (no receiver pose within its 0.25 s tolerance), so the RSSI guidance has no input. A
#                    fleet with a CPU Livox sensor runs at 0.13-0.25 x by itself and keeps 10 Hz
# SKID_RF_MODEL=distance_only  required: only 3D antenna distance changes RSSI
# SKID_RELAY_LINK_MODE=ideal|rssi  inter-robot link of the relay (default ideal: every message delivered). rssi: a link is up
#                    while the distance_only RSSI is >= SKID_RELAY_THRESHOLD_DBM (default -70 dBm, 124.6 m free space);
#                    held while down, dropped after 30 s; <run folder>/link_drops.csv (every drop), link_state.csv
# SKID_COOP_IDLE_ROUND=on|off  (default off) a robot with no assignment for 10 s whose map grew since the last
#                    round starts a CBBA round itself, at most one per 5 s (without it: rounds only on join,
#                    give-back, a teammate's newer round or parting from a meeting)
# SKID_MEET=off|periodic  planned meetings (needs SKID_COOP_CBBA=on): the team agrees its next meeting (P, t_meet =
#                    now + SKID_MEET_MAX_GAP_S, default 360 s) at each meeting; bundles must be back at P by t_meet.
#                    Meant with SKID_RELAY_LINK_MODE=rssi; keep SKID_ROBOT_GRAPH_NOISE=marginal to log the transform
#                    covariance (skid_merge log) for the later uncertainty rule
# SKID_LIO_BACKEND=gt|fastlio|kissicp|kissimu  robot odometry (default gt: Gazebo ground truth). fastlio: FAST-LIO on the
#             robot's LiDAR + IMU; kissicp: KISS-ICP on its LiDAR (needs kiss-icp in SKID_KISS_PYTHONPATH, default
#             /skidpp_ws/pydeps). Same topics/frames for all (skid_exploration/launch/include/lio_backend.launch).
#             SKID_R<n>_LIO_BACKEND overrides it per robot. kissimu: KISS-IMU online (kiss_imu_ros1 in the
#             workspace, the KISS-IMU repository at KISS_IMU_ROOT, default /kiss, its python deps at
#             SKID_KISSIMU_PYTHONPATH, default /kiss/.pydeps38, config configs/sim/<sensor>.yaml). A bad value or a
#             missing backend (fastlio: no built fastlio_mapping in SKID_WS) exits 2. The value each launched robot
#             gets is exported as SKID_R<n>_LIO_BACKEND, so scene_profile_env.txt records it.
#             SKID_R2_LIO_BACKEND=bievr (robot2 = ANYmal only, avia LiDAR; OPTIONAL, default stays fastlio): BIEVR-LIO
#             (ethz-asl/BIEVR-LIO c604b70, LiDAR + IMU) instead of FAST-LIO, same topics/frames after it
#             (lio_backend.launch, envs/common/ros1/bievr_lio_ros1/README.md). Needs the built node
#             (SKID_WS/devel/lib/bievr_lio_ros1/process_topics; the package is skipped in a build without the prefix
#             of scripts/setup_bievr_lio.sh) and bievr_lio_ros1/config/bievr_<sensor>.yaml + params.yaml
#             (SKID_BIEVR_SENSOR_CONFIG / SKID_BIEVR_PARAMS name other files). Anything missing, or bievr for another
#             robot, exits 2. launch.log gets "EVENT bievr_init_ok" or, when BIEVR-LIO does not initialise on the
#             standing robot, "EVENT bievr_init_not_standstill" / "EVENT bievr_init_timeout" and the run ends
#             (required node, exit code 3). SKID_R2_RELEVEL=on works on top.
#             Removed 2026-12-22: the value fastlio_hf (FAST-LIO + Holistic Fusion on the ANYmal) and every SKID_HF_*
#             variable. fastlio_hf exits 2 ("removed 2026-12-22 (Holistic Fusion); use fastlio"); a SKID_HF_* variable
#             that is still set is named in a warning and has no effect.
# SKID_MEET_WAYS_ONLY / SKID_MEET_TIMEBOX / SKID_MEET_REFILL / SKID_MEET_WINDOW / SKID_MEET_NEAR / SKID_MEET_COPRESENCE=on|off  (default off; need
#                    SKID_MEET=periodic) meeting rules R1-R4 (core params.hpp): R1 bundle feasibility by ways only (no
#                    predicted mapping time); R2 go to P only at the latest departure; R3 no assignment with time left
#                    starts a round; R4 arrival counts from t_meet - 60 s, a gathering robot far from P is steered back;
#                    R5 the next meeting's candidates always include the 2 region centres nearest to P
# SKID_SLOT=N  run beside other slots: own ROS/Gazebo ports, outputs/LAST_RUN_N, stops only its own processes
# SKID_MASTER_PORT=N  (default unset = the slot's own master, as before) start no ROS master: attach to the one already
#             listening on 127.0.0.1:N, so the caller's rostopic / RViz see the run (set by
#             `roslaunch skid_slam run.launch mode:=exploration`, ros1/scripts/run_mode.py). Gazebo keeps the slot's
#             port. The master must answer and be fresh (runtime_guard.py fresh-master: no parameters besides
#             roslaunch's own, no publishing node besides /rosout; SKID_MASTER_ALLOW = extra names to accept), else
#             exit 2. The cleanup is unchanged: it stops only processes carrying this run's SKID_SCENE_RUN_ID, never
#             the caller's master, rosout or viewers.
# SKID_SOLO=robotN  only that robot of the fleet, with its own settings and start pose (campus_three.launch); for short
#             single-robot comparisons before any merge. Default: the whole fleet
# SKID_GAZEBO_SEED=N  Gazebo and native TARE selection seed (default 103)
# SKID_INDEPENDENT_RSSI=true  receiver-local RSSI + TARE (default in small_maze)
# SKID_REFERENCE_SCENE=mine|campus  copy that scene's experimental settings; small_maze defaults to mine
# SKID_REG_LOG=0  disable concise live registration output (default: enabled)
# SKID_MTARE_COOPERATIVE=true  enable the experimental cooperative handoff
# SKID_TEAM_PLANNER=heha  HEHA (skid_heha) plans the robots in SKID_HEHA_ROBOTS (default robot1,robot2) instead of M-TARE
# SKID_HEHA_PREMERGE=heha|rssi  with SKID_TEAM_PLANNER=heha: what a HEHA robot does before Commerge aligns it.
#                            heha (default): its own HEHA (HEHA-Unknown). rssi: our RSSI-gradient rendezvous as in
#                            the M-TARE condition, HEHA (team) after it (HEHA + Ours). Sets
#                            SKID_INDEPENDENT_RSSI=false and SKID_MTARE_COOPERATIVE=false. With rssi a HEHA robot may
#                            also run SKID_R<n>_PLANNER=gbplanner|cute before the merge (configs/heha_ours.env)
# SKID_HEHA_START_HEIGHT=0.35|<m>  HEHA robots: height tolerance of the start cells, m: the terrain surfaces within 0.3 m
#                            of a robot at most this far above or below its floor seed its free cells (HEHA's 0.3 m
#                            cells store a mean height, merges can be ~0.15 m off in z; default 0.35; 0.2 = the
#                            behaviour before, HEHA's constant)
# SKID_HEHA_MASK_TEAMMATES=on|off  HEHA robots: drop the scan points on teammates (a box around each teammate whose pose
#                            is known in the team frame) before the team HEHA maps them, live and in the keyframes
#                            replayed at the merge (default on; off = the behaviour before)
# SKID_MTARE_KEEP_DRIVEN_EDGES=on|off  M-TARE: keep the edges of each robot's own driven track (odometry points
#                            snapped to roadmap nodes within 0.8 m, else a track node every 1.5 m) in its validated
#                            roadmap; the re-certification of the local horizon no longer erases the route a robot
#                            drove, so a robot that drove into a pocket can be routed back out (default on; off = the
#                            behaviour before)
# SKID_MTARE_CELL_FRONTIER_MIN=tare|<n>  M-TARE: a cell of the shared grid counts as EXPLORING only with at least n
#                            shared 3-D frontier voxels, else COVERED (tare = the robots' TARE frontier minimum
#                            kMinAddFrontierPointNum; default tare; 0 = the
#                            behaviour before: closed only at zero frontier voxels)
# SKID_MTARE_DEFER_BLACKLIST_COUNT=<n>  M-TARE: after n no-progress deferrals of a cell for a robot (no route progress,
#                            insufficient observed voxel growth, reschedule for no observation progress / back and
#                            forth; one per stall episode, 15 s apart), the cell is not given to that robot again;
#                            other robots can still get it; given back if its frontier count reaches 2 x (then) + 20;
#                            logged as defer_blacklist (default 3; 0 = the behaviour before)
# SKID_MTARE_UNASSIGNED_FALLBACK=true|false  M-TARE: a cell a robot's validated roadmap has no node in costs the
#                            roadmap path to the node nearest its centre + the straight line + kCellToCellDistanceOffset
#                            (upstream M-TARE's fallback); the robot is routed to that node (default true; false = the
#                            behaviour before: infinite, never assigned to that robot)
# SKID_MTARE_DEFER_BLACKLIST_GUARD=true|false  M-TARE: a robot's blacklisted cells are masked only while it keeps another
#                            reachable cell, else suspended that cycle; checked recovery skips them (default true;
#                            false = the behaviour before)
# SKID_HEHA_GUIDE_UNTIL_TEAM_JOINED=on|off  with SKID_HEHA_PREMERGE=rssi: a robot in the team HEHA keeps the rendezvous
#                            waypoint while its RSSI inlet guides it after its join (SKID_RSSI_GUIDE_UNTIL_TEAM_JOINED:
#                            until every robot has joined or it reaches the hold level), HEHA's after that (default on;
#                            off = the behaviour before: HEHA's waypoints from the robot's join on)
# SKID_TEAM_PLANNER=mui-tare  MUI-TARE baseline (re-implemented): native TARE per robot, AutoMerge-style region
#                            selection, active verification of an overlap before it is merged, M-TARE after the
#                            merge. Sets SKID_MERGE_SELECTION=automerge and SKID_MTARE_COOPERATIVE=true, RSSI
#                            guidance off. Constants: skid_active_merge/config. Compare with SKID_FLEET=scouts.
# SKID_MERGE_SERVER=commerge|commergepp_inlier|gt  merge server (default commerge). gt: the relative poses from the
#                            simulator, no registration (the oracle; configs/active_merge_oracle.env). Not with
#                            SKID_MERGE_VERIFY=on, SKID_ACTIVE_MERGE=on or SKID_MERGE_SELECTION=automerge
#                            SKiD-SLAM++: gt (and SKID_COOP_FRAMES=gt) is refused: no gt merge node yet (see the
#                            gt-oracle refusal block below)
# SKID_MEET_DIRECT=on|off      SKiD-SLAM++ merge worker (core/commergepp/commergepp_meet.py): at a meeting (both robots
#                            standing, both anchor levels >= SKID_ARRIVAL_DBM within 10 s) anchors every 5 m on the
#                            last 20 m of the source robot's own keyframes replace Commerge's region selection for
#                            that pair, once per meeting (re-armed after 2 m); registration (InLiER), the guided dense
#                            check, PCM and the join rule as before. Needs the guided checks (skid_merge guided:=true).
#                            Default off = the behaviour before.
# SKID_MATE_ARRIVAL_LEVEL=on|off  SKiD-SLAM++ skid_merge: a teammate's arrival message (skid/mate_anchor_level, the
#                            waits of rssi_planner_inlet) carries the level the teammate's own arrival rule read (a
#                            drone's at the reference antenna height) instead of its measured level; SKID_MEET_DIRECT=on
#                            implies it. Default off = the behaviour before.
# SKID_MERGE_MIN_AREA=<n>     SKiD-SLAM++ merge worker: the smallest bounding box (keyframes x keyframes) a region of
#                            affinity cells needs (default 6 = Commerge's own; the worker's config is not edited). Both
#                            the selection of closed regions and the hold gate use it (B10_REPLAY.md)
# SKID_CROSS_LEVEL_GATE=on|off SKiD-SLAM++ merge worker (core/commergepp/commergepp_worker.py): a registration
#                            hypothesis whose robot-frame transform tilts more than 1 deg (the map frames are
#                            gravity-level, so a true one turns only about the vertical) is dropped before Commerge++'s
#                            pool and the SKiD back end's PCM ("level_rejected" event). Default off = the behaviour
#                            before.
# SKID_CROSS_CONTRADICTION=on|off SKiD-SLAM++ merge worker (core/commergepp/commergepp_contradiction.py): in the dense check of a
#                            registration between robots, the share of points that one robot puts where the other one looked
#                            through (less than 5 % in both directions) decides instead of the limit on the GICP error per inlier
#                            (0.5); with fewer than 500 compared points in one direction that limit must hold as well. All other
#                            checks stay. Default off = the limit alone, as before.
# SKID_HOLD_TILE_LOG=on|off    SKiD-SLAM++ merge worker (core/commergepp/commergepp_worker.py): a "hold_tile" event in
#                            <run>/skid_merge events whenever what the hold gate sees in a tile a robot is still in
#                            changes: max affinity, cells >= threshold, regions with rows / columns, left / standing
#                            flags, held, skip reason (default off; logging only, the selection is unchanged)
# SKID_MERGE_SELECTION=commerge|automerge  region selection of the merge server (default commerge); automerge:
#                            AutoMerge-style selection on the SOLiD affinity, the whole selected region exchanged
# SKID_MERGE_RSSI_GATE=off|on  RSSI gate of the merge server (default off), for both selections: a keyframe pair is
#                            not a candidate when the robot-to-robot RSSI and the robots' own odometry prove its
#                            places to be farther apart than 50 m
# SKID_ACTIVE_MERGE=off|on    MUI-TARE's active merging as a separate choice (default off; on with
#                            SKID_TEAM_PLANNER=mui-tare): a registration reaches the map merger only when the overlap's
#                            inner connection is strong enough; a weaker overlap is first verified by driving one robot
#                            of the pair to it and along the other robot's key poses. Works with both selections
#                            (commerge: the selected region stands in for the matched sequence, skid_active_merge/README.md)
# SKID_PREMERGE_EXPLORE=tare|rssi|ours what a robot does before the merge while no active merging drives it (default rssi;
#                            tare with SKID_TEAM_PLANNER=mui-tare). tare: native TARE without RSSI guidance (sets
#                            SKID_RSSI_CUE_MIX=false). rssi: TARE under our RSSI-gradient rendezvous as in the
#                            M-TARE condition; SKID_TEAM_PLANNER=mui-tare SKID_PREMERGE_EXPLORE=rssi is "MUI-TARE + Ours"
#                            ours (with SKID_MTARE_COOPERATIVE=true and robots on gbplanner/cute): each such robot
#                            explores with its own planner as in configs/ours.env, TARE runs beside it from the start
#                            only to hold the map and graph M-TARE's handoff takes over (its waypoints unused), and
#                            M-TARE plans after the merge ("MUI-TARE + Ours", configs/active_merge_ours.env; tare and rssi
#                            = the behaviour before)
# SKID_PLANNER=gbplanner|cute  exploration planner of every ground robot: gbplanner = GBPlanner 3,
#                            cute = GBPlanner 3 + CUTE traversability. Each such robot explores on its own. No
#                            default: this tree has no TARE planner (the source stack's default, also the meaning of
#                            an unset variable), so a launched robot whose planner resolves to tare stops the run with
#                            one line (load_scene_profile.py). A drone needs its own SKID_R<n>_PLANNER=gbplanner (see
#                            below); Commerge merges as usual (not with SKID_INDEPENDENT_RSSI=true)
# SKID_R<n>_PLANNER           the same for robot n only (overrides SKID_PLANNER)
# SKID_RSSI_GBPLANNER=true    RSSI guidance inside GBPlanner 3 / CUTE (default false = the planner alone): the RSSI cue
#                            weights the planner's local path choice and its global frontier choice as it weights
#                            TARE's, and the robot holds at the anchor (SKID_ARRIVAL_DBM, SKID_TOUCH_DBM)
# SKID_RSSI_ANCHOR_ESTIMATE=true  the RSSI node also publishes where the anchor is, fitted to the robot's own RSSI samples
#                            (/<robot>/rssi_anchor_estimate); with SKID_RSSI_GBPLANNER the planner steers to it (default false)
# SKID_RSSI_GUIDE_UNTIL_TEAM_JOINED=true  a joined GBPlanner 3 / CUTE robot keeps the anchor cue until the whole team
#                            has joined or its RSSI reaches the hold level (default true; false = the behaviour before:
#                            the cue stops at the robot's own join)
# SKID_WHOLE_TEAM_RENDEZVOUS=true  with SKID_RSSI_GBPLANNER and SKID_GB_COOP: after a partial join a robot keeps the anchor
#                            guidance until its own merge holds the whole team (paths toward the anchor stay eligible,
#                            the anchor side is exempt from the coop rules; with no such path it drives to its own anchor
#                            estimate), holds at the hold level until then or SKID_WHOLE_TEAM_MAX_WAIT_S (default 200 s,
#                            derivation in configs/skidpp.env), keeping SKID_WHOLE_TEAM_SPACING_M (default 2.0; 0 = off)
#                            from joined teammates, and never returns by itself (default false = the behaviour before)
# SKID_WHOLE_TEAM_WAIT=explore|hold  with SKID_WHOLE_TEAM_RENDEZVOUS=true: how a robot held at the hold level waits,
#                            before or after its join (default explore: nearby trips bounded by a 45 s return on the
#                            known way back, the arrival judge paused; robots not joined to each other stand 25 s, then
#                            move one at a time; 200 s limit also before the join, then normal exploration with comebacks;
#                            hold = the behaviour before: standing hold.
#                            Development selector for the before/after comparison: hold goes, or becomes test-only, once
#                            explore has proven out)
# SKID_WAIT_MAP_SNAPSHOTS=true  with SKID_WHOLE_TEAM_WAIT=explore: the planner map of a waiting robot is saved at
#                            wait_start, wait_turn_back and wait_release (<= 12 per robot, <run>/wait_maps; logging only;
#                            default false = none)
# SKID_KEYFRAME_RECORDER=on|off  with SKID_KEYFRAME_DUMP=on and no merge pipeline (independent robots without Commerge,
#                            e.g. HEHA-Oracle): the keyframe adapters run alone and only record the dumps (default on;
#                            off = the behaviour before: no dumps without the merge pipeline)
# SKID_GB_COOP=off|on|release  cooperative stage of the GBPlanner 3 / CUTE robots after their frames are joined (default
#                            off = each explores on its own as before). on: a joined robot counts as gain only what no
#                            joined teammate knows or hides behind a mapped surface (team map) and no joined teammate
#                            reaches sooner (division by travel time); with nothing new to the team in reach it plans
#                            on its own map until it finds such space again. release: the comparison; joined and released from the hold in the same way, nothing
#                            shared. Needs the fleet mode (SKID_INDEPENDENT_RSSI=false)
# SKID_COOP_FRAMES=merge|gt   whose transforms join the robots: the frame manager's after the map merge (default), or the
#                            simulator's as a stand-in for the merge
# SKID_COOP_SPEED=achieved|configured  the speed a robot announces for the division by travel time: the mean it has
#                            achieved on its own odometry since its first motion, stops included, the hold at the RF
#                            source left out (default; the planner's v_max until one planner horizon is travelled),
#                            or the planner's configured v_max
# SKID_GB_BOUND_XY / SKID_GB_BOUND_Z  GBPlanner's global box around each robot's start, half extents in m (default: the
#                            scene's, skid_exploration/config/scenes/<scene>.yaml; without one there +-1000 / +-30)
# SKID_COOP_REGION_FENCE=on|off  (default off) with SKID_SCENE_FENCE=on: the region agreement knows the same area: no region
#                            and no gain outside it, so no robot is given a target its planner may not go to
# SKID_SCENE_FENCE=on|off  (default off) simulation geofence, Campus with GBPlanner 3 / CUTE robots: the scene's keep-in
#                            polygon (envs/gazebo/campus/ros1/config/scene_fence.yaml, world frame: the terrain mesh's
#                            outline 10 m inward) is given to each robot's exploration planner, in that robot's own frame,
#                            as areas it must not plan into, so no robot leaves the finite terrain model. The simulator
#                            converts it with the pose it spawned the robot at (scene_fence.py). Only the planners get
#                            it; mapping, registration, fusion and task allocation do not. SKID_GB_BOUND_XY still applies.
# SKID_GEOFENCE_CLEAR_START=true  GBPlanner 3 / CUTE with SKID_NAV=art: an edge from the robot's own position may leave a
#                            geofence area (an untraversable area the bridge reported) that its start box already
#                            touches; other edges still respect the area, and it stays (default false = the behaviour
#                            before; patches/after_cute/geofence_root_exit.patch)
# SKID_GB_WAY_BACK=all|art    GBPlanner 3 / CUTE ground robots: the way back along the robot's own track when a stall
#                            restart brings no way on (gbplanner_robot_bridge.py, class WayBack) for every ground robot,
#                            also without ART navigation (default all; art = the behaviour before: ART navigation only)
# SKID_NAV=default|art        navigation layer of every ground robot, separate from SKID_PLANNER (default default: the
#                            AEDE local planner). art = ART Planner plans the path to the waypoint on a height map
#                            and the AEDE path follower drives it; made for the ANYmal C, allowed on Scout and Husky
#                            (wheels treated as feet); a drone keeps its own navigation
# SKID_R<n>_NAV               the same for robot n only (overrides SKID_NAV; art on a drone is rejected)
# SKID_ART_SLOPE_CROSS_DEG / SKID_ART_SLOPE_ALONG_DEG  ART: a motion is invalid where the terrain tilts across it /
#                            rises or falls along it by more than this (deg). Default: the platform's
#                            config/art/<platform>/art_planner.yaml, 0 on every platform = no limit, the
#                            behaviour up to main 6666dcc (measured for the CHAMP gait of the ANYmal C: 4 / 4);
#                            under tbai 10 / 12 (SKID_ANYMAL_CONTROLLER below).
#                            These two, SKID_ART_SLOPE_FIT_RADIUS_M and SKID_ART_SLOPE_START_FREE_MAX_DEG act on the
#                            ANYmal only: a limit belongs to the robot it was measured with. Another robot keeps its
#                            file's (the Go2: config/art/hercules_go2/art_planner.yaml; its runs refuse these options)
# SKID_ART_TBAI_GEOMETRY=measured|config  ART on an ANYmal C under tbai: its LiDAR 1.00 m above the ground and its
#                            feet 0.55 m below the body origin, measured under tbai (default measured; config = the
#                            platform's files, 0.88 m and 0.43 m measured under CHAMP, the behaviour before)
# SKID_INLIER_GROUND=level|measured|ransac|attitude|guarded  the ground plane InLiER encodes against (default level:
#                            ground robots at their configured height, the drone level_scan; measured = the ground
#                            height measured from each robot's own scans, every platform, MEASURED_GROUND_PLAN.md)
# SKID_ART_TARE_RESET=off|on  ART on a robot that TARE drives: while ART finds no way to TARE's waypoint (UNREACHABLE),
#                            send TARE's own reset_waypoint input, on entry and then every 10 s, so that TARE replaces a
#                            waypoint behind an obstacle (default off = the behaviour before; on in the active_merge_unknown
#                            and active_merge_oracle configs)
# SKID_ART_TARE_BLOCK=on|off  ART on a robot that TARE drives: when ART gives up on TARE's waypoint (UNREACHABLE, at the
#                            moments of SKID_ART_TARE_RESET, whether that is on or not), add a disc of
#                            SKID_ART_TARE_BLOCK_RADIUS_M (default 1.5) m around it to TARE's no-go boundary for the
#                            rest of the run, so TARE's tour leaves it out (default on; off = the behaviour before)
# SKID_ANYMAL_NAV_FIX=off|on  ANYmal C with ART (GBPlanner 3 / CUTE bridge and ART adapter): keep the goal until ART
#                            answers or its time is up, stuck only when the robot did not walk forward, keep a turn in
#                            place over a goal change, way back also from a short track and after refused goals, the
#                            turn to the goal ends at dirDiffThre (default off = the behaviour before)
# SKID_ART_SLOPE_FIT_RADIUS_M ART, ANYmal: radius (m) of the terrain plane the two limits are judged on (default: the
#                            platform's file; ANYmal C 1.3, the radius that goes with limits of 4 degrees)
# SKID_ART_SLOPE_FIT=all|footprint  ART: how the terrain plane is fitted beside a wall (default all = one plane over all
#                            cells in the radius, the behaviour before; footprint = grown from the cells under the robot,
#                            so that wall cells do not tilt a flat floor). The limits and the radius stay
# SKID_R<n>_ART_SLOPE_FIT     the same for robot n only (overrides SKID_ART_SLOPE_FIT)
# SKID_ANYMAL_WAYPOINT_OBSERVATION=false|true  ANYmal C + Avia, path follower: turn to every waypoint that moved 0.3 m
#                            and stand until a scan, a terrain map and a path after it arrived (default false;
#                            true = the behaviour up to commit 70f0702; never with SKID_NAV=art)
# SKID_ANYMAL_DIR_DIFF_THRE   ANYmal C, path follower: walks while the path is within this angle (rad) of the heading
#                            (default 0.25; 0.1 = the value up to commit 70f0702)
# SKID_ANYMAL_TILT_RELEASE=on|off  (default on) ANYmal C, path follower: it stops while roll or pitch is above 20 deg and 5 s
#                            after. on: one tilt stops it for 5 s; still tilted then, it moves at half speed until level
# SKID_ANYMAL_YAW_RATE_GAIN   ANYmal C, path follower: yaw rate per rad of direction error while walking
#                            (default 1.0; 7.5 = the value up to commit 70f0702)
# SKID_ANYMAL_WALK_YAW_RATE   ANYmal C: yaw rate limit (rad/s) while the commanded speed is above 0.1 m/s
#                            (default 0.2; 0 = no limit, the behaviour up to commit 70f0702)
# SKID_ANYMAL_MAX_LINEAR_VEL_X=<m/s>  CHAMP-only forward gait limit override (default 0.3; reference unchanged).
#                            Use for speed experiments; ignored by tbai.
# SKID_ANYMAL_START_LOOK_AROUND=on|off  a walking robot whose LiDAR looks forward only (ANYmal C and D with the Avia): one
#                            turn in place (360 deg) after the controller first releases it, before any planner may move
#                            it; the planners start after it (default off = the behaviour before; on = one 360 deg turn
#                            before the planners start). Nothing on a robot whose LiDAR sees all round (Go2)
# SKID_ANYMAL_CONTROLLER=champ|tbai  ANYmal C: locomotion controller (default champ). tbai = model-predictive control
#                            with whole-body control (tbai_ros release_v3.1.0, blind), in an environment of its own
#                            (SKID_TBAI_ENV, default /opt/tbai; ros1/setup.sh with SKID_TBAI_ENV set). It reads the
#                            simulator's base state. One ANYmal per run. The roll slow-down
#                            (SKID_ANYMAL_TILT_SLOW_DEG) is then off by default, and ART's slope limits default
#                            to this controller's: 10 deg across, 12 deg along, plane radius 0.75 m
#                            (SKID_ART_SLOPE_*; reasons in launch/include/robot.launch)
# SKID_ASSETS_DIR=<folder>   (default /opt/skid_assets) the files that are not in this repository: gazebo_maps/ (mine),
#                            anymal_d/. scripts/fetch_assets.sh fills it; docs/GUIDE_run_all.md
# SKID_R<n>_ROBOT=anymal_c|anymal_d|auto  which ANYmal a robot of platform anymal_c is (default anymal_c). anymal_d: ANYmal D
#                            with tbai_bob's learned blind policy (needs SKID_ANYMAL_CONTROLLER=tbai). Model, policy and
#                            its node are not part of this repository: SKID_ANYMAL_D_ENV (default <SKID_ASSETS_DIR>/anymal_d) names
#                            their folder (scripts/fetch_assets.sh). auto: anymal_d; the run stops
#                            before the start when that folder is not complete. anymal_c only when it is asked for
# SKID_TBAI_TWIST=on          tbai: commanded vs measured base twist at 5 Hz to <run folder>/tbai_twist.jsonl (logging only;
#                            default off; SKID_TBAI_TWIST_LOG=<file> sets the file)
# SKID_TBAI_FALL_LOG          tbai: file with one JSON line per fall (default <run folder>/tbai_falls.jsonl). A fall is
#                            recovered (nodes restarted, robot set upright where it lies) and stays a fall
# SKID_DRONE_MIN_AGL / SKID_DRONE_MAX_AGL  BODY height above observed ground, default 0.8 / 5.0 m
# SKID_DRONE_FLOOR_RANGE_M=<m>  GBPlanner aerial bridge: over unmeasured ground a goal is kept above the lower limit (plus margins)
#                            as far as this from the place where the ground was last measured under the body (default empty = 6 m)
# SKID_TF_TREE_FIX=on|off  world_offset_adapter's <robot>/map -> X on /tf: X = the URDF frame the sensor offset is
#                            measured from (ANYmal C base, aerial drone drone_body, else base_link), so each robot has
#                            one tree map -> ... -> velodyne (default off = as before: X = base_link; ANYmal C's
#                            map -> velodyne 0.25 m off, the aerial drone's map not connected to its sensors)
# SKID_DRONE_GROUND_CAP=on|off  GBPlanner aerial bridge: goals no higher than the ground the lower Mid-360 can
#                            still measure (3.68 m body AGL), also over unmeasured ground (default off = as before)
# SKID_DRONE_GROUND_CAP_STALE=on|off  with SKID_DRONE_GROUND_CAP=on: a goal over unmeasured ground is not capped when
#                            the ground last measured under the body is older than 5 s or farther than 5 m from the
#                            goal; the planner's height is sent (default off = as before: capped on that old ground).
#                            With SKID_DRONE_NEARBY_GROUND=on where a ground is known around the drone: a goal whose capped height
#                            is not free may then be up to 0.3 m below SKID_DRONE_MAX_AGL, over space observed free below it
# SKID_DRONE_NEARBY_GROUND=on|off  drone: above a car, a container or a roof the body heights count from the ground it stands on,
#                            which the drone's map remembers within 6 m around the body, and SKID_DRONE_MIN_AGL also holds
#                            above the top. A top too high for both limits allows no height: no goal and no path above it. A drone
#                            at rest outside its height range is taken back into it, straight up or straight down, asked for
#                            once a second; where neither is free it may leave along a path that gets no farther outside (to 3 cm); its planner
#                            may start while only the height is wrong. The same rule in the flight layer, the GBPlanner aerial
#                            bridge and the radio arrival (default off = as before: heights count from the surface measured
#                            straight below, also a roof; docs in envs/common/ros1/aerial/skid_aerial_navigation/README.md)
# SKID_AERIAL_BELOW_BAND_CLIMB=on|off  drone flight backend: a goal refused because the body rests below the height
#                            band (body volume observed free, ground measured, 0 < min_agl - AGL <=
#                            SKID_AERIAL_BELOW_BAND_MAX_DEFICIT) starts a checked vertical climb to
#                            ground + min_agl + 0.25 m, at most once per 3 s (default off = as before: every start
#                            refused for as long as the body stays there). With SKID_DRONE_NEARBY_GROUND=on the climb is asked
#                            for by time instead, whatever this switch says
# SKID_AERIAL_BELOW_BAND_MAX_DEFICIT=<m>  the longest such climb (default empty = 0.6 m; with SKID_DRONE_NEARBY_GROUND=on the
#                            larger of 0.6 m and SKID_DRONE_MIN_AGL - 0.25 m). A value given here holds in both cases
# SKID_AERIAL_ESCAPE_BY_TIME=on|off  (default off; needs SKID_AERIAL_RIM_ESCAPE=on) the drone's way out of a blocked hover is
#                            also asked for once per second while it rests there, not only after a refused goal. Refused for
#                            10 s, it says that it is stuck: it gives its region back and bids on nothing until its body volume
#                            has been free for 1 s. The end of the run names every such time
# SKID_AERIAL_EARLY_BRAKING=on|off  (default off) the HERCULES simulator only: its drone answers a command about 0.7 s late, and the
#                            command makes up for it with the path's acceleration. Refused here: Gazebo's drone uses it already
# SKID_AERIAL_COMMAND_LOG=on|off  (default off) log only: every set-point and command of the drone, 50 Hz each
# SKID_AERIAL_INFLIGHT_HEIGHT=on|off  drone flight backend: a flown trajectory is also rechecked against the height
#                            band at each scan (default off = as before: observed swept-body occupancy only); a
#                            flight stopped by it is followed by the same below-band climb for 10 s. With
#                            SKID_DRONE_NEARBY_GROUND=on it always is, and the climb is asked for by time
# SKID_RSSI_RELEASE_FIX=on|off  GBPlanner 3 / CUTE with SKID_WHOLE_TEAM_RENDEZVOUS: at the whole-team release the
#                            planner drops the RSSI anchor estimate and cue, and the bridge restarts it if its path was
#                            forced by the RSSI stage (default off = as before: the estimate held 30 s, the forced path
#                            flown to its end; patches/after_cute/rssi_release.patch)
# SKID_RSSI_ADAPTIVE=on|off  needs SKID_RSSI_GBPLANNER and SKID_RSSI_ANCHOR_ESTIMATE: until a robot has reached the anchor's hold level once,
#                            its paths and the goals of its global step are ranked by w_E * exploration + (1 - w_E) * expected
#                            rise of the level - w_C * travel, and w_E follows what the guidance has achieved over the last
#                            12 m driven: little while the level goes on beating its best, more when it does not, most when the
#                            robot goes over its own track again; then the global step is run too and may lead away from the
#                            anchor (default off = as before: SKID_RSSI_GB_WEIGHT_MAX and _FRONTIER_LAMBDA, with which
#                            exploration may count for nothing; patches/after_cute/rssi_adaptive.patch)
# SKID_RSSI_ADAPTIVE_WEIGHTS=<w_E rising>,<stalled>,<repeating>,<w_C>  its weights, each 0 to 1 (default empty = 0.3,0.4,0.5,0.1)
# SKID_MEET_DIRECT_RETRY_S=<s>|off  (default 0 = off) with SKID_MEET_DIRECT: a pair not joined <s> after its direct
#   registration gets another one without having moved 2 m, at most 5 times in a row; while standing / level keep
#   it from starting, a "meet_direct" "waiting" event names the reason.
# SKID_R2_SENSOR_BAG_S=<sim s>  (default 0 = off) record robot2's IMU (both channels), raw cloud, joint states, tbai state, foot
#     contacts, GT, TF and /clock to <run>/robot2_sensors.bag until that simulation time. With it what its odometry was given
#     (gated IMU, gated cloud) and gave, for a replay of it alone, and robot1's drive commands on their way to the wheels.
# SKID_COOP_IDLE_GAP=on|off  (default off) idle rounds (SKID_COOP_IDLE_ROUND) also keep SKID_COOP_AUCTION_MIN_GAP_S.
# SKID_COOP_FIRST_AUCTION_WHOLE_TEAM=on|off  (default off) no auction before a robot's own merge holds the whole team: a
#   join of part of the team at the gathering starts none (and so does not delay the whole team's by
#   SKID_COOP_AUCTION_MIN_GAP_S). If a teammate drops out of the merge before that first auction, it waits for it again.
#   It does not keep a robot at the anchor: SKID_WHOLE_TEAM_MAX_WAIT_S does.
# SKID_COOP_FREE_LOCAL=on|off  (default off) with SKID_COOP_RELEASE_ON_ARRIVAL: a robot exploring freely that follows a
#   round it did not start bids only on regions within 10 m of itself (pinned, so no teammate drives into them) and does
#   not travel; farther regions are left to the robots that will travel. A round it starts itself is bid on as before.
# SKID_MEET_APPROACH=on|off  (default off) with SKID_MEET_MATE_REGISTER_AT=distance|rssi: when a proximity meeting opens,
#   the two robots agree on a point both can reach and drive there, 2 m short of it each, then register. Refused when the
#   later arrival is more than 60 s away; given up after that time + 60 s, without a way for 10 s, or without the
#   teammate's position for 6 s; the same pair again after 300 s (core/include/skid_slam/coop/approach.hpp).
# Corrections of the region agreement found in recorded runs, each on|off (default off), with
# SKID_COOP_RELEASE_ON_ARRIVAL=on:
# SKID_COOP_GIVEBACK_ZONE   a region the robot did not reach in time (past_predicted_arrival, no_progress) is left out of
#   its own bids for 300 s, 15 m around; a robot left without a region explores freely.
# SKID_COOP_MEETING_JOIN    the partner's auction counts as the meeting's one auction also when this robot has not closed
#   the meeting itself yet.
# SKID_COOP_TARGET_SPACING  no region within 15 m of one a teammate holds with a higher bid.
# SKID_COOP_HEARD_ONLY      the agreement waits only for teammates heard within 3 s (3 heartbeats).
# SKID_COOP_CONSUMED_SEEN   a region of which nothing was seen is not given back as "consumed".
# SKID_COOP_KEEP_TARGET=on|off  (default off) with SKID_COOP_RELEASE_ON_ARRIVAL: a robot on its way to its region
#   keeps it through a round it did not start (pinned to its region nearest the held centre, also past the ANYmal's
#   first-region limit); a teammate cannot win that region. Its own give-back or natural meeting re-auctions.
# SKID_COOP_AUCTION_MIN_GAP_S=<s>  (default 0 = off) with SKID_COOP_RELEASE_ON_ARRIVAL: a robot starts no auction
#   within <s> of the team's last round; a meeting's auction is held until then, stall/exhaustion fire after it.
# SKID_MEET_MATE_PROXIMITY_M=<m>  (default 0 = off) with SKID_COOP_CBBA: after the join, a joined teammate coming
#   within <m> m (horizontal; its own pose as received over the robot-robot link, in this robot's frame; never GT)
#   after the pair was farther apart is a natural meeting (coop_node's fusion_complete, without a new map revision):
#   one per approach, once either robot of the pair has moved 8 m since the last fusion and
#   SKID_COOP_AUCTION_MIN_GAP_S has passed; the pair leaves at <m> + 5 m; a teammate position older than 6 s starts
#   nothing. With it the anchor signals (arrival hold, post-join guidance) no longer arm a meeting. No registration is
#   asked for and no acceptance check changes. Events mate_proximity_enter / _leave, mate_meeting_held (why).
# SKID_MEET_MATE_REGISTER=on|off  (default off; only with SKID_MEET_MATE_PROXIMITY_M > 0) the proximity meeting is one
#   ordered episode per robot: open (mate_meeting_open) -> ONE cross registration episode per teammate at the closest
#   approach (mate_register_request; the meet_direct path of the robot's own worker with the standing / anchor-level
#   / one-robot-in-the-map conditions lifted; fit, dense check, level and RSSI gates, PCM, clique 3 / span 10 m or
#   the graph check exactly as they are; hypotheses of an unjoined pair accumulate over meetings) -> the pose graph
#   takes what was accepted -> mate_meeting_closed (registered or not, hypotheses added, transform change, time per
#   stage, timeout) -> the one fusion_complete (pose exchange, one auction). CBBA is not switched off while the
#   registration runs; nothing steers the robots toward each other.
# SKID_JOIN_CLOSE=on|off  (default off) while two robots are not in one map, a registration between them counts only if they
#   are near by the radio level measured between them (that of 30 m in the open, median of 5 samples for 3 s), it does not
#   put them further apart than that level allows and its keyframes are recent: two places that look the same cannot join two robots that are far apart
#   (core/commergepp/commergepp_near.py). Use it with SKID_MEET_BEFORE_JOIN=on, which makes the attempts.
# SKID_MATCHER=inlier|solid  (default inlier) what finds and registers places between robots. solid: SOLiD's descriptor
#   finds them, KISS-Matcher + small_gicp register the scans of joined keyframes, at meetings too; no InLiER tokens are
#   sent. The dense check, level gate, anchor-level gate, join rule and PCM are the same (core/commergepp/commergepp_solid.py).
#   A robot's own loops do not follow it: SKID_INTRA_DESCRIPTOR=inlier|solid (default inlier; flow.env: solid) is a switch of its own.
# SKID_MEET_BEFORE_JOIN=on|off  (default off; needs SKID_MEET_DIRECT=on or SKID_MEET_MATE_REGISTER=on for the worker's direct
#   registration, and the merge back end) a teammate that is NOT in the map yet and close by the level this robot measures of
#   its radio gets a direct registration episode: median of 5 samples >= SKID_MEET_BEFORE_JOIN_DBM (-48; 9.9 m in free space)
#   for SKID_MEET_BEFORE_JOIN_HOLD_S (3), again every SKID_MEET_BEFORE_JOIN_RETRY_S (30) while it stays close and not joined and one of
#   the two has moved 2 m.
#   No standing, no anchor level; fit, dense check, level gate, PCM and join rule as they are.
# SKID_MEET_MATE_REGISTER_TIMEOUT_S=<s>  (default 60) that fusion_complete comes at the latest <s> after the opening;
#   the registration is asked for at the latest after half of it.
# SKID_MEET_MATE_REGISTER_AT=closest|distance|rssi  (default closest = as above; the others only with
#   SKID_MEET_MATE_REGISTER=on) when the meeting's one request per teammate is made. The meeting still opens by the
#   positions (SKID_MEET_MATE_PROXIMITY_M). distance: when the teammate is within SKID_MEET_MATE_REGISTER_M. rssi: when
#   this robot's own radio level of the teammate (the link observations with this robot as the receiver; median of
#   the last 5, never a position or a distance) is at least SKID_MEET_MATE_REGISTER_DBM. If that does not happen:
#   when the pair parts again (5 m above the meeting's smallest distance: the registration works on the last 20 m
#   of both paths, so it is asked while the closest approach is in them), or SKID_MEET_MATE_REGISTER_MAX_WAIT_S after
#   the opening. mate_register_request why = within_distance | within_rssi | parting | episode_end | max_wait. The
#   answer is waited for half of SKID_MEET_MATE_REGISTER_TIMEOUT_S after the request, so the auction comes at the
#   latest MAX_WAIT_S + half of TIMEOUT_S after the opening. A teammate entering the range during the meeting joins
#   it (mate_meeting_joined). Still one request per teammate, one fusion_complete, one auction; no steering.
# SKID_MEET_MATE_REGISTER_M=<m>  (default 5) distance: the request is made within this many metres (horizontal).
# SKID_MEET_MATE_REGISTER_DBM=<dBm>  (default -40, the anchor hold level SKID_ARRIVAL_DBM; 3.9 m in free space at
#   12 dBm, 2.412 GHz) rssi: the request is made at this level or above.
# SKID_MEET_MATE_REGISTER_MAX_WAIT_S=<s>  (default 120) distance / rssi: the request is made at the latest <s> after
#   the opening.
# SKID_COOP_RELEASE_ON_ARRIVAL=on|off  (default off) with SKID_COOP_CBBA: on arrival within near_region_m the coop
#                            target and the held region are dropped without a round (phase free_explore); one auction on
#                            a natural meeting (after the pose update + fresh team map, 30 s at most), stall (own
#                            map not grown for no_progress_s), frontier exhaustion, or the timer
#                            SKID_COOP_FREE_EXPLORE_S (seconds, default 0 = off)
#                            (exhaustion: planner no path 20 s). Phases are logged as steer events "phase:<name>:<reason>".
# SKID_COOP_TARGET_LOCAL=on|off  (default off) GBPlanner 3 / CUTE with SKID_COOP_CBBA: while a region target is set and
#                            the global graph knows no place one step closer to it, the local step takes the local
#                            path ending nearest the target (>= 1 m closer than the robot) instead of the largest
#                            exploration gain (patches/after_cute/coop_target_local.patch)
# SKID_COOP_REASSIGN_CLEAR=on|off  (default off) GBPlanner 3 / CUTE with SKID_COOP_CBBA; needs SKID_COOP_AGREED_REGION=on,
#                            whose region key says what a new assignment is: a new assignment or a withdrawn target
#                            (give-back, arrival, hold) ends the goal the planner is walking to, so it chooses anew. Off:
#                            the goal is held until reached or stuck (patches/after_cute/coop_reassign_clear.patch)
# SKID_AERIAL_BODY_RADIUS_M=<m>  (default empty = 0.55, aerial.yaml) drone: radius of the cylinder the flight layer keeps free, 0.4 to
#                            1.5. Half-height, escape depth and the tolerance of the path following do not change with it.
# SKID_COOP_KEEP_HOMING=on|off  (default off) GBPlanner 3 / CUTE with SKID_COOP_CBBA: switching the region agreement on
#                            does not end the way home of a robot whose planner has sent it home (time budget). Off: the
#                            goal is cleared, the homing tree computes no other, and the robot stands for good
#                            (patches/after_cute/coop_keep_homing.patch)
# SKID_GB_TIME_BUDGET_S=<seconds>  (default empty = time_budget_limit of the robot's gbplanner_config.yaml, 2400 s, aerial
#                            4800 s) GBPlanner 3 / CUTE: the robot goes home, for good, once the way home at v_homing_max
#                            takes longer than what is left of it less 20 s. Applies to every robot of the run.
#                            Side effect: the planner's global step multiplies a frontier's score by (time left - time
#                            home), so a larger budget weakens its preference for places near home
# SKID_COOP_GATE_FALLBACK=on|off  GBPlanner 3 / CUTE with SKID_COOP_CBBA: when the gate refuses the coop target, the
#                            planner's own global step goes to the stored frontier nearest the target by route
#                            (default off = as before: the planner's own best frontier;
#                            patches/after_cute/coop_gate_fallback.patch)
# SKID_STEER_CONTINUE_DEADLINE=on|off  coop steer with SKID_COOP_KEEP + SKID_COOP_WAY_PROGRESS: a region continued under
#                            a new round's key gets a new arrival deadline (way to its moved centre / speed +
#                            no_progress_s), as at assignment (default off = as before: the first deadline is kept)
# SKID_COOP_CONTINUE_REKEY=on|off  coop steer with SKID_COOP_KEEP: a region continued under a new round's key keeps the
#                            gain cells of its assignment, so its seen part stays known; once the robot was near it, it
#                            is given back as low_remaining (unseen rest < 300 m3) or stalled_near (seen not up by a
#                            coop cell for 60 s; re-planned gain numbers do not count) or, with SKID_MEET, cannot_finish
#                            (unseen rest / seen rate of the last 60 s > time left before it must leave for P), the
#                            robot then bids on no region within 15 m (match_radius_m) of it for 300 s, and a new round
#                            starts at once (default off = as before: seen -1 after "continued")
# SKID_COOP_GAIN_ENVELOPE=on|off  coop regions: a region's gain counts unknown voxels only up to the column's ground +
#                            the robot's highest sensor height (drone: the max AGL with SKID_COOP_AIR_BAND, else 4 m) +
#                            its LiDAR's vertical reach within range (default off = as before: no height cap, so a
#                            viewpoint on a roof or canopy counted the air above it)
# SKID_TBAI_RESTART_TF_GUARD=on|off  ANYmal C under tbai: tbai gets the URDF with its absolute link names made plain, so
#                            the fixed transforms it publishes without a prefix no longer give <robot>/velodyne a second
#                            parent (GY0ilI: the ART height map froze after the tbai restart at 623.8 s); backstop: the
#                            supervisor republishes the robot's own fixed set when a frame of it got another parent
#                            anyway, one "tbai_supervisor tf_guard" line each time (default off = as before)
# SKID_ART_MAP_STALE=on|off  ART adapter: when the height map has not changed for 10 s while the robot moved, the
#                            refusal for want of known ground is reported as map_stale, not no_known_ground, and a
#                            map_stale / map_fresh event is logged (default off = as before)
# SKID_ART_LIVE_OBSTACLES=on|off  ART adapter: what the scans of the last second show on ground the averaged height map
#                            has as free, such as a teammate standing on ground seen many times, is closed for ART,
#                            and the robot stops when it stands in the next metre of its path
#                            (default off = as before)
# SKID_ART_KEEP_WAY=on|off  ART adapter: a robot that has a way does not take almost every new one of ART (one a second). While
#                            it is on its way and the rest of that is free in the scans, with the room ART itself keeps, lies on the
#                            ground it was planned on and leads to the present goal, it is left only for one on which the robot arrives
#                            sooner, turning included; needs SKID_ART_LIVE_OBSTACLES=on (default off = as before)
# SKID_ART_LOOK_FIRST=on|off  ART adapter, robots whose LiDAR looks forward only (Livox Avia): after ART has a path the robot
#                            stands and turns its body until the LiDAR has looked along it, and walks only as far as it has
#                            looked; a path it cannot look at is given up; needs SKID_ART_LIVE_OBSTACLES=on (default off = as before)
# SKID_SCOUT_BODY_CHECK_M=<m>|off  (default off) the robot that drives the AEDE local planner's path (Scout, Husky; not one with ART,
#                            not a drone): a path is taken only when the body itself, the rectangle of config/navigation/<platform>.yaml,
#                            turned in place to the path and moved along its first metre, stays this far (0 to 0.3) from everything the
#                            live scan shows. The path library knows only a circle: its corner touched a robot standing in a 2.4 m gallery
# SKID_SCOUT_BODY_ROOM_M=<m>|off  (default off; needs SKID_SCOUT_BODY_CHECK_M, larger than it, at most 1) the same robot: a path that
#                            leaves less room than this counts less, down to a fifth; below half of it the robot drives more slowly (40 %
#                            at least)
# SKID_SCOUT_MATE_AHEAD_S=<s>|off  (default off; at most 10) the same robot, after the join: a path is not taken when it would meet a
#                            walking teammate within this time. The two options above know only where a teammate is now: a Scout
#                            driving at 0.5 m/s touched one that walked across its way
# SKID_MASK_TEAMMATES_HEIGHT=on|off  (default off) with SKID_MASK_TEAMMATES: the teammates' bodies are also cut out of the scan
#   that CUTE's height map gets (it reads the raw scan), down to their feet. From the join on only, as SKID_MASK_TEAMMATES.
# SKID_ROUTE_RECHECK=on|off  (default off) GBPlanner 3 / CUTE, all robots: when a goal makes no progress, the edges of its
#   route are checked on the map of now; blocked ones are left out and the route is planned anew. With no way left the
#   region is given back at once ("no_route"). Edges and region come back when the map shows the way free
#   (patches/after_cute/route_recheck.patch).
# SKID_GB_EDGE_ENDS_ON_MAP=on|off  (default off) GBPlanner 3 / CUTE, ground robots: the slope check takes the two ends of an edge at
#   the height of the map. Off: at the height they were stored with, for the robot's own track that of its sensor, which counted as a
#   slope of 90 deg; the track then has no edge to the ways beside it and routes make long detours
#   (patches/after_cute/edge_ends_on_map.patch).
# SKID_LOCAL_NAV_FOLLOW_PATH=off|on|<robots>  (default off; comma list, e.g. robot1) GBPlanner 3 / CUTE, on the way along a global
#   path: when the robot's own place is the nearest one of the local graph to the target ahead, the robot goes along the global path
#   itself until that goal ends. Off: it stands until the goal is given up. CUTE hardly samples places the robot has been to, so on
#   the way back through a narrow lane the local graph may have no place at all (patches/after_cute/local_nav_follow_path.patch).
# SKID_COOP_NO_MOTION_GIVEBACK=on|off  (default off) coop steer: on the way to its region, a robot that has not got 1 m away
#   from one place for 60 s gives the region back ("no_motion", its zone avoided). no_progress asks the same of the planned
#   way, which a new plan can shorten while the robot stands still.
# SKID_COOP_ASK_MISSING=on|off  (default off) map and terrain announcements carry numbers; a robot asks a teammate for the ones
#   the link lost while it was down (more than 30 s), and gets them in small pieces (skid_coop/coop_parts.py). For all robots of a run.
# SKID_COOP_LOG_DROPPED=on|off  (default off) log only: per robot and auction the frontier groups left out before it, with the test
#   that decided (coop_cbba_<robot>.jsonl, event "dropped_groups").
# SKID_COOP_IGNORE_EMPTY_OK=on|off  (default off) region agreement: how long the planner has had no path (a free robot asks for an
#   auction after 20 s, a region goes back after 10 s standing, or 60 s near it) ends only with a path that arrives. Off: also with
#   an "ok" of the planner that brings none; it sends one every few seconds while it finds nothing, so the 20 s never pass.
# SKID_ROUTE_NO_WAY_AT_ONCE=on|off  (default off) with SKID_ROUTE_RECHECK: when the check of a route toward the region leaves no
#   way, the region goes back at that moment. Off: only when the robot is stuck a second time within 1 m, or finds no goal at
#   all; until then it may turn to another goal and keep the region (patches/after_cute/route_no_way.patch).
# SKID_COOP_UNREACHABLE_GIVEBACK=on|off  coop steer: give the held region back as "unreachable" after 3 ART goals became
#                            UNREACHABLE, or after 60 s of GBPlanner no-path, with the robot within R of its centre;
#                            the robot bids on no region whose centre is within R of it for 300 s (default off = as
#                            before). R = the region's extent (its farthest frontier cell from its centre) + margin
# SKID_COOP_UNREACHABLE_MARGIN_M=<m>  that margin, a number >= 0 (default 0.45: the ANYmal C's footprint half-length)
# SKID_COOP_CONSUMED_CONFIRM=on|off  coop steer with SKID_COOP_AGREED_REGION: an agreed region is given back as
#                            "consumed" only after 3 plans in a row (made after the assignment) without it (default off
#                            = as before: one such plan; a region whose way drops out of one 5 s plan was given back)
# SKID_COOP_AIR_BAND=on|off  coop regions on a drone: a column is passable when any cell up to SKID_DRONE_MAX_AGL
#                            (5.0 m, the aerial bridge's max_agl) above its ground is known free (default off = as
#                            before: the 1.6-3.2 m band must be known and hold no surface, so hedges and slopes the
#                            drone flies over can wall it in)
# SKID_R<n>_PLANNER=gbplanner on a drone (with SKID_DRONE_MODE=aerial): GBPlanner 3 in its aerial mode explores instead
#                            of TARE; the flight backend still flies. Only the robot's own variable does this
#                            (SKID_PLANNER leaves a drone on TARE); cute on a drone is rejected
#                            SKID_RSSI_GBPLANNER / SKID_RSSI_ANCHOR_ESTIMATE act on such a drone as on a ground
#                            robot; it arrives at the ground robots' horizontal distances (level referred to their
#                            antenna height) and holds by hovering
# SKID_TARE_NO_CANDIDATE_RECOVERY=true|false  ground robot on TARE: after SKID_TARE_NO_CANDIDATE_RECOVERY_CYCLES (default
#                            3) planning cycles in a row without a candidate viewpoint, TARE sends the robot back to the
#                            most recent point of its own driven track at least SKID_TARE_NO_CANDIDATE_RECOVERY_DIST_M
#                            (default 1.5) m away, one goal until reached or SKID_TARE_NO_CANDIDATE_RECOVERY_TIMEOUT_S
#                            (default 20) s, then the next older point; logged as no_candidate_recovery (default true;
#                            false = the behaviour before: no waypoint while there is no candidate)
# SKID_TARE_AERIAL_FOLLOW=continuous|hop  the drone on aerial TARE: continuous = the farthest viewpoint along TARE's
#                            tour within kLookAheadDistance whose route checks, TARE plans again every cycle while
#                            it flies, the backend in flight_mode continuous (as SKID_DRONE_FLIGHT for GBPlanner 3)
#                            (default continuous; hop = the behaviour before: the first viewpoint, ~1 m, no new plan
#                            until it is observed, each flown rest to rest, ~0.12 m/s). continuous also keeps the
#                            flown goal on a cycle without a checked target (hop / before: hover waypoint at the
#                            body) and, when the first viewpoint's check fails, sends the first viewpoint of its
#                            checked graph route if that checks
# SKID_TARE_AERIAL_SNAPSHOT_EXPIRED=repin|fail  aerial TARE: a query pinned to a map snapshot the flight backend no
#                            longer holds is sent once more on the newest one (default repin; fail = the behaviour
#                            before: the query failed and a route check looked like "no route")
# SKID_GB_AERIAL_Z_MIN / SKID_GB_AERIAL_Z_MAX  that planner's global box in height, m in <robot>/map (default: the scene's, as
#                            SKID_GB_BOUND_XY; without one there -10 / +10)
# SKID_DRONE_FLIGHT=hop|continuous  how such a drone flies the planner's path (default continuous). hop: goals 3 m
#                            apart, each flown rest to rest (0.3 m/s on average at most). continuous: the straight
#                            stretches of the path, cruising at the backend's speed limit, the next stretch taken
#                            in flight. The drone on TARE: SKID_TARE_AERIAL_FOLLOW
# Explicit SKID_* variables override profiles, except the required RF model.
#
# Writes $SKID_OUTPUTS/anchor_run_XXXXXX/ and records its path in $SKID_OUTPUTS/LAST_RUN.
set -u
task_run_stop=${STOP:-}
if [ -n "$task_run_stop" ] && [[ ! "$task_run_stop" =~ ^[0-9]+$ ]]; then
  echo 'STOP must be a non-negative integer number of simulation seconds.' >&2
  exit 2
fi
ROOT=$(cd "$(dirname "$0")/.." && pwd)   # exploration/
HERE=$ROOT/scripts/scene_runs
cd "$ROOT"
SLOT=${SKID_SLOT:-}
[[ ${SLOT:-0} =~ ^[0-9]+$ ]] && [ "${SLOT:-0}" -le 5000 ] || { echo 'Invalid SKID_SLOT' >&2; exit 2; }
P=$((14611 + 10 * 10#${SLOT:-0})); LAST=${SKID_OUTPUTS:-/skidpp_outputs}/LAST_RUN${SLOT:+_$SLOT}
# MP: the ROS master's port. The slot's own (P) unless SKID_MASTER_PORT names a caller's master.
MP=$P
if [ -n "${SKID_MASTER_PORT:-}" ]; then
  [[ $SKID_MASTER_PORT =~ ^[0-9]{1,5}$ ]] && [ "$((10#$SKID_MASTER_PORT))" -ge 1024 ] && [ "$((10#$SKID_MASTER_PORT))" -le 65535 ] || {
    echo 'SKID_MASTER_PORT must be a port number (1024-65535).' >&2; exit 2; }
  MP=$((10#$SKID_MASTER_PORT))
  [ "$MP" -ne "$((P + 1))" ] || { echo "SKID_MASTER_PORT=$MP is this slot's Gazebo port; select another SKID_SLOT." >&2; exit 2; }
fi
export ROS_MASTER_URI=http://127.0.0.1:$MP GAZEBO_MASTER_URI=http://127.0.0.1:$((P + 1)) ROS_IP=127.0.0.1 DISABLE_ROS1_EOL_WARNINGS=1
export QT_X11_NO_MITSHM=1
# The run is headless. The two switches that asked for a window are gone; asking for one stops the run instead of
# being ignored.
if [ "${SKID_RVIZ:-false}" = true ] || [ "${SKID_GAZEBO_GUI:-false}" = true ]; then
  echo 'SKID_RVIZ / SKID_GAZEBO_GUI: no windows from SKiD-SLAM++ runs (headless only); view a run with Rerun (SKID_RERUN=true).' >&2; exit 2
fi
export DISPLAY=${SKID_DISPLAY:-:98}
case "${SKID_IMU_MODEL:=velocities}" in
  velocities|pose_steps) export SKID_IMU_MODEL ;;
  *) echo 'SKID_IMU_MODEL must be velocities or pose_steps.' >&2; exit 2 ;;
esac
# Headless only: the desktop's display (:0, :1) is never used, also not through SKID_DISPLAY.
case "$DISPLAY" in :0|:0.*|:1|:1.*) echo "DISPLAY=$DISPLAY is a desktop: SKiD-SLAM++ runs are headless (default :98)." >&2; exit 2 ;; esac
source /opt/ros/noetic/setup.bash; source "${SKID_WS:-/skidpp_ws}/devel/setup.bash"
OUT=${SKID_OUTPUTS:-/skidpp_outputs}
# Optional isolated experiment overlay. Without it the existing workspace and
# binaries are unchanged; a running scene can keep using its original build.
if [ -n "${SKID_SCENE_OVERLAY_SETUP:-}" ]; then
  [ -f "$SKID_SCENE_OVERLAY_SETUP" ] || { echo 'Experiment overlay setup is missing' >&2; exit 2; }
  source "$SKID_SCENE_OVERLAY_SETUP"
fi
# A new launch must never attach to an old simulation's master/namespaces.
exec 9>"/tmp/skid-scene-$MP.lock"
flock -n 9 || { echo "A scene runner already owns port $MP. Stop it or select SKID_SLOT." >&2; exit 2; }
if [ -z "${SKID_MASTER_PORT:-}" ]; then
  python3 "$HERE/runtime_guard.py" ports "$P" "$((P + 1))" || exit 2
else
  # The caller's master: its port is in use by design and is accepted only here, and only when that master is
  # fresh. Gazebo's port must still be free.
  python3 "$HERE/runtime_guard.py" ports "$((P + 1))" || exit 2
  # shellcheck disable=SC2086
  python3 "$HERE/runtime_guard.py" fresh-master "$ROS_MASTER_URI" ${SKID_MASTER_ALLOW:-} || exit 2
fi
# >>> scene environment: from here to the closing marker, what a run means in the environment (defaults,
# switches that set other switches, checks of values, the scene profile). No ROS command is in it and its files
# are named relative to ROOT (ros1/, the working directory): ros2/tools/scene_runs/run_scene.sh runs these
# lines as they are.
# SKID_CONFIG=<name>: the settings of tools/scene_runs/configs/<name>.env (or a path to such a file; NAME=VALUE lines).
# A variable already set, e.g. on the command line, keeps its value.
if [ -n "${SKID_CONFIG:-}" ]; then
  SKID_CONFIG_FILE=$SKID_CONFIG; [ -f "$SKID_CONFIG_FILE" ] || SKID_CONFIG_FILE=configs/$SKID_CONFIG.env
  [ -f "$SKID_CONFIG_FILE" ] || { echo "SKID_CONFIG: no file $SKID_CONFIG_FILE" >&2; exit 2; }
  while IFS='=' read -r k v; do
    [[ $k =~ ^SKID_[A-Z0-9_]+$ ]] || continue
    [ -n "${!k+x}" ] || export "$k=$v"
  done < "$SKID_CONFIG_FILE"
  export SKID_CONFIG_FILE=$(readlink -f "$SKID_CONFIG_FILE")
fi
# >>> removed names (test: scripts/test_run_scene_removed_names.sh runs this block alone)
# Holistic Fusion was removed 2026-12-22. The backend value is refused; a SKID_HF_* variable left in an old
# environment (also from SKID_CONFIG or the image) is named and has no effect.
for k in SKID_LIO_BACKEND SKID_R{1..9}_LIO_BACKEND; do
  [ "${!k:-}" != fastlio_hf ] || { echo "$k=fastlio_hf: removed 2026-12-22 (Holistic Fusion); use fastlio." >&2; exit 2; }
done
for k in $(compgen -v SKID_HF_); do
  echo "WARNING: $k is set but was removed 2026-12-22 (Holistic Fusion); it has no effect. Unset it." >&2
done
# The planner's initial-meeting code was removed 2026-12-23 (patches/after_cute/coop_cbba_gate.patch): on is refused.
[ "${SKID_INITIAL_MEETING:-off}" != on ] ||
  { echo "SKID_INITIAL_MEETING=on: removed 2026-12-23 (planner initial meeting); leave it unset or off." >&2; exit 2; }
# <<< removed names
export SKID_SCENE=${SKID_SCENE:-campus}
case "${SKID_SOLO:=}" in
  ''|robot[1-9]) export SKID_SOLO ;;   # a robot of the fleet: checked after the scene profile
  *) echo 'SKID_SOLO must be empty or robot1, robot2, ... of the fleet.' >&2; exit 2 ;;
esac
export SKID_GAZEBO_SEED=${SKID_GAZEBO_SEED:-103}
if ! [[ "$SKID_GAZEBO_SEED" =~ ^[0-9]{1,10}$ ]] || (( 10#$SKID_GAZEBO_SEED > 2147483647 )); then
  echo 'SKID_GAZEBO_SEED must be a non-negative signed 32-bit integer.' >&2
  exit 2
fi
case "$SKID_SCENE" in
  campus|mine|indoor|tunnel) ;;
  *) echo "SKID_SCENE: only campus, mine, indoor and tunnel here (envs/gazebo)." >&2; exit 2 ;;
esac
case "$SKID_SCENE" in
  mine)
    # engcang/gazebo_maps at commit 6ecf68c, unpacked (envs/gazebo/mine/ros1/README.md)
    maps=${SKIDPP_GAZEBO_MAPS:-${SKID_ASSETS_DIR:-/opt/skid_assets}/gazebo_maps}
    for f in large_mine_abandoned/lc_mine/untitled2.dae large_mine_abandoned/smaze_wall/model.config common_models/grass_plane/model.config; do
      [ -s "$maps/$f" ] || { echo "mine: missing $maps/$f. Get it with: bash exploration/scripts/fetch_assets.sh mine (into SKID_ASSETS_DIR; docs/GUIDE_run_all.md)." >&2; exit 2; }
    done
    export GAZEBO_MODEL_PATH="$maps/large_mine_abandoned:$maps/common_models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
    SCENE_LAUNCH=(skidpp_mine mine_three.launch)
    ;;
  *)
    SCENE_LAUNCH=("skidpp_$SKID_SCENE" "${SKID_SCENE}_three.launch")
    MESH=$(python3 -c "import sys; print({'campus':'campus/meshes/campus.dae','tunnel':'tunnel/meshes/tunnel.dae','indoor':'indoor/meshes/indoor.dae'}.get(sys.argv[1],''))" "$SKID_SCENE")
    if [ -z "$MESH" ] || [ ! -s "thirdparty/aede/src/vehicle_simulator/mesh/$MESH" ]; then
      echo "AEDE mesh for '$SKID_SCENE' not found (thirdparty/aede/src/vehicle_simulator/mesh/$MESH). Run exploration/scripts/setup.sh." >&2; exit 2
    fi
    ;;
esac
# One switch for the MUI-TARE condition. Set before the profile is loaded: explicit variables
# override profiles, and the loader rejects the cooperative handoff for independent scenes.
export SKID_MERGE_SELECTION=${SKID_MERGE_SELECTION:-commerge}
if [ "${SKID_TEAM_PLANNER:-mtare}" = mui-tare ]; then
  # The published baseline: AutoMerge-style selection, active merging, native TARE before the merge.
  export SKID_MERGE_SELECTION=automerge SKID_MTARE_COOPERATIVE=true
  export SKID_ACTIVE_MERGE=${SKID_ACTIVE_MERGE:-on} SKID_PREMERGE_EXPLORE=${SKID_PREMERGE_EXPLORE:-tare}
fi
# MUI-TARE's parts as separate choices; without them the M-TARE condition is unchanged.
export SKID_ACTIVE_MERGE=${SKID_ACTIVE_MERGE:-off} SKID_PREMERGE_EXPLORE=${SKID_PREMERGE_EXPLORE:-rssi}
case "$SKID_ACTIVE_MERGE" in
  on|off) ;;
  *) echo 'SKID_ACTIVE_MERGE must be on or off.' >&2; exit 2 ;;
esac
case "$SKID_PREMERGE_EXPLORE" in
  tare|rssi) ;;
  ours)
    if [ "${SKID_MTARE_COOPERATIVE:-false}" != true ] || [ "${SKID_TEAM_PLANNER:-mtare}" != mtare ]; then
      echo 'SKID_PREMERGE_EXPLORE=ours needs SKID_MTARE_COOPERATIVE=true and the M-TARE team planner (SKID_TEAM_PLANNER=mtare).' >&2; exit 2
    fi ;;
  *) echo 'SKID_PREMERGE_EXPLORE must be tare, rssi or ours.' >&2; exit 2 ;;
esac
case "${SKID_GB_COOP:-off}" in
  off) ;;
  on|release)
    if [ "${SKID_INDEPENDENT_RSSI:-false}" = true ]; then
      echo 'SKID_GB_COOP needs the fleet mode: not with SKID_INDEPENDENT_RSSI=true.' >&2; exit 2
    fi
    case "${SKID_COOP_FRAMES:-merge}" in
      merge|gt) ;;
      *) echo 'SKID_COOP_FRAMES must be merge or gt.' >&2; exit 2 ;;
    esac
    case "${SKID_COOP_SPEED:-achieved}" in
      achieved|configured) ;;
      *) echo 'SKID_COOP_SPEED must be achieved or configured.' >&2; exit 2 ;;
    esac ;;
  *) echo 'SKID_GB_COOP must be off, on or release.' >&2; exit 2 ;;
esac
# >>> scene fence (test: scripts/test_run_scene_fence.sh runs this block alone)
case "${SKID_SCENE_FENCE:=off}" in
  off) export SKID_SCENE_FENCE ;;
  on)
    [ "${SKID_SCENE:-campus}" = campus ] || { echo 'SKID_SCENE_FENCE=on: only the campus scene has a fence polygon (envs/gazebo/campus/ros1/config/scene_fence.yaml).' >&2; exit 2; }
    # robots 1-3; a further robot of the fleet is read later, and load_scene_profile.py takes only GBPlanner 3 / CUTE for it
    for n in 1 2 3; do
      [ "$n" -le "${SKID_ROBOT_COUNT:-3}" ] || continue
      v=SKID_R${n}_PLANNER; v=${!v:-${SKID_PLANNER:-tare}}
      case "$v" in gbplanner|cute) ;; *) echo "SKID_SCENE_FENCE=on: robot$n plans with '$v'; the fence is given to GBPlanner 3 / CUTE only (SKID_PLANNER / SKID_R${n}_PLANNER)." >&2; exit 2 ;; esac
    done
    export SKID_SCENE_FENCE ;;
  *) echo 'SKID_SCENE_FENCE must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_COOP_REGION_FENCE:=off}" in
  off) export SKID_COOP_REGION_FENCE ;;
  on) [ "$SKID_SCENE_FENCE" = on ] || { echo 'SKID_COOP_REGION_FENCE=on needs SKID_SCENE_FENCE=on (the same area).' >&2; exit 2; }
    export SKID_COOP_REGION_FENCE ;;
  *) echo 'SKID_COOP_REGION_FENCE must be on or off.' >&2; exit 2 ;;
esac
# <<< scene fence
case "${SKID_GEOFENCE_CLEAR_START:=false}" in
  true|false) export SKID_GEOFENCE_CLEAR_START ;;
  *) echo 'SKID_GEOFENCE_CLEAR_START must be true or false.' >&2; exit 2 ;;
esac
case "${SKID_GB_WAY_BACK:=all}" in
  all|art) export SKID_GB_WAY_BACK ;;
  *) echo 'SKID_GB_WAY_BACK must be all or art.' >&2; exit 2 ;;
esac
case "${SKID_RELAY_LINK_MODE:=ideal}" in
  ideal|rssi) export SKID_RELAY_LINK_MODE ;;
  *) echo 'SKID_RELAY_LINK_MODE must be ideal or rssi.' >&2; exit 2 ;;
esac
if [ "$SKID_RELAY_LINK_MODE" = rssi ] && [ "${SKID_RF_MODEL:-distance_only}" != distance_only ]; then
  echo 'SKID_RELAY_LINK_MODE=rssi computes the distance_only RSSI; SKID_RF_MODEL must be distance_only.' >&2; exit 2
fi
case "${SKID_COOP_IDLE_ROUND:=off}" in
  off) ;;
  on)
    [ "${SKID_COOP_CBBA:-off}" = on ] || { echo 'SKID_COOP_IDLE_ROUND=on needs SKID_COOP_CBBA=on.' >&2; exit 2; }
    export SKID_COOP_IDLE_ROUND ;;
  *) echo 'SKID_COOP_IDLE_ROUND must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_MEET:=off}" in
  off|opportunistic) ;;
  periodic)
    if [ "${SKID_COOP_CBBA:-off}" != on ] || [ "${SKID_GB_COOP:-off}" != on ]; then
      echo 'SKID_MEET=periodic needs SKID_COOP_CBBA=on and SKID_GB_COOP=on.' >&2; exit 2
    fi
    export SKID_MEET
    if [ -n "${SKID_MEET_MAX_GAP_S:-}" ] && [ "$SKID_MEET_MAX_GAP_S" != 360 ]; then
      echo "SKID_MEET_MAX_GAP_S=$SKID_MEET_MAX_GAP_S: not the design value (360 s); a test setting only." >&2
    fi ;;
  *) echo 'SKID_MEET must be off, periodic, or opportunistic.' >&2; exit 2 ;;
esac
# >>> first auction (test: scripts/test_run_scene_first_auction.sh runs this block alone)
case "${SKID_COOP_FIRST_AUCTION_WHOLE_TEAM:=off}" in
  off) export SKID_COOP_FIRST_AUCTION_WHOLE_TEAM ;;
  on) [ "${SKID_COOP_CBBA:-off}" = on ] || { echo 'SKID_COOP_FIRST_AUCTION_WHOLE_TEAM=on needs SKID_COOP_CBBA=on.' >&2; exit 2; }
      export SKID_COOP_FIRST_AUCTION_WHOLE_TEAM ;;
  *) echo 'SKID_COOP_FIRST_AUCTION_WHOLE_TEAM must be on or off.' >&2; exit 2 ;;
esac
# <<< first auction
# meeting rules R1-R4 (on|off, default off; need SKID_MEET=periodic)
for v in SKID_COOP_IDLE_GAP SKID_MEET_WAYS_ONLY SKID_MEET_TIMEBOX SKID_MEET_REFILL SKID_MEET_WINDOW SKID_MEET_NEAR SKID_MEET_COPRESENCE SKID_COOP_RELEASE_ON_ARRIVAL SKID_COOP_KEEP_TARGET SKID_COOP_FREE_LOCAL; do
  val="${!v:-off}"
  case "$val" in
    off) export "$v=off" ;;
    on) [ "$SKID_MEET" = periodic ] || { echo "$v=on needs SKID_MEET=periodic." >&2; exit 2; }; export "$v=on" ;;
    *) echo "$v must be on or off." >&2; exit 2 ;;
  esac
done
# corrections of the region agreement (on|off, default off; they act only with release on arrival)
for v in SKID_COOP_GIVEBACK_ZONE SKID_COOP_MEETING_JOIN SKID_COOP_TARGET_SPACING SKID_COOP_HEARD_ONLY SKID_COOP_CONSUMED_SEEN; do
  case "${!v:-off}" in
    off) export "$v=off" ;;
    on) [ "${SKID_COOP_RELEASE_ON_ARRIVAL:-off}" = on ] || { echo "$v=on needs SKID_COOP_RELEASE_ON_ARRIVAL=on." >&2; exit 2; }
        export "$v=on" ;;
    *) echo "$v must be on or off." >&2; exit 2 ;;
  esac
done
case "${SKID_WHOLE_TEAM_RENDEZVOUS:-false}" in
  false) ;;
  true)
    if [ "${SKID_RSSI_GBPLANNER:-false}" != true ] || [ "${SKID_GB_COOP:-off}" = off ] || [ "${SKID_INDEPENDENT_RSSI:-false}" = true ]; then
      echo 'SKID_WHOLE_TEAM_RENDEZVOUS=true needs SKID_RSSI_GBPLANNER=true, SKID_GB_COOP=on|release and the fleet mode.' >&2; exit 2
    fi ;;
  *) echo 'SKID_WHOLE_TEAM_RENDEZVOUS must be true or false.' >&2; exit 2 ;;
esac
case "${SKID_WHOLE_TEAM_WAIT:=explore}" in
  explore|hold) export SKID_WHOLE_TEAM_WAIT ;;
  *) echo 'SKID_WHOLE_TEAM_WAIT must be explore or hold.' >&2; exit 2 ;;
esac
case "${SKID_KEYFRAME_RECORDER:-on}" in
  on|off) ;;
  *) echo 'SKID_KEYFRAME_RECORDER must be on or off.' >&2; exit 2 ;;
esac
if [ "${SKID_TEAM_PLANNER:-mtare}" = heha ] && { [ "$SKID_ACTIVE_MERGE" = on ] || [ "$SKID_PREMERGE_EXPLORE" = tare ]; }; then
  echo 'SKID_ACTIVE_MERGE=on and SKID_PREMERGE_EXPLORE=tare are not available with SKID_TEAM_PLANNER=heha (HEHA drives its robots itself).' >&2; exit 2
fi
if [ "$SKID_PREMERGE_EXPLORE" = tare ]; then export SKID_RSSI_CUE_MIX=false; fi
# One switch for the HEHA + Ours condition: the rendezvous of the M-TARE condition before the merge, the
# team HEHA in Commerge's common frame after it (no M-TARE handoff).
if [ "${SKID_TEAM_PLANNER:-mtare}" = heha ] && [ "${SKID_HEHA_PREMERGE:-heha}" = rssi ]; then
  export SKID_INDEPENDENT_RSSI=false SKID_MTARE_COOPERATIVE=false
fi
case "${SKID_HEHA_PREMERGE:-heha}" in
  heha|rssi) ;;
  *) echo 'SKID_HEHA_PREMERGE must be heha or rssi.' >&2; exit 2 ;;
esac
case "$SKID_MERGE_SELECTION" in
  commerge|automerge) ;;
  *) echo 'SKID_MERGE_SELECTION must be commerge or automerge.' >&2; exit 2 ;;
esac
case "${SKID_MERGE_RSSI_GATE:=off}" in
  off|on) export SKID_MERGE_RSSI_GATE ;;
  *) echo 'SKID_MERGE_RSSI_GATE must be off or on.' >&2; exit 2 ;;
esac
case "${SKID_ART_TARE_RESET:-off}" in
  off|on) ;;
  *) echo 'SKID_ART_TARE_RESET must be off or on.' >&2; exit 2 ;;
esac
case "${SKID_INLIER_GROUND:-level}" in
  level|measured|ransac|attitude|guarded) ;;
  *) echo 'SKID_INLIER_GROUND must be level, measured, ransac, attitude or guarded.' >&2; exit 2 ;;
esac
case "${SKID_ART_TBAI_GEOMETRY:-measured}" in
  measured|config) ;;
  *) echo 'SKID_ART_TBAI_GEOMETRY must be measured or config.' >&2; exit 2 ;;
esac
case "${SKID_MEET_DIRECT:=off}" in
  on|off) export SKID_MEET_DIRECT ;;
  *) echo 'SKID_MEET_DIRECT must be on or off.' >&2; exit 2 ;;
esac
# >>> meet direct retry: the merge worker reads this as a number and would end at its start with any other word, and with it all registration between robots
[ "${SKID_MEET_DIRECT_RETRY_S:-off}" != off ] || SKID_MEET_DIRECT_RETRY_S=0
[[ "$SKID_MEET_DIRECT_RETRY_S" =~ ^[0-9]+(\.[0-9]+)?$ ]] || {
  echo 'SKID_MEET_DIRECT_RETRY_S must be a number of seconds, or 0 or off (no retry).' >&2; exit 2; }
export SKID_MEET_DIRECT_RETRY_S
# <<< meet direct retry
case "${SKID_MATE_ARRIVAL_LEVEL:=off}" in
  on|off) export SKID_MATE_ARRIVAL_LEVEL ;;
  *) echo 'SKID_MATE_ARRIVAL_LEVEL must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_CROSS_LEVEL_GATE:=off}" in
  on|off) export SKID_CROSS_LEVEL_GATE ;;
  *) echo 'SKID_CROSS_LEVEL_GATE must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_CROSS_CONTRADICTION:=off}" in
  on|off) export SKID_CROSS_CONTRADICTION ;;
  *) echo 'SKID_CROSS_CONTRADICTION must be on or off.' >&2; exit 2 ;;
esac
# SKID_INTRA_LOOP=on|off (default off): intra-robot loop closing (skid_intra node beside each robot's odometry:
# InLiER candidates + SOLiD's LoopCloser GICP + iSAM2) on SKID_INTRA_ROBOTS (comma list, default all); skid_merge
# sends keyframes with the correction and re-sends moved ones as pose batches at meetings (SKID_INTRA_AT_MEETINGS=on,
# default; off = whenever the link is up). Planners keep the raw odometry. Build: -DSKID_BUILD_INTRA_NODE=ON.
# Meeting mode requires both robots' fresh gather states in the same epoch through the link relay; unacked
# batches are retained for the next meeting. Rebuild the merge nodes and relay together (updated wire payload).
case "${SKID_INTRA_LOOP:=off}" in
  on|off) export SKID_INTRA_LOOP ;;
  *) echo 'SKID_INTRA_LOOP must be on or off.' >&2; exit 2 ;;
esac
# SKID_R1_MAX_SPEED / SKID_R2_MAX_SPEED=<m/s> (default empty = the platform's speed; ANYmal 0.3): one value for the robot's
# local planner, path follower, ART max_lon_vel, GBPlanner v_max / v_homing_max and (ANYmal) the bridge's commit speed.
# SKID_INTRA_NATURAL=on|off (default off; with SKID_INTRA_AT_MEETINGS): the meeting that sends the pose batches is the
# natural one (coop_node's fusion_complete: a new robot joined, or a new proximity episode + motion), not the scheduled
# gather; one batch per pair per episode, sender and receiver both check. An accepted registration alone sends nothing.
case "${SKID_MEET_MATE_PROXIMITY_M:=0}" in
  ''|*[!0-9.]*|*.*.*) echo 'SKID_MEET_MATE_PROXIMITY_M must be a number of metres (0 = off).' >&2; exit 2 ;;
  *) export SKID_MEET_MATE_PROXIMITY_M ;;
esac
case "${SKID_MEET_MATE_REGISTER:=off}" in
  on|off) export SKID_MEET_MATE_REGISTER ;;
  *) echo 'SKID_MEET_MATE_REGISTER must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_MEET_MATE_REGISTER_TIMEOUT_S:=60}" in
  ''|*[!0-9.]*|*.*.*) echo 'SKID_MEET_MATE_REGISTER_TIMEOUT_S must be a number of seconds.' >&2; exit 2 ;;
  *) export SKID_MEET_MATE_REGISTER_TIMEOUT_S ;;
esac
case "${SKID_JOIN_CLOSE:=off}" in
  on|off) export SKID_JOIN_CLOSE ;;
  *) echo 'SKID_JOIN_CLOSE must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_MATCHER:=inlier}" in
  inlier|solid) export SKID_MATCHER ;;
  *) echo 'SKID_MATCHER must be inlier or solid.' >&2; exit 2 ;;
esac
case "${SKID_MEET_BEFORE_JOIN:=off}" in
  off) export SKID_MEET_BEFORE_JOIN ;;
  on) export SKID_MEET_BEFORE_JOIN
    for v in SKID_MEET_BEFORE_JOIN_DBM=-48 SKID_MEET_BEFORE_JOIN_HOLD_S=3 SKID_MEET_BEFORE_JOIN_RETRY_S=30; do
      k=${v%%=*}; export "$k=${!k:-${v#*=}}"
      [[ "${!k}" =~ ^-?[0-9]+(\.[0-9]+)?$ ]] || { echo "$k must be a number." >&2; exit 2; }
    done ;;
  *) echo 'SKID_MEET_BEFORE_JOIN must be on or off.' >&2; exit 2 ;;
esac
if [ "$SKID_MEET_MATE_REGISTER" = on ] && ! awk -v r="$SKID_MEET_MATE_PROXIMITY_M" 'BEGIN { exit !(r > 0) }'; then
  echo 'SKID_MEET_MATE_REGISTER=on needs SKID_MEET_MATE_PROXIMITY_M > 0 (it is the proximity meeting that registers).' >&2
  exit 2
fi
case "${SKID_MEET_MATE_REGISTER_AT:=closest}" in
  closest|distance|rssi) export SKID_MEET_MATE_REGISTER_AT ;;
  *) echo 'SKID_MEET_MATE_REGISTER_AT must be closest, distance or rssi.' >&2; exit 2 ;;
esac
case "${SKID_MEET_APPROACH:-off}" in
  off) export SKID_MEET_APPROACH=off ;;
  on) [ "$SKID_MEET" = periodic ] && [ "${SKID_MEET_MATE_REGISTER:-off}" = on ] && [ "$SKID_MEET_MATE_REGISTER_AT" != closest ] ||
        { echo 'SKID_MEET_APPROACH=on needs SKID_MEET=periodic, SKID_MEET_MATE_REGISTER=on and SKID_MEET_MATE_REGISTER_AT=distance or rssi.' >&2; exit 2; }
      export SKID_MEET_APPROACH=on ;;
  *) echo 'SKID_MEET_APPROACH must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_MEET_MATE_REGISTER_M:=5}" in
  ''|*[!0-9.]*|*.*.*|.*) echo 'SKID_MEET_MATE_REGISTER_M must be a number of metres above 0.' >&2; exit 2 ;;
  *) export SKID_MEET_MATE_REGISTER_M ;;
esac
case "${SKID_MEET_MATE_REGISTER_DBM:=-40}" in
  ''|-|*[!0-9.-]*|*.*.*|?*-*|.*|-.*) echo 'SKID_MEET_MATE_REGISTER_DBM must be a level in dBm (e.g. -40).' >&2; exit 2 ;;
  *) export SKID_MEET_MATE_REGISTER_DBM ;;
esac
case "${SKID_MEET_MATE_REGISTER_MAX_WAIT_S:=120}" in
  ''|*[!0-9.]*|*.*.*|.*) echo 'SKID_MEET_MATE_REGISTER_MAX_WAIT_S must be a number of seconds above 0.' >&2; exit 2 ;;
  *) export SKID_MEET_MATE_REGISTER_MAX_WAIT_S ;;
esac
if ! awk -v m="$SKID_MEET_MATE_REGISTER_M" -v w="$SKID_MEET_MATE_REGISTER_MAX_WAIT_S" 'BEGIN { exit !(m > 0 && w > 0) }'; then
  echo 'SKID_MEET_MATE_REGISTER_M and SKID_MEET_MATE_REGISTER_MAX_WAIT_S must be above 0.' >&2
  exit 2
fi
if [ "$SKID_MEET_MATE_REGISTER_AT" != closest ] && [ "$SKID_MEET_MATE_REGISTER" != on ]; then
  echo "SKID_MEET_MATE_REGISTER_AT=$SKID_MEET_MATE_REGISTER_AT needs SKID_MEET_MATE_REGISTER=on (it is that meeting's request)." >&2
  exit 2
fi
case "${SKID_INTRA_NATURAL:=off}" in
  on|off) export SKID_INTRA_NATURAL ;;
  *) echo 'SKID_INTRA_NATURAL must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_INTRA_AT_MEETINGS:=on}" in
  on|off) export SKID_INTRA_AT_MEETINGS ;;
  *) echo 'SKID_INTRA_AT_MEETINGS must be on or off.' >&2; exit 2 ;;
esac
export SKID_INTRA_ROBOTS="${SKID_INTRA_ROBOTS:-}"
# SKID_INTRA_ODOM_CONSISTENCY=on|off (default off = as before: a candidate within the 10 m odometry radius is accepted
# on GICP fitness < 0.3 alone): with SKID_INTRA_LOOP, a candidate must also agree with the relative pose of its two
# keyframes in skid_intra's current estimate: the descriptor's yaw (either sign) within 30 deg of their relative yaw
# (checked before GICP), and the loop's translation within 2.0 m of their relative translation (after GICP). A
# rejection is logged in skid_intra/intra_<robot>.jsonl (candidate_rejected: odom_yaw_inconsistent |
# odom_translation_inconsistent). Seen in a run: the ANYmal closed two loops 8 m apart, facing opposite ways.
case "${SKID_INTRA_ODOM_CONSISTENCY:=off}" in
  on|off) export SKID_INTRA_ODOM_CONSISTENCY ;;
  *) echo 'SKID_INTRA_ODOM_CONSISTENCY must be on or off.' >&2; exit 2 ;;
esac
# SKID_INTRA_REGISTRATION=gicp|kiss (default gicp = as before): with SKID_INTRA_LOOP, what registers a candidate. kiss: as
# between robots, KISS-Matcher and small_gicp with the two-way check on up to ten joined keyframes, in a child process of
# each robot's skid_intra; the 10 m, 30 deg and 2 m limits against the odometry stay.
case "${SKID_INTRA_REGISTRATION:=gicp}" in
  gicp|kiss) export SKID_INTRA_REGISTRATION ;;
  *) echo 'SKID_INTRA_REGISTRATION must be gicp or kiss.' >&2; exit 2 ;;
esac
# The robot's own path graph (skid_intra), each default = as before:
#   SKID_INTRA_ODOM_EDGE=plain|cauchy (default plain): cauchy = a Cauchy kernel on the odometry edges, as the loops have, so
#     that one step at which the odometry slipped can give way instead of bending the whole path
#   SKID_INTRA_ODOM_SIGMA_M, SKID_INTRA_ODOM_SIGMA_DEG (default 0.1, 1.0): the odometry's noise per keyframe
#   SKID_INTRA_KEYFRAME_S (default 0): with SKID_INTRA_DESCRIPTOR=solid a keyframe every so many seconds instead of every 1 m or 10 deg
#   SKID_INTRA_OWN_THREAD=on|off (default off): registrations in a thread of their own, beside the node's topics
case "${SKID_INTRA_ODOM_EDGE:=plain}" in
  plain|cauchy) export SKID_INTRA_ODOM_EDGE ;;
  *) echo 'SKID_INTRA_ODOM_EDGE must be plain or cauchy.' >&2; exit 2 ;;
esac
case "${SKID_INTRA_OWN_THREAD:=off}" in
  on|off) export SKID_INTRA_OWN_THREAD ;;
  *) echo 'SKID_INTRA_OWN_THREAD must be on or off.' >&2; exit 2 ;;
esac
[[ "${SKID_INTRA_KEYFRAME_S:=0}" =~ ^[0-9]*\.?[0-9]+$ ]] || { echo 'SKID_INTRA_KEYFRAME_S must be a number, 0 = off.' >&2; exit 2; }
export SKID_INTRA_KEYFRAME_S
for v in SKID_INTRA_ODOM_SIGMA_M:0.1 SKID_INTRA_ODOM_SIGMA_DEG:1.0; do
  n=${v%%:*}; [ -n "${!n:-}" ] || printf -v "$n" '%s' "${v#*:}"
  [[ "${!n}" =~ ^[0-9]*\.?[0-9]+$ ]] && awk "BEGIN{exit !(${!n} > 0)}" || { echo "$n must be a number above 0." >&2; exit 2; }
  export "${n?}"
done
# SKID_INTRA_4DOF=off|on|<robots> (default off = as before: the intra-robot pose graph moves all six degrees of freedom):
# with SKID_INTRA_LOOP, the accepted loops of the named robots (comma list, e.g. robot2; on = every robot) correct x, y,
# z and yaw only; roll and pitch stay the raw odometry's. The other robots keep six degrees of freedom.
# Relies on odometry that is level (gravity-aligned): a tilt of the odometry itself is kept.
[[ "${SKID_INTRA_4DOF:=off}" =~ ^(on|off|robot[0-9]+(,robot[0-9]+)*)$ ]] ||
  { echo 'SKID_INTRA_4DOF must be off, on or a comma list of robots (robot2,robot3).' >&2; exit 2; }
export SKID_INTRA_4DOF
# SKID_R2_RELEVEL=on|off (default off = as before: the backend's pose passes unchanged) robot2 with an estimated
# odometry backend (not gt): lio_odom_adapter.py re-levels the pose. FAST-LIO's world frame is not exactly the IMU
# frame of the standstill the gravity vector comes from (its first poses are already rotated 0.2-0.6 deg, and its world
# tilts further in the first minutes of walking), which leaves a constant 0.3-1.0 deg roll / pitch error in the level
# frame. on: the mean accelerometer reading over SKID_R2_RELEVEL_TAU_S (default 20 s), rotated with the backend's own
# rotation, is "up"; the pose is rotated by the tilt-only correction and the position re-integrated from the backend's
# increments. Inputs: gated IMU acceleration and the backend's odometry only (no gyro, no IMU orientation, no GT).
# The correction is blended in over the first SKID_R2_RELEVEL_TAU_S seconds; <run>/robot2_relevel_status.jsonl gets a
# line every 10 s (correction_deg).
# SKID_LIO_FORCE_LOG=on|off (default off) log only, every robot with an estimated odometry: <run>/robot<n>_lio_force.jsonl gets per
# published pose the mean accelerometer reading and the attitude, from which the odometry's tilt error can be seen at every keyframe.
case "${SKID_LIO_FORCE_LOG:=off}" in
  on|off) export SKID_LIO_FORCE_LOG ;;
  *) echo 'SKID_LIO_FORCE_LOG must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_R2_RELEVEL:=off}" in
  on|off) export SKID_R2_RELEVEL ;;
  *) echo 'SKID_R2_RELEVEL must be on or off.' >&2; exit 2 ;;
esac
: "${SKID_R2_RELEVEL_TAU_S:=20}"
[[ "$SKID_R2_RELEVEL_TAU_S" =~ ^[0-9]+(\.[0-9]+)?$ && ! "$SKID_R2_RELEVEL_TAU_S" =~ ^[0.]+$ ]] || {
  echo 'SKID_R2_RELEVEL_TAU_S must be a number of seconds > 0.' >&2; exit 2; }
export SKID_R2_RELEVEL_TAU_S
case "${SKID_MERGE_MIN_AREA:=6}" in
  ''|*[!0-9]*|0) echo 'SKID_MERGE_MIN_AREA must be an integer >= 1.' >&2; exit 2 ;;
  *) export SKID_MERGE_MIN_AREA ;;
esac
# >>> gt-oracle refusal (test: scripts/test_run_scene_gt_refusal.sh runs this block alone)
# The oracle switches are accepted by the source stack but nothing in SKiD-SLAM++ reads them: skid_robot.launch always
# starts skid_merge (registration), coop_view takes its frames only from /<robot>/skid/map_merge/state. A run with
# them would silently be a registration run. Refused until a gt merge-state node exists.
if [ "${SKID_MERGE_SERVER:-}" = gt ] || [ "${SKID_COOP_FRAMES:-}" = gt ]; then
  echo 'SKID_MERGE_SERVER=gt / SKID_COOP_FRAMES=gt: not implemented in SKiD-SLAM++: no gt merge node (skid_merge always runs).' >&2; exit 2
fi
# <<< gt-oracle refusal
case "${SKID_MERGE_SERVER:-commerge}" in
  commerge|commergepp_inlier) ;;
  skid) ;;   # SKiD-SLAM++: each robot merges on its own (skid_merge); no server

  gt)
    if [ "${SKID_MERGE_VERIFY:-off}" = on ] || [ "$SKID_ACTIVE_MERGE" = on ] || [ "$SKID_MERGE_SELECTION" != commerge ]; then
      echo 'SKID_MERGE_SERVER=gt has nothing to verify or select: not with SKID_MERGE_VERIFY=on, SKID_ACTIVE_MERGE=on or SKID_MERGE_SELECTION=automerge.' >&2; exit 2
    fi ;;
  *) echo 'SKID_MERGE_SERVER must be commerge, commergepp_inlier or gt.' >&2; exit 2 ;;
esac
PROFILE_EXPORTS=$(python3 envs/common/ros1/skid_exploration/scripts/load_scene_profile.py "$SKID_SCENE") || exit 2
eval "$PROFILE_EXPORTS"
# robots with settings: the fleet's; robots 1-3 also in a reduced independent roster
n_robots=${SKID_ROBOT_COUNT:-3}; [ "$n_robots" -ge 3 ] || n_robots=3
[ -z "$SKID_SOLO" ] || [ "${SKID_SOLO#robot}" -le "$n_robots" ] || {
  echo "SKID_SOLO=$SKID_SOLO: the fleet ${SKID_FLEET:-} has $n_robots robots." >&2; exit 2; }
# >>> odometry backend check (scripts/test_run_scene_bievr_backend.sh runs this block alone)
# Odometry backend of each robot (SKID_LIO_BACKEND, per robot SKID_R<n>_LIO_BACKEND; load_scene_profile.py checked
# the values). Resolved here and exported per robot; the backend each launched robot needs must be installed.
lio_ws=${SKID_WS:-/skidpp_ws}
for i in $(seq 1 "${n_robots:-3}"); do
  k=SKID_R${i}_LIO_BACKEND; b=${!k:-${SKID_LIO_BACKEND:-gt}}; pk=SKID_R${i}_PLATFORM
  # a robot whose platform is not set (this block alone, scripts/test_run_scene_bievr_backend.sh): robot2 is the ANYmal
  type=${!pk:-$([ "$i" = 2 ] && echo anymal_c || echo scout)}
  case "$b" in
    gt|fastlio|kissicp|kissimu) ;;
    bievr) [ "$type" = anymal_c ] || { echo "$k=bievr: BIEVR-LIO is set up for an ANYmal C only (robot$i: $type)." >&2; exit 2; } ;;
    *) echo "$k must be gt, fastlio, kissicp or kissimu$([ "$type" = anymal_c ] && echo " (an ANYmal C also bievr)")." >&2; exit 2 ;;
  esac
  export "$k=$b"
  if [ -n "$SKID_SOLO" ]; then [ "$SKID_SOLO" = robot$i ] || continue; else [ "$i" -le "${SKID_ROBOT_COUNT:-3}" ] || continue; fi
  lk=SKID_R${i}_LIDAR; sensor=${!lk:-os1}
  [ "${!pk:-scout}" = drone ] && [ "${SKID_DRONE_MODE:-planar}" = aerial ] && sensor=mid360
  case "$b" in
    fastlio)
      [ -x "$lio_ws/devel/lib/fast_lio/fastlio_mapping" ] || {
        echo "$k=$b: no FAST-LIO build ($lio_ws/devel/lib/fast_lio/fastlio_mapping); setup.sh step 1b, then catkin build fast_lio." >&2; exit 2; }
      [ -f envs/common/ros1/skid_exploration/config/lio/fastlio_$sensor.yaml ] || {
        echo "$k=$b: no FAST-LIO config for the $sensor LiDAR (skid_exploration/config/lio/fastlio_$sensor.yaml)." >&2; exit 2; } ;;
    bievr)
      bnode=$lio_ws/devel/lib/bievr_lio_ros1/process_topics
      [ -x "$bnode" ] || {
        echo "$k=bievr: no BIEVR-LIO node ($bnode). The package bievr_lio_ros1 is skipped in a build without the BIEVR-LIO prefix; optional: scripts/setup_bievr_lio.sh, then catkin build bievr_lio_ros1 (envs/common/ros1/bievr_lio_ros1/README.md)." >&2; exit 2; }
      # only the prefix's library: ROS libraries resolve through the environment roslaunch gets later
      ! ldd "$bnode" 2>&1 | grep -q 'libbievr_lio.*not found' || {
        echo "$k=bievr: libbievr_lio.so of process_topics is not found (the prefix it was built against, BIEVR_LIO_ROOT, is not in this container)." >&2; exit 2; }
      bcfg=${SKID_BIEVR_SENSOR_CONFIG:-envs/common/ros1/bievr_lio_ros1/config/bievr_$sensor.yaml}
      [ -f "$bcfg" ] || {
        echo "$k=bievr: no BIEVR-LIO sensor config for the $sensor LiDAR ($bcfg; SKID_BIEVR_SENSOR_CONFIG names another file)." >&2; exit 2; }
      bpar=${SKID_BIEVR_PARAMS:-envs/common/ros1/bievr_lio_ros1/config/params.yaml}
      [ -f "$bpar" ] || { echo "$k=bievr: no BIEVR-LIO parameter file at SKID_BIEVR_PARAMS=$bpar." >&2; exit 2; }
      case "$bcfg$bpar" in *[[:space:]]*) echo "$k=bievr: SKID_BIEVR_SENSOR_CONFIG / SKID_BIEVR_PARAMS must not contain white space." >&2; exit 2 ;; esac ;;
    kissicp)
      [ -d "${SKID_KISS_PYTHONPATH:-/skidpp_ws/pydeps}/kiss_icp" ] || {
        echo "$k=kissicp: kiss-icp is not installed in ${SKID_KISS_PYTHONPATH:-/skidpp_ws/pydeps} (setup.sh step 1b)." >&2; exit 2; } ;;
    kissimu)
      kroot=${KISS_IMU_ROOT:-/kiss}
      [ -f "$kroot/configs/sim/$sensor.yaml" ] && [ -f "$kroot/kiss_imu_ros1/scripts/kiss_imu_node.py" ] || {
        echo "$k=kissimu: no KISS-IMU repository with configs/sim/$sensor.yaml at KISS_IMU_ROOT=$kroot." >&2; exit 2; }
      [ -d "${SKID_KISSIMU_PYTHONPATH:-/kiss/.pydeps38}" ] || {
        echo "$k=kissimu: no KISS-IMU python deps at ${SKID_KISSIMU_PYTHONPATH:-/kiss/.pydeps38}." >&2; exit 2; }
      [ -e "$lio_ws/src/kiss_imu_ros1" ] || {
        echo "$k=kissimu: kiss_imu_ros1 is not in the workspace ($lio_ws/src/kiss_imu_ros1 -> \$KISS_IMU_ROOT/kiss_imu_ros1)." >&2; exit 2; } ;;
  esac
done
# <<< odometry backend check
if [ "${SKID_INDEPENDENT_RSSI:-false}" = true ] && { [ "$SKID_ACTIVE_MERGE" = on ] || [ "$SKID_PREMERGE_EXPLORE" = tare ]; }; then
  echo 'SKID_ACTIVE_MERGE=on and SKID_PREMERGE_EXPLORE=tare need the fleet merge pipeline: not with SKID_INDEPENDENT_RSSI=true.' >&2; exit 2
fi
# Simulation speed cap (see the head of this file). The default applies to the measured case only.
if [ -z "${SKID_SIM_RTF_MAX:-}" ]; then
  SKID_SIM_RTF_MAX=0
  if [ "${SKID_ROBOT_COUNT:-3}" = 3 ] && [ "${SKID_OS1_GPU:-true}" = true ] && [ "${SKID_R1_LIDAR:-}" = os1 ] &&
     [ "${SKID_R2_LIDAR:-}" = os1 ] && [ "${SKID_R3_LIDAR:-}" = os1 ]; then SKID_SIM_RTF_MAX=0.2; fi
fi
python3 -c 'import sys; f = float(sys.argv[1]); sys.exit(0 if 0 <= f <= 10 else 1)' "$SKID_SIM_RTF_MAX" 2>/dev/null || {
  echo 'SKID_SIM_RTF_MAX must be a number: 0 (no cap) or the largest simulation speed as a factor of real time.' >&2; exit 2; }
export SKID_SIM_RTF_MAX
# The robots' origin initialisation has a wall-clock limit of 15 s, meant for a simulation at about real time: under
# a cap of F the same simulated time takes 1/F as long (a value given by the caller is kept).
if [ "$SKID_SIM_RTF_MAX" != 0 ] && [ -z "${SKID_ORIGIN_INIT_TIMEOUT_S:-}" ]; then
  export SKID_ORIGIN_INIT_TIMEOUT_S=$(python3 -c 'import sys; print(round(15.0 / min(1.0, float(sys.argv[1])), 1))' "$SKID_SIM_RTF_MAX")
fi
case "${SKID_ART_TARE_BLOCK:=on}" in
  on|off) export SKID_ART_TARE_BLOCK ;;
  *) echo 'SKID_ART_TARE_BLOCK must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_TARE_AERIAL_FOLLOW:=continuous}" in
  continuous|hop) export SKID_TARE_AERIAL_FOLLOW ;;
  *) echo 'SKID_TARE_AERIAL_FOLLOW must be continuous or hop.' >&2; exit 2 ;;
esac
case "${SKID_TARE_AERIAL_SNAPSHOT_EXPIRED:=repin}" in
  repin|fail) export SKID_TARE_AERIAL_SNAPSHOT_EXPIRED ;;
  *) echo 'SKID_TARE_AERIAL_SNAPSHOT_EXPIRED must be repin or fail.' >&2; exit 2 ;;
esac
case "${SKID_TARE_NO_CANDIDATE_RECOVERY:=true}" in
  true|false) export SKID_TARE_NO_CANDIDATE_RECOVERY ;;
  *) echo 'SKID_TARE_NO_CANDIDATE_RECOVERY must be true or false.' >&2; exit 2 ;;
esac
[[ "${SKID_TARE_NO_CANDIDATE_RECOVERY_CYCLES:=3}" =~ ^[1-9][0-9]*$ ]] || {
  echo 'SKID_TARE_NO_CANDIDATE_RECOVERY_CYCLES must be a whole number >= 1.' >&2; exit 2; }
[[ "${SKID_TARE_NO_CANDIDATE_RECOVERY_DIST_M:=1.5}" =~ ^[0-9]*\.?[0-9]+$ ]] || {
  echo 'SKID_TARE_NO_CANDIDATE_RECOVERY_DIST_M must be a positive number (m).' >&2; exit 2; }
[[ "${SKID_TARE_NO_CANDIDATE_RECOVERY_TIMEOUT_S:=20}" =~ ^[0-9]*\.?[0-9]+$ ]] || {
  echo 'SKID_TARE_NO_CANDIDATE_RECOVERY_TIMEOUT_S must be a positive number (s).' >&2; exit 2; }
export SKID_TARE_NO_CANDIDATE_RECOVERY_CYCLES SKID_TARE_NO_CANDIDATE_RECOVERY_DIST_M SKID_TARE_NO_CANDIDATE_RECOVERY_TIMEOUT_S
case "${SKID_MTARE_KEEP_DRIVEN_EDGES:=on}" in
  on|off) export SKID_MTARE_KEEP_DRIVEN_EDGES ;;
  *) echo 'SKID_MTARE_KEEP_DRIVEN_EDGES must be on or off.' >&2; exit 2 ;;
esac
[[ "${SKID_MTARE_DEFER_BLACKLIST_COUNT:=3}" =~ ^[0-9]+$ ]] || {
  echo 'SKID_MTARE_DEFER_BLACKLIST_COUNT must be a whole number >= 0.' >&2; exit 2; }
export SKID_MTARE_DEFER_BLACKLIST_COUNT
case "${SKID_MTARE_UNASSIGNED_FALLBACK:=true}" in
  true|false) export SKID_MTARE_UNASSIGNED_FALLBACK ;;
  *) echo 'SKID_MTARE_UNASSIGNED_FALLBACK must be true or false.' >&2; exit 2 ;;
esac
case "${SKID_MTARE_DEFER_BLACKLIST_GUARD:=true}" in
  true|false) export SKID_MTARE_DEFER_BLACKLIST_GUARD ;;
  *) echo 'SKID_MTARE_DEFER_BLACKLIST_GUARD must be true or false.' >&2; exit 2 ;;
esac
[[ "${SKID_MTARE_CELL_FRONTIER_MIN:=tare}" =~ ^(tare|[0-9]+)$ ]] || {
  echo 'SKID_MTARE_CELL_FRONTIER_MIN must be tare or a whole number >= 0.' >&2; exit 2; }
export SKID_MTARE_CELL_FRONTIER_MIN
case "${SKID_HEHA_MASK_TEAMMATES:=on}" in
  on|off) export SKID_HEHA_MASK_TEAMMATES ;;
  *) echo 'SKID_HEHA_MASK_TEAMMATES must be on or off.' >&2; exit 2 ;;
esac
[[ "${SKID_HEHA_START_HEIGHT:=0.35}" =~ ^[0-9]*\.?[0-9]+$ ]] || {
  echo 'SKID_HEHA_START_HEIGHT must be a number >= 0 (m).' >&2; exit 2; }
export SKID_HEHA_START_HEIGHT
case "${SKID_HEHA_GUIDE_UNTIL_TEAM_JOINED:=on}" in
  on|off) export SKID_HEHA_GUIDE_UNTIL_TEAM_JOINED ;;
  *) echo 'SKID_HEHA_GUIDE_UNTIL_TEAM_JOINED must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_ANYMAL_START_LOOK_AROUND:=off}" in
  on|off) export SKID_ANYMAL_START_LOOK_AROUND ;;
  *) echo 'SKID_ANYMAL_START_LOOK_AROUND must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_ANYMAL_TILT_RELEASE:=on}" in
  on|off) export SKID_ANYMAL_TILT_RELEASE ;;
  *) echo 'SKID_ANYMAL_TILT_RELEASE must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_BATTERY:=off}" in
  on|off) export SKID_BATTERY ;;
  *) echo 'SKID_BATTERY must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_COOP_TARGET_LOCAL:=off}" in
  on|off) export SKID_COOP_TARGET_LOCAL ;;
  *) echo 'SKID_COOP_TARGET_LOCAL must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_COOP_REASSIGN_CLEAR:=off}" in
  on) [[ "${SKID_COOP_AGREED_REGION:-off}" == on ]] || {
        echo 'SKID_COOP_REASSIGN_CLEAR=on needs SKID_COOP_AGREED_REGION=on (the key of a new assignment).' >&2; exit 2; }
      export SKID_COOP_REASSIGN_CLEAR ;;
  off) export SKID_COOP_REASSIGN_CLEAR ;;
  *) echo 'SKID_COOP_REASSIGN_CLEAR must be on or off.' >&2; exit 2 ;;
esac
[[ -z "${SKID_AERIAL_BODY_RADIUS_M:=}" ]] || { [[ "$SKID_AERIAL_BODY_RADIUS_M" =~ ^[0-9]+(\.[0-9]+)?$ ]] &&
    awk -v r="$SKID_AERIAL_BODY_RADIUS_M" 'BEGIN { exit !(r >= 0.4 && r <= 1.5) }'; } || {
  echo 'SKID_AERIAL_BODY_RADIUS_M must be 0.4 to 1.5 (m), or empty (0.55).' >&2; exit 2; }
export SKID_AERIAL_BODY_RADIUS_M
case "${SKID_COOP_KEEP_HOMING:=off}" in
  on|off) export SKID_COOP_KEEP_HOMING ;;
  *) echo 'SKID_COOP_KEEP_HOMING must be on or off.' >&2; exit 2 ;;
esac
[[ "${SKID_GB_TIME_BUDGET_S:=}" =~ ^([1-9][0-9]*)?$ ]] || {
  echo 'SKID_GB_TIME_BUDGET_S must be a whole number of seconds, or empty (the planner configuration of each robot).' >&2; exit 2; }
export SKID_GB_TIME_BUDGET_S
case "${SKID_TF_TREE_FIX:=off}" in
  on|off) export SKID_TF_TREE_FIX ;;
  *) echo 'SKID_TF_TREE_FIX must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_DRONE_GROUND_CAP:=off}" in
  on|off) export SKID_DRONE_GROUND_CAP ;;
  *) echo 'SKID_DRONE_GROUND_CAP must be on or off.' >&2; exit 2 ;;
esac
for v in SKID_DRONE_GROUND_CAP_STALE SKID_DRONE_NEARBY_GROUND SKID_AERIAL_BELOW_BAND_CLIMB SKID_AERIAL_INFLIGHT_HEIGHT; do
  case "${!v:-off}" in
    on|off) export "$v=${!v:-off}" ;;
    *) echo "$v must be on or off." >&2; exit 2 ;;
  esac
done
[[ "${SKID_DRONE_FLOOR_RANGE_M:=}" =~ ^([0-9]*\.?[0-9]+)?$ ]] || {
  echo 'SKID_DRONE_FLOOR_RANGE_M must be a number (m), or empty.' >&2; exit 2; }
export SKID_DRONE_FLOOR_RANGE_M
[[ "${SKID_AERIAL_BELOW_BAND_MAX_DEFICIT:=}" =~ ^([0-9]*\.?[0-9]+)?$ ]] || {
  echo 'SKID_AERIAL_BELOW_BAND_MAX_DEFICIT must be a number > 0 (m), or empty.' >&2; exit 2; }
export SKID_AERIAL_BELOW_BAND_MAX_DEFICIT
case "${SKID_RSSI_RELEASE_FIX:=off}" in
  on|off) export SKID_RSSI_RELEASE_FIX ;;
  *) echo 'SKID_RSSI_RELEASE_FIX must be on or off.' >&2; exit 2 ;;
esac
# >>> rssi adaptive
case "${SKID_RSSI_ADAPTIVE:=off}" in
  off) export SKID_RSSI_ADAPTIVE ;;
  on)
    if [ "${SKID_RSSI_GBPLANNER:-false}" != true ] || [ "${SKID_RSSI_ANCHOR_ESTIMATE:-false}" != true ]; then
      echo 'SKID_RSSI_ADAPTIVE=on needs SKID_RSSI_GBPLANNER=true and SKID_RSSI_ANCHOR_ESTIMATE=true.' >&2; exit 2
    fi
    export SKID_RSSI_ADAPTIVE ;;
  *) echo 'SKID_RSSI_ADAPTIVE must be on or off.' >&2; exit 2 ;;
esac
[[ "${SKID_RSSI_ADAPTIVE_WEIGHTS:=}" =~ ^((0(\.[0-9]+)?|1(\.0+)?),){3}(0(\.[0-9]+)?|1(\.0+)?)$ || -z "$SKID_RSSI_ADAPTIVE_WEIGHTS" ]] || {
  echo 'SKID_RSSI_ADAPTIVE_WEIGHTS must be four numbers from 0 to 1 with commas between them (w_E rising, stalled, repeating, w_C), or empty.' >&2; exit 2; }
export SKID_RSSI_ADAPTIVE_WEIGHTS
# <<< rssi adaptive
case "${SKID_COOP_GATE_FALLBACK:=off}" in
  on|off) export SKID_COOP_GATE_FALLBACK ;;
  *) echo 'SKID_COOP_GATE_FALLBACK must be on or off.' >&2; exit 2 ;;
esac
# SKID_COOP_TARGET_STRICT=on|off  gbplanner: a fresh coop target forces the step whenever a connected place is clearly
#   closer (route-gate refusals fall back to distance); every refusal logged (run12_plan row 21). Default off.
case "${SKID_COOP_TARGET_STRICT:=off}" in
  on|off) export SKID_COOP_TARGET_STRICT ;;
  *) echo 'SKID_COOP_TARGET_STRICT must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_STEER_CONTINUE_DEADLINE:=off}" in
  on|off) export SKID_STEER_CONTINUE_DEADLINE ;;
  *) echo 'SKID_STEER_CONTINUE_DEADLINE must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_COOP_CONTINUE_REKEY:=off}" in
  on|off) export SKID_COOP_CONTINUE_REKEY ;;
  *) echo 'SKID_COOP_CONTINUE_REKEY must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_COOP_GAIN_ENVELOPE:=off}" in
  on|off) export SKID_COOP_GAIN_ENVELOPE ;;
  *) echo 'SKID_COOP_GAIN_ENVELOPE must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_TBAI_RESTART_TF_GUARD:=off}" in
  on|off) export SKID_TBAI_RESTART_TF_GUARD ;;
  *) echo 'SKID_TBAI_RESTART_TF_GUARD must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_ART_MAP_STALE:=off}" in
  on|off) export SKID_ART_MAP_STALE ;;
  *) echo 'SKID_ART_MAP_STALE must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_ART_LIVE_OBSTACLES:=off}" in
  on|off) export SKID_ART_LIVE_OBSTACLES ;;
  *) echo 'SKID_ART_LIVE_OBSTACLES must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_AERIAL_ESCAPE_BY_TIME:=off}" in
  on) [ "${SKID_AERIAL_RIM_ESCAPE:-off}" = on ] || { echo 'SKID_AERIAL_ESCAPE_BY_TIME=on needs SKID_AERIAL_RIM_ESCAPE=on.' >&2; exit 2; }; export SKID_AERIAL_ESCAPE_BY_TIME ;;
  off) export SKID_AERIAL_ESCAPE_BY_TIME ;;
  *) echo 'SKID_AERIAL_ESCAPE_BY_TIME must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_AERIAL_EARLY_BRAKING:=off}" in
  on|off) export SKID_AERIAL_EARLY_BRAKING ;;
  *) echo 'SKID_AERIAL_EARLY_BRAKING must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_AERIAL_COMMAND_LOG:=off}" in
  on|off) export SKID_AERIAL_COMMAND_LOG ;;
  *) echo 'SKID_AERIAL_COMMAND_LOG must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_COOP_ASK_MISSING:=off}" in
  on|off) export SKID_COOP_ASK_MISSING ;;
  *) echo 'SKID_COOP_ASK_MISSING must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_COOP_LOG_DROPPED:=off}" in
  on|off) export SKID_COOP_LOG_DROPPED ;;
  *) echo 'SKID_COOP_LOG_DROPPED must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_COOP_IGNORE_EMPTY_OK:=off}" in
  on|off) export SKID_COOP_IGNORE_EMPTY_OK ;;
  *) echo 'SKID_COOP_IGNORE_EMPTY_OK must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_ROUTE_NO_WAY_AT_ONCE:=off}" in
  on|off) export SKID_ROUTE_NO_WAY_AT_ONCE ;;
  *) echo 'SKID_ROUTE_NO_WAY_AT_ONCE must be on or off.' >&2; exit 2 ;;
esac
# >>> art keep way
case "${SKID_ART_KEEP_WAY:=off}" in
  on|off) export SKID_ART_KEEP_WAY ;;
  *) echo 'SKID_ART_KEEP_WAY must be on or off.' >&2; exit 2 ;;
esac
[[ "$SKID_ART_KEEP_WAY" == off || "${SKID_ART_LIVE_OBSTACLES:-off}" == on ]] || {
  echo 'SKID_ART_KEEP_WAY=on needs SKID_ART_LIVE_OBSTACLES=on (the scans say whether the way the robot keeps is still free).' >&2; exit 2; }
# <<< art keep way
case "${SKID_ART_LOOK_FIRST:=off}" in
  on|off) export SKID_ART_LOOK_FIRST ;;
  *) echo 'SKID_ART_LOOK_FIRST must be on or off.' >&2; exit 2 ;;
esac
[[ "$SKID_ART_LOOK_FIRST" == off || "$SKID_ART_LIVE_OBSTACLES" == on ]] || {
  echo 'SKID_ART_LOOK_FIRST=on needs SKID_ART_LIVE_OBSTACLES=on (the look passes over what is lower than 0.4 m).' >&2; exit 2; }
# >>> body options (test: scripts/test_run_scene_body_options.sh runs this block alone)
# off is the empty value; a profile's NAME?=VALUE line puts its default in the place of an empty value, but not of off
for v in SKID_SCOUT_BODY_CHECK_M SKID_SCOUT_BODY_ROOM_M SKID_SCOUT_MATE_AHEAD_S; do [[ "${!v:-}" != off ]] || export "$v="; done
[[ -z "${SKID_SCOUT_BODY_CHECK_M:=}" ]] || { [[ "$SKID_SCOUT_BODY_CHECK_M" =~ ^[0-9]+(\.[0-9]+)?$ ]] &&
    awk -v r="$SKID_SCOUT_BODY_CHECK_M" 'BEGIN { exit !(r <= 0.3) }'; } || {
  echo 'SKID_SCOUT_BODY_CHECK_M must be 0 to 0.3 (m), or off.' >&2; exit 2; }
export SKID_SCOUT_BODY_CHECK_M
[[ -z "${SKID_SCOUT_BODY_ROOM_M:=}" ]] || { [[ "$SKID_SCOUT_BODY_ROOM_M" =~ ^[0-9]+(\.[0-9]+)?$ && -n "$SKID_SCOUT_BODY_CHECK_M" ]] &&
    awk -v r="$SKID_SCOUT_BODY_ROOM_M" -v m="$SKID_SCOUT_BODY_CHECK_M" 'BEGIN { exit !(r > m && r <= 1) }'; } || {
  echo "SKID_SCOUT_BODY_ROOM_M=$SKID_SCOUT_BODY_ROOM_M must be larger than SKID_SCOUT_BODY_CHECK_M (which it needs, now '${SKID_SCOUT_BODY_CHECK_M:-off}') and at most 1 (m), or off. Without the body check both are off." >&2; exit 2; }
export SKID_SCOUT_BODY_ROOM_M
[[ -z "${SKID_SCOUT_MATE_AHEAD_S:=}" ]] || { [[ "$SKID_SCOUT_MATE_AHEAD_S" =~ ^[0-9]+(\.[0-9]+)?$ ]] &&
    awk -v r="$SKID_SCOUT_MATE_AHEAD_S" 'BEGIN { exit !(r > 0 && r <= 10) }'; } || {
  echo 'SKID_SCOUT_MATE_AHEAD_S must be above 0 and at most 10 (s), or off.' >&2; exit 2; }
export SKID_SCOUT_MATE_AHEAD_S
# <<< body options
case "${SKID_COOP_NO_MOTION_GIVEBACK:=off}" in
  on|off) export SKID_COOP_NO_MOTION_GIVEBACK ;;
  *) echo 'SKID_COOP_NO_MOTION_GIVEBACK must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_ROUTE_RECHECK:=off}" in
  on|off) export SKID_ROUTE_RECHECK ;;
  *) echo 'SKID_ROUTE_RECHECK must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_GB_EDGE_ENDS_ON_MAP:=off}" in
  on|off) export SKID_GB_EDGE_ENDS_ON_MAP ;;
  *) echo 'SKID_GB_EDGE_ENDS_ON_MAP must be on or off.' >&2; exit 2 ;;
esac
[[ "${SKID_LOCAL_NAV_FOLLOW_PATH:=off}" =~ ^(on|off|robot[0-9]+(,robot[0-9]+)*)$ ]] || {
  echo 'SKID_LOCAL_NAV_FOLLOW_PATH must be off, on or a comma list of robots (robot1,robot2).' >&2; exit 2; }
export SKID_LOCAL_NAV_FOLLOW_PATH
case "${SKID_MASK_TEAMMATES_HEIGHT:=off}" in
  on|off) export SKID_MASK_TEAMMATES_HEIGHT ;;
  *) echo 'SKID_MASK_TEAMMATES_HEIGHT must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_COOP_UNREACHABLE_GIVEBACK:=off}" in
  on|off) export SKID_COOP_UNREACHABLE_GIVEBACK ;;
  *) echo 'SKID_COOP_UNREACHABLE_GIVEBACK must be on or off.' >&2; exit 2 ;;
esac
if [[ ${SKID_COOP_UNREACHABLE_MARGIN_M:=0.45} =~ ^[0-9]+([.][0-9]+)?$ ]]; then export SKID_COOP_UNREACHABLE_MARGIN_M
else echo 'SKID_COOP_UNREACHABLE_MARGIN_M must be a number >= 0 (metres).' >&2; exit 2; fi
case "${SKID_COOP_CONSUMED_CONFIRM:=off}" in
  on|off) export SKID_COOP_CONSUMED_CONFIRM ;;
  *) echo 'SKID_COOP_CONSUMED_CONFIRM must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_COOP_AIR_BAND:=off}" in
  on|off) export SKID_COOP_AIR_BAND ;;
  *) echo 'SKID_COOP_AIR_BAND must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_RERUN:=false}" in
  false) export SKID_RERUN ;;
  true)
    export SKID_RERUN SKID_RERUN_PYTHON=${SKID_RERUN_PYTHON:-/opt/skid_rerun/bin/python}
    [ -x "$SKID_RERUN_PYTHON" ] || {
      echo "SKID_RERUN=true: no Rerun environment at $SKID_RERUN_PYTHON (exploration/scripts/setup_rerun.sh with SKID_RERUN_ENV, then SKID_RERUN_PYTHON=<env>/python)." >&2; exit 2; } ;;
  *) echo 'SKID_RERUN must be true or false.' >&2; exit 2 ;;
esac
# <<< scene environment
[ "$SKID_AERIAL_EARLY_BRAKING" = off ] || { echo 'SKID_AERIAL_EARLY_BRAKING=on is for the HERCULES simulator (config:=town, config:=city) only.' >&2; exit 2; }
# A SKID_* variable this tree does not know (removed, misspelt, of another branch) is named, so that it cannot
# change what a run means without a word. The list is generated from the sources (scripts/known_options.sh).
if [ -f configs/known_options.txt ]; then
  while IFS= read -r k; do
    grep -qxF "$k" configs/known_options.txt || echo "run_scene.sh: unknown option $k, ignored (not in exploration/configs/known_options.txt)" >&2
  done < <(env | grep -oE '^SKID_[A-Za-z0-9_]+' | LC_ALL=C sort -u)
fi
if ! python3 "$HERE/runtime_guard.py" display; then
  if [ "$DISPLAY" = :98 ]; then
    python3 "$HERE/runtime_guard.py" clear-stale-display :98 || true   # left by a run whose container was stopped
    display_log=$(mktemp)
    (Xvfb :98 -screen 0 1920x1080x24 9>&- >"$display_log" 2>&1 &)
    sleep 2
  fi
  python3 "$HERE/runtime_guard.py" display || {
    [ -z "${display_log:-}" ] || { sed -n 's/^./Xvfb: &/p' "$display_log" >&2; rm -f "$display_log"; }
    echo "Cannot open DISPLAY=$DISPLAY (the headless display; the default :98 is started here with Xvfb)." >&2; exit 2;
  }
  [ -z "${display_log:-}" ] || rm -f "$display_log"
fi

case "${SKID_ANYMAL_CONTROLLER:-champ}" in
  champ) ;;
  tbai)
    [ -x "${SKID_TBAI_ENV:-/opt/tbai}/ws/devel/lib/tbai_ros_mpc/simple_blind" ] || {
      echo "SKID_ANYMAL_CONTROLLER=tbai: no tbai environment in ${SKID_TBAI_ENV:-/opt/tbai} (ros1/setup.sh with SKID_TBAI_ENV)." >&2; exit 2; }
    built=false; IFS=: read -ra prefixes <<< "${CMAKE_PREFIX_PATH:-}"
    for d in "${prefixes[@]}"; do [ -e "$d/lib/libskid_tbai_state.so" ] && built=true; done
    $built || {
      echo 'SKID_ANYMAL_CONTROLLER=tbai: skid_tbai is not built (ros1/setup.sh with SKID_TBAI_ENV, then build the workspace).' >&2; exit 2; }
    n=0; for i in $(seq 1 "${SKID_ROBOT_COUNT:-3}"); do pk=SKID_R${i}_PLATFORM; [ "${!pk:-scout}" != anymal_c ] || n=$((n + 1)); done
    # tbai's nodes read parameters at fixed global names: one robot of that kind per ROS master.
    [ "$n" -le 1 ] || { echo 'SKID_ANYMAL_CONTROLLER=tbai allows one ANYmal C per run.' >&2; exit 2; } ;;
  *) echo 'SKID_ANYMAL_CONTROLLER must be champ or tbai.' >&2; exit 2 ;;
esac
# >>> which ANYmal (test: scripts/test_anymal_choice.sh runs this block alone)
# SKID_R<n>_ROBOT: the D's model and policy are not in this repository (SKID_ANYMAL_D_ENV).
for i in $(seq 1 "${SKID_ROBOT_COUNT:-3}"); do
  k=SKID_R${i}_ROBOT; pk=SKID_R${i}_PLATFORM; d=${SKID_ANYMAL_D_ENV:-${SKID_ASSETS_DIR:-/opt/skid_assets}/anymal_d}; missing=
  for f in anymal_d.urdf run.sh config_anymal_d_blind.yaml ws/devel/lib/tbai_ros_bob/simple_blind; do [ -e "$d/$f" ] || missing="$missing $f"; done
  if [ "${!k:-}" = auto ]; then
    if [ "${!pk:-scout}" != anymal_c ] || [ "${SKID_ANYMAL_CONTROLLER:-champ}" != tbai ]; then export "$k=anymal_c"
    elif [ -z "$missing" ]; then export "$k=anymal_d"
    else   # never the C in silence: with the settings of the runs it does not always pass its start check (docs/KNOWN_ISSUES.md)
      echo "MISSING the ANYmal D of robot$i in $d (missing:$missing): bash exploration/scripts/fetch_assets.sh anymal_d (exploration/docs/GUIDE_run_all.md, step 2)" >&2; exit 2
    fi
  fi
  case "${!k:-anymal_c}" in
    anymal_c) ;;
    anymal_d)
      export SKID_ANYMAL_D_ENV=$d   # the launch files read it
      [ "${!pk:-scout}" = anymal_c ] && [ "${SKID_ANYMAL_CONTROLLER:-champ}" = tbai ] || {
        echo "$k=anymal_d needs $pk=anymal_c and SKID_ANYMAL_CONTROLLER=tbai." >&2; exit 2; }
      [ -z "$missing" ] || { echo "$k=anymal_d: missing in $d (SKID_ANYMAL_D_ENV):$missing. exploration/docs/GUIDE_run_all.md, step 2: bash exploration/scripts/fetch_assets.sh anymal_d" >&2; exit 2; } ;;
    *) echo "$k must be anymal_c, anymal_d or auto." >&2; exit 2 ;;
  esac
done
# <<< which ANYmal
mkdir -p "$OUT"; RUN=$(mktemp -d "$OUT/anchor_run_XXXXXX"); echo "$RUN" > "$LAST"
[ "${SKID_ANYMAL_CONTROLLER:-champ}" = tbai ] && export SKID_TBAI_FALL_LOG=${SKID_TBAI_FALL_LOG:-$RUN/tbai_falls.jsonl}
[ "${SKID_ANYMAL_CONTROLLER:-champ}" = tbai ] && [ "${SKID_TBAI_TWIST:-off}" = on ] && export SKID_TBAI_TWIST_LOG=${SKID_TBAI_TWIST_LOG:-$RUN/tbai_twist.jsonl}
export ROS_LOG_DIR=$RUN/ros_logs
export SKID_SCENE_RUN_ID=$RUN
LAUNCH=0
REG_WATCH=0
task_run_stop_reason='script exited'
task_last_sim_time=unknown
run_start_s=
cleanup() {
  local result=$?
  trap - EXIT
  trap '' INT TERM HUP
  echo "Stopping this run only: $RUN (reason: $task_run_stop_reason); messages: $RUN/stop.log"
  # No `set -e` in this script: with the terminal closed directly (SIGHUP) the echo above fails, and the clean-up must go on.
  # Into the run's folder: roslaunch gives up 17 s after Ctrl-C and the terminal closes, this goes on up to about 45 s.
  exec 3>&1 >> "$RUN/stop.log" 2>&1
  # The speed cap as the simulator has it now (it is still up when the run was stopped by STOP or a signal), and
  # what set_sim_rtf.py had to do for it.
  local cap='none asked'
  if [ "${SKID_SIM_RTF_MAX:-0}" != 0 ]; then
    cap=$(timeout 8 python3 "$HERE/set_sim_rtf.py" --read 2>/dev/null | tail -n 1)
    cap="asked $SKID_SIM_RTF_MAX x real time; at the end: ${cap:-no answer from the simulator}; writes $(grep -c 'written' "$RUN/sim_rtf.log" 2>/dev/null || true), lost $(grep -c 'LOST' "$RUN/sim_rtf.log" 2>/dev/null || true), confirmed in force $(grep -c ' in force: ' "$RUN/sim_rtf.log" 2>/dev/null || true)"
    echo "Simulation speed cap: $cap"
  fi
  printf 'reason=%s\nlast_sim_time_s=%s\nexit_code=%s\nsim_rtf_cap=%s\nrun_start_sim_s=%s\n' \
    "$task_run_stop_reason" "$task_last_sim_time" "$result" "$cap" "${run_start_s:-not started}" > "$RUN/exit_reason.txt"
  python3 "$HERE/runtime_guard.py" stop "$RUN" "$LAUNCH" || true
  [ "$LAUNCH" -gt 0 ] && wait "$LAUNCH" 2>/dev/null
  [ "$REG_WATCH" -gt 0 ] && wait "$REG_WATCH" 2>/dev/null
  jobs -pr | grep -qx "${BAG_WAIT:-none}" && kill "$BAG_WAIT"
  # Scan health of the merge (scans asked / with points / unavailable, guided checks with points); a report only,
  # loud when every scan came back empty. Also in $RUN/scan_health.txt.
  python3 "$HERE/scan_health.py" "$RUN" 2>&1 | tee "$RUN/scan_health.txt" || true
  python3 "$HERE/stuck_times.py" "$RUN" 2>&1 | tee "$RUN/stuck_times.txt" || true
  gzip -1 "$RUN"/cpp_controller.jsonl "$RUN"/cpp_controller_robot?.jsonl "$RUN"/robot?_viewpoint.jsonl 2>/dev/null || true
  # tbai's child logs (controller, MPC; tbai_supervisor.py writes them to /tmp/skid_tbai/<port>_<robot>, which
  # the next run on this port overwrites) go with the run, so a fall keeps its cause. Logging only.
  for d in /tmp/skid_tbai/"$MP"_robot*; do
    [ -d "$d" ] && mkdir -p "$RUN/tbai_logs" && cp -r "$d" "$RUN/tbai_logs/${d##*/}" 2>/dev/null || true
  done
  cat "$RUN/stop.log" >&3 || true   # a terminal that is still there gets them now
  echo "$RUN" >&3 || true
  exit "$result"
}
trap cleanup EXIT
trap 'task_run_stop_reason="SIGINT"; exit 130' INT
trap 'task_run_stop_reason="SIGTERM"; exit 143' TERM
trap 'task_run_stop_reason="SIGHUP"; exit 129' HUP
echo "Run: $RUN"
echo "Master: $ROS_MASTER_URI; DISPLAY=$DISPLAY (headless)"
echo "Task time limit: ${T:-180}s; automatic scene stop: ${task_run_stop:-disabled}${task_run_stop:+s}"
echo "Commerge descriptor/affinity: $SKID_AFFINITY"
echo "RF model: $SKID_RF_MODEL; OS1 GPU: $SKID_OS1_GPU; Livox Avia/Mid-360: CPU CSV rays"
echo "Simulation speed cap: $SKID_SIM_RTF_MAX x real time (0 = none)"
echo "Log: $RUN/launch.log (Ctrl+C stops this run)"
env | grep -E "^(SKID_|DLIM=)" | sort > "$RUN/scene_profile_env.txt"
printf 'DISPLAY=%s\nROS_MASTER_URI=%s\nGAZEBO_MASTER_URI=%s\nTASK_TIME_LIMIT_S=%s\nSTOP_SIM_TIME_S=%s\n' \
  "$DISPLAY" "$ROS_MASTER_URI" "$GAZEBO_MASTER_URI" "${T:-180}" "${task_run_stop:-disabled}" > "$RUN/runtime_env.txt"
# GPU rendering of Gazebo sensors through VirtualGL's EGL back end.
VGL=(); [ "${SKID_VGL:-1}" = 1 ] && [ -x /opt/VirtualGL/bin/vglrun ] && VGL=(/opt/VirtualGL/bin/vglrun -d egl)

# Detach from terminal signals; the EXIT trap tracks all child sessions by run ID.
setsid "${VGL[@]}" roslaunch --port="$MP" "${SCENE_LAUNCH[@]}" log_dir:="$RUN" \
  task_time_limit_s:="${T:-180}" task_distance_limit_m:="${DLIM:-150}" gazebo_gui:=false \
  single_rviz:=false gazebo_seed:="$((10#$SKID_GAZEBO_SEED))" 9>&- > "$RUN/launch.log" 2>&1 &
LAUNCH=$!
if [ "${SKID_REG_LOG:-1}" != 0 ] && [ "${SKID_INDEPENDENT_RSSI:-false}" != true ]; then
  echo "Registration: requests / approvals / numeric rejections / map success -> $RUN/registration.log"
  setsid python3 -u "$HERE/registration_watch.py" "$RUN" --follow \
    --parent-pid "$$" --output "$RUN/registration.log" 9>&- &
  REG_WATCH=$!
fi
if [ "${SKID_WAIT_MAP_SNAPSHOTS:-false}" = true ]; then
  echo "Waiting robots' planner maps at wait_start / wait_turn_back / wait_release -> $RUN/wait_maps"
  setsid python3 -u "$HERE/wait_map_snapshots.py" "$RUN" --robots "$(seq -s, -f 'robot%g' 1 "${SKID_ROBOT_COUNT:-3}")" --parent-pid "$$" 9>&- > /dev/null 2>&1 &
fi
MASTER_READY=false
for ((i=0; i<30; i++)); do
  kill -0 "$LAUNCH" 2>/dev/null || break
  # rospy chooses wall time or /clock when a node initializes. A running ROS
  # master alone is not enough: Gazebo sets /use_sim_time slightly later.
  if python3 "$HERE/runtime_guard.py" sim-time "$ROS_MASTER_URI"; then MASTER_READY=true; break; fi
  sleep 1
done
if [ "$MASTER_READY" != true ] || ! kill -0 "$LAUNCH" 2>/dev/null; then
  echo 'roslaunch or simulated time did not start; no diagnostic nodes will be started.' >&2
  tail -35 "$RUN/launch.log" >&2
  exit 1
fi
if [ "$SKID_SIM_RTF_MAX" != 0 ]; then
  python3 "$HERE/set_sim_rtf.py" "$SKID_SIM_RTF_MAX" 9>&- > "$RUN/sim_rtf.log" 2>&1 &
fi
python3 "$HERE/gt_logger.py" "$RUN/gt_lio_diag.jsonl" 9>&- > "$RUN/gt_logger.log" 2>&1 &
if [ "${SKID_PROCESS_MEMORY_S:-0}" != 0 ]; then   # logging only, default off: memory of every process of the run, anonymous and file-backed apart
  python3 "$HERE/process_memory.py" "$RUN" "$SKID_PROCESS_MEMORY_S" 9>&- > "$RUN/process_memory.log" 2>&1 &
fi
if [ "${BAG:-0}" = 1 ]; then
  R=${BAG_ROBOT:-robot2}
  rosbag record -O "$RUN/$R.bag" /$R/fastlio/points /$R/fastlio/imu /$R/imu/data /$R/fastlio/odometry \
    /$R/velodyne_points /gazebo/model_states __name:=diag_bag 9>&- > "$RUN/bag.log" 2>&1 &
fi
if [ "${SKID_R2_SENSOR_BAG_S:-0}" != 0 ]; then   # robot2's raw sensors for offline odometry tests; a separate recorder only
  R=robot2
  ( until [ "$(tail -n 1 "$RUN/gt_lio_diag.jsonl" 2>/dev/null | python3 -c 'import json,sys; print(int(json.load(sys.stdin)["t"] >= '"${SKID_R2_SENSOR_BAG_S}"'))' 2>/dev/null)" = 1 ]; do sleep 5; kill -0 "$$" 2>/dev/null || exit; done
    rosnode kill /r2_sensor_bag >/dev/null 2>&1 ) 9>&- &
  BAG_WAIT=$!   # ended in cleanup: a run that stops before SKID_R2_SENSOR_BAG_S would leave it behind
  rosbag record --lz4 -b 1024 -O "$RUN/${R}_sensors.bag" /clock /$R/imu/data /$R/velodyne_points /$R/joint_states /$R/tbai/state \
    /$R/tbai/contact/lf /$R/tbai/contact/lh /$R/tbai/contact/rf /$R/tbai/contact/rh /gazebo/model_states /tf /tf_static /$R/lio_core/odometry \
    /$R/fastlio/imu /$R/lio_core/points_timed /$R/lio_core/bievr_lio/odom /$R/lio_core/bievr_lio/bias/acc /$R/lio_core/bievr_lio/bias/gyro \
    /robot1/cmd_vel_stamped /robot1/cmd_vel /robot1/final_stop /robot1/final_speed /robot1/path_internal \
    __name:=r2_sensor_bag 9>&- > "$RUN/r2_sensor_bag.log" 2>&1 &
fi
while sleep 5; do
  # The RF controller intentionally stops updating its status after the
  # one-way cooperative handoff. Use the independent GT diagnostic clock so
  # STOP still ends a cooperative run at the requested simulation time.
  s=$(tail -n 1 "$RUN/gt_lio_diag.jsonl" 2>/dev/null | python3 -c 'import json,sys; print(int(json.load(sys.stdin)["t"]))' 2>/dev/null || echo 0)
  task_last_sim_time=$s
  [ -n "$run_start_s" ] || run_start_s=$(timeout 8 rosparam get /skid_exploration/start_s 2>/dev/null | grep -E '^[0-9.]+$' || true)
  if ! kill -0 "$LAUNCH" 2>/dev/null; then
    wait "$LAUNCH"; result=$?
    # roslaunch may return zero even after a required node (including Gazebo)
    # crashed and forced it to shut down. Do not record that as a valid run.
    if [ "$result" -eq 0 ] && grep -Eq 'REQUIRED process \[[^]]+\] has died!' "$RUN/launch.log"; then
      result=1
      task_run_stop_reason='required ROS process died (roslaunch returned 0)'
      grep -q 'did not stand up at the start' "$RUN/launch.log" && task_run_stop_reason='the ANYmal did not stand up at the start'
    else
      task_run_stop_reason="roslaunch exited with code $result"
    fi
    echo "roslaunch exited ($result); closing owned viewers and loggers." >&2
    tail -25 "$RUN/launch.log" >&2
    exit "$result"
  fi
  if [ -n "$task_run_stop" ] && [ -n "$run_start_s" ] && [ "$s" -ge $(( task_run_stop + ${run_start_s%.*} )) ]; then
    task_run_stop_reason="automatic STOP=${task_run_stop}s after the start (simulation ${run_start_s}s) reached at simulation ${s}s"
    echo "$task_run_stop_reason"
    break
  fi
done
# EXIT/INT/TERM/HUP all use the same run-owned cleanup. Never kill other slots.
