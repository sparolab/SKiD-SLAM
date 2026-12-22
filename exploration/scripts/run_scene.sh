#!/bin/bash
# One three-robot run of a scene (ROS 1 Noetic), SKiD-SLAM++.
# Copied from the source stack 8cd9999 (ros1/tools/scene_runs/run_scene.sh) with the same SKID_* variables, slots, STOP,
# gt_logger and Rerun. Changed: the launch (sspp_campus campus_three.launch: no merge server, no coop relay, each
# robot's own RSSI controller), the paths of this repository (exploration/), the workspace (/sspp_ws), the outputs
# (/sspp_outputs) and the scene (campus only). No window is ever opened: SKID_RVIZ / SKID_GAZEBO_GUI are refused.
#
#   SKID_CONFIG=sspp T=10000 DLIM=10000 STOP=900 exploration/scripts/run_scene.sh
#
# SKID_WS       catkin workspace built by exploration/scripts/setup.sh (default /sspp_ws)
# SKID_OUTPUTS  run directories (default /sspp_outputs)
#
# Below: the source stack's list of options. Those of the merge server, the coop relay, HEHA, MUI-TARE, M-TARE and TARE
# have no effect here (their nodes are not launched).
#
# SKID_SCENE   campus | tunnel | indoor | large_mine | military_fortress | travel_hill | small_maze | forest | urban_street
# SKID_FLEET   heterogeneous (Mine: Scout/OS1, Husky/Avia, drone/Mid-360;
#             elsewhere ANYmal C/Avia instead of Husky) | scouts
# SKID_AFFINITY selected from platforms: heterogeneous=inlier, all Scout=solid
# T           task time limit passed to the controller, s (default 180)
# STOP        optional automatic stop at this simulated time, s (default: disabled)
# DLIM        task distance limit, m (scene profile, else 150)
# BAG=1       record a diagnostic rosbag of $BAG_ROBOT (default robot2)
# TDUMP=1     dump terrain maps every few seconds
# SKID_RVIZ=true  start RViz on the current desktop ($DISPLAY, default :1)
# SKID_RVIZ_STYLE=clean|classic  RViz layout (default clean: robot models, each robot's map as the merge server
#             received it, GBPlanner paths, one colour per robot, labels in the robot's colour without
#             "DISPLAY ONLY", a larger RF anchor, debug displays in collapsed groups;
#             classic = the layout before, rviz/heterogeneous_three.rviz)
# SKID_RERUN=true  live Rerun visualizer (default false = none; ros1/server/skid_rerun/README.md): server map view
#             with the merge animation, a chase view per robot, RSSI and event plots; recording <run folder>/skid.rrd.
#             SKID_RERUN_PYTHON its interpreter (default /opt/skid_rerun/bin/python; ros1/setup.sh with
#             SKID_RERUN_ENV), SKID_RERUN_CONNECT a viewer to stream to (default none = record only;
#             the viewer needs the GPU), SKID_RERUN_CACHE converted
#             meshes (default /sspp_outputs/rerun_cache)
# SKID_GAZEBO_GUI=true  show Gazebo's physical world on the same display
# SKID_DISPLAY   explicit X display override (:98 for headless screenshots)
# SKID_VGL=0   render Gazebo sensors without VirtualGL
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
#             /sspp_ws/pydeps). Same topics/frames for all (skid_exploration/launch/include/lio_backend.launch).
#             SKID_R1_LIO_BACKEND / _R2_ / _R3_ override it per robot. kissimu: KISS-IMU online (kiss_imu_ros1 in the
#             workspace, the KISS-IMU repository at KISS_IMU_ROOT, default /kiss, its python deps at
#             SKID_KISSIMU_PYTHONPATH, default /kiss/.pydeps38, config configs/sim/<sensor>.yaml). A bad value or a
#             missing backend (fastlio: no built fastlio_mapping in SKID_WS) exits 2. The value each launched robot
#             gets is exported as SKID_R<n>_LIO_BACKEND, so scene_profile_env.txt records it.
#             SKID_R2_LIO_BACKEND=fastlio_hf (robot2 = ANYmal only): FAST-LIO + Holistic Fusion (IMU smoother, no leg
#             term; lio_backend.launch). Needs FAST-LIO as above, the ANYmal platform, and, mounted read-only into the
#             sim container: the built HF workspace at SKID_HF_WS (default /hf_ws, its source at SKID_HF_SRC, default
#             /hf_src), the GTSAM 4.3 runtime from kissimu-hf:noetic at SKID_HF_LIB (default /hf_rt/lib), and the
#             KISS-IMU repository (HF sim overrides) at KISS_IMU_ROOT. Anything missing, or fastlio_hf for another
#             robot (one HF per ROS master), exits 2. GTSAM 4.3 is loaded by the HF process only (hf_node.sh sets
#             LD_LIBRARY_PATH; only .so files are mounted, no headers), never by the sim or its build. SKID_HF_OUTPUT=opt
#             (default: HF's real-time smoother) | est; SKID_HF_IMU_TOPIC (default the gated /robot2/fastlio/imu)
# SKID_MEET_WAYS_ONLY / SKID_MEET_TIMEBOX / SKID_MEET_REFILL / SKID_MEET_WINDOW / SKID_MEET_NEAR / SKID_MEET_COPRESENCE=on|off  (default off; need
#                    SKID_MEET=periodic) meeting rules R1-R4 (core params.hpp): R1 bundle feasibility by ways only (no
#                    predicted mapping time); R2 go to P only at the latest departure; R3 no assignment with time left
#                    starts a round; R4 arrival counts from t_meet - 60 s, a gathering robot far from P is steered back;
#                    R5 the next meeting's candidates always include the 2 region centres nearest to P
# SKID_SLOT=N  run beside other slots: own ROS/Gazebo ports, outputs/LAST_RUN_N, stops only its own processes
# SKID_SOLO=robotN  only that robot of the fleet, with its own settings and start pose (campus_three.launch); for short
#             single-robot comparisons before any merge (outputs/turn_cost/README.md). Default: the whole fleet
# SKID_GAZEBO_SEED=N  Gazebo and native TARE selection seed (default 103)
# SKID_INDEPENDENT_RSSI=true  receiver-local RSSI + TARE (default in small_maze)
# SKID_REFERENCE_SCENE=large_mine|campus  copy that scene's experimental settings; small_maze defaults to large_mine
# SKID_RSSI_WEIGHTED=false  independent TARE baseline with the same RF arrival judge
# SKID_RSSI_ROUTE_GATE=false  use signal-only weights in the independent fusion control
# SKID_START_LAYOUT=far  use the independent Large Mine start positions
# SKID_REG_LOG=0  disable concise live registration output (default: enabled)
# SKID_COOP_LOG=0 disable concise cooperative status output (default: enabled)
# SKID_MTARE_COOPERATIVE=true  enable the experimental cooperative handoff
# SKID_TEAM_PLANNER=heha  HEHA (skid_heha) plans the robots in SKID_HEHA_ROBOTS (default robot1,robot2) instead of M-TARE
# SKID_HEHA_FRAMES=gt|commerge  gt: one team HEHA in the world frame (HEHA-Oracle); commerge: relative poses
#                            unknown, one HEHA per robot until Commerge aligns it (HEHA-Unknown)
# SKID_HEHA_PREMERGE=heha|rssi  with SKID_TEAM_PLANNER=heha: what a HEHA robot does before Commerge aligns it.
#                            heha (default): its own HEHA (HEHA-Unknown). rssi: our RSSI-gradient rendezvous as in
#                            the M-TARE condition, HEHA (team) after it (HEHA + Ours). Sets SKID_HEHA_FRAMES=commerge,
#                            SKID_INDEPENDENT_RSSI=false and SKID_MTARE_COOPERATIVE=false. With rssi a HEHA robot may
#                            also run SKID_R<n>_PLANNER=gbplanner|cute before the merge (configs/heha_ours.env); with
#                            SKID_MERGE_VERIFY=on give SKID_MERGE_VERIFY_PLANNER_TOPIC=heha_nominal_waypoint
# SKID_HEHA_CONFIG  HEHA config (default skid_heha/config/<scene>.yaml)
# SKID_HEHA_LOCAL_PERIOD=10.0|config  HEHA local.period in simulated s (config: the config file's value)
# SKID_HEHA_TIMERS=sim|wall  clock of HEHA's map, plan and waypoint timers (see skid_heha/launch/heha.launch)
# SKID_HEHA_TBAI_SENSOR_HEIGHT=1.00|config  HEHA's sensor height of an ANYmal C walking under tbai, m: its LiDAR above
#                            the ground under its feet, measured in Gazebo (default 1.00; config = the config file's
#                            0.70, measured under CHAMP, the behaviour before)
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
#                            kMinAddFrontierPointNum, i.e. SKID_TARE_FRONTIER_GAIN_MIN when set; default tare; 0 = the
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
# SKID_TEAM_PLANNER=muitare  MUI-TARE baseline (re-implemented): native TARE per robot, AutoMerge-style region
#                            selection, active verification of an overlap before it is merged, M-TARE after the
#                            merge. Sets SKID_MERGE_SELECTION=automerge and SKID_MTARE_COOPERATIVE=true, RSSI
#                            guidance off. Constants: skid_muitare/config. Compare with SKID_FLEET=scouts.
# SKID_MERGE_SERVER=commerge|commergepp_inlier|gt  merge server (default commerge). gt: the relative poses from the
#                            simulator, no registration (the oracle; configs/muitare_oracle.env). Not with
#                            SKID_MERGE_VERIFY=on, SKID_ACTIVE_MERGE=on or SKID_MERGE_SELECTION=automerge
#                            SKiD-SLAM++: gt (and SKID_COOP_FRAMES=gt) is refused: no gt merge node yet (see the
#                            gt-oracle refusal block below)
# SKID_MEET_DIRECT=on|off      SKiD-SLAM++ merge worker (core/commergepp/commergepp_meet.py): at a meeting (both robots
#                            standing, both anchor levels >= SKID_ARRIVAL_DBM within 10 s) anchors every 5 m on the
#                            last 20 m of the source robot's own keyframes replace Commerge's region selection for
#                            that pair, once per meeting (re-armed after 2 m); registration (InLiER), the guided dense
#                            check, PCM and the join rule as before. Needs the guided checks (skid_merge guided:=true).
#                            Default off = the behaviour before. outputs/night_20261218/drone_gap/MEET_DIRECT.md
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
#                            before. Run 11 drone dz 0.35 m: outputs/handoff_parts/dronez.md
# SKID_HOLD_TILE_LOG=on|off    SKiD-SLAM++ merge worker (core/commergepp/commergepp_worker.py): a "hold_tile" event in
#                            <run>/skid_merge events whenever what the hold gate sees in a tile a robot is still in
#                            changes: max affinity, cells >= threshold, regions with rows / columns, left / standing
#                            flags, held, skip reason (default off; logging only, the selection is unchanged)
# SKID_MERGE_SELECTION=commerge|automerge  region selection of the merge server (default commerge); automerge:
#                            AutoMerge-style selection on the SOLiD affinity, the whole selected region exchanged
# SKID_MERGE_RSSI_GATE=off|on  RSSI gate of the merge server (default off), for both selections: a keyframe pair is
#                            not a candidate when the robot-to-robot RSSI and the robots' own odometry prove its
#                            places to be farther apart than SKID_MERGE_RSSI_GATE_RADIUS_M (default 50 m).
#                            SKID_MERGE_RSSI_GATE_MARGIN_DB (1 dB) and SKID_MERGE_RSSI_GATE_ODOM_M (2 m) are its margins
# SKID_AUTOMERGE_MIN_SIM  mean SOLiD cosine a matched sequence needs (default SKID_AFF_THR; 0 = no gate)
# SKID_MUITARE_PAIR_TEST=true  MUI-TARE for robot1 and robot2 only (first test of the condition; robot3 explores)
# SKID_ACTIVE_MERGE=off|on    MUI-TARE's active merging as a separate choice (default off; on with
#                            SKID_TEAM_PLANNER=muitare): a registration reaches the map merger only when the overlap's
#                            inner connection is strong enough; a weaker overlap is first verified by driving one robot
#                            of the pair to it and along the other robot's key poses. Works with both selections
#                            (commerge: the selected region stands in for the matched sequence, skid_muitare/README.md)
# SKID_MUITARE_PREMERGE=tare|rssi|ours what a robot does before the merge while no active merging drives it (default rssi;
#                            tare with SKID_TEAM_PLANNER=muitare). tare: native TARE without RSSI guidance (sets
#                            SKID_RSSI_CUE_MIX=false). rssi: TARE under our RSSI-gradient rendezvous as in the
#                            M-TARE condition; SKID_TEAM_PLANNER=muitare SKID_MUITARE_PREMERGE=rssi is "MUI-TARE + Ours"
#                            ours (with SKID_MTARE_COOPERATIVE=true and robots on gbplanner/cute): each such robot
#                            explores with its own planner as in configs/ours.env, TARE runs beside it from the start
#                            only to hold the map and graph M-TARE's handoff takes over (its waypoints unused), and
#                            M-TARE plans after the merge ("MUI-TARE + Ours", configs/muitare_ours.env; tare and rssi
#                            = the behaviour before)
# SKID_PLANNER=tare|gbplanner|cute  exploration planner of every ground robot (default tare): gbplanner = GBPlanner 3,
#                            cute = GBPlanner 3 + CUTE traversability. Each such robot explores on its own; the
#                            drone stays on TARE unless its own SKID_R<n>_PLANNER says gbplanner (see below);
#                            Commerge merges as usual (not with SKID_INDEPENDENT_RSSI=true)
# SKID_R<n>_PLANNER           the same for robot n only (overrides SKID_PLANNER)
# SKID_RSSI_GBPLANNER=true    RSSI guidance inside GBPlanner 3 / CUTE (default false = the planner alone): the RSSI cue
#                            weights the planner's local path choice and its global frontier choice as it weights
#                            TARE's (SKID_RSSI_WEIGHTED), and the robot holds at the anchor (SKID_ARRIVAL_DBM, SKID_TOUCH_DBM)
# SKID_RSSI_ANCHOR_ESTIMATE=true  the RSSI node also publishes where the anchor is, fitted to the robot's own RSSI samples
#                            (/<robot>/rssi_anchor_estimate); with SKID_RSSI_GBPLANNER the planner steers to it (default false)
# SKID_RSSI_GUIDE_UNTIL_TEAM_JOINED=true  a joined GBPlanner 3 / CUTE robot keeps the anchor cue until the whole team
#                            has joined or its RSSI reaches the hold level (default true; false = the behaviour before:
#                            the cue stops at the robot's own join)
# SKID_WHOLE_TEAM_RENDEZVOUS=true  with SKID_RSSI_GBPLANNER and SKID_GB_COOP: after a partial join a robot keeps the anchor
#                            guidance until its own merge holds the whole team (paths toward the anchor stay eligible,
#                            the anchor side is exempt from the coop rules; with no such path it drives to its own anchor
#                            estimate), holds at the hold level until then or SKID_WHOLE_TEAM_MAX_WAIT_S (default 200 s,
#                            derivation in configs/sspp.env), keeping SKID_WHOLE_TEAM_SPACING_M (default 2.0; 0 = off)
#                            from joined teammates, and never returns by itself (default false = the behaviour before)
# SKID_WHOLE_TEAM_WAIT=explore|hold  with SKID_WHOLE_TEAM_RENDEZVOUS=true: how a robot held at the hold level waits,
#                            before or after its join (default explore: nearby trips bounded by a 45 s return on the
#                            known way back, the arrival judge paused; robots not joined to each other stand 25 s, then
#                            move one at a time; 200 s limit also before the join, then normal exploration with comebacks;
#                            outputs/whole_team_rendezvous/WAITING_DESIGN.md; hold = the behaviour before: standing hold.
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
#                            simulator's as a stand-in for the merge (joined at SKID_COOP_JOIN)
# SKID_COOP_JOIN=arrival|<s>  with SKID_COOP_FRAMES=gt: joined when holding at the RF source with another robot or when
#                            the pre-merge phase has ended (default), or every robot that many seconds after the start
# SKID_COOP_SPEED=achieved|configured  the speed a robot announces for the division by travel time: the mean it has
#                            achieved on its own odometry since its first motion, stops included, the hold at the RF
#                            source left out (default; the planner's v_max until one planner horizon is travelled),
#                            or the planner's configured v_max
# SKID_GB_BOUND_XY / SKID_GB_BOUND_Z  GBPlanner's global box around each robot's start, half extents in m (scene default)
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
#                            behaviour up to main 6666dcc (measured for the CHAMP gait of the ANYmal C: 4 / 4)
# SKID_ART_TBAI_GEOMETRY=measured|config  ART on an ANYmal C under tbai: its LiDAR 1.00 m above the ground and its
#                            feet 0.55 m below the body origin, measured under tbai (default measured; config = the
#                            platform's files, 0.88 m and 0.43 m measured under CHAMP, the behaviour before)
# SKID_INLIER_GROUND=level|measured|ransac|attitude|guarded  the ground plane InLiER encodes against (default level:
#                            ground robots at their configured height, the drone level_scan; measured = the ground
#                            height measured from each robot's own scans, every platform, MEASURED_GROUND_PLAN.md)
# SKID_ART_TARE_RESET=off|on  ART on a robot that TARE drives: while ART finds no way to TARE's waypoint (UNREACHABLE),
#                            send TARE's own reset_waypoint input, on entry and then every 10 s, so that TARE replaces a
#                            waypoint behind an obstacle (default off = the behaviour before; on in the muitare_unknown
#                            and muitare_oracle configs)
# SKID_ART_TARE_BLOCK=on|off  ART on a robot that TARE drives: when ART gives up on TARE's waypoint (UNREACHABLE, at the
#                            moments of SKID_ART_TARE_RESET, whether that is on or not), add a disc of
#                            SKID_ART_TARE_BLOCK_RADIUS_M (default 1.5) m around it to TARE's no-go boundary for the
#                            rest of the run, so TARE's tour leaves it out (default on; off = the behaviour before)
# SKID_ANYMAL_NAV_FIX=off|on  ANYmal C with ART (GBPlanner 3 / CUTE bridge and ART adapter): keep the goal until ART
#                            answers or its time is up, stuck only when the robot did not walk forward, keep a turn in
#                            place over a goal change, way back also from a short track and after refused goals, the
#                            turn to the goal ends at dirDiffThre (default off = the behaviour before;
#                            outputs/night_20261218/ANYMAL_OSC_STALL.md)
# SKID_ART_SLOPE_FIT_RADIUS_M ART: radius (m) of the terrain plane the two limits are judged on (default: the
#                            platform's file; ANYmal C 1.3, the radius that goes with limits of 4 degrees)
# SKID_ANYMAL_WAYPOINT_OBSERVATION=false|true  ANYmal C + Avia, path follower: turn to every waypoint that moved 0.3 m
#                            and stand until a scan, a terrain map and a path after it arrived (default false;
#                            true = the behaviour up to commit 70f0702; never with SKID_NAV=art)
# SKID_ANYMAL_DIR_DIFF_THRE   ANYmal C, path follower: walks while the path is within this angle (rad) of the heading
#                            (default 0.25; 0.1 = the value up to commit 70f0702)
# SKID_ANYMAL_YAW_RATE_GAIN   ANYmal C, path follower: yaw rate per rad of direction error while walking
#                            (default 1.0; 7.5 = the value up to commit 70f0702)
# SKID_ANYMAL_WALK_YAW_RATE   ANYmal C: yaw rate limit (rad/s) while the commanded speed is above 0.1 m/s
#                            (default 0.2; 0 = no limit, the behaviour up to commit 70f0702)
# SKID_ANYMAL_MAX_LINEAR_VEL_X=<m/s>  CHAMP-only forward gait limit override (default 0.3; reference unchanged).
#                            Use for speed experiments; ignored by tbai.
# SKID_ANYMAL_START_LOOK_AROUND=on|off  ANYmal C: one turn in place (360 deg) after the controller first releases it,
#                            before any planner may move it; the planners start after it (default off = the
#                            behaviour before; on = one 360 deg turn before the planners start)
# SKID_ANYMAL_CONTROLLER=champ|tbai  ANYmal C: locomotion controller (default champ). tbai = model-predictive control
#                            with whole-body control (tbai_ros release_v3.1.0, blind), in an environment of its own
#                            (SKID_TBAI_ENV, default /opt/tbai; ros1/setup.sh with SKID_TBAI_ENV set). It reads the
#                            simulator's base state. One ANYmal per run. The roll slow-down
#                            (SKID_ANYMAL_TILT_SLOW_DEG) is then off by default, and ART's slope limits default
#                            to this controller's: 10 deg across, 12 deg along, plane radius 0.75 m
#                            (SKID_ART_SLOPE_*; reasons in launch/include/robot.launch)
# SKID_TBAI_TWIST=on          tbai: commanded vs measured base twist at 5 Hz to <run folder>/tbai_twist.jsonl (logging only;
#                            default off; SKID_TBAI_TWIST_LOG=<file> sets the file)
# SKID_TBAI_FALL_LOG          tbai: file with one JSON line per fall (default <run folder>/tbai_falls.jsonl). A fall is
#                            recovered (nodes restarted, robot set upright where it lies) and stays a fall
# SKID_COMPARE_LOCAL_GRAPH=true  run one read-only independent shadow graph;
# SKID_COMPARE_ROBOT=robot2     compare this robot at a cooperative stop
# SKID_COMPARE_ACTIVE_WAYPOINT=true compare its actual accepted approach waypoint
# SKID_DRONE_FULL_AUDIT=true  include full per-point drone planning diagnostics (can be large)
# SKID_DRONE_MIN_AGL / SKID_DRONE_MAX_AGL  BODY height above observed ground, default 0.8 / 5.0 m
# SKID_TF_TREE_FIX=on|off  world_offset_adapter's <robot>/map -> X on /tf: X = the URDF frame the sensor offset is
#                            measured from (ANYmal C base, aerial drone drone_body, else base_link), so each robot has
#                            one tree map -> ... -> velodyne (default off = as before: X = base_link; ANYmal C's
#                            map -> velodyne 0.25 m off, the aerial drone's map not connected to its sensors)
# SKID_DRONE_GROUND_CAP=on|off  GBPlanner aerial bridge: goals no higher than the ground the lower Mid-360 can
#                            still measure (3.68 m body AGL), also over unmeasured ground (default off = as before)
# SKID_DRONE_GROUND_CAP_STALE=on|off  with SKID_DRONE_GROUND_CAP=on: a goal over unmeasured ground is not capped when
#                            the ground last measured under the body is older than 5 s or farther than 5 m from the
#                            goal; the planner's height is sent (default off = as before: capped on that old ground)
# SKID_AERIAL_BELOW_BAND_CLIMB=on|off  drone flight backend: a goal refused because the body rests below the height
#                            band (body volume observed free, ground measured, 0 < min_agl - AGL <=
#                            SKID_AERIAL_BELOW_BAND_MAX_DEFICIT, default 0.6 m) starts a checked vertical climb to
#                            ground + min_agl + 0.25 m, at most once per 3 s (default off = as before: every start
#                            refused for as long as the body stays there)
# SKID_AERIAL_INFLIGHT_HEIGHT=on|off  drone flight backend: a flown trajectory is also rechecked against the height
#                            band at each scan (default off = as before: observed swept-body occupancy only); a
#                            flight stopped by it is followed by the same below-band climb for 10 s
# SKID_RSSI_RELEASE_FIX=on|off  GBPlanner 3 / CUTE with SKID_WHOLE_TEAM_RENDEZVOUS: at the whole-team release the
#                            planner drops the RSSI anchor estimate and cue, and the bridge restarts it if its path was
#                            forced by the RSSI stage (default off = as before: the estimate held 30 s, the forced path
#                            flown to its end; patches/after_cute/rssi_release.patch)
# SKID_HF_QR=on|off  (default off) HF's real-time smoother uses QR instead of Cholesky (no abort on a weak bias block).
# SKID_HF_FALLBACK=on|off  (default off) a dead HF is not respawned: FAST-LIO continues from the last fused pose
#     (replaces SKID_HF_RESPAWN in that run).
# SKID_R2_SENSOR_BAG_S=<sim s>  (default 0 = off) record robot2's IMU, raw cloud, joint states, tbai state, foot
#     contacts, GT, TF and /clock to <run>/robot2_sensors.bag until that simulation time.
# SKID_HF_BAG=on|off  (default off) record robot2's HF states (opt_, est_), FAST-LIO and fused odometry and the
#   correction to <run folder>/robot2_hf.bag.
# SKID_HF_ANCHOR_SETTLE_S=<s>  (default 0 = off) with fastlio_hf: HF's world is anchored in FAST-LIO's frame only once
#   HF has settled (the last <s> s of anchor candidates agree within 0.005 rad / 0.05 m), from their mean; FAST-LIO
#   passes through until then; 30 s without agreement takes the newest window and logs it. off: HF's first state.
# SKID_HF_ANCHOR_LEVEL=on|off  (default off; needs SKID_HF_ANCHOR_SETTLE_S > 0) the anchor's roll/pitch come from the
#   still-IMU gravity in FAST-LIO's frame, only yaw and position from the window (HF's world is gravity-aligned).
# SKID_COOP_IDLE_GAP=on|off  (default off) idle rounds (SKID_COOP_IDLE_ROUND) also keep SKID_COOP_AUCTION_MIN_GAP_S.
# SKID_COOP_FREE_LOCAL=on|off  (default off) with SKID_COOP_RELEASE_ON_ARRIVAL: a robot exploring freely that follows a
#   round it did not start bids only on regions within 10 m of itself (pinned, so no teammate drives into them) and does
#   not travel; farther regions are left to the robots that will travel. A round it starts itself is bid on as before.
# SKID_COOP_KEEP_TARGET=on|off  (default off) with SKID_COOP_RELEASE_ON_ARRIVAL: a robot on its way to its region
#   keeps it through a round it did not start (pinned to its region nearest the held centre, also past the ANYmal's
#   first-region limit); a teammate cannot win that region. Its own give-back or natural meeting re-auctions.
# SKID_COOP_AUCTION_MIN_GAP_S=<s>  (default 0 = off) with SKID_COOP_RELEASE_ON_ARRIVAL: a robot starts no auction
#   within <s> of the team's last round; a meeting's auction is held until then, stall/exhaustion fire after it.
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
# SKID_TARE_AERIAL_Z_MIN / SKID_TARE_AERIAL_Z_MAX  aerial TARE: absolute height band of its viewpoints, m in <robot>/map
#                            (default: the drone's GBPlanner box, SKID_GB_AERIAL_Z_MIN / _Z_MAX or the scene's
#                            -6 / 8 Campus, -20 / 20 Large Mine, -10 / 10 else; none = no band, the behaviour before)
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
# SKID_GB_AERIAL_Z_MIN / SKID_GB_AERIAL_Z_MAX  that planner's global box in height, m in <robot>/map (scene default)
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
P=$((14611 + 10 * 10#${SLOT:-0})); LAST=${SKID_OUTPUTS:-/sspp_outputs}/LAST_RUN${SLOT:+_$SLOT}
export ROS_MASTER_URI=http://127.0.0.1:$P GAZEBO_MASTER_URI=http://127.0.0.1:$((P + 1)) ROS_IP=127.0.0.1 DISABLE_ROS1_EOL_WARNINGS=1
export QT_X11_NO_MITSHM=1
if [ "${SKID_RVIZ:-false}" = true ] || [ "${SKID_GAZEBO_GUI:-false}" = true ]; then
  echo 'SKID_RVIZ / SKID_GAZEBO_GUI: no windows from SKiD-SLAM++ runs (headless only).' >&2; exit 2
  export DISPLAY=${SKID_DISPLAY:-${DISPLAY:-:1}}
else
  export DISPLAY=${SKID_DISPLAY:-:98}
fi
# Headless only: the desktop's display (:0, :1) is never used, also not through SKID_DISPLAY.
case "$DISPLAY" in :0|:0.*|:1|:1.*) echo "DISPLAY=$DISPLAY is a desktop: SKiD-SLAM++ runs are headless (default :98)." >&2; exit 2 ;; esac
source /opt/ros/noetic/setup.bash; source "${SKID_WS:-/sspp_ws}/devel/setup.bash"
OUT=${SKID_OUTPUTS:-/sspp_outputs}
# Optional isolated experiment overlay. Without it the existing workspace and
# binaries are unchanged; a running scene can keep using its original build.
if [ -n "${SKID_SCENE_OVERLAY_SETUP:-}" ]; then
  [ -f "$SKID_SCENE_OVERLAY_SETUP" ] || { echo 'Experiment overlay setup is missing' >&2; exit 2; }
  source "$SKID_SCENE_OVERLAY_SETUP"
fi
# A new launch must never attach to an old simulation's master/namespaces.
exec 9>"/tmp/skid-scene-$P.lock"
flock -n 9 || { echo "A scene runner already owns port $P. Stop it or select SKID_SLOT." >&2; exit 2; }
python3 "$HERE/runtime_guard.py" ports "$P" "$((P + 1))" || exit 2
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
export SKID_SCENE=${SKID_SCENE:-campus}
case "${SKID_SOLO:=}" in
  ''|robot1|robot2|robot3) export SKID_SOLO ;;
  *) echo 'SKID_SOLO must be empty, robot1, robot2 or robot3.' >&2; exit 2 ;;
esac
export SKID_GAZEBO_SEED=${SKID_GAZEBO_SEED:-103}
if ! [[ "$SKID_GAZEBO_SEED" =~ ^[0-9]{1,10}$ ]] || (( 10#$SKID_GAZEBO_SEED > 2147483647 )); then
  echo 'SKID_GAZEBO_SEED must be a non-negative signed 32-bit integer.' >&2
  exit 2
fi
case "$SKID_SCENE" in
  campus) ;;
  *) echo "SKID_SCENE: only campus here (envs/gazebo/campus)." >&2; exit 2 ;;
esac
case "$SKID_SCENE" in
  *)
    MESH=$(python3 -c "import sys; print({'campus':'campus/meshes/campus.dae','tunnel':'tunnel/meshes/tunnel.dae','indoor':'indoor/meshes/indoor.dae'}.get(sys.argv[1],''))" "$SKID_SCENE")
    if [ -z "$MESH" ] || [ ! -s "thirdparty/aede/src/vehicle_simulator/mesh/$MESH" ]; then
      echo "AEDE mesh for '$SKID_SCENE' not found (thirdparty/aede/src/vehicle_simulator/mesh/$MESH). Run exploration/scripts/setup.sh." >&2; exit 2
    fi
    ;;
esac
# One switch for the MUI-TARE condition. Set before the profile is loaded: explicit variables
# override profiles, and the loader rejects the cooperative handoff for independent scenes.
export SKID_MERGE_SELECTION=${SKID_MERGE_SELECTION:-commerge}
if [ "${SKID_TEAM_PLANNER:-mtare}" = muitare ]; then
  # The published baseline: AutoMerge-style selection, active merging, native TARE before the merge.
  export SKID_MERGE_SELECTION=automerge SKID_MTARE_COOPERATIVE=true
  export SKID_ACTIVE_MERGE=${SKID_ACTIVE_MERGE:-on} SKID_MUITARE_PREMERGE=${SKID_MUITARE_PREMERGE:-tare}
fi
# MUI-TARE's parts as separate choices; without them the M-TARE condition is unchanged.
export SKID_ACTIVE_MERGE=${SKID_ACTIVE_MERGE:-off} SKID_MUITARE_PREMERGE=${SKID_MUITARE_PREMERGE:-rssi}
case "$SKID_ACTIVE_MERGE" in
  on|off) ;;
  *) echo 'SKID_ACTIVE_MERGE must be on or off.' >&2; exit 2 ;;
esac
case "$SKID_MUITARE_PREMERGE" in
  tare|rssi) ;;
  ours)
    if [ "${SKID_MTARE_COOPERATIVE:-false}" != true ] || [ "${SKID_TEAM_PLANNER:-mtare}" != mtare ]; then
      echo 'SKID_MUITARE_PREMERGE=ours needs SKID_MTARE_COOPERATIVE=true and the M-TARE team planner (SKID_TEAM_PLANNER=mtare).' >&2; exit 2
    fi ;;
  *) echo 'SKID_MUITARE_PREMERGE must be tare, rssi or ours.' >&2; exit 2 ;;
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
# meeting rules R1-R4 (on|off, default off; need SKID_MEET=periodic)
for v in SKID_COOP_IDLE_GAP SKID_MEET_WAYS_ONLY SKID_MEET_TIMEBOX SKID_MEET_REFILL SKID_MEET_WINDOW SKID_MEET_NEAR SKID_MEET_COPRESENCE SKID_COOP_RELEASE_ON_ARRIVAL SKID_COOP_KEEP_TARGET SKID_COOP_FREE_LOCAL; do
  val="${!v:-off}"
  case "$val" in
    off) export "$v=off" ;;
    on) [ "$SKID_MEET" = periodic ] || { echo "$v=on needs SKID_MEET=periodic." >&2; exit 2; }; export "$v=on" ;;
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
if [ "${SKID_TEAM_PLANNER:-mtare}" = heha ] && { [ "$SKID_ACTIVE_MERGE" = on ] || [ "$SKID_MUITARE_PREMERGE" = tare ]; }; then
  echo 'SKID_ACTIVE_MERGE=on and SKID_MUITARE_PREMERGE=tare are not available with SKID_TEAM_PLANNER=heha (HEHA drives its robots itself).' >&2; exit 2
fi
if [ "$SKID_MUITARE_PREMERGE" = tare ]; then export SKID_RSSI_CUE_MIX=false; fi
# One switch for the HEHA + Ours condition: the rendezvous of the M-TARE condition before the merge, the
# team HEHA in Commerge's common frame after it (no M-TARE handoff).
if [ "${SKID_TEAM_PLANNER:-mtare}" = heha ] && [ "${SKID_HEHA_PREMERGE:-heha}" = rssi ]; then
  export SKID_HEHA_FRAMES=commerge SKID_INDEPENDENT_RSSI=false SKID_MTARE_COOPERATIVE=false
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
case "${SKID_MATE_ARRIVAL_LEVEL:=off}" in
  on|off) export SKID_MATE_ARRIVAL_LEVEL ;;
  *) echo 'SKID_MATE_ARRIVAL_LEVEL must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_CROSS_LEVEL_GATE:=off}" in
  on|off) export SKID_CROSS_LEVEL_GATE ;;
  *) echo 'SKID_CROSS_LEVEL_GATE must be on or off.' >&2; exit 2 ;;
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
# odom_translation_inconsistent). anchor_run_HvnWsl: ANYmal closed two loops 8 m apart, facing opposite ways.
case "${SKID_INTRA_ODOM_CONSISTENCY:=off}" in
  on|off) export SKID_INTRA_ODOM_CONSISTENCY ;;
  *) echo 'SKID_INTRA_ODOM_CONSISTENCY must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_MERGE_MIN_AREA:=6}" in
  ''|*[!0-9]*|0) echo 'SKID_MERGE_MIN_AREA must be an integer >= 1.' >&2; exit 2 ;;
  *) export SKID_MERGE_MIN_AREA ;;
esac
# >>> gt-oracle refusal (test: scripts/test_run_scene_gt_refusal.sh runs this block alone)
# The oracle switches are accepted by the source stack but nothing in SKiD-SLAM++ reads them: skid_robot.launch always
# starts skid_merge (registration), coop_view takes its frames only from /<robot>/skid/map_merge/state. A run with
# them would silently be a registration run. Refused until a gt merge-state node exists.
if [ "${SKID_MERGE_SERVER:-}" = gt ] || [ "${SKID_COOP_FRAMES:-}" = gt ]; then
  echo 'SKID_MERGE_SERVER=gt / SKID_COOP_FRAMES=gt: not implemented in SKiD-SLAM++: no gt merge node (skid_merge always runs); see outputs/night_20261218/surface_metric/E_GAP.md.' >&2; exit 2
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
# Odometry backend of each robot (SKID_LIO_BACKEND, per robot SKID_R<n>_LIO_BACKEND; load_scene_profile.py checked
# the values). Resolved here and exported per robot; the backend each launched robot needs must be installed.
lio_ws=${SKID_WS:-/sspp_ws}
for i in 1 2 3; do
  k=SKID_R${i}_LIO_BACKEND; b=${!k:-${SKID_LIO_BACKEND:-gt}}
  case "$b" in
    gt|fastlio|kissicp|kissimu) ;;
    # exactly one HF per ROS master (HF publishes global /holistic_fusion/* topics): robot2 only
    fastlio_hf) [ "$i" = 2 ] || { echo "$k=fastlio_hf: FAST-LIO + Holistic Fusion is for robot2 (ANYmal) only (one HF per ROS master)." >&2; exit 2; } ;;
    *) echo "$k must be gt, fastlio, kissicp or kissimu$([ "$i" = 2 ] && echo " (robot2 also fastlio_hf)")." >&2; exit 2 ;;
  esac
  export "$k=$b"
  if [ -n "$SKID_SOLO" ]; then [ "$SKID_SOLO" = robot$i ] || continue; else [ "$i" -le "${SKID_ROBOT_COUNT:-3}" ] || continue; fi
  pk=SKID_R${i}_PLATFORM; lk=SKID_R${i}_LIDAR; sensor=${!lk:-os1}
  [ "${!pk:-scout}" = drone ] && [ "${SKID_DRONE_MODE:-planar}" = aerial ] && sensor=mid360
  case "$b" in
    fastlio|fastlio_hf)
      [ -x "$lio_ws/devel/lib/fast_lio/fastlio_mapping" ] || {
        echo "$k=$b: no FAST-LIO build ($lio_ws/devel/lib/fast_lio/fastlio_mapping); setup.sh step 1b, then catkin build fast_lio." >&2; exit 2; }
      [ -f envs/common/ros1/skid_exploration/config/lio/fastlio_$sensor.yaml ] || {
        echo "$k=$b: no FAST-LIO config for the $sensor LiDAR (skid_exploration/config/lio/fastlio_$sensor.yaml)." >&2; exit 2; }
      [ "$b" = fastlio_hf ] || continue
      case "${SKID_HF_OUTPUT:-opt}" in opt|est) ;; *) echo "SKID_HF_OUTPUT must be opt or est." >&2; exit 2 ;; esac
      case "${SKID_HF_INIT_GATE:-off}" in on|off) ;; *) echo "SKID_HF_INIT_GATE must be on or off." >&2; exit 2 ;; esac
      case "${SKID_HF_RESPAWN:-off}" in on|off) ;; *) echo "SKID_HF_RESPAWN must be on or off." >&2; exit 2 ;; esac
      [ "${!pk:-scout}" = anymal_c ] || {
        echo "$k=fastlio_hf: Holistic Fusion is set up for the ANYmal (SKID_R${i}_PLATFORM=${!pk:-scout})." >&2; exit 2; }
      hws=${SKID_HF_WS:-/hf_ws}; hsrc=${SKID_HF_SRC:-/hf_src}; hlib=${SKID_HF_LIB:-/hf_rt/lib}
      [ -x "$hws/devel/lib/anymal_estimator_graph/anymal_estimator_graph_node" ] || {
        echo "$k=fastlio_hf: no Holistic Fusion build at SKID_HF_WS=$hws (mount IDEA Manager's hf_ws read-only)." >&2; exit 2; }
      [ -f "$hsrc/ros/examples/anymal_estimator_graph/config/core/core_graph_params_no_gnss.yaml" ] || {
        echo "$k=fastlio_hf: no Holistic Fusion source/configs at SKID_HF_SRC=$hsrc." >&2; exit 2; }
      compgen -G "$hlib/libgtsam.so.4.3*" > /dev/null || {
        echo "$k=fastlio_hf: no GTSAM 4.3 runtime at SKID_HF_LIB=$hlib (exploration/tools/hf/extract_hf_runtime.sh, from a kissimu-hf:noetic container)." >&2; exit 2; }
      # GTSAM 4.3 keeps the soname libgtsam.so.4 of the image's GTSAM 4.0: the node must resolve it from SKID_HF_LIB
      # (hf_node.sh sets LD_LIBRARY_PATH for that process only), never from /usr/lib.
      hldd=$(LD_LIBRARY_PATH=$hlib:$hws/devel/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH} \
        ldd "$hws/devel/lib/anymal_estimator_graph/anymal_estimator_graph_node" 2>&1)
      missing=$(grep -c 'not found' <<< "$hldd")
      [ "$missing" = 0 ] || {
        echo "$k=fastlio_hf: $missing shared libraries of the HF node are not found (SKID_HF_LIB=$hlib)." >&2; exit 2; }
      grep -q "libgtsam.so.4 => $hlib/" <<< "$hldd" || {
        echo "$k=fastlio_hf: the HF node would load GTSAM from outside SKID_HF_LIB=$hlib (the image's GTSAM 4.0)." >&2; exit 2; }
      [ -f "${KISS_IMU_ROOT:-/kiss}/tools/legged/hf/anymal_sim_overrides.yaml" ] || {
        echo "$k=fastlio_hf: no HF sim overrides at ${KISS_IMU_ROOT:-/kiss}/tools/legged/hf/anymal_sim_overrides.yaml." >&2; exit 2; } ;;
    kissicp)
      [ -d "${SKID_KISS_PYTHONPATH:-/sspp_ws/pydeps}/kiss_icp" ] || {
        echo "$k=kissicp: kiss-icp is not installed in ${SKID_KISS_PYTHONPATH:-/sspp_ws/pydeps} (setup.sh step 1b)." >&2; exit 2; } ;;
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
if [ "${SKID_INDEPENDENT_RSSI:-false}" = true ] && { [ "$SKID_ACTIVE_MERGE" = on ] || [ "$SKID_MUITARE_PREMERGE" = tare ]; }; then
  echo 'SKID_ACTIVE_MERGE=on and SKID_MUITARE_PREMERGE=tare need the fleet merge pipeline: not with SKID_INDEPENDENT_RSSI=true.' >&2; exit 2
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
case "${SKID_COOP_TARGET_LOCAL:=off}" in
  on|off) export SKID_COOP_TARGET_LOCAL ;;
  *) echo 'SKID_COOP_TARGET_LOCAL must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_TF_TREE_FIX:=off}" in
  on|off) export SKID_TF_TREE_FIX ;;
  *) echo 'SKID_TF_TREE_FIX must be on or off.' >&2; exit 2 ;;
esac
case "${SKID_DRONE_GROUND_CAP:=off}" in
  on|off) export SKID_DRONE_GROUND_CAP ;;
  *) echo 'SKID_DRONE_GROUND_CAP must be on or off.' >&2; exit 2 ;;
esac
for v in SKID_DRONE_GROUND_CAP_STALE SKID_AERIAL_BELOW_BAND_CLIMB SKID_AERIAL_INFLIGHT_HEIGHT; do
  case "${!v:-off}" in
    on|off) export "$v=${!v:-off}" ;;
    *) echo "$v must be on or off." >&2; exit 2 ;;
  esac
done
[[ "${SKID_AERIAL_BELOW_BAND_MAX_DEFICIT:=0.6}" =~ ^[0-9]*\.?[0-9]+$ ]] || {
  echo 'SKID_AERIAL_BELOW_BAND_MAX_DEFICIT must be a number > 0 (m).' >&2; exit 2; }
export SKID_AERIAL_BELOW_BAND_MAX_DEFICIT
case "${SKID_RSSI_RELEASE_FIX:=off}" in
  on|off) export SKID_RSSI_RELEASE_FIX ;;
  *) echo 'SKID_RSSI_RELEASE_FIX must be on or off.' >&2; exit 2 ;;
esac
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
case "${SKID_RVIZ_STYLE:=clean}" in
  clean|classic) export SKID_RVIZ_STYLE ;;
  *) echo 'SKID_RVIZ_STYLE must be clean or classic.' >&2; exit 2 ;;
esac
case "${SKID_RERUN:=false}" in
  false) export SKID_RERUN ;;
  true)
    export SKID_RERUN SKID_RERUN_PYTHON=${SKID_RERUN_PYTHON:-/opt/skid_rerun/bin/python}
    [ -x "$SKID_RERUN_PYTHON" ] || {
      echo "SKID_RERUN=true: no Rerun environment at $SKID_RERUN_PYTHON (ros1/setup.sh with SKID_RERUN_ENV, or SKID_RERUN_PYTHON)." >&2; exit 2; } ;;
  *) echo 'SKID_RERUN must be true or false.' >&2; exit 2 ;;
esac
# <<< scene environment
if ! python3 "$HERE/runtime_guard.py" display; then
  if [ "${SKID_RVIZ:-false}" != true ] && [ "${SKID_GAZEBO_GUI:-false}" != true ] && [ "$DISPLAY" = :98 ]; then
    # Headless batches only. Do not silently move a requested visible RViz here.
    (Xvfb :98 -screen 0 1920x1080x24 9>&- >/dev/null 2>&1 &)
    sleep 2
  fi
  python3 "$HERE/runtime_guard.py" display || {
    echo "Cannot open DISPLAY=$DISPLAY. Select your desktop, e.g. SKID_DISPLAY=:1." >&2; exit 2;
  }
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
    n=0; i=0; for p in "${SKID_R1_PLATFORM:-scout}" "${SKID_R2_PLATFORM:-scout}" "${SKID_R3_PLATFORM:-scout}"; do
      i=$((i + 1)); [ "$i" -le "${SKID_ROBOT_COUNT:-3}" ] && [ "$p" = anymal_c ] && n=$((n + 1)); done
    # tbai's nodes read parameters at fixed global names: one robot of that kind per ROS master.
    [ "$n" -le 1 ] || { echo 'SKID_ANYMAL_CONTROLLER=tbai allows one ANYmal C per run.' >&2; exit 2; } ;;
  *) echo 'SKID_ANYMAL_CONTROLLER must be champ or tbai.' >&2; exit 2 ;;
esac
mkdir -p "$OUT"; RUN=$(mktemp -d "$OUT/anchor_run_XXXXXX"); echo "$RUN" > "$LAST"
[ "${SKID_ANYMAL_CONTROLLER:-champ}" = tbai ] && export SKID_TBAI_FALL_LOG=${SKID_TBAI_FALL_LOG:-$RUN/tbai_falls.jsonl}
[ "${SKID_ANYMAL_CONTROLLER:-champ}" = tbai ] && [ "${SKID_TBAI_TWIST:-off}" = on ] && export SKID_TBAI_TWIST_LOG=${SKID_TBAI_TWIST_LOG:-$RUN/tbai_twist.jsonl}
export ROS_LOG_DIR=$RUN/ros_logs
export SKID_SCENE_RUN_ID=$RUN
LAUNCH=0
REG_WATCH=0
COOP_WATCH=0
COMPARE=0
task_run_stop_reason='script exited'
task_last_sim_time=unknown
cleanup() {
  local result=$?
  trap - EXIT
  trap '' INT TERM HUP
  echo "Stopping this run only: $RUN (reason: $task_run_stop_reason)"
  # The speed cap as the simulator has it now (it is still up when the run was stopped by STOP or a signal), and
  # what set_sim_rtf.py had to do for it.
  local cap='none asked'
  if [ "${SKID_SIM_RTF_MAX:-0}" != 0 ]; then
    cap=$(timeout 8 python3 "$HERE/set_sim_rtf.py" --read 2>/dev/null | tail -n 1)
    cap="asked $SKID_SIM_RTF_MAX x real time; at the end: ${cap:-no answer from the simulator}; writes $(grep -c 'written' "$RUN/sim_rtf.log" 2>/dev/null || true), lost $(grep -c 'LOST' "$RUN/sim_rtf.log" 2>/dev/null || true), confirmed in force $(grep -c ' in force: ' "$RUN/sim_rtf.log" 2>/dev/null || true)"
    echo "Simulation speed cap: $cap"
  fi
  printf 'reason=%s\nlast_sim_time_s=%s\nexit_code=%s\nsim_rtf_cap=%s\n' \
    "$task_run_stop_reason" "$task_last_sim_time" "$result" "$cap" > "$RUN/exit_reason.txt"
  python3 "$HERE/runtime_guard.py" stop "$RUN" "$LAUNCH" || true
  [ "$LAUNCH" -gt 0 ] && wait "$LAUNCH" 2>/dev/null
  [ "$REG_WATCH" -gt 0 ] && wait "$REG_WATCH" 2>/dev/null
  [ "$COOP_WATCH" -gt 0 ] && wait "$COOP_WATCH" 2>/dev/null
  [ "$COMPARE" -gt 0 ] && wait "$COMPARE" 2>/dev/null
  # Scan health of the merge (scans asked / with points / unavailable, guided checks with points); a report only,
  # loud when every scan came back empty. Also in $RUN/scan_health.txt.
  python3 "$HERE/scan_health.py" "$RUN" 2>&1 | tee "$RUN/scan_health.txt" || true
  gzip -1 "$RUN"/cpp_controller.jsonl "$RUN"/cpp_controller_robot?.jsonl "$RUN"/robot?_viewpoint.jsonl 2>/dev/null || true
  # tbai's child logs (controller, MPC; tbai_supervisor.py writes them to /tmp/skid_tbai/<port>_<robot>, which
  # the next run on this port overwrites) go with the run, so a fall keeps its cause. Logging only.
  for d in /tmp/skid_tbai/"$P"_robot*; do
    [ -d "$d" ] && mkdir -p "$RUN/tbai_logs" && cp -r "$d" "$RUN/tbai_logs/${d##*/}" 2>/dev/null || true
  done
  echo "$RUN"
  exit "$result"
}
trap cleanup EXIT
trap 'task_run_stop_reason="SIGINT"; exit 130' INT
trap 'task_run_stop_reason="SIGTERM"; exit 143' TERM
trap 'task_run_stop_reason="SIGHUP"; exit 129' HUP
if [ "${SKID_RVIZ:-false}" = true ] && [ -z "${SKID_RVIZ_CONFIG:-}" ]; then
  export SKID_RVIZ_CONFIG="$RUN/robots_named.rviz"
  python3 "$HERE/prepare_named_rviz.py" --scene "$SKID_SCENE" --output "$SKID_RVIZ_CONFIG" || exit 2
fi
echo "Run: $RUN"
echo "Master: $ROS_MASTER_URI; RViz=${SKID_RVIZ:-false}; Gazebo GUI=${SKID_GAZEBO_GUI:-false}; DISPLAY=$DISPLAY"
echo "Task time limit: ${T:-180}s; automatic scene stop: ${task_run_stop:-disabled}${task_run_stop:+s}"
echo "Commerge descriptor/affinity: $SKID_AFFINITY"
echo "RF model: $SKID_RF_MODEL; OS1 GPU: $SKID_OS1_GPU; Livox Avia/Mid-360: CPU CSV rays"
echo "Simulation speed cap: $SKID_SIM_RTF_MAX x real time (0 = none)"
echo "Log: $RUN/launch.log (Ctrl+C stops this run, including RViz)"
env | grep -E "^(SKID_|DLIM=)" | sort > "$RUN/scene_profile_env.txt"
printf 'DISPLAY=%s\nROS_MASTER_URI=%s\nGAZEBO_MASTER_URI=%s\nTASK_TIME_LIMIT_S=%s\nSTOP_SIM_TIME_S=%s\n' \
  "$DISPLAY" "$ROS_MASTER_URI" "$GAZEBO_MASTER_URI" "${T:-180}" "${task_run_stop:-disabled}" > "$RUN/runtime_env.txt"
# Mine/Fortress wrappers use their own shared display.rviz, not this suffix.
case "$SKID_SCENE" in
  tunnel|indoor) export SKID_RVIZ_SUFFIX="_$SKID_SCENE" ;;
  *) export SKID_RVIZ_SUFFIX="" ;;
esac
# GPU rendering of Gazebo sensors through VirtualGL's EGL back end.
VGL=(); [ "${SKID_VGL:-1}" = 1 ] && [ -x /opt/VirtualGL/bin/vglrun ] && VGL=(/opt/VirtualGL/bin/vglrun -d egl)

# Detach from terminal signals; the EXIT trap tracks all child sessions by run ID.
setsid "${VGL[@]}" roslaunch --port="$P" sspp_campus campus_three.launch log_dir:="$RUN" \
  task_time_limit_s:="${T:-180}" task_distance_limit_m:="${DLIM:-150}" gazebo_gui:="${SKID_GAZEBO_GUI:-false}" \
  single_rviz:="${SKID_RVIZ:-false}" gazebo_seed:="$((10#$SKID_GAZEBO_SEED))" 9>&- > "$RUN/launch.log" 2>&1 &
LAUNCH=$!
if [ "${SKID_REG_LOG:-1}" != 0 ] && [ "${SKID_INDEPENDENT_RSSI:-false}" != true ]; then
  echo "Registration: requests / approvals / numeric rejections / map success -> $RUN/registration.log"
  setsid python3 -u "$HERE/registration_watch.py" "$RUN" --follow \
    --parent-pid "$$" --output "$RUN/registration.log" 9>&- &
  REG_WATCH=$!
fi
if [ "${SKID_WAIT_MAP_SNAPSHOTS:-false}" = true ]; then
  echo "Waiting robots' planner maps at wait_start / wait_turn_back / wait_release -> $RUN/wait_maps"
  setsid python3 -u "$HERE/wait_map_snapshots.py" "$RUN" --parent-pid "$$" 9>&- > /dev/null 2>&1 &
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
if [ "${SKID_COMPARE_LOCAL_GRAPH:-false}" = true ]; then
  if [ "${SKID_MTARE_COOPERATIVE:-false}" != true ]; then
    echo 'SKID_COMPARE_LOCAL_GRAPH requires cooperative mode.' >&2; exit 2
  fi
  echo "Read-only local graph comparison: ${SKID_COMPARE_ROBOT:-robot2} -> $RUN"
  setsid python3 -u "$HERE/compare_local_graphs.py" 9>&- > "$RUN/compare_local_graphs.log" 2>&1 &
  COMPARE=$!
fi
if [ "${SKID_MTARE_COOPERATIVE:-false}" = true ] && [ "${SKID_COOP_LOG:-1}" != 0 ]; then
  echo "Cooperative: handoff / assigned cells / robot status -> $RUN/cooperative.log"
  setsid python3 -u "$HERE/cooperative_watch.py" --parent-pid "$$" \
    --output "$RUN/cooperative.log" --raw-output "$RUN/cooperative_status.jsonl" 9>&- &
  COOP_WATCH=$!
fi
python3 "$HERE/gt_logger.py" "$RUN/gt_lio_diag.jsonl" 9>&- > "$RUN/gt_logger.log" 2>&1 &
if [ -n "${TDUMP:-}" ]; then
  python3 "$HERE/terrain_dump.py" "$RUN/terrain" 9>&- > "$RUN/terrain_dump.log" 2>&1 &
fi
if [ "${BAG:-0}" = 1 ]; then
  R=${BAG_ROBOT:-robot2}
  rosbag record -O "$RUN/$R.bag" /$R/fastlio/points /$R/fastlio/imu /$R/imu/data /$R/fastlio/odometry \
    /$R/velodyne_points /gazebo/model_states __name:=diag_bag 9>&- > "$RUN/bag.log" 2>&1 &
fi
if [ "${SKID_R2_SENSOR_BAG_S:-0}" != 0 ]; then   # robot2's raw sensors for offline odometry tests; a separate recorder only
  R=robot2
  ( until [ "$(tail -n 1 "$RUN/gt_lio_diag.jsonl" 2>/dev/null | python3 -c 'import json,sys; print(int(json.load(sys.stdin)["t"] >= '"${SKID_R2_SENSOR_BAG_S}"'))' 2>/dev/null)" = 1 ]; do sleep 5; done
    rosnode kill /r2_sensor_bag >/dev/null 2>&1 ) 9>&- &
  rosbag record --lz4 -b 1024 -O "$RUN/${R}_sensors.bag" /clock /$R/imu/data /$R/velodyne_points /$R/joint_states /$R/tbai/state \
    /$R/tbai/contact/lf /$R/tbai/contact/lh /$R/tbai/contact/rf /$R/tbai/contact/rh /gazebo/model_states /tf /tf_static /$R/lio_core/odometry \
    /$R/lio_core/odometry_fl __name:=r2_sensor_bag 9>&- > "$RUN/r2_sensor_bag.log" 2>&1 &
fi
if [ "${SKID_HF_BAG:-off}" = on ]; then   # HF's own states and the fuser's input/output of robot2, for replaying the anchor
  R=robot2
  rosbag record --lz4 -O "$RUN/${R}_hf.bag" /$R/lio_core/hf/opt_odometry_world_imu /$R/lio_core/hf/est_odometry_world_imu \
    /$R/lio_core/odometry_fl /$R/lio_core/odometry /$R/lio_core/hf/correction __name:=hf_bag 9>&- > "$RUN/hf_bag.log" 2>&1 &
fi
while sleep 5; do
  # The RF controller intentionally stops updating its status after the
  # one-way cooperative handoff. Use the independent GT diagnostic clock so
  # STOP still ends a cooperative run at the requested simulation time.
  s=$(tail -n 1 "$RUN/gt_lio_diag.jsonl" 2>/dev/null | python3 -c 'import json,sys; print(int(json.load(sys.stdin)["t"]))' 2>/dev/null || echo 0)
  task_last_sim_time=$s
  if ! kill -0 "$LAUNCH" 2>/dev/null; then
    wait "$LAUNCH"; result=$?
    # roslaunch may return zero even after a required node (including Gazebo)
    # crashed and forced it to shut down. Do not record that as a valid run.
    if [ "$result" -eq 0 ] && grep -Eq 'REQUIRED process \[[^]]+\] has died!' "$RUN/launch.log"; then
      result=1
      task_run_stop_reason='required ROS process died (roslaunch returned 0)'
    else
      task_run_stop_reason="roslaunch exited with code $result"
    fi
    echo "roslaunch exited ($result); closing owned viewers and loggers." >&2
    tail -25 "$RUN/launch.log" >&2
    exit "$result"
  fi
  if [ -n "$task_run_stop" ] && [ "$s" -ge "$task_run_stop" ]; then
    task_run_stop_reason="automatic STOP=${task_run_stop}s reached at simulation ${s}s"
    echo "$task_run_stop_reason"
    break
  fi
done
# EXIT/INT/TERM/HUP all use the same run-owned cleanup. Never kill other slots.
