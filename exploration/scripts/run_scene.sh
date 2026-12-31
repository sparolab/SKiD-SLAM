#!/bin/bash
# One run of a scene (three robots; four with SKID_FLEET=heterogeneous_four) (ROS 1 Noetic), SKiD-SLAM++. Headless: no
# window is ever opened (X display :98). Scenes: campus, mine, indoor, tunnel (campus_three.launch); town and city have
# envs/hercules/ros1/run_hercules.sh, which uses the settings part of this file.
#
#   SKID_CONFIG=skidpp T=10000 DLIM=10000 STOP=900 exploration/scripts/run_scene.sh
#
# The options are described in docs/GUIDE_config.md. Below: only those that the guide does not describe, or names only.
# Accepted and checked further down, but without effect here because their planners and nodes are not in this tree:
# SKID_TEAM_PLANNER, SKID_MTARE_*, SKID_ACTIVE_MERGE, SKID_MERGE_SELECTION, SKID_MERGE_RSSI_GATE, SKID_PREMERGE_EXPLORE,
# SKID_KEYFRAME_RECORDER. SKID_HEHA_*, SKID_TARE_* and SKID_ART_TARE_* act with a baseline planner only
# (exploration/baselines/README.md; their lines below begin with "baseline").
#
# SKID_WS       catkin workspace built by exploration/scripts/setup/setup_workspace.sh (default /skidpp_ws)
# SKID_OUTPUTS  run directories (default /skidpp_outputs)
# SKID_SCENE   campus | mine | indoor | tunnel
# SKID_AFFINITY selected from platforms: heterogeneous=inlier, all Scout=solid
# T           task time limit passed to the controller, s (default 180)
# SKID_BATTERY=on|off  (default off) the Scout's battery model (skid_energy_model): return to the start at a low charge. Its values
#             are provisional and it reads the simulator's state
# STOP        optional automatic stop this many simulated seconds after the start of the run (default: disabled). The run
#             starts when every robot is in the simulator and the ANYmal stands (/skid_exploration/start_s)
# DLIM        task distance limit, m (scene profile, else 150)
# BAG=1       record a diagnostic rosbag of $BAG_ROBOT (default robot2)
# SKID_RERUN=true  live Rerun visualizer (default false = none; ros1/skid_rerun/README.md): server map view
#             with the merge animation, a chase view per robot, RSSI and event plots; recording <run folder>/skid.rrd.
#             SKID_RERUN_PYTHON its interpreter (default /opt/skid_rerun/bin/python; scripts/setup/setup_rerun.sh with
#             SKID_RERUN_ENV), SKID_RERUN_CONNECT a viewer to stream to (default none = record only;
#             the viewer needs the GPU), SKID_RERUN_CACHE converted
#             meshes (default /skidpp_outputs/rerun_cache)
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
#             (lio_backend.launch, ros1/bievr_lio_ros1/README.md). Needs the built node
#             (SKID_WS/devel/lib/bievr_lio_ros1/process_topics; the package is skipped in a build without the prefix
#             of scripts/setup/setup_bievr_lio.sh) and bievr_lio_ros1/config/bievr_<sensor>.yaml + params.yaml
#             (SKID_BIEVR_SENSOR_CONFIG / SKID_BIEVR_PARAMS name other files). Anything missing, or bievr for another
#             robot, exits 2. launch.log gets "EVENT bievr_init_ok" or, when BIEVR-LIO does not initialise on the
#             standing robot, "EVENT bievr_init_not_standstill" / "EVENT bievr_init_timeout" and the run ends
#             (required node, exit code 3). SKID_R2_RELEVEL=on works on top.
#             Not supported any more: the value fastlio_hf (FAST-LIO + Holistic Fusion on the ANYmal) and every SKID_HF_*
#             variable. fastlio_hf exits 2 ("removed (Holistic Fusion); use fastlio"); a SKID_HF_* variable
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
# SKID_GAZEBO_SEED=N  Gazebo seed (default 103)
# SKID_INDEPENDENT_RSSI=true  receiver-local RSSI (needs a TARE planner, so not in this tree)
# SKID_REFERENCE_SCENE=mine|campus  copy that scene's experimental settings
# SKID_REG_LOG=0  disable concise live registration output (default: enabled)
# SKID_MERGE_SERVER=commerge|commergepp_inlier|gt  merge server (default commerge). gt: the relative poses from the
#                            simulator, no registration (the oracle). Not with
#                            SKID_MERGE_VERIFY=on, SKID_ACTIVE_MERGE=on or SKID_MERGE_SELECTION=automerge
#                            SKiD-SLAM++: gt (and SKID_COOP_FRAMES=gt) is refused: no gt merge node yet (see the
#                            gt-oracle refusal block below)
# SKID_MEET_DIRECT=on|off      SKiD-SLAM++ merge worker (core/commergepp/commergepp_meet.py): at a meeting (both robots
#                            standing, both anchor levels >= SKID_ARRIVAL_DBM within 10 s) anchors every 5 m on the
#                            last 20 m of the source robot's own keyframes replace Commerge's region selection for
#                            that pair, once per meeting (re-armed after 2 m); registration (InLiER), the guided dense
#                            check, PCM and the join rule as before. Needs the guided checks (skid_merge guided:=true).
#                            Default off.
# SKID_MATE_ARRIVAL_LEVEL=on|off  SKiD-SLAM++ skid_merge: a teammate's arrival message (skid/mate_anchor_level, the
#                            waits of rssi_planner_inlet) carries the level the teammate's own arrival rule read (a
#                            drone's at the reference antenna height) instead of its measured level; SKID_MEET_DIRECT=on
#                            implies it. Default off.
# SKID_MERGE_MIN_AREA=<n>     SKiD-SLAM++ merge worker: the smallest bounding box (keyframes x keyframes) a region of
#                            affinity cells needs (default 6 = Commerge's own; the worker's config is not edited). Both
#                            the selection of closed regions and the hold gate use it
# SKID_CROSS_LEVEL_GATE=on|off SKiD-SLAM++ merge worker (core/commergepp/commergepp_worker.py): a registration
#                            hypothesis whose robot-frame transform tilts more than 1 deg (the map frames are
#                            gravity-level, so a true one turns only about the vertical) is dropped before Commerge++'s
#                            pool and the SKiD back end's PCM ("level_rejected" event). Default off.
# SKID_CROSS_CONTRADICTION=on|off SKiD-SLAM++ merge worker (core/commergepp/commergepp_contradiction.py): in the dense check of a
#                            registration between robots, the share of points that one robot puts where the other one looked
#                            through (less than 5 % in both directions) decides instead of the limit on the GICP error per inlier
#                            (0.5); with fewer than 500 compared points in one direction that limit must hold as well. All other
#                            checks stay. Default off = the limit alone, as before.
# SKID_HOLD_TILE_LOG=on|off    SKiD-SLAM++ merge worker (core/commergepp/commergepp_worker.py): a "hold_tile" event in
#                            <run>/skid_merge events whenever what the hold gate sees in a tile a robot is still in
#                            changes: max affinity, cells >= threshold, regions with rows / columns, left / standing
#                            flags, held, skip reason (default off; logging only, the selection is unchanged)
# SKID_PLANNER=gbplanner|cute  exploration planner of every ground robot: gbplanner = GBPlanner 3,
#                            cute = GBPlanner 3 + CUTE traversability. Each such robot explores on its own. No
#                            default: tare alone is not one of them, so a launched robot whose planner resolves to it stops the run with
#                            one line (load_scene_profile.py). A drone needs its own SKID_R<n>_PLANNER=gbplanner (see
#                            below); Commerge merges as usual (not with SKID_INDEPENDENT_RSSI=true)
# SKID_R<n>_PLANNER           the same for robot n only (overrides SKID_PLANNER)
# SKID_R<n>_PLANNER=mgg       baseline, ground robots only: MGGPlanner (exploration/baselines/skid_mgg) plans this robot in
#                            GBPlanner 3's place, on the same odometry, navigation, link and fence. The robots with mgg are
#                            its team (SKID_MGG_ROBOTS is derived from them); unset = no baseline node runs.
# SKID_MGG_FRAMES=merge|gt|offsets  where a teammate's graph is placed (default merge: the robot's own merge state,
#                            /<robot>/skid/map_merge/state; gt: fitted once to the simulator at the start; offsets:
#                            upstream's fixed table)
# SKID_MGG_LINK=relay|ideal|rssi  how graphs travel (default relay: skid_link_relay under SKID_RELAY_LINK_MODE, name
#                            mgg_graph, in link_log.csv; ideal: every graph arrives, upstream's assumption;
#                            rssi: a gate on the level of the direct link at SKID_MGG_LINK_MIN_DBM, default -70)
# SKID_MGG_SEED=run|random|<n>  MGGPlanner's samplers (default run: SKID_GAZEBO_SEED; random: std::random_device)
# SKID_MGG_FILL_START_ONLY=scout|off|<robots, by comma>  (default scout) ground that the LiDAR never saw counts as ground
#                            for a Scout, or a robot named here, only while it drives its first 2 m, afterwards only where its
#                            body has stood; off: round every place the robot has been, all run long
# SKID_MGG_PLANNER_STATUS=on|off  (default off) the bridge hears the control interface's
#                            planning result (mggplanner_status) and asks again after a failed call at once
# SKID_R<n>_PLANNER=tare      baselines M-TARE and MUI-TARE (SKID_BASELINE_TEAM says which), ground robots only (scout,
#                            anymal_c), by the robot's own variable: a TARE planner of the team plans this robot in
#                            GBPlanner 3's place, on the same odometry, terrain maps, navigation, waypoint chain,
#                            scene fence (as TARE's viewpoint boundary) and teammate crop. Not together with mgg or heha
# SKID_TARE_EXTEND_WAYPOINT=auto|true|false  baselines M-TARE and MUI-TARE (default unset = the planner's file,
#                            upstream's files say true): TARE's kExtendWayPoint, the push-out of
#                            its lookahead point to 8 m along the line from the robot, made for a local planner that
#                            takes a waypoint as a direction. auto: false for a robot whose navigation plans TO the
#                            waypoint (SKID_R<n>_NAV=art: a point pushed through a wall is a goal inside a
#                            building), the file for every other robot. true | false: that value for every robot
# SKID_TARE_ENVIRONMENT=campus|forest|garage|indoor|matterport|tunnel  baselines M-TARE and
#                            MUI-TARE: which of upstream's environment files (config/<name>.yaml) the planner reads, as it
#                            is (default unset = the file of the scene's name; in the mine scene, for which upstream has
#                            none, tunnel: the nearest by kind, not the authors' setting for a mine.)
# SKID_TARE_TERRAIN_HEIGHT=true|false  baselines M-TARE and MUI-TARE: TARE's kUseTerrainHeight, whether the viewpoints
#                            follow the height of the ground (default unset = the value of the file that is read; in the
#                            mine scene, when no SKID_TARE_ENVIRONMENT is named, true, where tunnel.yaml says false:
#                            its floor is sloped. false there = upstream's file as it is, the behaviour before)
# SKID_TARE_END=upstream|guard|never  baseline MUI-TARE (its profiles set guard; unset = upstream):
#                            when the planner says its exploration is over. upstream: its
#                            own rule: a cycle with no cell to explore and no selected viewpoint, 5 s after the
#                            start at the earliest, and never taken back (the robot then drives home and stops).
#                            guard: the rule of the same authors' M-TARE: the same two conditions, 300 s after
#                            the start at the earliest, and taken back in a cycle that does not hold them. never:
#                            the flag is never set. One block
#                            in the planner's source (skid_muitare/patches/tare_team.patch). M-TARE has its own
#                            rule: guard and never are refused with it
# SKID_TARE_VIEWPOINT_HEIGHT=auto|config  baselines M-TARE and MUI-TARE (default auto): the
#                            height above the terrain at which the planner places viewpoints. config: the platform's
#                            file (ANYmal: 0.88 m, its LiDAR under CHAMP). auto: for an ANYmal under tbai the height its
#                            LiDAR has there (ANYmal D: config/anymal_d/geometry.yaml; ANYmal C: 1.00 m); other robots
#                            keep their file
# SKID_BASELINE_TEAM=mtare|muitare  (no default, must be given with SKID_R<n>_PLANNER=tare) mtare: the robots with SKID_R<n>_PLANNER=tare, two
#                            at least, are planned by M-TARE (exploration/baselines/skid_mtare: upstream mtare_planner
#                            with its patch), one planner per robot from the start of the run, each solving the team's
#                            routing for itself; no coordinator, no result of the map merge. The planners share the
#                            scene's frame by the poses the robots are spawned at (needs SKID_SCENE_FENCE=on, whose
#                            parameters hold them) and take upstream's files as they are, but for the SKID_TARE_* values above.
#                            muitare: MUI-TARE, re-implemented from the paper (exploration/baselines/skid_muitare; no
#                            code of it is public): the same robots each run TARE from upstream's source with a team
#                            interface and plan alone until their maps are merged; one of them carries the team's
#                            server, which matches their keyframes, registers the overlap with this environment's own
#                            registration, drives a robot along a short overlap (ActiveMerge) and, after the merge, routes
#                            the robots of one sub-map. No start pose is given. Needs SKID_MATCHER=solid (the keyframes
#                            then carry the place descriptor the server matches)
# SKID_BASELINE_TEAM_SERVER=robot<n>  muitare (default: the first robot with SKID_R<n>_PLANNER=tare): the robot that
#                            carries the server
# SKID_BASELINE_TEAM_CELL_BLOCK=on|off  muitare (default on): not in the paper. A cell of
#                            the server's route that a robot's own navigation gives up on (the ART adapter's no-go
#                            disc, SKID_ART_TARE_BLOCK, or its state UNREACHABLE with a goal inside such a disc) is
#                            kept off that robot's routes for the rest of the run; another robot may still be given it
# SKID_BASELINE_TEAM_LINK=relay|ideal  no default, must be given with mtare and muitare: how the planners' messages
#                            travel. relay: through skid_link_relay (mtare: names mtare_exploration_info,
#                            mtare_position; muitare: muitare_state_to_, muitare_plan_to_, muitare_active_to_; needs
#                            SKID_RELAY_LINK_MODE=rssi). ideal: every message arrives (muitare: the scans the server asks
#                            a robot for too)
# SKID_BASELINE_TEAM_RANGE_M=<n>  (default 124) relay: the distance within which a planner takes a teammate it hears to be
#                            in communication (upstream's kTestID), whole metres: the link relay's free-space range, or
#                            the run stops. ideal: 999 is used
# SKID_BASELINE_TEAM_GRID_CENTER=<x>,<y>,<z>  (default 0,0,0) the middle of the planners' cell grid in the shared frame,
#                            one for all robots; the run stops when the grid does not hold the scene fence
# SKID_R<n>_PLANNER=heha      baseline, ground robots only: HEHA (exploration/baselines/skid_heha), one central planner for
#                            the robots with heha (SKID_HEHA_TEAM is derived from them), on the same odometry, navigation
#                            and waypoint chain. Not together with mgg. The scene fence is not given to it (its area is the
#                            box of its parameter file).
# SKID_HEHA_LINK=relay|ideal  the profiles give relay; without a profile it must be given: how the other robots reach the robot the team HEHA runs on.
#                            relay: through skid_link_relay under SKID_RELAY_LINK_MODE (names heha_odom_to_<b>,
#                            heha_scan_to_<b>, heha_wp_to_<b>; bytes in link_log.csv). ideal: every message arrives at
#                            once, HEHA's own assumption (bytes in heha_link_log.csv)
# SKID_HEHA_SERVER=robot<n>   the robot the team HEHA runs on (default: the first HEHA robot)
# SKID_HEHA_FRAMES=merge|gt   the team frame (default merge: the server's map, each robot joins when its own merging node
#                            has aligned it with the server, and explores with a HEHA of its own until then; gt: the
#                            world, each robot's frame fitted once to the simulator at the start)
# SKID_HEHA_LOCAL_PERIOD=10.0|config|<s>, SKID_HEHA_TIMERS=sim|wall, SKID_HEHA_TBAI_SENSOR_HEIGHT=auto|config|<m>,
# SKID_HEHA_CONFIG=<file>     HEHA's own settings (baselines/skid_heha/launch/heha.launch)
# SKID_HEHA_BOX=file|fence     HEHA's box. file (default): the one of config/<scene>.yaml. fence: config/<scene>_fence.yaml,
#                            the ground inside the scene fence (campus only)
# SKID_HEHA_SPEED=env|config  HEHA's speed of a robot (default env: SKID_R<n>_MAX_SPEED where set; config: its file's)
# SKID_RELAY_EXTRA_DIRECTED=<prefix>_to_[,..]  (default empty) further directed names of the link relay; set here for
#                            HEHA's messages with SKID_HEHA_LINK=relay. Like SKID_RELAY_EXTRA_BROADCAST, SKID_MGG_ROBOTS,
#                            SKID_HEHA_TEAM and SKID_HEHA_BEACONS it is derived from the planners; a value from outside
#                            that differs from the derived one stops the run before it starts
# SKID_BASELINE_MASK_TEAMMATES=on|off  a run with a baseline planner: the teammate crop of the environment (SKID_MASK_TEAMMATES)
#                            also without our cooperative stage: every robot sends its pose over the link (coop_self,
#                            every 2 s; teammate_pose_link.py, poses only), and from the merge on the scan that MGGPlanner's
#                            map and the drone's GBPlanner 3 map get has no points on a teammate's body. A HEHA robot keeps
#                            its own mask (SKID_HEHA_MASK_TEAMMATES) and is not cropped twice. (default on with a baseline
#                            planner; off: no crop there; refused without a baseline planner)
# SKID_RELAY_EXTRA_BROADCAST=<name>[,..]  (default empty) further broadcast names of the link relay; set here for a
#                            baseline's team messages (mgg_graph with SKID_MGG_LINK=relay), not meant to be set by hand
# SKID_RSSI_GBPLANNER=true    RSSI guidance inside GBPlanner 3 / CUTE (default false = the planner alone): the RSSI cue
#                            weights the planner's local path choice and its global frontier choice as it weights
#                            TARE's, and the robot holds at the anchor (SKID_ARRIVAL_DBM, SKID_TOUCH_DBM)
# SKID_RSSI_ANCHOR_ESTIMATE=true  the RSSI node also publishes where the anchor is, fitted to the robot's own RSSI samples
#                            (/<robot>/rssi_anchor_estimate); with SKID_RSSI_GBPLANNER the planner steers to it (default false)
# SKID_RSSI_GUIDE_UNTIL_TEAM_JOINED=true  a joined GBPlanner 3 / CUTE robot keeps the anchor cue until the whole team
#                            has joined or its RSSI reaches the hold level (default true; false:
#                            the cue stops at the robot's own join)
# SKID_WHOLE_TEAM_RENDEZVOUS=true  with SKID_RSSI_GBPLANNER and SKID_GB_COOP: after a partial join a robot keeps the anchor
#                            guidance until its own merge holds the whole team (paths toward the anchor stay eligible,
#                            the anchor side is exempt from the coop rules; with no such path it drives to its own anchor
#                            estimate), holds at the hold level until then or SKID_WHOLE_TEAM_MAX_WAIT_S (default 200 s,
#                            derivation in configs/skidpp.env), keeping SKID_WHOLE_TEAM_SPACING_M (default 2.0; 0 = off)
#                            from joined teammates, and never returns by itself (default false)
# SKID_WHOLE_TEAM_WAIT=explore|hold  with SKID_WHOLE_TEAM_RENDEZVOUS=true: how a robot held at the hold level waits,
#                            before or after its join (default explore: nearby trips bounded by a 45 s return on the
#                            known way back, the arrival judge paused; robots not joined to each other stand 25 s, then
#                            move one at a time; 200 s limit also before the join, then normal exploration with comebacks;
#                            hold: it stands still.
#                            Development selector for the before/after comparison: hold goes, or becomes test-only, once
#                            explore has proven out)
# SKID_WAIT_MAP_SNAPSHOTS=true  with SKID_WHOLE_TEAM_WAIT=explore: the planner map of a waiting robot is saved at
#                            wait_start, wait_turn_back and wait_release (<= 12 per robot, <run>/wait_maps; logging only;
#                            default false = none)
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
# SKID_GEOFENCE_CLEAR_START=true  GBPlanner 3 / CUTE with SKID_NAV=art: an edge from the robot's own position may leave a
#                            geofence area (an untraversable area the bridge reported) that its start box already
#                            touches; other edges still respect the area, and it stays (default false;
#                            patches/after_cute/geofence_root_exit.patch)
# SKID_GB_WAY_BACK=all|art    GBPlanner 3 / CUTE ground robots: the way back along the robot's own track when a stall
#                            restart brings no way on (gbplanner_robot_bridge.py, class WayBack) for every ground robot,
#                            also without ART navigation (default all; art: with ART navigation only)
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
#                            platform's files, 0.88 m and 0.43 m measured under CHAMP)
# SKID_INLIER_GROUND=level|measured|ransac|attitude|guarded  the ground plane InLiER encodes against (default level:
#                            ground robots at their configured height, the drone level_scan; measured = the ground
#                            height measured from each robot's own scans, every platform, MEASURED_GROUND_PLAN.md)
# SKID_ANYMAL_NAV_FIX=off|on  ANYmal C with ART (GBPlanner 3 / CUTE bridge and ART adapter): keep the goal until ART
#                            answers or its time is up, stuck only when the robot did not walk forward, keep a turn in
#                            place over a goal change, way back also from a short track and after refused goals, the
#                            turn to the goal ends at dirDiffThre (default off)
# SKID_ART_SLOPE_FIT_RADIUS_M ART, ANYmal: radius (m) of the terrain plane the two limits are judged on (default: the
#                            platform's file; ANYmal C 1.3, the radius that goes with limits of 4 degrees)
# SKID_ART_SLOPE_FIT=all|footprint  ART: how the terrain plane is fitted beside a wall (default all = one plane over all
#                            cells in the radius; footprint = grown from the cells under the robot,
#                            so that wall cells do not tilt a flat floor). The limits and the radius stay
# SKID_R<n>_ART_SLOPE_FIT     the same for robot n only (overrides SKID_ART_SLOPE_FIT)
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
# SKID_ANYMAL_START_LOOK_AROUND=on|off  a walking robot whose LiDAR looks forward only (ANYmal C and D with the Avia): one
#                            turn in place (360 deg) after the controller first releases it, before any planner may move
#                            it; the planners start after it (default off; on = one 360 deg turn
#                            before the planners start). Nothing on a robot whose LiDAR sees all round (Go2)
# SKID_ANYMAL_CONTROLLER=champ|tbai  ANYmal C: locomotion controller (default champ). tbai = model-predictive control
#                            with whole-body control (tbai_ros release_v3.1.0, blind), in an environment of its own
#                            (SKID_TBAI_ENV, default /opt/tbai; scripts/setup/setup_tbai.sh with SKID_TBAI_ENV set). It reads the
#                            simulator's base state. One ANYmal per run. The roll slow-down
#                            (SKID_ANYMAL_TILT_SLOW_DEG) is then off by default, and ART's slope limits default
#                            to this controller's: 10 deg across, 12 deg along, plane radius 0.75 m
#                            (SKID_ART_SLOPE_*; reasons in launch/include/robot.launch)
# SKID_ASSETS_DIR=<folder>   (default /opt/skid_assets) the files that are not in this repository: gazebo_maps/ (mine),
#                            anymal_d/. scripts/setup/fetch_assets.sh fills it; docs/GUIDE_run_all.md
# SKID_R<n>_ROBOT=anymal_c|anymal_d|auto  which ANYmal a robot of platform anymal_c is (default anymal_c). anymal_d: ANYmal D
#                            with tbai_bob's learned blind policy (needs SKID_ANYMAL_CONTROLLER=tbai). Model, policy and
#                            its node are not part of this repository: SKID_ANYMAL_D_ENV (default <SKID_ASSETS_DIR>/anymal_d) names
#                            their folder (scripts/setup/fetch_assets.sh). auto: anymal_d; the run stops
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
#                            straight below, also a roof; docs in ros1/aerial/skid_aerial_navigation/README.md)
# SKID_AERIAL_BELOW_BAND_CLIMB=on|off  drone flight backend: a goal refused because the body rests below the height
#                            band (body volume observed free, ground measured, 0 < min_agl - AGL <=
#                            SKID_AERIAL_BELOW_BAND_MAX_DEFICIT) starts a checked vertical climb to
#                            ground + min_agl + 0.25 m, at most once per 3 s (default off = as before: every start
#                            refused for as long as the body stays there). With SKID_DRONE_NEARBY_GROUND=on the climb is asked
#                            for by time instead, whatever this switch says
# SKID_AERIAL_BELOW_BAND_MAX_DEFICIT=<m>  the longest such climb (default empty = 0.6 m; with SKID_DRONE_NEARBY_GROUND=on the
#                            larger of 0.6 m and SKID_DRONE_MIN_AGL - 0.25 m). A value given here holds in both cases
# SKID_AERIAL_ESCAPE_BY_TIME=on|off  (default off; needs SKID_AERIAL_RIM_ESCAPE=on) the drone's way out of a blocked hover is
# SKID_AERIAL_INFLIGHT_HEIGHT=on|off  drone flight backend: a flown trajectory is also rechecked against the height
#                            band at each scan (default off = as before: observed swept-body occupancy only); a
#                            flight stopped by it is followed by the same below-band climb for 10 s. With
#                            SKID_DRONE_NEARBY_GROUND=on it always is, and the climb is asked for by time
# SKID_RSSI_RELEASE_FIX=on|off  GBPlanner 3 / CUTE with SKID_WHOLE_TEAM_RENDEZVOUS: at the whole-team release the
#                            planner drops the RSSI anchor estimate and cue, and the bridge restarts it if its path was
#                            forced by the RSSI stage (default off = as before: the estimate held 30 s, the forced path
#                            flown to its end; patches/after_cute/rssi_release.patch)
# SKID_COOP_IDLE_GAP=on|off  (default off) idle rounds (SKID_COOP_IDLE_ROUND) also keep SKID_COOP_AUCTION_MIN_GAP_S.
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
# SKID_DRONE_FLIGHT=hop|continuous  how such a drone flies the planner's path (default continuous). hop: goals 3 m
#                            apart, each flown rest to rest (0.3 m/s on average at most). continuous: the straight
#                            stretches of the path, cruising at the backend's speed limit, the next stretch taken
#                            in flight. The drone on TARE: SKID_TARE_AERIAL_FOLLOW
# SKID_DRONE_LOCAL_TIMING=on|off  (default off = as before) continuous flight: where a route bends sharply only the pieces
#                            around the bend are given more time, not the whole flight; the shorter of the two that the
#                            checks allow is flown
#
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
HERE=$ROOT/scripts/run/scene_runs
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
unset SIMULATOR_SCENE   # only envs/hercules/ros1/settings.sh names one (the baselines' part below)
# >>> scene environment: from here to the closing marker, what a run means in the environment (defaults,
# switches that set other switches, checks of values, the scene profile). No ROS command is in it and its files
# are named relative to ROOT (exploration/, the working directory): envs/hercules/ros1/settings.sh runs these
# lines as they are.
# SKID_CONFIG=<name>: the settings of configs/<name>.env (or a path to such a file; NAME=VALUE lines).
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
# >>> removed names (test: scripts/test/test_run_scene_removed_names.sh runs this block alone)
# Holistic Fusion was removed. The backend value is refused; a SKID_HF_* variable left in an old
# environment (also from SKID_CONFIG or the image) is named and has no effect.
for k in SKID_LIO_BACKEND SKID_R{1..9}_LIO_BACKEND; do
  [ "${!k:-}" != fastlio_hf ] || { echo "$k=fastlio_hf: removed (Holistic Fusion); use fastlio." >&2; exit 2; }
done
for k in $(compgen -v SKID_HF_); do
  echo "WARNING: $k is set but was removed (Holistic Fusion); it has no effect. Unset it." >&2
done
# The planner's initial-meeting code was removed (patches/after_cute/coop_cbba_gate.patch): on is refused.
[ "${SKID_INITIAL_MEETING:-off}" != on ] ||
  { echo "SKID_INITIAL_MEETING=on: removed (planner initial meeting); leave it unset or off." >&2; exit 2; }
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
    # engcang/gazebo_maps at commit 6ecf68c, unpacked (envs/gazebo/ros1/docs/mine.md)
    maps=${SKIDPP_GAZEBO_MAPS:-${SKID_ASSETS_DIR:-/opt/skid_assets}/gazebo_maps}
    for f in large_mine_abandoned/lc_mine/untitled2.dae large_mine_abandoned/smaze_wall/model.config common_models/grass_plane/model.config; do
      [ -s "$maps/$f" ] || { echo "mine: missing $maps/$f. Get it with: bash exploration/scripts/setup/fetch_assets.sh mine (into SKID_ASSETS_DIR; docs/GUIDE_run_all.md)." >&2; exit 2; }
    done
    export GAZEBO_MODEL_PATH="$maps/large_mine_abandoned:$maps/common_models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
    SCENE_LAUNCH=(skidpp_gazebo mine_three.launch)
    ;;
  *)
    SCENE_LAUNCH=(skidpp_gazebo "${SKID_SCENE}_three.launch")
    MESH=$(python3 -c "import sys; print({'campus':'campus/meshes/campus.dae','tunnel':'tunnel/meshes/tunnel.dae','indoor':'indoor/meshes/indoor.dae'}.get(sys.argv[1],''))" "$SKID_SCENE")
    if [ -z "$MESH" ] || [ ! -s "thirdparty/aede/src/vehicle_simulator/mesh/$MESH" ]; then
      echo "AEDE mesh for '$SKID_SCENE' not found (thirdparty/aede/src/vehicle_simulator/mesh/$MESH). Run exploration/scripts/setup/setup_workspace.sh." >&2; exit 2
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
# >>> scene fence (test: scripts/test/test_run_scene_fence.sh runs this block alone)
case "${SKID_SCENE_FENCE:=off}" in
  off) export SKID_SCENE_FENCE ;;
  on)
    [ "${SKID_SCENE:-campus}" = campus ] || { echo 'SKID_SCENE_FENCE=on: only the campus scene has a fence polygon (envs/gazebo/ros1/config/scene_fence.yaml).' >&2; exit 2; }
    # robots 1-3; a further robot of the fleet is read later, and load_scene_profile.py takes only GBPlanner 3 / CUTE for it
    for n in 1 2 3; do
      [ "$n" -le "${SKID_ROBOT_COUNT:-3}" ] || continue
      v=SKID_R${n}_PLANNER; v=${!v:-${SKID_PLANNER:-tare}}
      # heha: the fence is not given to HEHA (it has no such input; its area is the box of its parameter file)
      # tare: only the baseline, named by the robot's own variable (it takes the polygon as its viewpoint boundary)
      w=SKID_R${n}_PLANNER; [ "${!w:-}" != tare ] || v=tare-baseline
      case "$v" in gbplanner|cute|mgg|heha|tare-baseline) ;; *) echo "SKID_SCENE_FENCE=on: robot$n plans with '$v'; the fence is given to GBPlanner 3 / CUTE and the baselines MGGPlanner and TARE only, and a robot of the baseline HEHA runs beside it without one (SKID_PLANNER / SKID_R${n}_PLANNER)." >&2; exit 2 ;; esac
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
# >>> baseline planners (exploration/baselines/). Nothing is exported unless a robot's planner is a baseline.
# SKID_MGG_ROBOTS, SKID_HEHA_TEAM, SKID_HEHA_BEACONS and SKID_RELAY_EXTRA_* are derived here from the planners and
# never taken from outside: the launch files look at these names alone, so a value left in the shell by an earlier
# run would start baseline nodes or relay routes in a run of our own method. A value from outside that is not what
# the planners give is refused (without a baseline robot: any value).
given_mgg=${SKID_MGG_ROBOTS:-}; given_team=${SKID_HEHA_TEAM:-}; given_beacons=${SKID_HEHA_BEACONS:-}
given_broadcast=${SKID_RELAY_EXTRA_BROADCAST:-}; given_directed=${SKID_RELAY_EXTRA_DIRECTED:-}
given_team_robots=${SKID_BASELINE_TEAM_ROBOTS:-}
unset SKID_MGG_ROBOTS SKID_HEHA_TEAM SKID_HEHA_BEACONS SKID_RELAY_EXTRA_BROADCAST SKID_RELAY_EXTRA_DIRECTED SKID_BASELINE_TEAM_ROBOTS
mgg_robots=; heha_team=; heha_others=; tare_robots=
# The scene whose files a baseline gets, and whether the ground robots have a fence node. SIMULATOR_SCENE, a shell variable of
# envs/hercules/ros1/settings.sh, names the HERCULES map there: SKID_SCENE is the campus these settings start from, and the fence
# is the drone's alone. SKID_SCENE_FENCE_ROBOTS (derived, only there) tells the baselines' launch files which robot has a fence node.
bl_scene=${SIMULATOR_SCENE:-${SKID_SCENE:-campus}}; bl_fence=$SKID_SCENE_FENCE; given_fence_robots=${SKID_SCENE_FENCE_ROBOTS:-}; unset SKID_SCENE_FENCE_ROBOTS
if [ -n "${SIMULATOR_SCENE:-}" ]; then bl_fence=off; export SKID_SCENE_FENCE_ROBOTS=robot3; fi
for n in 1 2 3 4; do
  [ "$n" -le "${SKID_ROBOT_COUNT:-3}" ] || continue
  v=SKID_R${n}_PLANNER; v=${!v:-${SKID_PLANNER:-tare}}
  [ "$v" != mgg ] || mgg_robots=${mgg_robots:+$mgg_robots,}robot$n
  if [ "$v" = heha ]; then heha_team=${heha_team:+$heha_team,}robot$n; else heha_others=${heha_others:+$heha_others,}robot$n; fi
  # the baseline TARE only by the robot's own variable: an unset planner also reads "tare" (a drone named so is
  # refused with the profile, load_scene_profile.py)
  v=SKID_R${n}_PLANNER
  [ "${!v:-}" != tare ] || tare_robots=${tare_robots:+$tare_robots,}robot$n
done
if [ -n "$tare_robots" ] && [ -n "$mgg_robots$heha_team" ]; then echo 'One baseline per run: SKID_R<n>_PLANNER has tare together with mgg or heha.' >&2; exit 2; fi
if [ -n "$tare_robots" ]; then
  # as for the other baselines: no cooperative stage and no RSSI guidance of ours, the fleet mode
  if [ "${SKID_GB_COOP:-off}" != off ] || [ "${SKID_RSSI_GBPLANNER:-false}" != false ] || [ "${SKID_INDEPENDENT_RSSI:-false}" != false ]; then
    echo 'A baseline planner (SKID_R<n>_PLANNER=tare) runs without our cooperative stage and RSSI guidance, in the fleet mode: set SKID_GB_COOP=off, SKID_RSSI_GBPLANNER=false and SKID_INDEPENDENT_RSSI=false.' >&2; exit 2
  fi
  # no cooperative stage of ours, and no other way before the merge, on top of a comparison method
  if [ "${SKID_MTARE_COOPERATIVE:-false}" != false ] || [ "${SKID_MTARE_PREPARE:-false}" != false ] || [ "${SKID_TEAM_PLANNER:-mtare}" != mtare ] || [ "${SKID_ACTIVE_MERGE:-off}" != off ]; then
    echo 'SKID_R<n>_PLANNER=tare (M-TARE, MUI-TARE): SKID_MTARE_COOPERATIVE, SKID_MTARE_PREPARE, SKID_TEAM_PLANNER and SKID_ACTIVE_MERGE are not connected to it in this stack (baselines/skid_tare/README.md).' >&2; exit 2
  fi
  case "$bl_scene" in campus|indoor|tunnel|mine|hercules_town|hercules_city) ;; *)
    echo "SKID_R<n>_PLANNER=tare: TARE has no environment file for the scene '$bl_scene' (campus, indoor, tunnel; mine: tunnel; town and city: campus)." >&2; exit 2 ;; esac
  # the environment file of upstream's planner (its config/<name>.yaml, as it is): the scene's name where upstream has a file of
  # that name. It has none for a mine and for the HERCULES town and city: tunnel and campus are read, the nearest by kind, our choice and
  # not the authors' setting.
  case "${SKID_TARE_ENVIRONMENT:-}" in
    '') case "$bl_scene" in mine) export SKID_TARE_ENVIRONMENT=tunnel; : "${SKID_TARE_TERRAIN_HEIGHT:=true}" ;; hercules_*) export SKID_TARE_ENVIRONMENT=campus ;; esac ;;
    campus|forest|garage|indoor|matterport|tunnel)
      export SKID_TARE_ENVIRONMENT ;;
    *) echo "SKID_TARE_ENVIRONMENT must be a file of upstream's config: campus, forest, garage, indoor, matterport or tunnel (unset = the scene's name; mine: tunnel; town and city: campus)." >&2; exit 2 ;;
  esac
  case "${SKID_TARE_VIEWPOINT_HEIGHT:=auto}" in auto|config) export SKID_TARE_VIEWPOINT_HEIGHT ;; *) echo 'SKID_TARE_VIEWPOINT_HEIGHT must be auto or config.' >&2; exit 2 ;; esac
  case "${SKID_TARE_TERRAIN_HEIGHT:-}" in '') ;; true|false) export SKID_TARE_TERRAIN_HEIGHT ;; *) echo "SKID_TARE_TERRAIN_HEIGHT must be true or false (unset = the planner's file; mine: true)." >&2; exit 2 ;; esac
  case "${SKID_TARE_EXTEND_WAYPOINT:-}" in '') ;; auto|true|false) export SKID_TARE_EXTEND_WAYPOINT ;; *) echo "SKID_TARE_EXTEND_WAYPOINT must be auto, true or false (unset = the planner's file)." >&2; exit 2 ;; esac
  case "${SKID_TARE_END:-}" in '') ;; upstream|guard|never) export SKID_TARE_END ;; *) echo "SKID_TARE_END must be upstream, guard or never (unset = upstream)." >&2; exit 2 ;; esac
  case "${SKID_BASELINE_TEAM:=off}" in
    off) echo 'SKID_R<n>_PLANNER=tare needs SKID_BASELINE_TEAM=mtare or muitare: TARE runs as the planner of these two teams only.' >&2; exit 2 ;;
    mtare)
      [ "$tare_robots" != "${tare_robots%,*}" ] || { echo 'SKID_BASELINE_TEAM=mtare: M-TARE plans a team, two robots with SKID_R<n>_PLANNER=tare at least.' >&2; exit 2; }
      case "${SKID_BASELINE_TEAM_LINK:-}" in relay|ideal) ;; *) echo 'SKID_BASELINE_TEAM=mtare: SKID_BASELINE_TEAM_LINK must be given, relay (through the link relay) or ideal (every message arrives).' >&2; exit 2 ;; esac
      if [ "$SKID_BASELINE_TEAM_LINK" = relay ] && [ "${SKID_RELAY_LINK_MODE:-ideal}" != rssi ]; then
        echo 'SKID_BASELINE_TEAM_LINK=relay needs a link relay that cuts by RSSI (SKID_RELAY_LINK_MODE=rssi); with every message delivered use SKID_BASELINE_TEAM_LINK=ideal.' >&2; exit 2
      fi
      case "${SKID_TARE_END:-}" in guard|never) echo "SKID_BASELINE_TEAM=mtare: M-TARE ends by its own rule (not before 300 s, taken back), SKID_TARE_END=$SKID_TARE_END does not reach it: unset it." >&2; exit 2 ;; esac
      [ "${SKID_ART_TARE_RESET:-off}" = off ] || { echo 'SKID_BASELINE_TEAM=mtare: SKID_ART_TARE_RESET=on uses TARE'"'"'s reset input, upstream M-TARE has none: set it off.' >&2; exit 2; }
      if [ "$bl_fence" != on ]; then   # no fence: no viewpoint boundary (as upstream in its indoor and tunnel), the frame from the start poses
        case "$bl_scene" in
          indoor|tunnel|mine|hercules_town|hercules_city) ;;
          *) echo 'SKID_BASELINE_TEAM=mtare without SKID_SCENE_FENCE=on runs in the indoor, tunnel, mine, town and city scenes only (the extent of their place: baselines/skid_mtare/config/places.yaml). The campus scene has a fence, which gives the planners their frame and boundary: set SKID_SCENE_FENCE=on.' >&2; exit 2 ;;
        esac
        for mtare_robot in ${tare_robots//,/ }; do
          for mtare_pose in X Y YAW; do
            mtare_name="SKID_R${mtare_robot#robot}_$mtare_pose"
            [[ "${!mtare_name:-}" =~ ^-?[0-9]+(\.[0-9]+)?$ ]] || { echo "SKID_BASELINE_TEAM=mtare without a scene fence: $mtare_name must be given, a number (the planners share a frame by the robots' start poses; the scene's profile sets them)." >&2; exit 2; }
          done
        done
        unset mtare_robot mtare_pose mtare_name
      fi
      [[ "${SKID_BASELINE_TEAM_RANGE_M:=124}" =~ ^[1-9][0-9]{0,2}$ ]] || { echo 'SKID_BASELINE_TEAM_RANGE_M must be a whole number of metres, 1 to 999.' >&2; exit 2; }
      [[ "${SKID_BASELINE_TEAM_GRID_CENTER:=0,0,0}" =~ ^(-?[0-9]+(\.[0-9]+)?,){2}-?[0-9]+(\.[0-9]+)?$ ]] || { echo 'SKID_BASELINE_TEAM_GRID_CENTER must be <x>,<y>,<z> in metres.' >&2; exit 2; }
      export SKID_BASELINE_TEAM SKID_BASELINE_TEAM_LINK SKID_BASELINE_TEAM_RANGE_M SKID_BASELINE_TEAM_GRID_CENTER SKID_BASELINE_TEAM_ROBOTS=$tare_robots
      [ "$SKID_BASELINE_TEAM_LINK" != relay ] || SKID_RELAY_EXTRA_BROADCAST=mtare_exploration_info,mtare_position ;;
    muitare)
      [ "$tare_robots" != "${tare_robots%,*}" ] || { echo 'SKID_BASELINE_TEAM=muitare: MUI-TARE plans a team, two robots with SKID_R<n>_PLANNER=tare at least.' >&2; exit 2; }
      case "${SKID_BASELINE_TEAM_LINK:-}" in relay|ideal) ;; *) echo 'SKID_BASELINE_TEAM=muitare: SKID_BASELINE_TEAM_LINK must be given, relay (through the link relay) or ideal (every message arrives).' >&2; exit 2 ;; esac
      if [ "$SKID_BASELINE_TEAM_LINK" = relay ] && [ "${SKID_RELAY_LINK_MODE:-ideal}" != rssi ]; then
        echo 'SKID_BASELINE_TEAM_LINK=relay needs a link relay that cuts by RSSI (SKID_RELAY_LINK_MODE=rssi); with every message delivered use SKID_BASELINE_TEAM_LINK=ideal.' >&2; exit 2
      fi
      [ "${SKID_ART_TARE_RESET:-off}" = off ] || { echo 'SKID_BASELINE_TEAM=muitare: SKID_ART_TARE_RESET=on is not part of the upstream pair: set it off.' >&2; exit 2; }
      [ "${SKID_MATCHER:-inlier}" = solid ] || { echo 'SKID_BASELINE_TEAM=muitare needs SKID_MATCHER=solid: its server matches the place descriptors (R-SOLiD) the keyframes carry then, and registers with the program that matcher brings.' >&2; exit 2; }
      : "${SKID_BASELINE_TEAM_SERVER:=${tare_robots%%,*}}"
      case ",$tare_robots," in *",$SKID_BASELINE_TEAM_SERVER,"*) ;; *) echo "SKID_BASELINE_TEAM_SERVER must be one of the team's robots ($tare_robots)." >&2; exit 2 ;; esac
      case "${SKID_BASELINE_TEAM_CELL_BLOCK:=on}" in on|off) ;; *) echo 'SKID_BASELINE_TEAM_CELL_BLOCK must be on or off.' >&2; exit 2 ;; esac
      export SKID_BASELINE_TEAM SKID_BASELINE_TEAM_LINK SKID_BASELINE_TEAM_SERVER SKID_BASELINE_TEAM_ROBOTS=$tare_robots SKID_BASELINE_TEAM_CELL_BLOCK
      [ "$SKID_BASELINE_TEAM_LINK" != relay ] || SKID_RELAY_EXTRA_DIRECTED=muitare_state_to_,muitare_plan_to_,muitare_active_to_ ;;
    *) echo 'SKID_BASELINE_TEAM must be mtare or muitare.' >&2; exit 2 ;;
  esac
elif [ "${SKID_BASELINE_TEAM:-off}" != off ]; then
  echo 'SKID_BASELINE_TEAM is for a run whose robots plan with the baseline TARE (SKID_R<n>_PLANNER=tare): unset it.' >&2; exit 2
fi
if [ -n "$mgg_robots" ] && [ -n "$heha_team" ]; then echo 'One baseline per run: SKID_R<n>_PLANNER has both mgg and heha.' >&2; exit 2; fi
if [ -n "$mgg_robots" ]; then
  export SKID_MGG_ROBOTS=$mgg_robots
  case "${SKID_MGG_FRAMES:=merge}" in merge|gt|offsets) export SKID_MGG_FRAMES ;; *) echo 'SKID_MGG_FRAMES must be merge, gt or offsets.' >&2; exit 2 ;; esac
  case "${SKID_MGG_LINK:=relay}" in relay|ideal|rssi) export SKID_MGG_LINK ;; *) echo 'SKID_MGG_LINK must be relay, ideal or rssi.' >&2; exit 2 ;; esac
  case "${SKID_MGG_SEED:=run}" in run|random) export SKID_MGG_SEED ;; *) [[ "$SKID_MGG_SEED" =~ ^[0-9]{1,9}$ ]] && export SKID_MGG_SEED || { echo 'SKID_MGG_SEED must be run, random or a non-negative integer.' >&2; exit 2; } ;; esac
  case "${SKID_MGG_PLANNER_STATUS:=off}" in on|off) export SKID_MGG_PLANNER_STATUS ;; *) echo 'SKID_MGG_PLANNER_STATUS must be on or off.' >&2; exit 2 ;; esac
  export SKID_MGG_LINK_MIN_DBM=${SKID_MGG_LINK_MIN_DBM:--70.0}
  export SKID_MGG_FILL_START_ONLY=${SKID_MGG_FILL_START_ONLY:-scout}
  case "$SKID_MGG_FILL_START_ONLY" in scout|off) ;; *)
    for r in ${SKID_MGG_FILL_START_ONLY//,/ } "${SKID_MGG_FILL_START_ONLY//[a-z0-9,]/}"; do [ -n "$r" ] || continue
      case ",$mgg_robots," in *",$r,"*) ;; *) echo "SKID_MGG_FILL_START_ONLY must be scout, off or robots that MGG plans ($mgg_robots), by comma: '$SKID_MGG_FILL_START_ONLY'." >&2; exit 2 ;; esac
    done ;;
  esac
  if [ "$SKID_MGG_LINK" = relay ]; then
    SKID_RELAY_EXTRA_BROADCAST=mgg_graph
  fi
  # Our cooperative stage (coop_node: auction, regions) and RSSI guidance (the cues our planners take, SKID_RSSI_GBPLANNER)
  # are not part of a baseline: a baseline robot would take part in the auction without following it. The run stays in
  # the fleet mode (SKID_INDEPENDENT_RSSI=false): the merging nodes run, and rssi_gradient_exploration, one per robot,
  # only forwards the planner's waypoint (it guides nothing there, and refuses to start in the independent mode).
  if [ "${SKID_GB_COOP:-off}" != off ] || [ "${SKID_RSSI_GBPLANNER:-false}" != false ] || [ "${SKID_INDEPENDENT_RSSI:-false}" != false ]; then
    echo 'A baseline planner (SKID_R<n>_PLANNER=mgg) runs without our cooperative stage and RSSI guidance, in the fleet mode: set SKID_GB_COOP=off, SKID_RSSI_GBPLANNER=false and SKID_INDEPENDENT_RSSI=false.' >&2; exit 2
  fi
  if [ "$SKID_MGG_FRAMES" = merge ] && [ "${SKID_MERGE_SERVER:-commerge}" != skid ]; then
    echo 'SKID_MGG_FRAMES=merge reads the robot'"'"'s own merge state: SKID_MERGE_SERVER must be skid.' >&2; exit 2
  fi
fi
if [ -n "$heha_team" ]; then
  export SKID_HEHA_TEAM=$heha_team
  case "${SKID_HEHA_BOX:=file}" in
    file) heha_file=$bl_scene ;;
    fence) heha_file=${bl_scene}_fence
      [ -z "${SKID_HEHA_CONFIG:-}" ] || { echo 'SKID_HEHA_BOX=fence and SKID_HEHA_CONFIG both name a parameter file: set one.' >&2; exit 2; }
      [ -f "${ROOT:-.}/baselines/skid_heha/config/$heha_file.yaml" ] || { echo "SKID_HEHA_BOX=fence: no box of the fenced ground for the scene '$bl_scene'." >&2; exit 2; } ;;
    *) echo 'SKID_HEHA_BOX must be file or fence.' >&2; exit 2 ;;
  esac
  export SKID_HEHA_BOX
  [ -n "${SKID_HEHA_CONFIG:-}" ] || [ -f "${ROOT:-.}/baselines/skid_heha/config/$heha_file.yaml" ] || {
    echo "SKID_R<n>_PLANNER=heha: no HEHA parameter file for the scene '$bl_scene' (baselines/skid_heha/config; SKID_HEHA_CONFIG names another)." >&2; exit 2; }
  case "${SKID_HEHA_LINK:-}" in relay|ideal) export SKID_HEHA_LINK ;; *) echo 'SKID_R<n>_PLANNER=heha: SKID_HEHA_LINK must be given, relay (through the link relay) or ideal (every message arrives, HEHA'"'"'s own assumption).' >&2; exit 2 ;; esac
  case "${SKID_HEHA_FRAMES:=merge}" in merge|gt) export SKID_HEHA_FRAMES ;; *) echo 'SKID_HEHA_FRAMES must be merge or gt.' >&2; exit 2 ;; esac
  heha_yaws=()
  [ "$SKID_HEHA_FRAMES" = gt ] || for r in ${heha_team//,/ }; do k=SKID_R${r#robot}_YAW; heha_yaws+=("${!k:-0}"); done
  python3 "${ROOT:-.}/baselines/skid_heha/scripts/heha_instance.py" --check \
    "${SKID_HEHA_CONFIG:-${ROOT:-.}/baselines/skid_heha/config/$heha_file.yaml}" "${heha_yaws[@]}" || exit 2
  : "${SKID_HEHA_SERVER:=${heha_team%%,*}}"
  case ",$heha_team," in *,"$SKID_HEHA_SERVER",*) export SKID_HEHA_SERVER ;; *) echo "SKID_HEHA_SERVER=$SKID_HEHA_SERVER is not a HEHA robot ($heha_team)." >&2; exit 2 ;; esac
  # Our rendezvous before the merge with HEHA after it is not connected.
  [ "${SKID_HEHA_PREMERGE:-heha}" = heha ] || { echo 'SKID_HEHA_PREMERGE=rssi is not connected in this stack (baselines/skid_heha/README.md).' >&2; exit 2; }
  case "${SKID_HEHA_LOCAL_PERIOD:=10.0}" in config) ;; *) [[ "$SKID_HEHA_LOCAL_PERIOD" =~ ^[0-9]*\.?[0-9]+$ ]] || { echo 'SKID_HEHA_LOCAL_PERIOD must be config or a number of seconds.' >&2; exit 2; } ;; esac
  case "${SKID_HEHA_TIMERS:=sim}" in sim|wall) ;; *) echo 'SKID_HEHA_TIMERS must be sim or wall.' >&2; exit 2 ;; esac
  case "${SKID_HEHA_TBAI_SENSOR_HEIGHT:=auto}" in auto|config) ;; *) [[ "$SKID_HEHA_TBAI_SENSOR_HEIGHT" =~ ^[0-9]*\.?[0-9]+$ ]] || { echo 'SKID_HEHA_TBAI_SENSOR_HEIGHT must be auto, config or a number of metres.' >&2; exit 2; } ;; esac
  case "${SKID_HEHA_SPEED:=env}" in env|config) ;; *) echo 'SKID_HEHA_SPEED must be env or config.' >&2; exit 2 ;; esac
  export SKID_HEHA_LOCAL_PERIOD SKID_HEHA_TIMERS SKID_HEHA_TBAI_SENSOR_HEIGHT SKID_HEHA_SPEED
  if [ "$SKID_HEHA_LINK" = relay ]; then
    SKID_RELAY_EXTRA_DIRECTED=heha_odom_to_,heha_scan_to_,heha_wp_to_
    # With the teammate mask on, a robot HEHA does not plan sends its pose to the HEHA robots over the link (a beacon).
    [ "${SKID_HEHA_MASK_TEAMMATES:-on}" != on ] || [ -z "$heha_others" ] || export SKID_HEHA_BEACONS=$heha_others
  fi
  if [ "${SKID_GB_COOP:-off}" != off ] || [ "${SKID_RSSI_GBPLANNER:-false}" != false ] || [ "${SKID_INDEPENDENT_RSSI:-false}" != false ]; then
    echo 'A baseline planner (SKID_R<n>_PLANNER=heha) runs without our cooperative stage and RSSI guidance, in the fleet mode: set SKID_GB_COOP=off, SKID_RSSI_GBPLANNER=false and SKID_INDEPENDENT_RSSI=false.' >&2; exit 2
  fi
  if [ "$SKID_HEHA_FRAMES" = merge ] && [ "${SKID_MERGE_SERVER:-commerge}" != skid ]; then
    echo 'SKID_HEHA_FRAMES=merge reads the robot'"'"'s own merge state: SKID_MERGE_SERVER must be skid.' >&2; exit 2
  fi
fi
# The environment's teammate crop in a baseline run (see the list at the top). Exported with a baseline planner only.
if [ -n "$mgg_robots$heha_team$tare_robots" ]; then
  case "${SKID_BASELINE_MASK_TEAMMATES:=on}" in on|off) export SKID_BASELINE_MASK_TEAMMATES ;; *) echo 'SKID_BASELINE_MASK_TEAMMATES must be on or off.' >&2; exit 2 ;; esac
elif [ -n "${SKID_BASELINE_MASK_TEAMMATES:-}" ]; then
  echo 'SKID_BASELINE_MASK_TEAMMATES is for a run with a baseline planner (SKID_R<n>_PLANNER=mgg|heha|tare); our own planners crop with SKID_MASK_TEAMMATES: unset it.' >&2; exit 2
fi
[ -z "${SKID_RELAY_EXTRA_BROADCAST:-}" ] || export SKID_RELAY_EXTRA_BROADCAST
[ -z "${SKID_RELAY_EXTRA_DIRECTED:-}" ] || export SKID_RELAY_EXTRA_DIRECTED
for kv in "SKID_SCENE_FENCE_ROBOTS=$given_fence_robots" "SKID_MGG_ROBOTS=$given_mgg" "SKID_HEHA_TEAM=$given_team" "SKID_HEHA_BEACONS=$given_beacons" \
    "SKID_RELAY_EXTRA_BROADCAST=$given_broadcast" "SKID_RELAY_EXTRA_DIRECTED=$given_directed" \
    "SKID_BASELINE_TEAM_ROBOTS=$given_team_robots"; do
  k=${kv%%=*}; g=${kv#*=}
  [ -z "$g" ] || [ "$g" = "${!k:-}" ] || {
    echo "$k=$g is set in the environment, but it is derived from the planners (SKID_R<n>_PLANNER) and would be '${!k:-}' here: unset it (left over from an earlier run?)." >&2; exit 2; }
done
# <<< baseline planners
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
# >>> first auction (test: scripts/test/test_run_scene_first_auction.sh runs this block alone)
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
# >>> gt-oracle refusal (test: scripts/test/test_run_scene_gt_refusal.sh runs this block alone)
# Nothing in SKiD-SLAM++ reads the oracle switches: skid_robot.launch always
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
PROFILE_EXPORTS=$(python3 ros1/skid_exploration/scripts/load_scene_profile.py "$SKID_SCENE") || exit 2
eval "$PROFILE_EXPORTS"
# robots with settings: the fleet's; robots 1-3 also in a reduced independent roster
n_robots=${SKID_ROBOT_COUNT:-3}; [ "$n_robots" -ge 3 ] || n_robots=3
[ -z "$SKID_SOLO" ] || [ "${SKID_SOLO#robot}" -le "$n_robots" ] || {
  echo "SKID_SOLO=$SKID_SOLO: the fleet ${SKID_FLEET:-} has $n_robots robots." >&2; exit 2; }
# >>> odometry backend check (scripts/test/test_run_scene_bievr_backend.sh runs this block alone)
# Odometry backend of each robot (SKID_LIO_BACKEND, per robot SKID_R<n>_LIO_BACKEND; load_scene_profile.py checked
# the values). Resolved here and exported per robot; the backend each launched robot needs must be installed.
lio_ws=${SKID_WS:-/skidpp_ws}
for i in $(seq 1 "${n_robots:-3}"); do
  k=SKID_R${i}_LIO_BACKEND; b=${!k:-${SKID_LIO_BACKEND:-gt}}; pk=SKID_R${i}_PLATFORM
  # a robot whose platform is not set (this block alone, scripts/test/test_run_scene_bievr_backend.sh): robot2 is the ANYmal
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
        echo "$k=$b: no FAST-LIO build ($lio_ws/devel/lib/fast_lio/fastlio_mapping); setup_workspace.sh step 1b, then catkin build fast_lio." >&2; exit 2; }
      [ -f ros1/skid_exploration/config/lio/fastlio_$sensor.yaml ] || {
        echo "$k=$b: no FAST-LIO config for the $sensor LiDAR (skid_exploration/config/lio/fastlio_$sensor.yaml)." >&2; exit 2; } ;;
    bievr)
      bnode=$lio_ws/devel/lib/bievr_lio_ros1/process_topics
      [ -x "$bnode" ] || {
        echo "$k=bievr: no BIEVR-LIO node ($bnode). The package bievr_lio_ros1 is skipped in a build without the BIEVR-LIO prefix; optional: scripts/setup/setup_bievr_lio.sh, then catkin build bievr_lio_ros1 (ros1/bievr_lio_ros1/README.md)." >&2; exit 2; }
      # only the prefix's library: ROS libraries resolve through the environment roslaunch gets later
      ! ldd "$bnode" 2>&1 | grep -q 'libbievr_lio.*not found' || {
        echo "$k=bievr: libbievr_lio.so of process_topics is not found (the prefix it was built against, BIEVR_LIO_ROOT, is not in this container)." >&2; exit 2; }
      bcfg=${SKID_BIEVR_SENSOR_CONFIG:-ros1/bievr_lio_ros1/config/bievr_$sensor.yaml}
      [ -f "$bcfg" ] || {
        echo "$k=bievr: no BIEVR-LIO sensor config for the $sensor LiDAR ($bcfg; SKID_BIEVR_SENSOR_CONFIG names another file)." >&2; exit 2; }
      bpar=${SKID_BIEVR_PARAMS:-ros1/bievr_lio_ros1/config/params.yaml}
      [ -f "$bpar" ] || { echo "$k=bievr: no BIEVR-LIO parameter file at SKID_BIEVR_PARAMS=$bpar." >&2; exit 2; }
      case "$bcfg$bpar" in *[[:space:]]*) echo "$k=bievr: SKID_BIEVR_SENSOR_CONFIG / SKID_BIEVR_PARAMS must not contain white space." >&2; exit 2 ;; esac ;;
    kissicp)
      [ -d "${SKID_KISS_PYTHONPATH:-/skidpp_ws/pydeps}/kiss_icp" ] || {
        echo "$k=kissicp: kiss-icp is not installed in ${SKID_KISS_PYTHONPATH:-/skidpp_ws/pydeps} (setup_workspace.sh step 1b)." >&2; exit 2; } ;;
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
for v in SKID_DRONE_GROUND_CAP_STALE SKID_DRONE_NEARBY_GROUND SKID_DRONE_LOCAL_TIMING SKID_AERIAL_BELOW_BAND_CLIMB SKID_AERIAL_INFLIGHT_HEIGHT; do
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
case "${SKID_ART_TURN_ROOM:=off}" in
  on|off) export SKID_ART_TURN_ROOM ;;
  *) echo 'SKID_ART_TURN_ROOM must be on or off.' >&2; exit 2 ;;
esac
[[ "$SKID_ART_TURN_ROOM" == off || "$SKID_ART_LOOK_FIRST" == on ]] || {
  echo 'SKID_ART_TURN_ROOM=on needs SKID_ART_LOOK_FIRST=on.' >&2; exit 2; }
# >>> body options (test: scripts/test/test_run_scene_body_options.sh runs this block alone)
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
      echo "SKID_RERUN=true: no Rerun environment at $SKID_RERUN_PYTHON (exploration/scripts/setup/setup_rerun.sh with SKID_RERUN_ENV, then SKID_RERUN_PYTHON=<env>/python)." >&2; exit 2; } ;;
  *) echo 'SKID_RERUN must be true or false.' >&2; exit 2 ;;
esac
# <<< scene environment
[ "$SKID_AERIAL_EARLY_BRAKING" = off ] || { echo 'SKID_AERIAL_EARLY_BRAKING=on is for the HERCULES simulator (config:=town, config:=city) only.' >&2; exit 2; }
# A SKID_* variable this tree does not know (removed, misspelt, of another branch) is named, so that it cannot
# change what a run means without a word. The list is generated from the sources (scripts/run/known_options.sh).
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
      echo "SKID_ANYMAL_CONTROLLER=tbai: no tbai environment in ${SKID_TBAI_ENV:-/opt/tbai} (exploration/scripts/setup/setup_tbai.sh with SKIDPP_TBAI_ENV)." >&2; exit 2; }
    built=false; IFS=: read -ra prefixes <<< "${CMAKE_PREFIX_PATH:-}"
    for d in "${prefixes[@]}"; do [ -e "$d/lib/libskid_tbai_state.so" ] && built=true; done
    $built || {
      echo 'SKID_ANYMAL_CONTROLLER=tbai: skid_tbai is not built (exploration/scripts/setup/setup_workspace.sh with SKIDPP_TBAI_ENV, then build the workspace).' >&2; exit 2; }
    n=0; for i in $(seq 1 "${SKID_ROBOT_COUNT:-3}"); do pk=SKID_R${i}_PLATFORM; [ "${!pk:-scout}" != anymal_c ] || n=$((n + 1)); done
    # tbai's nodes read parameters at fixed global names: one robot of that kind per ROS master.
    [ "$n" -le 1 ] || { echo 'SKID_ANYMAL_CONTROLLER=tbai allows one ANYmal C per run.' >&2; exit 2; } ;;
  *) echo 'SKID_ANYMAL_CONTROLLER must be champ or tbai.' >&2; exit 2 ;;
esac
# >>> which ANYmal (test: scripts/test/test_anymal_choice.sh runs this block alone)
# SKID_R<n>_ROBOT: the D's model and policy are not in this repository (SKID_ANYMAL_D_ENV).
for i in $(seq 1 "${SKID_ROBOT_COUNT:-3}"); do
  k=SKID_R${i}_ROBOT; pk=SKID_R${i}_PLATFORM; d=${SKID_ANYMAL_D_ENV:-${SKID_ASSETS_DIR:-/opt/skid_assets}/anymal_d}; missing=
  for f in anymal_d.urdf run.sh config_anymal_d_blind.yaml ws/devel/lib/tbai_ros_bob/simple_blind; do [ -e "$d/$f" ] || missing="$missing $f"; done
  if [ "${!k:-}" = auto ]; then
    if [ "${!pk:-scout}" != anymal_c ] || [ "${SKID_ANYMAL_CONTROLLER:-champ}" != tbai ]; then export "$k=anymal_c"
    elif [ -z "$missing" ]; then export "$k=anymal_d"
    else   # never the C in silence: with the settings of the runs it does not always pass its start check (docs/KNOWN_ISSUES.md)
      echo "MISSING the ANYmal D of robot$i in $d (missing:$missing): bash exploration/scripts/setup/fetch_assets.sh anymal_d (exploration/docs/GUIDE_run_all.md, step 2)" >&2; exit 2
    fi
  fi
  case "${!k:-anymal_c}" in
    anymal_c) ;;
    anymal_d)
      export SKID_ANYMAL_D_ENV=$d   # the launch files read it
      [ "${!pk:-scout}" = anymal_c ] && [ "${SKID_ANYMAL_CONTROLLER:-champ}" = tbai ] || {
        echo "$k=anymal_d needs $pk=anymal_c and SKID_ANYMAL_CONTROLLER=tbai." >&2; exit 2; }
      [ -z "$missing" ] || { echo "$k=anymal_d: missing in $d (SKID_ANYMAL_D_ENV):$missing. exploration/docs/GUIDE_run_all.md, step 2: bash exploration/scripts/setup/fetch_assets.sh anymal_d" >&2; exit 2; } ;;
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
