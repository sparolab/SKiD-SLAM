#!/bin/bash
# One three-robot run of a scene (ROS 1 Noetic), SKiD-SLAM++.
# Copied from Hexplore 8cd9999 (ros1/tools/scene_runs/run_scene.sh) with the same HEX_* variables, slots, STOP,
# gt_logger and Rerun. Changed: the launch (sspp_campus campus_three.launch: no merge server, no coop relay, each
# robot's own RSSI controller), the paths of this repository (exploration/), the workspace (/sspp_ws), the outputs
# (/sspp_outputs) and the scene (campus only). No window is ever opened: HEX_RVIZ / HEX_GAZEBO_GUI are refused.
#
#   HEX_CONFIG=sspp T=10000 DLIM=10000 STOP=900 exploration/scripts/run_scene.sh
#
# HEX_WS       catkin workspace built by exploration/scripts/setup.sh (default /sspp_ws)
# HEX_OUTPUTS  run directories (default /sspp_outputs)
#
# Below: Hexplore's list of options. Those of the merge server, the coop relay, HEHA, MUI-TARE, M-TARE and TARE
# have no effect here (their nodes are not launched).
#
# HEX_SCENE   campus | tunnel | indoor | large_mine | military_fortress | travel_hill | small_maze | forest | urban_street
# HEX_FLEET   heterogeneous (Mine: Scout/OS1, Husky/Avia, drone/Mid-360;
#             elsewhere ANYmal C/Avia instead of Husky) | scouts
# HEX_AFFINITY selected from platforms: heterogeneous=inlier, all Scout=solid
# T           task time limit passed to the controller, s (default 180)
# STOP        optional automatic stop at this simulated time, s (default: disabled)
# DLIM        task distance limit, m (scene profile, else 150)
# BAG=1       record a diagnostic rosbag of $BAG_ROBOT (default robot2)
# TDUMP=1     dump terrain maps every few seconds
# HEX_RVIZ=true  start RViz on the current desktop ($DISPLAY, default :1)
# HEX_RVIZ_STYLE=clean|classic  RViz layout (default clean: robot models, each robot's map as the merge server
#             received it, GBPlanner paths, one colour per robot, labels in the robot's colour without
#             "DISPLAY ONLY", a larger RF anchor, debug displays in collapsed groups;
#             classic = the layout before, rviz/heterogeneous_three.rviz)
# HEX_RERUN=true  live Rerun visualizer (default false = none; ros1/server/hexplore_rerun/README.md): server map view
#             with the merge animation, a chase view per robot, RSSI and event plots; recording <run folder>/hexplore.rrd.
#             HEX_RERUN_PYTHON its interpreter (default /opt/hexplore_rerun/bin/python; ros1/setup.sh with
#             HEX_RERUN_ENV), HEX_RERUN_CONNECT a viewer to stream to (default none = record only;
#             the viewer needs the GPU), HEX_RERUN_CACHE converted
#             meshes (default /data/Hogyun/hexplore_outputs/rerun_cache)
# HEX_GAZEBO_GUI=true  show Gazebo's physical world on the same display
# HEX_DISPLAY   explicit X display override (:98 for headless screenshots)
# HEX_VGL=0   render Gazebo sensors without VirtualGL
# HEX_OS1_GPU=true  OS1 GPU ray sensor (default); Livox CSV sensors remain CPU
# HEX_SIM_RTF_MAX=F  cap the simulation at F x real time (Gazebo's max_update_rate; set_sim_rtf.py writes it when the
#                    simulator answers, reads it back and writes it again until it has held: one write at start-up
#                    can be undone. <run folder>/sim_rtf.log: every write and loss, and the line "in force";
#                    exit_reason.txt: the cap read back when the run ends. 0 = no cap). Default 0.2 for three robots that all carry the GPU OS1, otherwise 0. Reason: Gazebo
#                    does not wait for its GPU LiDARs. Three GPU OS1 robots alone ran at 0.58 x real time with LiDAR and
#                    odometry at 4 Hz of simulated time instead of 10 Hz, and the RSSI node then refuses nearly every
#                    RF sample (no receiver pose within its 0.25 s tolerance), so the RSSI guidance has no input. A
#                    fleet with a CPU Livox sensor runs at 0.13-0.25 x by itself and keeps 10 Hz
# HEX_RF_MODEL=distance_only  required: only 3D antenna distance changes RSSI
# HEX_LIO_BACKEND=gt  required: use Gazebo ground truth for all robot odometry
# HEX_SLOT=N  run beside other slots: own ROS/Gazebo ports, outputs/LAST_RUN_N, stops only its own processes
# HEX_GAZEBO_SEED=N  Gazebo and native TARE selection seed (default 103)
# HEX_INDEPENDENT_RSSI=true  receiver-local RSSI + TARE (default in small_maze)
# HEX_REFERENCE_SCENE=large_mine|campus  copy that scene's experimental settings; small_maze defaults to large_mine
# HEX_RSSI_WEIGHTED=false  independent TARE baseline with the same RF arrival judge
# HEX_RSSI_ROUTE_GATE=false  use signal-only weights in the independent fusion control
# HEX_START_LAYOUT=far  use the independent Large Mine start positions
# HEX_REG_LOG=0  disable concise live registration output (default: enabled)
# HEX_COOP_LOG=0 disable concise cooperative status output (default: enabled)
# HEX_MTARE_COOPERATIVE=true  enable the experimental cooperative handoff
# HEX_TEAM_PLANNER=heha  HEHA (hexplore_heha) plans the robots in HEX_HEHA_ROBOTS (default robot1,robot2) instead of M-TARE
# HEX_HEHA_FRAMES=gt|commerge  gt: one team HEHA in the world frame (HEHA-Oracle); commerge: relative poses
#                            unknown, one HEHA per robot until Commerge aligns it (HEHA-Unknown)
# HEX_HEHA_PREMERGE=heha|rssi  with HEX_TEAM_PLANNER=heha: what a HEHA robot does before Commerge aligns it.
#                            heha (default): its own HEHA (HEHA-Unknown). rssi: our RSSI-gradient rendezvous as in
#                            the M-TARE condition, HEHA (team) after it (HEHA + Ours). Sets HEX_HEHA_FRAMES=commerge,
#                            HEX_INDEPENDENT_RSSI=false and HEX_MTARE_COOPERATIVE=false. With rssi a HEHA robot may
#                            also run HEX_R<n>_PLANNER=gbplanner|cute before the merge (configs/heha_ours.env); with
#                            HEX_MERGE_VERIFY=on give HEX_MERGE_VERIFY_PLANNER_TOPIC=heha_nominal_waypoint
# HEX_HEHA_CONFIG  HEHA config (default hexplore_heha/config/<scene>.yaml)
# HEX_HEHA_LOCAL_PERIOD=10.0|config  HEHA local.period in simulated s (config: the config file's value)
# HEX_HEHA_TIMERS=sim|wall  clock of HEHA's map, plan and waypoint timers (see hexplore_heha/launch/heha.launch)
# HEX_HEHA_TBAI_SENSOR_HEIGHT=1.00|config  HEHA's sensor height of an ANYmal C walking under tbai, m: its LiDAR above
#                            the ground under its feet, measured in Gazebo (default 1.00; config = the config file's
#                            0.70, measured under CHAMP, the behaviour before)
# HEX_HEHA_START_HEIGHT=0.35|<m>  HEHA robots: height tolerance of the start cells, m: the terrain surfaces within 0.3 m
#                            of a robot at most this far above or below its floor seed its free cells (HEHA's 0.3 m
#                            cells store a mean height, merges can be ~0.15 m off in z; default 0.35; 0.2 = the
#                            behaviour before, HEHA's constant)
# HEX_HEHA_MASK_TEAMMATES=on|off  HEHA robots: drop the scan points on teammates (a box around each teammate whose pose
#                            is known in the team frame) before the team HEHA maps them, live and in the keyframes
#                            replayed at the merge (default on; off = the behaviour before)
# HEX_MTARE_KEEP_DRIVEN_EDGES=on|off  M-TARE: keep the edges of each robot's own driven track (odometry points
#                            snapped to roadmap nodes within 0.8 m, else a track node every 1.5 m) in its validated
#                            roadmap; the re-certification of the local horizon no longer erases the route a robot
#                            drove, so a robot that drove into a pocket can be routed back out (default on; off = the
#                            behaviour before)
# HEX_MTARE_CELL_FRONTIER_MIN=tare|<n>  M-TARE: a cell of the shared grid counts as EXPLORING only with at least n
#                            shared 3-D frontier voxels, else COVERED (tare = the robots' TARE frontier minimum
#                            kMinAddFrontierPointNum, i.e. HEX_TARE_FRONTIER_GAIN_MIN when set; default tare; 0 = the
#                            behaviour before: closed only at zero frontier voxels)
# HEX_MTARE_DEFER_BLACKLIST_COUNT=<n>  M-TARE: after n no-progress deferrals of a cell for a robot (no route progress,
#                            insufficient observed voxel growth, reschedule for no observation progress / back and
#                            forth; one per stall episode, 15 s apart), the cell is not given to that robot again;
#                            other robots can still get it; given back if its frontier count reaches 2 x (then) + 20;
#                            logged as defer_blacklist (default 3; 0 = the behaviour before)
# HEX_MTARE_UNASSIGNED_FALLBACK=true|false  M-TARE: a cell a robot's validated roadmap has no node in costs the
#                            roadmap path to the node nearest its centre + the straight line + kCellToCellDistanceOffset
#                            (upstream M-TARE's fallback); the robot is routed to that node (default true; false = the
#                            behaviour before: infinite, never assigned to that robot)
# HEX_MTARE_DEFER_BLACKLIST_GUARD=true|false  M-TARE: a robot's blacklisted cells are masked only while it keeps another
#                            reachable cell, else suspended that cycle; checked recovery skips them (default true;
#                            false = the behaviour before)
# HEX_HEHA_GUIDE_UNTIL_TEAM_JOINED=on|off  with HEX_HEHA_PREMERGE=rssi: a robot in the team HEHA keeps the rendezvous
#                            waypoint while its RSSI inlet guides it after its join (HEX_RSSI_GUIDE_UNTIL_TEAM_JOINED:
#                            until every robot has joined or it reaches the hold level), HEHA's after that (default on;
#                            off = the behaviour before: HEHA's waypoints from the robot's join on)
# HEX_TEAM_PLANNER=muitare  MUI-TARE baseline (re-implemented): native TARE per robot, AutoMerge-style region
#                            selection, active verification of an overlap before it is merged, M-TARE after the
#                            merge. Sets HEX_MERGE_SELECTION=automerge and HEX_MTARE_COOPERATIVE=true, RSSI
#                            guidance off. Constants: hexplore_muitare/config. Compare with HEX_FLEET=scouts.
# HEX_MERGE_SERVER=commerge|commergepp_inlier|gt  merge server (default commerge). gt: the relative poses from the
#                            simulator, no registration (the oracle; configs/muitare_oracle.env). Not with
#                            HEX_MERGE_VERIFY=on, HEX_ACTIVE_MERGE=on or HEX_MERGE_SELECTION=automerge
# HEX_MERGE_SELECTION=commerge|automerge  region selection of the merge server (default commerge); automerge:
#                            AutoMerge-style selection on the SOLiD affinity, the whole selected region exchanged
# HEX_MERGE_RSSI_GATE=off|on  RSSI gate of the merge server (default off), for both selections: a keyframe pair is
#                            not a candidate when the robot-to-robot RSSI and the robots' own odometry prove its
#                            places to be farther apart than HEX_MERGE_RSSI_GATE_RADIUS_M (default 50 m).
#                            HEX_MERGE_RSSI_GATE_MARGIN_DB (1 dB) and HEX_MERGE_RSSI_GATE_ODOM_M (2 m) are its margins
# HEX_AUTOMERGE_MIN_SIM  mean SOLiD cosine a matched sequence needs (default HEX_AFF_THR; 0 = no gate)
# HEX_MUITARE_PAIR_TEST=true  MUI-TARE for robot1 and robot2 only (first test of the condition; robot3 explores)
# HEX_ACTIVE_MERGE=off|on    MUI-TARE's active merging as a separate choice (default off; on with
#                            HEX_TEAM_PLANNER=muitare): a registration reaches the map merger only when the overlap's
#                            inner connection is strong enough; a weaker overlap is first verified by driving one robot
#                            of the pair to it and along the other robot's key poses. Works with both selections
#                            (commerge: the selected region stands in for the matched sequence, hexplore_muitare/README.md)
# HEX_MUITARE_PREMERGE=tare|rssi|ours what a robot does before the merge while no active merging drives it (default rssi;
#                            tare with HEX_TEAM_PLANNER=muitare). tare: native TARE without RSSI guidance (sets
#                            HEX_FLEET_TARE_RSSI_MIX=false). rssi: TARE under our RSSI-gradient rendezvous as in the
#                            M-TARE condition; HEX_TEAM_PLANNER=muitare HEX_MUITARE_PREMERGE=rssi is "MUI-TARE + Ours"
#                            ours (with HEX_MTARE_COOPERATIVE=true and robots on gbplanner/cute): each such robot
#                            explores with its own planner as in configs/ours.env, TARE runs beside it from the start
#                            only to hold the map and graph M-TARE's handoff takes over (its waypoints unused), and
#                            M-TARE plans after the merge ("MUI-TARE + Ours", configs/muitare_ours.env; tare and rssi
#                            = the behaviour before)
# HEX_PLANNER=tare|gbplanner|cute  exploration planner of every ground robot (default tare): gbplanner = GBPlanner 3,
#                            cute = GBPlanner 3 + CUTE traversability. Each such robot explores on its own; the
#                            drone stays on TARE unless its own HEX_R<n>_PLANNER says gbplanner (see below);
#                            Commerge merges as usual (not with HEX_INDEPENDENT_RSSI=true)
# HEX_R<n>_PLANNER           the same for robot n only (overrides HEX_PLANNER)
# HEX_RSSI_GBPLANNER=true    RSSI guidance inside GBPlanner 3 / CUTE (default false = the planner alone): the RSSI cue
#                            weights the planner's local path choice and its global frontier choice as it weights
#                            TARE's (HEX_RSSI_WEIGHTED), and the robot holds at the anchor (HEX_ARRIVAL_DBM, HEX_TOUCH_DBM)
# HEX_RSSI_ANCHOR_ESTIMATE=true  the RSSI node also publishes where the anchor is, fitted to the robot's own RSSI samples
#                            (/<robot>/rssi_anchor_estimate); with HEX_RSSI_GBPLANNER the planner steers to it (default false)
# HEX_RSSI_GUIDE_UNTIL_TEAM_JOINED=true  a joined GBPlanner 3 / CUTE robot keeps the anchor cue until the whole team
#                            has joined or its RSSI reaches the hold level (default true; false = the behaviour before:
#                            the cue stops at the robot's own join)
# HEX_KEYFRAME_RECORDER=on|off  with HEX_KEYFRAME_DUMP=on and no merge pipeline (independent robots without Commerge,
#                            e.g. HEHA-Oracle): the keyframe adapters run alone and only record the dumps (default on;
#                            off = the behaviour before: no dumps without the merge pipeline)
# HEX_GB_COOP=off|on|release  cooperative stage of the GBPlanner 3 / CUTE robots after their frames are joined (default
#                            off = each explores on its own as before). on: a joined robot counts as gain only what no
#                            joined teammate knows or hides behind a mapped surface (team map) and no joined teammate
#                            reaches sooner (division by travel time); with nothing new to the team in reach it plans
#                            on its own map until it finds such space again. release: the comparison; joined and released from the hold in the same way, nothing
#                            shared. Needs the fleet mode (HEX_INDEPENDENT_RSSI=false)
# HEX_COOP_FRAMES=merge|gt   whose transforms join the robots: the frame manager's after the map merge (default), or the
#                            simulator's as a stand-in for the merge (joined at HEX_COOP_JOIN)
# HEX_COOP_JOIN=arrival|<s>  with HEX_COOP_FRAMES=gt: joined when holding at the RF source with another robot or when
#                            the pre-merge phase has ended (default), or every robot that many seconds after the start
# HEX_COOP_SPEED=achieved|configured  the speed a robot announces for the division by travel time: the mean it has
#                            achieved on its own odometry since its first motion, stops included, the hold at the RF
#                            source left out (default; the planner's v_max until one planner horizon is travelled),
#                            or the planner's configured v_max
# HEX_GB_BOUND_XY / HEX_GB_BOUND_Z  GBPlanner's global box around each robot's start, half extents in m (scene default)
# HEX_GB_WAY_BACK=all|art    GBPlanner 3 / CUTE ground robots: the way back along the robot's own track when a stall
#                            restart brings no way on (gbplanner_robot_bridge.py, class WayBack) for every ground robot,
#                            also without ART navigation (default all; art = the behaviour before: ART navigation only)
# HEX_NAV=default|art        navigation layer of every ground robot, separate from HEX_PLANNER (default default: the
#                            AEDE local planner). art = ART Planner plans the path to the waypoint on a height map
#                            and the AEDE path follower drives it; made for the ANYmal C, allowed on Scout and Husky
#                            (wheels treated as feet); a drone keeps its own navigation
# HEX_R<n>_NAV               the same for robot n only (overrides HEX_NAV; art on a drone is rejected)
# HEX_ART_SLOPE_CROSS_DEG / HEX_ART_SLOPE_ALONG_DEG  ART: a motion is invalid where the terrain tilts across it /
#                            rises or falls along it by more than this (deg). Default: the platform's
#                            config/art/<platform>/art_planner.yaml, 0 on every platform = no limit, the
#                            behaviour up to main 6666dcc (measured for the CHAMP gait of the ANYmal C: 4 / 4)
# HEX_ART_TBAI_GEOMETRY=measured|config  ART on an ANYmal C under tbai: its LiDAR 1.00 m above the ground and its
#                            feet 0.55 m below the body origin, measured under tbai (default measured; config = the
#                            platform's files, 0.88 m and 0.43 m measured under CHAMP, the behaviour before)
# HEX_ART_TARE_RESET=off|on  ART on a robot that TARE drives: while ART finds no way to TARE's waypoint (UNREACHABLE),
#                            send TARE's own reset_waypoint input, on entry and then every 10 s, so that TARE replaces a
#                            waypoint behind an obstacle (default off = the behaviour before; on in the muitare_unknown
#                            and muitare_oracle configs)
# HEX_ART_TARE_BLOCK=on|off  ART on a robot that TARE drives: when ART gives up on TARE's waypoint (UNREACHABLE, at the
#                            moments of HEX_ART_TARE_RESET, whether that is on or not), add a disc of
#                            HEX_ART_TARE_BLOCK_RADIUS_M (default 1.5) m around it to TARE's no-go boundary for the
#                            rest of the run, so TARE's tour leaves it out (default on; off = the behaviour before)
# HEX_ART_SLOPE_FIT_RADIUS_M ART: radius (m) of the terrain plane the two limits are judged on (default: the
#                            platform's file; ANYmal C 1.3, the radius that goes with limits of 4 degrees)
# HEX_ANYMAL_WAYPOINT_OBSERVATION=false|true  ANYmal C + Avia, path follower: turn to every waypoint that moved 0.3 m
#                            and stand until a scan, a terrain map and a path after it arrived (default false;
#                            true = the behaviour up to commit 70f0702; never with HEX_NAV=art)
# HEX_ANYMAL_DIR_DIFF_THRE   ANYmal C, path follower: walks while the path is within this angle (rad) of the heading
#                            (default 0.25; 0.1 = the value up to commit 70f0702)
# HEX_ANYMAL_YAW_RATE_GAIN   ANYmal C, path follower: yaw rate per rad of direction error while walking
#                            (default 1.0; 7.5 = the value up to commit 70f0702)
# HEX_ANYMAL_WALK_YAW_RATE   ANYmal C: yaw rate limit (rad/s) while the commanded speed is above 0.1 m/s
#                            (default 0.2; 0 = no limit, the behaviour up to commit 70f0702)
# HEX_ANYMAL_START_LOOK_AROUND=on|off  ANYmal C: one turn in place (360 deg) after the controller first releases it,
#                            before any planner may move it; the planners start after it (default off = the
#                            behaviour before; on = one 360 deg turn before the planners start)
# HEX_ANYMAL_CONTROLLER=champ|tbai  ANYmal C: locomotion controller (default champ). tbai = model-predictive control
#                            with whole-body control (tbai_ros release_v3.1.0, blind), in an environment of its own
#                            (HEX_TBAI_ENV, default /opt/tbai; ros1/setup.sh with HEX_TBAI_ENV set). It reads the
#                            simulator's base state. One ANYmal per run. The roll slow-down
#                            (HEX_ANYMAL_TILT_SLOW_DEG) is then off by default, and ART's slope limits default
#                            to this controller's: 10 deg across, 12 deg along, plane radius 0.75 m
#                            (HEX_ART_SLOPE_*; reasons in launch/include/robot.launch)
# HEX_TBAI_FALL_LOG          tbai: file with one JSON line per fall (default <run folder>/tbai_falls.jsonl). A fall is
#                            recovered (nodes restarted, robot set upright where it lies) and stays a fall
# HEX_COMPARE_LOCAL_GRAPH=true  run one read-only independent shadow graph;
# HEX_COMPARE_ROBOT=robot2     compare this robot at a cooperative stop
# HEX_COMPARE_ACTIVE_WAYPOINT=true compare its actual accepted approach waypoint
# HEX_DRONE_FULL_AUDIT=true  include full per-point drone planning diagnostics (can be large)
# HEX_DRONE_MIN_AGL / HEX_DRONE_MAX_AGL  BODY height above observed ground, default 0.8 / 5.0 m
# HEX_R<n>_PLANNER=gbplanner on a drone (with HEX_DRONE_MODE=aerial): GBPlanner 3 in its aerial mode explores instead
#                            of TARE; the flight backend still flies. Only the robot's own variable does this
#                            (HEX_PLANNER leaves a drone on TARE); cute on a drone is rejected
#                            HEX_RSSI_GBPLANNER / HEX_RSSI_ANCHOR_ESTIMATE act on such a drone as on a ground
#                            robot; it arrives at the ground robots' horizontal distances (level referred to their
#                            antenna height) and holds by hovering
# HEX_TARE_NO_CANDIDATE_RECOVERY=true|false  ground robot on TARE: after HEX_TARE_NO_CANDIDATE_RECOVERY_CYCLES (default
#                            3) planning cycles in a row without a candidate viewpoint, TARE sends the robot back to the
#                            most recent point of its own driven track at least HEX_TARE_NO_CANDIDATE_RECOVERY_DIST_M
#                            (default 1.5) m away, one goal until reached or HEX_TARE_NO_CANDIDATE_RECOVERY_TIMEOUT_S
#                            (default 20) s, then the next older point; logged as no_candidate_recovery (default true;
#                            false = the behaviour before: no waypoint while there is no candidate)
# HEX_TARE_AERIAL_Z_MIN / HEX_TARE_AERIAL_Z_MAX  aerial TARE: absolute height band of its viewpoints, m in <robot>/map
#                            (default: the drone's GBPlanner box, HEX_GB_AERIAL_Z_MIN / _Z_MAX or the scene's
#                            -6 / 8 Campus, -20 / 20 Large Mine, -10 / 10 else; none = no band, the behaviour before)
# HEX_TARE_AERIAL_FOLLOW=continuous|hop  the drone on aerial TARE: continuous = the farthest viewpoint along TARE's
#                            tour within kLookAheadDistance whose route checks, TARE plans again every cycle while
#                            it flies, the backend in flight_mode continuous (as HEX_DRONE_FLIGHT for GBPlanner 3)
#                            (default continuous; hop = the behaviour before: the first viewpoint, ~1 m, no new plan
#                            until it is observed, each flown rest to rest, ~0.12 m/s). continuous also keeps the
#                            flown goal on a cycle without a checked target (hop / before: hover waypoint at the
#                            body) and, when the first viewpoint's check fails, sends the first viewpoint of its
#                            checked graph route if that checks
# HEX_TARE_AERIAL_SNAPSHOT_EXPIRED=repin|fail  aerial TARE: a query pinned to a map snapshot the flight backend no
#                            longer holds is sent once more on the newest one (default repin; fail = the behaviour
#                            before: the query failed and a route check looked like "no route")
# HEX_GB_AERIAL_Z_MIN / HEX_GB_AERIAL_Z_MAX  that planner's global box in height, m in <robot>/map (scene default)
# HEX_DRONE_FLIGHT=hop|continuous  how such a drone flies the planner's path (default continuous). hop: goals 3 m
#                            apart, each flown rest to rest (0.3 m/s on average at most). continuous: the straight
#                            stretches of the path, cruising at the backend's speed limit, the next stretch taken
#                            in flight. The drone on TARE: HEX_TARE_AERIAL_FOLLOW
# Explicit HEX_* variables override profiles, except the required RF/GT models.
#
# Writes $HEX_OUTPUTS/anchor_run_XXXXXX/ and records its path in $HEX_OUTPUTS/LAST_RUN.
set -u
task_run_stop=${STOP:-}
if [ -n "$task_run_stop" ] && [[ ! "$task_run_stop" =~ ^[0-9]+$ ]]; then
  echo 'STOP must be a non-negative integer number of simulation seconds.' >&2
  exit 2
fi
ROOT=$(cd "$(dirname "$0")/.." && pwd)   # exploration/
HERE=$ROOT/scripts/scene_runs
cd "$ROOT"
SLOT=${HEX_SLOT:-}
[[ ${SLOT:-0} =~ ^[0-9]+$ ]] && [ "${SLOT:-0}" -le 5000 ] || { echo 'Invalid HEX_SLOT' >&2; exit 2; }
P=$((14611 + 10 * 10#${SLOT:-0})); LAST=${HEX_OUTPUTS:-/sspp_outputs}/LAST_RUN${SLOT:+_$SLOT}
export ROS_MASTER_URI=http://127.0.0.1:$P GAZEBO_MASTER_URI=http://127.0.0.1:$((P + 1)) ROS_IP=127.0.0.1 DISABLE_ROS1_EOL_WARNINGS=1
export QT_X11_NO_MITSHM=1
if [ "${HEX_RVIZ:-false}" = true ] || [ "${HEX_GAZEBO_GUI:-false}" = true ]; then
  echo 'HEX_RVIZ / HEX_GAZEBO_GUI: no windows from SKiD-SLAM++ runs (headless only).' >&2; exit 2
  export DISPLAY=${HEX_DISPLAY:-${DISPLAY:-:1}}
else
  export DISPLAY=${HEX_DISPLAY:-:98}
fi
# Headless only: the desktop's display (:0, :1) is never used, also not through HEX_DISPLAY.
case "$DISPLAY" in :0|:0.*|:1|:1.*) echo "DISPLAY=$DISPLAY is a desktop: SKiD-SLAM++ runs are headless (default :98)." >&2; exit 2 ;; esac
source /opt/ros/noetic/setup.bash; source "${HEX_WS:-/sspp_ws}/devel/setup.bash"
OUT=${HEX_OUTPUTS:-/sspp_outputs}
# Optional isolated experiment overlay. Without it the existing workspace and
# binaries are unchanged; a running scene can keep using its original build.
if [ -n "${HEX_SCENE_OVERLAY_SETUP:-}" ]; then
  [ -f "$HEX_SCENE_OVERLAY_SETUP" ] || { echo 'Experiment overlay setup is missing' >&2; exit 2; }
  source "$HEX_SCENE_OVERLAY_SETUP"
fi
# A new launch must never attach to an old simulation's master/namespaces.
exec 9>"/tmp/hexplore-scene-$P.lock"
flock -n 9 || { echo "A scene runner already owns port $P. Stop it or select HEX_SLOT." >&2; exit 2; }
python3 "$HERE/runtime_guard.py" ports "$P" "$((P + 1))" || exit 2
# >>> scene environment: from here to the closing marker, what a run means in the environment (defaults,
# switches that set other switches, checks of values, the scene profile). No ROS command is in it and its files
# are named relative to ROOT (ros1/, the working directory): ros2/tools/scene_runs/run_scene.sh runs these
# lines as they are.
# HEX_CONFIG=<name>: the settings of tools/scene_runs/configs/<name>.env (or a path to such a file; NAME=VALUE lines).
# A variable already set, e.g. on the command line, keeps its value.
if [ -n "${HEX_CONFIG:-}" ]; then
  HEX_CONFIG_FILE=$HEX_CONFIG; [ -f "$HEX_CONFIG_FILE" ] || HEX_CONFIG_FILE=configs/$HEX_CONFIG.env
  [ -f "$HEX_CONFIG_FILE" ] || { echo "HEX_CONFIG: no file $HEX_CONFIG_FILE" >&2; exit 2; }
  while IFS='=' read -r k v; do
    [[ $k =~ ^HEX_[A-Z0-9_]+$ ]] || continue
    [ -n "${!k+x}" ] || export "$k=$v"
  done < "$HEX_CONFIG_FILE"
  export HEX_CONFIG_FILE=$(readlink -f "$HEX_CONFIG_FILE")
fi
export HEX_SCENE=${HEX_SCENE:-campus}
export HEX_GAZEBO_SEED=${HEX_GAZEBO_SEED:-103}
if ! [[ "$HEX_GAZEBO_SEED" =~ ^[0-9]{1,10}$ ]] || (( 10#$HEX_GAZEBO_SEED > 2147483647 )); then
  echo 'HEX_GAZEBO_SEED must be a non-negative signed 32-bit integer.' >&2
  exit 2
fi
case "$HEX_SCENE" in
  campus) ;;
  *) echo "HEX_SCENE: only campus here (envs/gazebo/campus)." >&2; exit 2 ;;
esac
case "$HEX_SCENE" in
  *)
    MESH=$(python3 -c "import sys; print({'campus':'campus/meshes/campus.dae','tunnel':'tunnel/meshes/tunnel.dae','indoor':'indoor/meshes/indoor.dae'}.get(sys.argv[1],''))" "$HEX_SCENE")
    if [ -z "$MESH" ] || [ ! -s "thirdparty/aede/src/vehicle_simulator/mesh/$MESH" ]; then
      echo "AEDE mesh for '$HEX_SCENE' not found (thirdparty/aede/src/vehicle_simulator/mesh/$MESH). Run exploration/scripts/setup.sh." >&2; exit 2
    fi
    ;;
esac
# One switch for the MUI-TARE condition. Set before the profile is loaded: explicit variables
# override profiles, and the loader rejects the cooperative handoff for independent scenes.
export HEX_MERGE_SELECTION=${HEX_MERGE_SELECTION:-commerge}
if [ "${HEX_TEAM_PLANNER:-mtare}" = muitare ]; then
  # The published baseline: AutoMerge-style selection, active merging, native TARE before the merge.
  export HEX_MERGE_SELECTION=automerge HEX_MTARE_COOPERATIVE=true
  export HEX_ACTIVE_MERGE=${HEX_ACTIVE_MERGE:-on} HEX_MUITARE_PREMERGE=${HEX_MUITARE_PREMERGE:-tare}
fi
# MUI-TARE's parts as separate choices; without them the M-TARE condition is unchanged.
export HEX_ACTIVE_MERGE=${HEX_ACTIVE_MERGE:-off} HEX_MUITARE_PREMERGE=${HEX_MUITARE_PREMERGE:-rssi}
case "$HEX_ACTIVE_MERGE" in
  on|off) ;;
  *) echo 'HEX_ACTIVE_MERGE must be on or off.' >&2; exit 2 ;;
esac
case "$HEX_MUITARE_PREMERGE" in
  tare|rssi) ;;
  ours)
    if [ "${HEX_MTARE_COOPERATIVE:-false}" != true ] || [ "${HEX_TEAM_PLANNER:-mtare}" != mtare ]; then
      echo 'HEX_MUITARE_PREMERGE=ours needs HEX_MTARE_COOPERATIVE=true and the M-TARE team planner (HEX_TEAM_PLANNER=mtare).' >&2; exit 2
    fi ;;
  *) echo 'HEX_MUITARE_PREMERGE must be tare, rssi or ours.' >&2; exit 2 ;;
esac
case "${HEX_GB_COOP:-off}" in
  off) ;;
  on|release)
    if [ "${HEX_INDEPENDENT_RSSI:-false}" = true ]; then
      echo 'HEX_GB_COOP needs the fleet mode: not with HEX_INDEPENDENT_RSSI=true.' >&2; exit 2
    fi
    case "${HEX_COOP_FRAMES:-merge}" in
      merge|gt) ;;
      *) echo 'HEX_COOP_FRAMES must be merge or gt.' >&2; exit 2 ;;
    esac
    case "${HEX_COOP_SPEED:-achieved}" in
      achieved|configured) ;;
      *) echo 'HEX_COOP_SPEED must be achieved or configured.' >&2; exit 2 ;;
    esac ;;
  *) echo 'HEX_GB_COOP must be off, on or release.' >&2; exit 2 ;;
esac
case "${HEX_GB_WAY_BACK:=all}" in
  all|art) export HEX_GB_WAY_BACK ;;
  *) echo 'HEX_GB_WAY_BACK must be all or art.' >&2; exit 2 ;;
esac
case "${HEX_KEYFRAME_RECORDER:-on}" in
  on|off) ;;
  *) echo 'HEX_KEYFRAME_RECORDER must be on or off.' >&2; exit 2 ;;
esac
if [ "${HEX_TEAM_PLANNER:-mtare}" = heha ] && { [ "$HEX_ACTIVE_MERGE" = on ] || [ "$HEX_MUITARE_PREMERGE" = tare ]; }; then
  echo 'HEX_ACTIVE_MERGE=on and HEX_MUITARE_PREMERGE=tare are not available with HEX_TEAM_PLANNER=heha (HEHA drives its robots itself).' >&2; exit 2
fi
if [ "$HEX_MUITARE_PREMERGE" = tare ]; then export HEX_FLEET_TARE_RSSI_MIX=false; fi
# One switch for the HEHA + Ours condition: the rendezvous of the M-TARE condition before the merge, the
# team HEHA in Commerge's common frame after it (no M-TARE handoff).
if [ "${HEX_TEAM_PLANNER:-mtare}" = heha ] && [ "${HEX_HEHA_PREMERGE:-heha}" = rssi ]; then
  export HEX_HEHA_FRAMES=commerge HEX_INDEPENDENT_RSSI=false HEX_MTARE_COOPERATIVE=false
fi
case "${HEX_HEHA_PREMERGE:-heha}" in
  heha|rssi) ;;
  *) echo 'HEX_HEHA_PREMERGE must be heha or rssi.' >&2; exit 2 ;;
esac
case "$HEX_MERGE_SELECTION" in
  commerge|automerge) ;;
  *) echo 'HEX_MERGE_SELECTION must be commerge or automerge.' >&2; exit 2 ;;
esac
case "${HEX_MERGE_RSSI_GATE:=off}" in
  off|on) export HEX_MERGE_RSSI_GATE ;;
  *) echo 'HEX_MERGE_RSSI_GATE must be off or on.' >&2; exit 2 ;;
esac
case "${HEX_ART_TARE_RESET:-off}" in
  off|on) ;;
  *) echo 'HEX_ART_TARE_RESET must be off or on.' >&2; exit 2 ;;
esac
case "${HEX_ART_TBAI_GEOMETRY:-measured}" in
  measured|config) ;;
  *) echo 'HEX_ART_TBAI_GEOMETRY must be measured or config.' >&2; exit 2 ;;
esac
case "${HEX_MERGE_SERVER:-commerge}" in
  commerge|commergepp_inlier) ;;
  skid) ;;   # SKiD-SLAM++: each robot merges on its own (skid_merge); no server

  gt)
    if [ "${HEX_MERGE_VERIFY:-off}" = on ] || [ "$HEX_ACTIVE_MERGE" = on ] || [ "$HEX_MERGE_SELECTION" != commerge ]; then
      echo 'HEX_MERGE_SERVER=gt has nothing to verify or select: not with HEX_MERGE_VERIFY=on, HEX_ACTIVE_MERGE=on or HEX_MERGE_SELECTION=automerge.' >&2; exit 2
    fi ;;
  *) echo 'HEX_MERGE_SERVER must be commerge, commergepp_inlier or gt.' >&2; exit 2 ;;
esac
PROFILE_EXPORTS=$(python3 envs/common/ros1/hexplore_server_bringup/scripts/load_scene_profile.py "$HEX_SCENE") || exit 2
eval "$PROFILE_EXPORTS"
if [ "${HEX_INDEPENDENT_RSSI:-false}" = true ] && { [ "$HEX_ACTIVE_MERGE" = on ] || [ "$HEX_MUITARE_PREMERGE" = tare ]; }; then
  echo 'HEX_ACTIVE_MERGE=on and HEX_MUITARE_PREMERGE=tare need the fleet merge pipeline: not with HEX_INDEPENDENT_RSSI=true.' >&2; exit 2
fi
# Simulation speed cap (see the head of this file). The default applies to the measured case only.
if [ -z "${HEX_SIM_RTF_MAX:-}" ]; then
  HEX_SIM_RTF_MAX=0
  if [ "${HEX_ROBOT_COUNT:-3}" = 3 ] && [ "${HEX_OS1_GPU:-true}" = true ] && [ "${HEX_R1_LIDAR:-}" = os1 ] &&
     [ "${HEX_R2_LIDAR:-}" = os1 ] && [ "${HEX_R3_LIDAR:-}" = os1 ]; then HEX_SIM_RTF_MAX=0.2; fi
fi
python3 -c 'import sys; f = float(sys.argv[1]); sys.exit(0 if 0 <= f <= 10 else 1)' "$HEX_SIM_RTF_MAX" 2>/dev/null || {
  echo 'HEX_SIM_RTF_MAX must be a number: 0 (no cap) or the largest simulation speed as a factor of real time.' >&2; exit 2; }
export HEX_SIM_RTF_MAX
# The robots' origin initialisation has a wall-clock limit of 15 s, meant for a simulation at about real time: under
# a cap of F the same simulated time takes 1/F as long (a value given by the caller is kept).
if [ "$HEX_SIM_RTF_MAX" != 0 ] && [ -z "${HEX_ORIGIN_INIT_TIMEOUT_S:-}" ]; then
  export HEX_ORIGIN_INIT_TIMEOUT_S=$(python3 -c 'import sys; print(round(15.0 / min(1.0, float(sys.argv[1])), 1))' "$HEX_SIM_RTF_MAX")
fi
case "${HEX_ART_TARE_BLOCK:=on}" in
  on|off) export HEX_ART_TARE_BLOCK ;;
  *) echo 'HEX_ART_TARE_BLOCK must be on or off.' >&2; exit 2 ;;
esac
case "${HEX_TARE_AERIAL_FOLLOW:=continuous}" in
  continuous|hop) export HEX_TARE_AERIAL_FOLLOW ;;
  *) echo 'HEX_TARE_AERIAL_FOLLOW must be continuous or hop.' >&2; exit 2 ;;
esac
case "${HEX_TARE_AERIAL_SNAPSHOT_EXPIRED:=repin}" in
  repin|fail) export HEX_TARE_AERIAL_SNAPSHOT_EXPIRED ;;
  *) echo 'HEX_TARE_AERIAL_SNAPSHOT_EXPIRED must be repin or fail.' >&2; exit 2 ;;
esac
case "${HEX_TARE_NO_CANDIDATE_RECOVERY:=true}" in
  true|false) export HEX_TARE_NO_CANDIDATE_RECOVERY ;;
  *) echo 'HEX_TARE_NO_CANDIDATE_RECOVERY must be true or false.' >&2; exit 2 ;;
esac
[[ "${HEX_TARE_NO_CANDIDATE_RECOVERY_CYCLES:=3}" =~ ^[1-9][0-9]*$ ]] || {
  echo 'HEX_TARE_NO_CANDIDATE_RECOVERY_CYCLES must be a whole number >= 1.' >&2; exit 2; }
[[ "${HEX_TARE_NO_CANDIDATE_RECOVERY_DIST_M:=1.5}" =~ ^[0-9]*\.?[0-9]+$ ]] || {
  echo 'HEX_TARE_NO_CANDIDATE_RECOVERY_DIST_M must be a positive number (m).' >&2; exit 2; }
[[ "${HEX_TARE_NO_CANDIDATE_RECOVERY_TIMEOUT_S:=20}" =~ ^[0-9]*\.?[0-9]+$ ]] || {
  echo 'HEX_TARE_NO_CANDIDATE_RECOVERY_TIMEOUT_S must be a positive number (s).' >&2; exit 2; }
export HEX_TARE_NO_CANDIDATE_RECOVERY_CYCLES HEX_TARE_NO_CANDIDATE_RECOVERY_DIST_M HEX_TARE_NO_CANDIDATE_RECOVERY_TIMEOUT_S
case "${HEX_MTARE_KEEP_DRIVEN_EDGES:=on}" in
  on|off) export HEX_MTARE_KEEP_DRIVEN_EDGES ;;
  *) echo 'HEX_MTARE_KEEP_DRIVEN_EDGES must be on or off.' >&2; exit 2 ;;
esac
[[ "${HEX_MTARE_DEFER_BLACKLIST_COUNT:=3}" =~ ^[0-9]+$ ]] || {
  echo 'HEX_MTARE_DEFER_BLACKLIST_COUNT must be a whole number >= 0.' >&2; exit 2; }
export HEX_MTARE_DEFER_BLACKLIST_COUNT
case "${HEX_MTARE_UNASSIGNED_FALLBACK:=true}" in
  true|false) export HEX_MTARE_UNASSIGNED_FALLBACK ;;
  *) echo 'HEX_MTARE_UNASSIGNED_FALLBACK must be true or false.' >&2; exit 2 ;;
esac
case "${HEX_MTARE_DEFER_BLACKLIST_GUARD:=true}" in
  true|false) export HEX_MTARE_DEFER_BLACKLIST_GUARD ;;
  *) echo 'HEX_MTARE_DEFER_BLACKLIST_GUARD must be true or false.' >&2; exit 2 ;;
esac
[[ "${HEX_MTARE_CELL_FRONTIER_MIN:=tare}" =~ ^(tare|[0-9]+)$ ]] || {
  echo 'HEX_MTARE_CELL_FRONTIER_MIN must be tare or a whole number >= 0.' >&2; exit 2; }
export HEX_MTARE_CELL_FRONTIER_MIN
case "${HEX_HEHA_MASK_TEAMMATES:=on}" in
  on|off) export HEX_HEHA_MASK_TEAMMATES ;;
  *) echo 'HEX_HEHA_MASK_TEAMMATES must be on or off.' >&2; exit 2 ;;
esac
[[ "${HEX_HEHA_START_HEIGHT:=0.35}" =~ ^[0-9]*\.?[0-9]+$ ]] || {
  echo 'HEX_HEHA_START_HEIGHT must be a number >= 0 (m).' >&2; exit 2; }
export HEX_HEHA_START_HEIGHT
case "${HEX_HEHA_GUIDE_UNTIL_TEAM_JOINED:=on}" in
  on|off) export HEX_HEHA_GUIDE_UNTIL_TEAM_JOINED ;;
  *) echo 'HEX_HEHA_GUIDE_UNTIL_TEAM_JOINED must be on or off.' >&2; exit 2 ;;
esac
case "${HEX_ANYMAL_START_LOOK_AROUND:=off}" in
  on|off) export HEX_ANYMAL_START_LOOK_AROUND ;;
  *) echo 'HEX_ANYMAL_START_LOOK_AROUND must be on or off.' >&2; exit 2 ;;
esac
case "${HEX_RVIZ_STYLE:=clean}" in
  clean|classic) export HEX_RVIZ_STYLE ;;
  *) echo 'HEX_RVIZ_STYLE must be clean or classic.' >&2; exit 2 ;;
esac
case "${HEX_RERUN:=false}" in
  false) export HEX_RERUN ;;
  true)
    export HEX_RERUN HEX_RERUN_PYTHON=${HEX_RERUN_PYTHON:-/opt/hexplore_rerun/bin/python}
    [ -x "$HEX_RERUN_PYTHON" ] || {
      echo "HEX_RERUN=true: no Rerun environment at $HEX_RERUN_PYTHON (ros1/setup.sh with HEX_RERUN_ENV, or HEX_RERUN_PYTHON)." >&2; exit 2; } ;;
  *) echo 'HEX_RERUN must be true or false.' >&2; exit 2 ;;
esac
# <<< scene environment
if ! python3 "$HERE/runtime_guard.py" display; then
  if [ "${HEX_RVIZ:-false}" != true ] && [ "${HEX_GAZEBO_GUI:-false}" != true ] && [ "$DISPLAY" = :98 ]; then
    # Headless batches only. Do not silently move a requested visible RViz here.
    (Xvfb :98 -screen 0 1920x1080x24 9>&- >/dev/null 2>&1 &)
    sleep 2
  fi
  python3 "$HERE/runtime_guard.py" display || {
    echo "Cannot open DISPLAY=$DISPLAY. Select your desktop, e.g. HEX_DISPLAY=:1." >&2; exit 2;
  }
fi

case "${HEX_ANYMAL_CONTROLLER:-champ}" in
  champ) ;;
  tbai)
    [ -x "${HEX_TBAI_ENV:-/opt/tbai}/ws/devel/lib/tbai_ros_mpc/simple_blind" ] || {
      echo "HEX_ANYMAL_CONTROLLER=tbai: no tbai environment in ${HEX_TBAI_ENV:-/opt/tbai} (ros1/setup.sh with HEX_TBAI_ENV)." >&2; exit 2; }
    built=false; IFS=: read -ra prefixes <<< "${CMAKE_PREFIX_PATH:-}"
    for d in "${prefixes[@]}"; do [ -e "$d/lib/libhexplore_tbai_state.so" ] && built=true; done
    $built || {
      echo 'HEX_ANYMAL_CONTROLLER=tbai: hexplore_tbai is not built (ros1/setup.sh with HEX_TBAI_ENV, then build the workspace).' >&2; exit 2; }
    n=0; i=0; for p in "${HEX_R1_PLATFORM:-scout}" "${HEX_R2_PLATFORM:-scout}" "${HEX_R3_PLATFORM:-scout}"; do
      i=$((i + 1)); [ "$i" -le "${HEX_ROBOT_COUNT:-3}" ] && [ "$p" = anymal_c ] && n=$((n + 1)); done
    # tbai's nodes read parameters at fixed global names: one robot of that kind per ROS master.
    [ "$n" -le 1 ] || { echo 'HEX_ANYMAL_CONTROLLER=tbai allows one ANYmal C per run.' >&2; exit 2; } ;;
  *) echo 'HEX_ANYMAL_CONTROLLER must be champ or tbai.' >&2; exit 2 ;;
esac
mkdir -p "$OUT"; RUN=$(mktemp -d "$OUT/anchor_run_XXXXXX"); echo "$RUN" > "$LAST"
[ "${HEX_ANYMAL_CONTROLLER:-champ}" = tbai ] && export HEX_TBAI_FALL_LOG=${HEX_TBAI_FALL_LOG:-$RUN/tbai_falls.jsonl}
export ROS_LOG_DIR=$RUN/ros_logs
export HEX_SCENE_RUN_ID=$RUN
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
  if [ "${HEX_SIM_RTF_MAX:-0}" != 0 ]; then
    cap=$(timeout 8 python3 "$HERE/set_sim_rtf.py" --read 2>/dev/null | tail -n 1)
    cap="asked $HEX_SIM_RTF_MAX x real time; at the end: ${cap:-no answer from the simulator}; writes $(grep -c 'written' "$RUN/sim_rtf.log" 2>/dev/null || true), lost $(grep -c 'LOST' "$RUN/sim_rtf.log" 2>/dev/null || true), confirmed in force $(grep -c ' in force: ' "$RUN/sim_rtf.log" 2>/dev/null || true)"
    echo "Simulation speed cap: $cap"
  fi
  printf 'reason=%s\nlast_sim_time_s=%s\nexit_code=%s\nsim_rtf_cap=%s\n' \
    "$task_run_stop_reason" "$task_last_sim_time" "$result" "$cap" > "$RUN/exit_reason.txt"
  python3 "$HERE/runtime_guard.py" stop "$RUN" "$LAUNCH" || true
  [ "$LAUNCH" -gt 0 ] && wait "$LAUNCH" 2>/dev/null
  [ "$REG_WATCH" -gt 0 ] && wait "$REG_WATCH" 2>/dev/null
  [ "$COOP_WATCH" -gt 0 ] && wait "$COOP_WATCH" 2>/dev/null
  [ "$COMPARE" -gt 0 ] && wait "$COMPARE" 2>/dev/null
  gzip -1 "$RUN"/cpp_controller.jsonl "$RUN"/cpp_controller_robot?.jsonl "$RUN"/robot?_viewpoint.jsonl 2>/dev/null || true
  # tbai's child logs (controller, MPC; tbai_supervisor.py writes them to /tmp/hexplore_tbai/<port>_<robot>, which
  # the next run on this port overwrites) go with the run, so a fall keeps its cause. Logging only.
  for d in /tmp/hexplore_tbai/"$P"_robot*; do
    [ -d "$d" ] && mkdir -p "$RUN/tbai_logs" && cp -r "$d" "$RUN/tbai_logs/${d##*/}" 2>/dev/null || true
  done
  echo "$RUN"
  exit "$result"
}
trap cleanup EXIT
trap 'task_run_stop_reason="SIGINT"; exit 130' INT
trap 'task_run_stop_reason="SIGTERM"; exit 143' TERM
trap 'task_run_stop_reason="SIGHUP"; exit 129' HUP
if [ "${HEX_RVIZ:-false}" = true ] && [ -z "${HEX_RVIZ_CONFIG:-}" ]; then
  export HEX_RVIZ_CONFIG="$RUN/robots_named.rviz"
  python3 "$HERE/prepare_named_rviz.py" --scene "$HEX_SCENE" --output "$HEX_RVIZ_CONFIG" || exit 2
fi
echo "Run: $RUN"
echo "Master: $ROS_MASTER_URI; RViz=${HEX_RVIZ:-false}; Gazebo GUI=${HEX_GAZEBO_GUI:-false}; DISPLAY=$DISPLAY"
echo "Task time limit: ${T:-180}s; automatic scene stop: ${task_run_stop:-disabled}${task_run_stop:+s}"
echo "Commerge descriptor/affinity: $HEX_AFFINITY"
echo "RF model: $HEX_RF_MODEL; OS1 GPU: $HEX_OS1_GPU; Livox Avia/Mid-360: CPU CSV rays"
echo "Simulation speed cap: $HEX_SIM_RTF_MAX x real time (0 = none)"
echo "Log: $RUN/launch.log (Ctrl+C stops this run, including RViz)"
env | grep -E "^(HEX_|DLIM=)" | sort > "$RUN/scene_profile_env.txt"
printf 'DISPLAY=%s\nROS_MASTER_URI=%s\nGAZEBO_MASTER_URI=%s\nTASK_TIME_LIMIT_S=%s\nSTOP_SIM_TIME_S=%s\n' \
  "$DISPLAY" "$ROS_MASTER_URI" "$GAZEBO_MASTER_URI" "${T:-180}" "${task_run_stop:-disabled}" > "$RUN/runtime_env.txt"
# Mine/Fortress wrappers use their own shared display.rviz, not this suffix.
case "$HEX_SCENE" in
  tunnel|indoor) export HEX_RVIZ_SUFFIX="_$HEX_SCENE" ;;
  *) export HEX_RVIZ_SUFFIX="" ;;
esac
# GPU rendering of Gazebo sensors through VirtualGL's EGL back end.
VGL=(); [ "${HEX_VGL:-1}" = 1 ] && [ -x /opt/VirtualGL/bin/vglrun ] && VGL=(/opt/VirtualGL/bin/vglrun -d egl)

# Detach from terminal signals; the EXIT trap tracks all child sessions by run ID.
setsid "${VGL[@]}" roslaunch --port="$P" sspp_campus campus_three.launch log_dir:="$RUN" \
  task_time_limit_s:="${T:-180}" task_distance_limit_m:="${DLIM:-150}" gazebo_gui:="${HEX_GAZEBO_GUI:-false}" \
  single_rviz:="${HEX_RVIZ:-false}" gazebo_seed:="$((10#$HEX_GAZEBO_SEED))" 9>&- > "$RUN/launch.log" 2>&1 &
LAUNCH=$!
if [ "${HEX_REG_LOG:-1}" != 0 ] && [ "${HEX_INDEPENDENT_RSSI:-false}" != true ]; then
  echo "Registration: requests / approvals / numeric rejections / map success -> $RUN/registration.log"
  setsid python3 -u "$HERE/registration_watch.py" "$RUN" --follow \
    --parent-pid "$$" --output "$RUN/registration.log" 9>&- &
  REG_WATCH=$!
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
if [ "$HEX_SIM_RTF_MAX" != 0 ]; then
  python3 "$HERE/set_sim_rtf.py" "$HEX_SIM_RTF_MAX" 9>&- > "$RUN/sim_rtf.log" 2>&1 &
fi
if [ "${HEX_COMPARE_LOCAL_GRAPH:-false}" = true ]; then
  if [ "${HEX_MTARE_COOPERATIVE:-false}" != true ]; then
    echo 'HEX_COMPARE_LOCAL_GRAPH requires cooperative mode.' >&2; exit 2
  fi
  echo "Read-only local graph comparison: ${HEX_COMPARE_ROBOT:-robot2} -> $RUN"
  setsid python3 -u "$HERE/compare_local_graphs.py" 9>&- > "$RUN/compare_local_graphs.log" 2>&1 &
  COMPARE=$!
fi
if [ "${HEX_MTARE_COOPERATIVE:-false}" = true ] && [ "${HEX_COOP_LOG:-1}" != 0 ]; then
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
