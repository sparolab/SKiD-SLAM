# skid_muitare: baseline MUI-TARE (re-implemented)

MUI-TARE (Yan, Che, Li, et al., "MUI-TARE: Cooperative Multi-Agent Exploration with Unknown Initial Position",
IEEE RA-L 2023) has no public code. This package is a re-implementation from the paper; every result made with it is
named "MUI-TARE (re-implemented)". Where the RA-L text is silent, what is done here is listed below as ours.

State of this package: the merge stage (Sec. IV-A/B, Alg. 1, Eq. 1-3: matched sequence, inner connection, active
merge) and the planner after the merge (Sec. IV-C, Alg. 2, Eq. 4), built and tested without a simulator. Runs: `../README.md`.

## Parts

| Part | Where | From |
|---|---|---|
| TARE on each ground robot | package `tare_team` = upstream `tare_planner` at 4450059 + `patches/tare_team.patch` | upstream's source; the patch adds the team topics below and nothing else to the planning |
| Robot's side of the team | `scripts/muitare_agent.py` | ours |
| Server: sub-map's cells and roadmap, D' | `src/skid_muitare/submap.py`, `team.py` | paper: one global planner per sub-map over its subspaces and keypose graph; how two robots' grids and roadmaps become one: ours |
| Server: min-max routing (Eq. 4) | `src/minmax_vrp.cpp` (or-tools routing, the library upstream TARE bundles) | paper: "heuristic methods", no software named; set up as public M-TARE sets up its routing |
| What each robot is told | `src/skid_muitare/plan.py`, `scripts/muitare_server.py` | Alg. 2 lines 3-6; the rules without the server: ours |
| Merge stage on the server | `scripts/muitare_merge.py`, `src/skid_muitare/merge/stage.py` | Alg. 1; how it sits on this environment's keyframes and scans: ours |
| Matched sequence between two robots | `src/skid_muitare/merge/sequence.py` over `thirdparty/Commerge` (sparolab/Commerge at 9a9e354, `python/commerge/baselines/automerge.py`) | the paper takes AutoMerge's sequence matching; AutoMerge's code is not used here: this is Commerge's public re-implementation of that selection, on this environment's place descriptor (R-SOLiD) instead of AutoMerge's |
| Inner connection, distance, gain (Eq. 1-3) | `src/skid_muitare/merge/inner_connection.py` | the RA-L equations with the constants its footnotes give (eps of Eq. 1; C_t, eps of Eq. 3); the others: ours (table below) |
| IsMatchValid, the gate before the merge, removed overlaps | `src/skid_muitare/merge/coordinator.py` | Alg. 1 lines 3-13; the rules where it is silent: ours |
| ActiveMerge | `src/skid_muitare/merge/active_merge.py`, `trajectory.py` | the paper's two phases (back to the overlap by A* on the agent's own path, then A_dist frame viewpoints of the other robot, the closest first); radii and the two time limits: ours |
| Registration of the overlap | `src/skid_muitare/merge/register.py` -> `skid_kiss_register --dense` of this environment | this environment's (KISS-Matcher, then small_gicp both ways, with its own checks); the paper registers with AutoMerge's back end |

## What the patch adds to TARE (`tare_team`)

With no team input the planner is upstream's. In its own namespace:

| Topic | Type | Meaning |
|---|---|---|
| `team_route` (in) | `nav_msgs/Path` | the server's route in the robot's own frame: each pose a point, `orientation.x = 1` a cell to visit, `0` a point on the way. It takes the place of the planner's own tour (the global path); the local planner joins its path to it as upstream does. `frame_id "hold"`: the team has cells left, the robot does not go home. Empty: no route |
| `team_not_mine` (in) | `nav_msgs/Path` | positions whose cells are a teammate's (covered by it, on its route, or around it with its local planner at work). While listed: out of the own tour, and the local planner leaves their viewpoints, also those it selected before (upstream's reuse of earlier viewpoints does not look at the cell). The cell's own status is still updated from what the robot sees (it can become covered when the robot sees all of it on its way); only upstream's rule "no viewpoint selected in it, so covered once the robot has left" is off for it, since none is selected because of the list. Nothing is marked for good |
| `team_cells_exploring`, `team_cells_covered` (out) | point cloud | the planner's own exploring / covered cells: centre, intensity = cell index. A cell around the robot in which the local planner selects no viewpoint (upstream's "almost covered", set covered when the robot leaves) is told as covered from then on; a viewpoint selected in it later takes that back |
| `team_cells_local` (out) | point cloud | the exploring cells around the robot that have viewpoints: the local planner has them, and upstream's own tour leaves them out |
| `team_cells_connection` (out) | point cloud | for each exploring cell the own tour could go to: its point on the roadmap, by the rule of upstream's `SolveGlobalTSP` |

Parameter `team_hold_s` (10 s): after that long without a message of the server, route and list are dropped and the
planner plans alone.

## Decisions that are ours

- TARE runs on the robots, not on the server: the paper's server holds each agent's local planner; here the server
  holds the global planner only, and what crosses the link is small (cells, roadmap, route).
- LiDAR: the ANYmal's looks only forward (Avia, 70.4 x 77.2 deg), the same for every method; upstream TARE was made for
  one that looks all round. TARE takes what no scan has shown as free, so it can set the ANYmal a goal inside a building
  that it has seen from one side only (seen with M-TARE, whose planner has the same rule: `../skid_mtare/README.md`). In
  the one run looked at (Campus, 400 s) MUI-TARE set none. Nothing is changed for it.
- Cells are TARE's of upstream's `campus.yaml` etc. (9.6 x 9.6 x 3 m in campus), not the paper's 10 x 10 x 5 m.
- Sub-map lattice: the first member's cells; another member's cell belongs to the subspace that holds its centre.
  A subspace is covered if any member reports it covered, else exploring if any reports it exploring.
- Roadmaps are joined by edges between nodes of different members within 1.0 m in the plane and 1.0 m in height
  (TARE's own node spacing and vertical threshold). The server cannot check such an edge against obstacles. Each
  use of one by a route is counted and its position logged.
- Targets of the routing problem: every exploring subspace with a roadmap point some heard member can reach,
  except those around a robot whose local planner has them (`team_cells_local`): TARE's own tour leaves such cells
  to the local path, and so do the routes, for every robot. Such a cell is a target once that robot has left it
  exploring behind, or once it has no viewpoint left (upstream tours a cell without viewpoints from the second
  visit on; here it is a target at once). A subspace nobody reaches is on no route and stays with its holder.
- A robot Eq. 4 gives no cell does not go home while a route has targets or a teammate's local planner still has
  cells ("hold"). Its own local cells do not hold it: upstream's way of ending them (leaving) must stay possible.
- One member's "covered" covers a subspace for the team, also when it comes from that member's TARE finding no
  viewpoint there (a place it cannot stand in may be reachable for a teammate from another side).
- Which robot carries the server: `SKID_BASELINE_TEAM_SERVER`, default the first robot of the team (robot1, the
  Scout). It then runs, beside its own TARE, the server's cycle once per second: the shortest paths on the joined
  roadmap and up to 500 ms of routing search per sub-map on one core. The other baselines have no such load on a
  robot; the run's log has each cycle's solve time (`solve_ms`), and the table's notes give its median and maximum.
- A robot not heard for 10 s is no start and is told nothing; what it last told stays in the sub-map. A robot that
  does not hear the server for 10 s plans alone, as upstream TARE.
- Routing search: 500 ms per problem (one problem per sub-map and second). Against the exact routes of 60 small
  problems the program was longer in 2-3 at 80 ms (M-TARE's limit), in none at 500 ms and 1000 ms.
- The drone is not in the team (GBPlanner 3 alone), as for the other ground baselines.

Merge stage:

- Where it runs: on the server's robot, on what every robot's merge node of this environment broadcasts anyway
  (keyframes once a second with their pose in the robot's own map and their R-SOLiD descriptor) and on the scans it
  asks them for. This environment's own merge runs beside it, as in every run; the scans MUI-TARE asks for travel
  over the same link (their count is in the log).
- Keyframes: one per metre of path is kept (`spacing_m`), the newest 512 per robot (the robots keep that many
  scans). L of Eq. 1 is the number of matched keyframes of the sequence, so one keyframe of overlap is 1 m of path.
- F of Eq. 1: the R-SOLiD descriptors of the matched keyframes, each L2-normalised (ours; the selection's cosine
  affinity measures them so), concatenated as in the paper: the squared distance is the sum over the sequence's
  pairs.
- With C_w and w_thresh as chosen (table), w is in effect a measure of the overlap's length: the sum of the
  descriptor distances of matched keyframes (at most 2 each) is small against C_w = 554.5, and w reaches w_thresh at
  21 matched keyframes for any distance a matched pair can have (at 20 only below 3.5e-6 per keyframe). The paper
  says the same of a correct match ("close to zero").
- Eq. 2: A_dist = L_thresh - L_t, the number of the other robot's frame viewpoints (keyframes, 1 m apart) still to
  visit, each L from Eq. 1 with equal descriptors. The last line of Eq. 2 as printed has the square root of
  1 / (2 ln w), which is not real for w < 1, and its two terms in the opposite order of the line before it; we read
  it as a misprint of sqrt(C_w) (sqrt(-1 / (2 ln w_thresh)) - sqrt(-1 / (2 ln w_t))). A part of a frame viewpoint
  counts as one; after them the agent goes on, with A_dist from the w it has then, until the merge or Eq. 3 ends it.
- Eq. 3: t in seconds of the run's clock (the paper names no unit), t0 = the moment the agent is back at the overlap
  and starts to extend it (our reading). With C_t = 2, G is about (2 + rise of w) / t, so its threshold is a time budget: 120 s
  without a rise of w, 5 % more per 0.1 of rise. It also ends an ActiveMerge whose w has reached w_thresh while no
  registration of the overlap was accepted (the overlap is then kept as verified, not removed).
- Which robot ActiveMerge drives: the one with the shorter way along its own path to the overlap. Its TARE keeps
  planning; only its waypoint is replaced (`muitare_agent`). The other robot explores on.
- Which of the selection's regions is the overlap: Commerge's baseline returns several regions and ranks them by a
  score of its own (mean similarity and area), made for whole recorded sequences. Here every region's matched
  sequence (the longest chain of the baseline's own matches inside it, at most 2 unmatched keyframes apart and 2
  keyframes off a unit-slope line) is taken, also for the query in reverse order, and the one with the highest w
  of Eq. 1 is the overlap. With the baseline's own first region, two histories of 512 keyframes that share 30 m,
  60 m or 300 m gave a chain of 2 keyframes elsewhere and missed the overlap (`test/merge/test_sequence.py`).
- Two histories without a common place still give chance sequences of 3 to 9 keyframes in the tests' synthetic
  descriptors (w below 0.04). They are valid for Alg. 1 (3 keyframes at least), so their scans are asked for and
  registered; the registration's checks are what refuses them. How often this happens with R-SOLiD in a scene is
  not known before a run; the log counts selections, scans and bytes.
- Registration: for every new valid sequence the scans of its region (at most 10 keyframes per robot, as this
  environment's registration joins) are asked for, joined per robot in the frame of the sequence's last matched
  keyframe, and registered by this environment's program. Acceptance checks, all this environment's, none ours:
  200 points per side, share of source points within 0.5 m of the target >= 0.08, GICP both ways with 100 inliers,
  closure <= 0.5 m and 0.1 rad, error per inlier <= 0.5. Not applied: this environment's radio-level gates, its
  pool and join rule, its graph check and PCM; MUI-TARE's own gate (w >= w_thresh, Alg. 1) stands in their place.
- A registration that the program refuses gives no transform, also not a rough one for ActiveMerge.
- The merge's transform (robot a's map <- robot b's map, height included) is given out once, when w >= w_thresh and
  the registration of that sequence is accepted, and is not refined afterwards.
- The keyframe poses this environment broadcasts may hold the correction of a robot's own loops, while its TARE plans
  in the odometry's frame without it: the two differ by that correction, and nothing here removes the difference.
- An overlap whose ActiveMerge ends without the merge (gain below its threshold, no way back within its time limit,
  no frame viewpoint left) is removed: a
  sequence with half of its pairs inside it is no longer valid (Alg. 1 line 5).
- Three robots and more: pairs are handled one by one; a pair already in one sub-map (also over a third robot) is
  not matched again.
- k-means of the selection: the image has no scikit-learn; the same clustering in numpy (k-means++ seeding, Lloyd)
  with a fixed seed stands in for it.

## Constants of the planner after the merge

None was chosen by an exploration result. Both tables are frozen (with the hash of this file) before the first
counted run.

| Constant | Value | Where | Source |
|---|---|---|---|
| Cell size | the scene file's (campus: 9.6 x 9.6 x 3.0 m) | upstream `config/<scene>.yaml` | upstream TARE |
| TARE's thresholds and speeds | the scene file's | upstream `config/<scene>.yaml` | upstream TARE |
| Server cycle | 1 s | `muitare_server.py` `~period_s` | TARE's own planning cycle (1 Hz); Alg. 2 runs every cycle |
| Hold without the other side (T_hold) | 10 s | `team_hold_s` (robot), `~hold_s` (server) | ours |
| Roadmap sent every | 5 s | `muitare_agent.py` `~roadmap_period_s` | ours (transport; cells go every cycle) |
| Roadmap join distance | 1.0 m plane, 1.0 m height | `submap.py` `JOIN_XY_M`, `JOIN_Z_M` | TARE's `kAddNodeMinDist`, `kAddEdgeVerticalThreshold`; their use for joining is ours |
| Routing first solution / search | parallel cheapest insertion / guided local search | `minmax_vrp.cpp` | public M-TARE's routing set-up |
| Routing span cost coefficient | 100 | `minmax_vrp.cpp` | public M-TARE's routing set-up |
| Routing time limit | 500 ms | `solver.py` `LIMIT_MS` | ours: against exact routes of 60 small problems longer in 2-3 at 80 ms (M-TARE's limit), 0 at 500 ms and at 1000 ms |
| Routing cost unit | 0.1 m | `minmax_vrp.cpp` | ours (the library takes whole numbers) |

## Constants of the merge stage

The RA-L text gives eps of Eq. 1 (footnote 1) and C_t, eps of Eq. 3 (footnote 2); it gives no value for C_w, for
w_thresh or for the threshold of G, and no unit for t. None below was chosen by an exploration result.

| Constant | Value | Where | Source |
|---|---|---|---|
| eps (Eq. 1) | 1e-4 | `inner_connection.py` `ConnectionParams` | the paper, footnote 1 |
| w_thresh (Eq. 1, 2) | 0.5 | `ConnectionParams` | ours, from the paper's Fig. 5: W = 0.25 no correct transform, 0.38 a short, unstable overlap, 0.51 a long, stable one |
| C_w (Eq. 1, 2) | 2 x 20^2 x ln 2 = 554.5 | `ConnectionParams` | ours: L_thresh = 20 matched keyframes (20 m) of equal descriptors give w_thresh; then 14 keyframes give 0.24 and 17 give 0.38, near the figure. With real descriptors the threshold is reached at 21 |
| C_t, eps (Eq. 3) | 2, 1e-4 | `ConnectionParams` | the paper, footnote 2 |
| Threshold of G (Eq. 3) | C_t / 120 s = 0.0167 per s | `ConnectionParams.gain_budget_s` | ours, a time budget: without a rise of w ActiveMerge ends 120 s after the agent started to extend the overlap. 20 frame viewpoints (20 m, the most Eq. 2 asks for) take 40 s at 0.5 m/s, the speed of the slower ground robot in the campus profile (`SKID_R2_MAX_SPEED`); three times that. One value for every scene, as the paper's constants |
| t of Eq. 3 | seconds of the run's clock | `active_merge.py` | ours (the paper names no unit) |
| Keyframe spacing | 1.0 m | `OnlineParams.spacing_m`, `ActiveMergeParams.keyframe_spacing_m` | ours; this environment makes a keyframe every second |
| Keyframe history | 512 per robot, 24 more while a selection is on its way | `OnlineParams` | this environment's scan cache (512 keyframes): an older keyframe has no scan |
| Selection period | 5 s | `muitare_merge.py` `~period_s` | this environment's own selection (every 5 keyframes, one per second). One selection of two full histories took 0.6 to 0.9 s on one desktop core |
| Sequence: shortest, gap, line tolerance | 3, 2, 2 keyframes | `OnlineParams` | ours (IsMatchValid's length; the paper gives none) |
| Sequence selection parameters | contrast_r 50, vmin 0.8, vmax 1.2, r_window 10, ratio 0.8, n_clusters 5, ransac_iters 100, padding 20 | `OnlineParams` | Commerge's AutoMerge baseline, its defaults |
| ... of them changed | ds 10, min_area 1 | `OnlineParams` | ours: the baseline's defaults are for whole recorded sequences; with 512 keyframes at 1 m they would find nothing |
| Scans per robot and registration | 10 | `OnlineParams.max_region_keyframes` | this environment's registration (`dense_keyframes`) |
| Points used by the two-way check | at least 3.0 m from their sensor | `stage.py` `MIN_RANGE_M` | this environment's (`min_range_m`) |
| Own scans thinned to | 0.5 m voxels | `muitare_merge.py` `LINK_VOXEL_M` | this environment's thinning of a scan that crosses the link (the other robots' scans arrive so) |
| Wait for a scan | 15 s | `stage.py` `scan_timeout_s` | this environment's (`scan_timeout_s`) |
| Registration checks | see "Decisions" | `skid_kiss_register --dense` | this environment's, unchanged |
| Registration process replaced after | 100 calls | `register.py` `RESTART` | this environment's (`restart`) |
| Removed overlap: share of pairs | 0.5 | `CoordinatorParams.removed_fraction` | ours |
| Same overlap radius | 10 m | `CoordinatorParams.same_overlap_radius_m` | ours |
| ActiveMerge: path graph link, in the overlap, point reached, key pose visited | 2.0, 3.0, 1.5, 2.0 m | `ActiveMergeParams` | ours (2 to 3 keyframe spacings) |
| ActiveMerge: waypoint ahead | 3.0 m | `ActiveMergeParams.waypoint_lookahead_m` | ours |
| ActiveMerge: time limits (way back, no frame viewpoint left) | 180 s, 30 s | `ActiveMergeParams` | ours (the paper has none; Eq. 3 starts when the agent is back at the overlap: our reading of the sentence under it) |
| ActiveMerge word not heard: robot back to TARE after | 10 s | `muitare_agent.py` `~hold_s` (= T_hold) | ours |

## Safety fix that is not in the paper: a cell a robot cannot get to

The paper's server knows a cell as reachable when the roadmap has a way to it (D' by A*), and names no word from a
robot's navigation back to the server. Without one, a cell with a way on the roadmap that a robot's navigation
cannot get to stays on that robot's route for the rest of the run, with `hold` keeping the robot from ending.

`SKID_BASELINE_TEAM_CELL_BLOCK=on|off` (default on):

- The verdict is the navigation's, in the environment's two words, with no time or distance of this package: (1) a
  new disc the ART adapter adds to TARE's no-go areas (`SKID_ART_TARE_BLOCK`), (2) the adapter's state `UNREACHABLE`
  with a goal inside a disc that is already there (for such a goal the adapter adds no disc). For (2) also: TARE's
  own latest waypoint lies in a disc, and TARE has given two waypoints since this cell became the route's first.
- Either one, while the server's route is what the planner follows (a plan within `team_hold_s`, a cell on it, no
  ActiveMerge drive), makes the helper keep the route's first cell (its subspace's centre, `TeamPlan.route_cell_centre`)
  for the rest of the run and send the list with every state (`AgentState.blocked`).
- The server never puts such a cell on that robot's route, also not behind another cell (the routing program takes
  the pairs robot / cell). Another member that reaches it may be given it. Blocked for every member that reaches it,
  it counts as unreachable and holds nobody. The robot that blocked it has it in its "not yours" list, so its own
  TARE leaves it out as well.
- Counted per robot and cell by `scripts/muitare_merge_report.py <run folder>`, each act with what the planner and
  the navigation held then.

Named limits: a robot whose navigation gives no such verdict (the Scout with the stack's local planner) never blocks
a cell. The adapter itself is unchanged (TARE, M-TARE and the other planners' runs share it): with TARE's waypoint
pushed out to 8 m (`kExtendWayPoint`) a disc lies round a point that is not on TARE's path, and a goal inside an old
disc is not reported by the adapter again; case (2) above is this package's reading of that silence. Which cell the
navigation failed on is taken to be the route's first; the records beside each act show whether TARE's waypoint came
from the route or from a local viewpoint.

## Messages and link

`/<robot>/skid/out/muitare_state_to_<server>` (`AgentState`, once per planning cycle; the roadmap every 5 s) and
`/<server>/skid/out/muitare_plan_to_<robot>` (`TeamPlan`, 1 Hz). With `SKID_BASELINE_TEAM_LINK=relay` the other side
reads them behind `skid_link_relay`; `ideal` reads them directly (the paper assumes communication). The server's own
robot uses `/<server>/muitare/{state,plan}`.

Merge stage: `/<server>/skid/out/muitare_active_to_<robot>` (`ActiveMerge`, 1 Hz: whether the robot is driven, and
its waypoint), the same way; the server's own robot: `/<server>/muitare/active`. Keyframes and scans are this
environment's own link records (`src/skid_muitare/merge/wire.py`): keyframes are read where the server's robot hears
them, a scan is asked for with the record the robots' merge nodes answer (`scan_req_to_<robot>`) and comes back as
theirs (`scan_resp_to_<server>`). With `ideal` the server reads a robot's side directly. The server's own robot's
scans come from its keyframe node. The merge goes to the server above as `/<server>/muitare/merge`
(`geometry_msgs/TransformStamped`, frame = robot a, child = robot b).

## Logs

- `<log_dir>/muitare_server.jsonl`: per sub-map and cycle: members, who is heard, exploring / targets / unreachable,
  longest and summed route, join edges (present, used, positions), `solve_ms` (joining and routing), cells per robot,
  how many cells changed their robot since the last cycle, solver failures, the cells blocked per member (centres
  in the sub-map frame) and how many unreachable cells have a way but are blocked for all who have it.
- `<log_dir>/<robot>_muitare_agent.jsonl`: per plan received: its age, cells, list length, hold, and beside it the
  robot's position, the route's first cell and first two points, TARE's waypoint and lookahead point, the
  navigation's state, goal and reason, whether that goal and the waypoint lie in a no-go disc, the number of discs and
  of blocked cells; per start and end of an ActiveMerge drive: time, why; per verdict of the navigation (`disc`,
  `goal_in_disc`): the disc, the cell blocked or why none, and the same fields beside it.
- `<log_dir>/muitare_merge.jsonl`: per selection: pair, L, descriptor distance, w, valid or why not, history sizes,
  scans asked; per registration: accepted, the program's numbers, missing scans, points, seconds, what the gate did
  with it; the merge with its transform; ActiveMerge's events (assigned robot and distances, states, gain, end and
  why); every 5 s the counts (keyframes, scans asked / here / missing, bytes of scans that came over the link,
  registration calls and failures, selections with their summed and longest time).
  `scripts/muitare_merge_report.py <run folder>` counts it: sequences by length, registrations by their end, every
  ActiveMerge with the robot it drove, its seconds and its end (merged, budget of Eq. 3, no way back in time, no
  frame viewpoint left), the merges.
- `<log_dir>/<robot>_exploration_end.jsonl` (skid_tare): when the planner ended its exploration.
- `<log_dir>/<robot>_planner_cycle.jsonl` (skid_tare): once a second, the size of the planner's uncovered surface and
  frontier points, of its selected-viewpoint cloud and of the cells on its global route, each with its age.

## Checks

| Test | What |
|---|---|
| `test/test_submap.py` | A is given a cell only B has seen (route over one join edge, B told it is not its own); every exploring subspace on exactly one route or named unreachable; roadmaps that do not meet; coverage of one counts for all; a robot without a cell waits; a cell around a robot whose local planner has it is on nobody's route, the teammate that also holds it is told so and stays; a member not heard |
| `test/test_team.py` | nothing before a merge; chain of merges; silent member; solver without answer; owner changes counted; topic names of both sides meet; the launch file; the names of the ActiveMerge word and of this environment's keyframe and scan records for both links; TARE's waypoint reaches the robot only through the helper; `robot.launch` includes `muitare.launch` only with `SKID_BASELINE_TEAM=muitare`; a cell blocked for one robot goes to the other; blocked for both it is unreachable and holds nobody; a recorded sequence (two discs, then UNREACHABLE on a goal inside the second) step by step; what blocks no cell; the report |
| `test/test_minmax_vrp.py` | or-tools program against exact routes on 60 small problems; a missing way is not taken; a cell one robot must not have is on no route of it, 30 problems against the exact routes under the same rule |
| `test/planner.test` | one `tare_team` planner on stand-in inputs with the test as server: cells around the robot with viewpoints are told as local; route becomes the global path; a route to a cell around the robot does not stop the local planner; listed cells are left while listed and come back after the hold; no end of exploration under hold; end when nothing is left; while ActiveMerge drives the robot the server's waypoint goes out in the place of TARE's, which keeps planning, and TARE's comes back on release and when the server is not heard for T_hold; a new no-go disc while a route is in force: the helper tells the route's first cell as blocked and writes the act |
| `test/end_rule.test` | `SKID_TARE_END` in three `tare_team` planners, each alone in a closed room with nothing to explore, on a clock ten times faster than the wall's: upstream's rule ends the exploration within the first cycles, `never` does not in more than 350 s, `guard` ends it 300 s after the start |
| `test/server.test` | server and two helpers as nodes with the test as the two planners and the merge: nothing before the merge; robot1's route ends at the cell only robot2 has seen; robot2's list and route in its own frame |
| `test/test_merge_library.py` -> `test/merge/` | Eq. 1-3; path graph and follower; ActiveMerge's states and ends; the coordinator's gate, removed overlaps, three robots; the selection on a synthetic corridor (Commerge's baseline must be there: no skip); the stage without ROS (merge of a long overlap with the transform between the two maps, ActiveMerge on a short one, refused registration, scans given up); the link records |
| `test/test_register_program.py` | this environment's program behind this package's pipes: one scene in two frames gives target <- source, two places are refused, too few points are refused and the program goes on. Needs the program (`SKID_KISS_REGISTER`, or beside the environment's merge node) |
| `test/merge.test` | the stage as a node between two stand-in robots (ideal link, stand-in registration with the same pipes): short overlap -> scans over the link records and from the own keyframe node with every identity field -> ActiveMerge word to the nearer robot -> the sequence grows -> the merge's transform; nothing asked after the merge |

Not checked yet in a full run (`../README.md`): two planners driving in a team; how a robot drives when a route (one cycle old)
names a cell around it (the stand-in robot of `planner.test` does not move); the merge stage on real keyframes and
scans (whether R-SOLiD sequences of two robots are found in a scene, how long a registration of joined scans takes
on the server's robot, how a robot drives under ActiveMerge, whether it can visit the frame viewpoints inside the
120 s of Eq. 3 and get back inside 180 s, how many chance sequences there are and what their scans cost); the link
relay with the three new names.

## Viewpoint height in the mine: a value of ours

In the mine the planner reads upstream's `tunnel.yaml` with one value changed: `kUseTerrainHeight: true`, the file says
false (`SKID_TARE_TERRAIN_HEIGHT`; the file itself is not touched). This is a mixed setting, ours and not the authors'.

- **Why.** With false a candidate viewpoint keeps the height the robot had when that part of the planner's grid came into
  reach, and never follows the floor. The mine's floor rises: 13 to 19 m ahead of the Scout's start the viewpoints lie 0.1 to
  0.3 m below it (computed from the scans of a run). With true each viewpoint stands above the terrain map, as in the authors' own
  files `campus.yaml` and `garage.yaml`.
- **Why not `garage.yaml` as it is.** Neighbouring viewpoints connect only when their heights differ by less than 0.25 m
  (`kConnectivityHeightDiffThr`, the same in all three files). At its spacing of 1.2 m that is about 12 deg of slope, at the 0.6 m
  of `tunnel.yaml` about 22 deg. Share of the mine's ground within 2 m of a viewpoint that is connected to the start:

| Ground up to | `tunnel.yaml`, terrain height on (used) | `garage.yaml` |
|---|---|---|
| 15 deg | 100 % | 98 % |
| 20 deg | 100 % | 75 % |
| 30 deg | 73 % | 55 % |

  Computed from the mine's mesh for a map that is seen completely, without a run. `tunnel.yaml` as it is has no such number:
  its viewpoints do not follow the floor.
- **Decided before any run with it**, and not changed by what the runs show. `SKID_TARE_TERRAIN_HEIGHT=false` is the file as
  it is. Every other scene keeps its file's value.

## TARE's waypoint and a goal planner

`SKID_TARE_EXTEND_WAYPOINT=auto|true|false` (unset = upstream's file, true) acts on MUI-TARE's
planners: `auto` gives a robot on ART the lookahead point itself instead of the point pushed out to
8 m, and leaves the Scout upstream's value. Reason, what is known and the sentence for the comparison:
`../skid_tare/README.md`. `<log_dir>/<robot>_lookahead.jsonl` records the lookahead point and the waypoint once a second.

## When a planner of the team ends its exploration

For the time it plans alone, each robot's planner ends its exploration by M-TARE's rule: no cell to explore and no selected
viewpoint in a cycle, 300 s after its start at the earliest, and taken back when this no longer holds. The method's profiles set
this with `SKID_TARE_END=guard`; it is our choice and to be named in a comparison. TARE's own rule, `SKID_TARE_END=upstream`, may
end 5 s after the start and is never taken back; with it the Scout often stays at its start ([known issue](../../docs/KNOWN_ISSUES.md#mui-tare-with-tares-own-end-rule-the-scout-stops-after-5-s)). A route
of the server with the word "hold" keeps a planner from going home. The values, and the block in `patches/tare_team.patch`:
`../skid_tare/README.md`, `SKID_TARE_END`.
