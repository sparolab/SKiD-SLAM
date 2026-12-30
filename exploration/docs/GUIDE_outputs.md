# Outputs guide (SKiD-SLAM++ exploration)

[← exploration README](../README.md)

Each run writes one folder, `anchor_run_XXXXXX/` in the Gazebo scenes and `hercules_run_XXXXXX/` in town and city. It lies in `SKID_OUTPUTS` (default `~/skid_slam_data/outputs`), which is `/skidpp_outputs` in the container.
The file `LAST_RUN_43` there (town and city: `LAST_RUN_HERCULES`) holds the path of the latest run; `./skid eval` without a name uses it. 43 is the port slot, `SKID_SLOT`.

For town and city the simulator writes a folder of its own into `~/.cache/skid-hercules/<user number>` (`HERC_OUT`), with [its logs](../envs/hercules/sim/README.md#interface-of-launchsh). The files that an evaluation needs are copied into the run folder.

First files to look at: `exit_reason.txt`, `launch.log`, and what `./skid eval` prints ([judging a run](../evaluation/README.md)).

## Viewing a run

In the Gazebo scenes the run records `skid.rrd` for [Rerun](https://rerun.io): a team map placed by the merge of one robot, the map of each robot with its planner graph and frontiers, a view that follows each robot, and plots of radio level and events.
Open it on the host with a viewer of the same version as the logger (0.46.1); the viewer needs a GPU:

```bash
uv venv --python 3.12 <venv>
uv pip install --python <venv>/bin/python rerun-sdk==0.46.1
<venv>/bin/rerun <outputs>/anchor_run_XXXXXX/skid.rrd      # a recording, finished or still growing
```

The first run of a scene converts its mesh for the viewer once, which takes a few minutes and about 20 GB of memory. `./skid run campus SKID_RERUN=false` skips the recording.
Layout and live streaming: [`skid_rerun/README.md`](../ros1/skid_rerun/README.md).

## Run folder

Files are JSON lines (`.jsonl`) unless the table says otherwise. Times in them are simulated times, not times since the start of the run.

| File | Content |
|---|---|
| `scene_profile_env.txt`, `runtime_env.txt` | every `SKID_*` setting and the ports of the run, as launched. In town and city `SKID_GAZEBO_SEED` is not the seed of the simulator: that is `seed` in `hub.json` |
| `hub.json` | town and city: the whole configuration of the simulator |
| `robot_distances.csv`, `robot_distances.json` | town and city: distances between the robots, which can pass through each other in this simulator |
| `exit_reason.txt` | why and at which simulated time the run ended, and the simulated time of its start (`run_start_sim_s`: every robot in the simulator, the ANYmal standing) |
| `launch.log` | output of roslaunch and of the nodes |
| `ros_logs/` | every node's log |
| `registration.log` | does not count anything: its counters stay at zero with the merge program of this repository. The registrations are the `guided_registration` lines of `skid_merge/events_robot<n>.jsonl` |
| `skid_merge/events_robot<n>.jsonl` | merge events of each robot: candidates, verdicts, joins, keyframes. `guided_registration`: one registration in the dense check, with what it was judged by and `reason` ([how](GUIDE_config.md#how-a-registration-between-robots-is-judged)); `proposal_dropped`: how many matches with a teammate were not tried so far, because it was not near by its radio level (`not_close`) or the places lay too far back on the way (`old_keyframes`), at most one line per pair in 60 s |
| `skid_intra/intra_robot<n>.jsonl` | intra-robot loop closing: every candidate and verdict; an accepted loop also has its rotation against the raw odometry, `turn_vs_odom_deg` [roll, pitch, yaw] and `tilt_vs_odom_deg` (logging only). `ms`: time of the registration, `since_came_ms`: since the keyframe came, `waiting`: keyframes behind it; `unanswered`: registrations so far for which the registration process gave no answer (should be 0); `candidate_given_up`: a place that was not registered because a newer keyframe had one |
| `skid_merge/fusion_robot<n>.jsonl` | the robot-frame graph after each optimisation (`frames`: this robot and the robots that registrations tie to it, directly or through others; `edges`: every estimate in the graph, also those of robots not tied to it yet); `pcm`: a registration given to PCM; `cross_dropped`: a registration between joined robots not given to PCM (`reason`: `graph_chi2` = Commerge++ rejected it against its graph, `no_verdict` = no verdict came) |
| `coop_cbba_robot<n>.jsonl` | auctions: bids, assignments, give-backs, phases, meetings; `dropped_groups` (log only): the frontier groups left out before an auction, `small_gain` or `few_cells`, with size, place (robot's own frame) and way, the largest first and at most 60, beside the full number per reason and the number of frontier cells without a way |
| `coop_status_robot<n>.jsonl` | cooperative steering status, and the planner's [local navigation](#local-navigation-of-gbplanner) |
| `link_log.csv`, `link_state.csv`, `link_drops.csv` | the robot-to-robot link: log, link state, dropped messages. With `SKID_COOP_ASK_MISSING=on` map and terrain go as `coop_parts`, requests and confirmations as `coop_ask_to_robot<n>`, answers as `coop_piece_to_robot<n>` |
| `robot<n>_rssi_inlet.jsonl` | RSSI rendezvous decisions; with `SKID_RSSI_ADAPTIVE=on` also the [weights of the radio guidance](#weights-of-the-radio-guidance) |
| `gt_lio_diag.jsonl` | simulator pose and odometry of each robot over time (evaluation only) |
| `robot2_art_nav.jsonl` | the robot that ART guides (ANYmal, Go2): goals, every [answer of ART](#answers-of-art) and what became of it, stops, looks |
| `robot2_start_look_around.jsonl` | the ANYmal's turn before the planners start (with `SKID_ANYMAL_START_LOOK_AROUND=on`): `start_look_around` (`yaw_rate`, `turn_deg`), `start_look_around_done` (`turned_deg`, `duration_s`, `timed_out`) |
| `robot<n>_gbplanner_waypoints.jsonl` | between planner and robot: each `path` of the planner and the points sent on from it (`waypoint`, for the drone `goal`); `no_flyable_point`: the drone waits, with `why`; `body_below_height_band`: the drone is at rest outside its height range, too low or, although the name does not say so, too high. `agl` and `min_agl` tell which; where `agl` is `null` (nothing measured straight below) the next `below_band_climb_*` or `above_band_descent_*` in `robot3_aerial_events.jsonl` does |
| `tbai_falls.jsonl`, `tbai_twist.jsonl`, `tbai_logs/` | ANYmal controller |
| `robot<n>_lio_force.jsonl` | per odometry pose: stamp `t`, mean accelerometer reading `f` since the pose before, its samples `n`, attitude `q` (with `SKID_LIO_FORCE_LOG=on`); `q` applied to `f` of a standing robot points up, the angle to it is the odometry's tilt error. With this log on, `launch.log` gets `EVENT odometry_tilt_over` when that angle, averaged over 2 s, passes 5 degrees, and `EVENT odometry_tilt_back` when it is under 2.5 again: a line for the reader, no program acts on it |
| `robot2_relevel_status.jsonl` | ANYmal re-level correction (with `SKID_R2_RELEVEL=on`) |
| `robot3_aerial_events.jsonl` | drone flight events; with `SKID_AERIAL_ESCAPE_BY_TIME=on` also `stuck` and `stuck_end`; with `SKID_DRONE_NEARBY_GROUND=on` `nearby_ground_on` at the start, and for the way back into the height range `below_band_climb_*` (up), `above_band_descent_*` (down), each `attempt`, `refused`, `started`, `done`, and `height_way_out` (along a path). In the reason of an `attempt`, and of a `refused` that found no way, `range=<lowest>..<highest>;over_top=1`: body heights allowed there, and that something stands below |
| `stuck_times.txt` | with `SKID_AERIAL_ESCAPE_BY_TIME=on`: when, where and how long the drone was stuck, written at the end; first line: whether the run ended that way |
| `robot3_aerial_commands.jsonl` | every set-point and command of the drone (with `SKID_AERIAL_COMMAND_LOG=on`, so in every profile but `campus_basic`), about 100 lines per simulated second |
| `robot3_early_braking.jsonl` | HERCULES, with `SKID_AERIAL_EARLY_BRAKING=on`: per flown path the largest correction and how often the limits held it back |
| `drone_command_sent.jsonl` | HERCULES, with `SKID_AERIAL_COMMAND_LOG=on`: every command as the simulator got it |
| `keyframes/robot<n>.kfdump` | keyframe points and poses |
| `sim_rtf.log` | the simulation speed cap |
| `scan_health.txt` | scans the merge asked for and received, written at the end |
| `fleet4_watch.csv` | town and city: about every 20 s the wall time, the simulated time and the memory of the container |
| `truth.bin`, `state_<robot>.csv`, `truth_subscribers.jsonl`, `map.json` | town and city: true poses at 200 per second, the robots' own poses, who read the ground truth, the map |
| `process_memory.csv` | memory of every process (with `SKID_PROCESS_MEMORY_S=<s>`) |
| `stop.log` | messages of the end of the run (stopping its processes, packing the logs) |
| `skid.rrd` | Rerun recording |

## Weights of the radio guidance

With `SKID_RSSI_ADAPTIVE=on` ([what it does](GUIDE_config.md#weights-that-follow-what-the-radio-guidance-achieves)) every `planner_step` line of `robot<n>_rssi_inlet.jsonl` has the block `step.adaptive`:

| Field | Meaning |
|---|---|
| `on` | the weights act in this step: there is a fresh cue or a fresh estimate of the anchor, and the hold level has never been reached |
| `state`, `judged` | `rising`, `stalled`, `repeating` or `unknown`. `judged` false: less than 12 m driven since the start, the last goal of the local navigation or the last step this rule has called for, or no certain estimate of the anchor, or no level known; the state is then the one before. `unknown`: nothing judged yet, or `on` is false; the weights are then those of `rising` |
| `effect`, `repeat` | what the state was judged from (`null` when not judged) |
| `w_explore`, `w_travel` | the weights of this step while `on` is true; the radio guidance has `step.q` = (1 - `w_explore`) x `step.signal` (1 in the ascent close to the anchor) |
| `level_dbm`, `reached` | the newest level the planner has; whether the hold level has been reached, which ends the weights for good |
| `driven_m`, `since_mark_m` | m driven in all, and since judging began anew |
| `tried` | goals of global steps since the last rise |
| `force_global` | a global step is called for now, by this rule or by the whole-team rule (then `step.whole_team.goto_global` is true) |

Each global step under these weights writes one `planner_global` line, with the state and `w_explore` it was made with, whether one of these two rules had called for it (`forced`), the number of `candidates`, the vertex `chosen`, and in `best` the
eight best candidates: `[vertex, x, y, gain, way along the graph (m), straight way from there to the estimate of the anchor (m), rank]`, places in the robot's own frame.
The rank is (U + `w_travel`) / (1 + `w_travel`), times 0.001 for a place tried before and 0 for one left out; the choice also weighs the time left, so the chosen vertex need not be the first.

## Local navigation of GBPlanner

After a global step GBPlanner holds one goal, a vertex of its global graph, and walks toward it in iterations; each
iteration aims at a point about 10 m along the graph's shortest path. `coop_status_robot<n>.jsonl` has one
`local_nav` line per iteration (distances in 3D, m; `null` = not known):

| Field | Meaning |
|---|---|
| `robot`, `goal`, `straight_m` | robot and goal position, straight distance between them |
| `why` | who set the goal: `coop_target` (forced toward the region target), `gate_fallback` (the frontier nearest a refused target), `planner` (its own frontier), `rssi`, `homing`, `external` |
| `set_s`, `age_s` | when the goal was set, and how long ago |
| `from_target`, `key` | the region target it was chosen for, and the last announced region key (with `coop_target` and `gate_fallback` only) |
| `branch` | source of the intermediate target: `graph` (path to the vertex nearest the goal), `frontier` (no vertex within 2 m of the goal: path to a stored frontier), `direct` (the goal itself) |
| `start`, `start_xyz`, `start_off_m` | the vertex nearest the robot, where the path starts, and its distance from the robot |
| `end`, `end_xyz`, `end_off_m` | the vertex the path leads to, and its distance from the goal |
| `path_m`, `path_vertices` | length of the whole path; 0 vertices = the graph does not connect the two |
| `mid`, `mid_along_m`, `mid_goal_m` | the intermediate target, how far along the path it lies, its distance from the goal |
| `away` | the intermediate target is farther from the goal than the robot is |
| `follow` | `true`: the robot goes along the global path itself (`SKID_LOCAL_NAV_FOLLOW_PATH`); written only then |
| `chosen`, `chosen_goal_m` | end of the local path taken toward it, and its distance from the goal |
| `fails` | iterations so far that did not come closer to the goal than ever before; at 5 the goal is given up |
| `status` | `ok`, `reached`, `stuck`, `no_path`, `graph_failed` (no local graph: nothing was chosen), `no_goal` |

`local_nav_end` has the same goal fields and the `reason` the goal ended: `reached`, `stuck`, `replaced` (a new goal
was set), `cbba_enabled` (the region agreement was switched on) and, with `SKID_COOP_REASSIGN_CLEAR=on`,
`new_assignment` or `target_withdrawn`. After a goal ended that way one `no_goal` iteration follows before the
planner chooses anew. `SKID_COOP_REASSIGN_CLEAR` is off in every scene.

## Answers of ART

Each line `plan` in `robot2_art_nav.jsonl` is one call of ART. `ok`, `reason`: whether it found a way; with `live_blocked` it did, but the live scans showed something there, on the next metre of it. `accepted`: the way is for the present goal. Then `decision` says what became of it:

| `decision` | The robot |
|---|---|
| `new` | goes along the new way (`published`) |
| `keep` | stays on its way |
| `keep_look` | stays: it is looking along its way (`SKID_ART_LOOK_FIRST`) |
| `keep_turning` | stays: it is turning round towards its way. With `SKID_ART_KEEP_WAY=on` only as `no_way`, see below |

Without `SKID_ART_KEEP_WAY` a way is kept when the new one is the same route: `deviation_m`, how far the first 2 m of the new way lie from the present one, is at most 0.15. With it ([rule](GUIDE_config.md#when-a-robot-that-art-guides-changes-its-way)) the line has these fields:

| Field | Meaning |
|---|---|
| `why`, with `new` | `no_way`: the robot had none for this goal (of the fields below the line then has at most `deviation_m`, from its way for the goal before). The way it had: `other_goal`; `off_way`: the robot is farther beside it than `half_width` (below); `ground_changed`, `ground_lost`: the height map; `blocked`: the live scans; `old`: more than 10 s; `ends`: less than 1.35 m left. `sooner`: it was good, but the robot arrives sooner on the new one |
| `why`, with `keep` | `good`: nothing against the way, and the new one is not sooner; `new_blocked`: the live scans show something on the new one, `instead_of` says why it would have been taken; `new_empty`: the new one ends where the robot is |
| `why`, with `keep`, `keep_turning` | `no_way`: another goal has ended the way it had, but the robot goes on along it as without the option: while the new one is the same route (at most 10 s) or while it is turning round towards it (at most 5 s) |
| `at` | [x, y] of what is on the way, the ground or the new way that `why` names, in the robot's map |
| `age_s`, `rest_m` | age of the present way, m of it left |
| `arrive_s` | [s to the goal on the present way, on the new one], only where that decided; `null`: the way does not lead to the goal |
| `off_way_m` | how far the robot is from the present way |
| `deviation_m` | as above |

The line `adapter_started` at the top has the values in force under `keep_way`: the room to the side (`half_width`) and the path follower's parameters; `null` when the option is off.

## Evaluation tools

None of these touches a running simulation. Ground truth from the simulator is used for evaluation only.

```bash
./skid eval <run>             # judges a finished run by 14 lines, and reports the gaps between the robots
./skid eval <run> --volume    # explored volume, campus only
```

In `./skid shell`, with `R=/skidpp_outputs/<run>`:

```bash
python3 exploration/evaluation/merged_map/merge_eval.py $R --merge $R/skid_merge   # error of the merged map (CSV)
python3 exploration/scripts/run/scene_runs/scan_health.py $R                       # scans that the merge asked for and received
python3 exploration/scripts/run/scene_runs/stuck_times.py $R                       # when, where and how long the drone was stuck
```

- What they compute: [judging a run](../evaluation/README.md) and [explored volume](../evaluation/explored_volume/README.md).
- [`tools/lio_check`](../tools/lio_check/README.md) checks the odometry on recorded bags.
- When you compare the odometry in `gt_lio_diag.jsonl` with the ground truth, align the two at the start of the odometry first: the odometry of each robot starts in its own frame.
