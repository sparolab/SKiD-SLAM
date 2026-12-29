# skid_coop (ROS 2)

ROS 2 Jazzy port of `exploration/ros1/skid_coop`: `coop_node`, the region agreement (CBBA) after
the merge, one node per robot, and `coop_view.py`, one robot's view of the cooperative stage (join, teammate
frames, the teammates' cells and poses). `coop_view.py` is an rclpy wrapper of the ROS-free
`coop_logic.py` (`exploration/common/skid_coop/python`, one copy for ROS 1 and ROS 2), which is installed from that directory. `teammate_crop.py` and `map_dump.py` are rclpy twins of
the ROS 1 scripts on the same installed modules (`teammate_crop`, `release_trigger`).

`coop_node` is a thin wrapper of SKiD core's coop library (`core/src/coop`), which is
built here from the same sources as for ROS 1. The ROS-free headers of the ROS 1 package (`meeting_coordinator.hpp`,
`first_auction.hpp`) and of `skid_rendezvous` (`wait_excursion.hpp`) are read from the ROS 1 directories.

```bash
ros2 launch skid_coop coop_node.launch.py robot:=robot1 index:=1 mates:=robot2,robot3 log_dir:=/tmp/run start:=true
```

`coop_node.launch.py` is the `coop_node` block of `skid_exploration`'s `skid_robot.launch`: the same `SKID_*`
variables with the same defaults, so one profile gives the same node in ROS 1 and ROS 2. It starts the node only
when `SKID_COOP_CBBA=on` and `SKID_GB_COOP=on`, as ROS 1 does, unless `start:=true`.

The values are checked before anything starts, as ROS 1's run script (`scripts/run_scene.sh`) checks them before a
run, and with its sentences: a switch that is neither `on` nor `off` (`true`, `ON`, `1`), a word that is not one of
the values of `SKID_GB_COOP`, `SKID_MEET` or `SKID_MEET_MATE_REGISTER_AT`, a number that is none, or a variable set
without the one it needs (`SKID_COOP_REGION_FENCE=on` needs `SKID_SCENE_FENCE=on`; the meeting rules need
`SKID_MEET=periodic`; ...) ends the launch and starts no node. The run script leaves a few switches unchecked
(`SKID_COOP_CBBA`, `SKID_COOP_KEEP`, `SKID_COOP_NO_EXHAUSTED_PIN`, `SKID_COOP_WAY_PROGRESS`,
`SKID_COOP_AGREED_REGION`: ROS 1 takes another word as off there); here they are refused like the others.
Every profile in `configs/` passes (`test_coop_options_launch.py`). `coop_view.launch.py` and the relay's launch
file refuse a `SKID_COOP_ASK_MISSING` that is neither `on` nor `off` in the same way.

```bash
ros2 launch skid_coop coop_view.launch.py robot:=robot1 mates:=robot2,robot3 log_dir:=/tmp/run
```

`coop_view.launch.py` is the ROS 1 package's `coop_view.launch`: the same arguments (`robot`, `mates`, `mode`,
`period_s`, `log_dir`) and `ask_missing` from `SKID_COOP_ASK_MISSING` (default off). With that variable on, start
both nodes of a robot through their launch files: `coop_node.launch.py` then sends coop_node's terrain to
`coop/terrain_out`, which only a coop_view with `ask_missing` reads.

## Differences from ROS 1

| ROS 1 | ROS 2 | Why |
| --- | --- | --- |
| `gbplanner/coop/team_known`: each message replaced the teammate's cells (6b88be5..388f144); since "Region agreement: always keep the teammates' whole announced map, no switch" the messages add up, no switch | The messages always add up; no parameter, launch argument or `SKID_*` variable | Same as ROS 1 now. The sender (`coop_view.py`) sends the backlog at the join, then only the cells that became known since; replacing kept only the last increment. |
| Latched topics | `transient_local`, depth as the ROS 1 queue size; the subscriptions of latched topics (`rf_arrival_hold`, `rssi_post_join_guidance`, `rssi_guidance_active`) are `transient_local` too | ROS 2 equivalent of latching: only a `transient_local` subscription gets the last message when it starts later. All topics and their QoS: `exploration/ros2/QOS.md` |
| `ros::Timer` on ROS time | `rclcpp::create_timer` on the node clock | Same simulated-time behaviour with `use_sim_time` |
| `AsyncSpinner(2)` | `MultiThreadedExecutor` with two threads and one reentrant callback group | Same concurrency; the node's mutex guards the state as before |
| `ros::Time::toSec()` | `sec + 1e-9 * nsec` of the same stamp | Keeps ROS 1's floating-point time, so time comparisons fall as in ROS 1 |
| `~mates` as a string | A string array or a comma-separated string | ROS 2 parameters are typed |
| `~fence_area` as a list of points `[[x, y], ...]`, loaded by the scene's launch file | A flat array `x0, y0, x1, y1, ...` (integers are taken too); `coop_node.launch.py` reads it from a scene file given as `fence_file:=` and the start pose from `fence_spawn:="x y yaw"` or, without that, from `SKID_R<index>_X`, `_Y`, `_YAW`, with `SKID_COOP_REGION_FENCE=on`. With the variable on and no file or no pose the launch is refused and no node starts (ROS 1 always loads the scene's fence with the variable; `campus.env` and `city.env` set it) | A ROS 2 parameter has no nested list, and there is no ROS 2 scene launch file yet. The launch file takes x and y of every point, as the ROS 1 node does (a third value is left out), and refuses a file with fewer than three points or a point without x and y. The node ends with the ROS 1 message (`fence_area needs at least three points and the start pose`) for fewer than three points, an odd count or no `fence_spawn_x`; an empty array in a hand-written parameter file is stopped by rcl before the node reads it, with rcl's message. The node prints the fence in its start frame once on the console (not in ROS 1, not in the log file) |
| coop_view: `rospy.Timer(0.5)`, `rospy.get_time()`, `Time.from_sec` / `to_sec` | `create_timer(0.5)` on the node clock; the same second arithmetic as rospy | Same stamps in the logs and messages |
| `ROS_WARN_THROTTLE(5, ...)` | `RCLCPP_WARN_THROTTLE(..., 5000, ...)` on the node clock | ROS 2 logging |
| `coop_cbba_<robot>.jsonl` written and flushed in the callback, under the node's mutex | The callback queues the line; a thread of the node's own writes the lines in order and flushes when its queue runs empty | A write to a slow disk (an append to an ext4 file on a busy hard disk can block for tens of milliseconds or longer) held the mutex, so the other executor thread and the timer waited too. Same file, same lines, same order |

The node has one TEST ONLY parameter, `test_replace_mate_map` (default false, set by no launch file or profile, a
warning at start when set, not in the start line): each team_known message replaces the teammate's cells, as the ROS 1
node of 6b88be5..388f144 did. It exists only for the A/B replay against that node (`drive_ros2.py --replace`).

Everything else (parameters, topics, the JSON events and `coop_cbba_<robot>.jsonl`) is the same.

## Debugging: per-callback timing

`SKID_COOP_CALLBACK_TRACE=<dir>` (an environment variable, for debugging only; not a run option) makes the node write
`<dir>/cb_trace_<robot>.csv`: one line per callback with `name` (topic, `tick` or `clock`), `group`, `tid` (thread
id), `wall_start_ns`/`wall_end_ns` (steady clock), `sim_start_s`/`sim_end_s` (node clock) and `note`. The note gives
for a subscription the transport delay (`pub_to_rcv_ms`, source to received timestamp) and the wait in the executor
(`rcv_to_cb_ms`); for a tick why it returned early (`no_pose`, `no_team`); for a `clock` line (written from the clock's
jump callback on the time source's thread) `until_ns`, the time left until the tick timer is due. Put the directory on
a fast disk: it is written through the same queued writer as the log.

## Checks

- `colcon test --packages-select skid_coop` runs SKiD core's coop gtests (`skid_coop_tests`, built with
  `-DSKID_COOP_BUILD_TESTS=ON`) and `test/test_coop_node_launch.py`. The launch test starts two nodes, one as in a run
  and one with the test-only `test_replace_mate_map:=true`, and gives each a join, then two team_known messages of 100 and 50
  cells. The node holds 100 then 150 cells with the default, and 100 then 50 with `false`. Both start the meeting's
  auction after `fusion_wait_s`, and the state line comes once a second of simulated time.
- `test/test_coop_options_launch.py`: the parameters `no_route_giveback`, `ignore_empty_ok`, `no_motion_giveback`,
  `log_dropped`, `stuck_word` and `fence_area` (all off by default, as in ROS 1). With them the node subscribes
  `gbplanner/no_route`, `gbplanner_status`, `gbplanner/trajectory` and `aerial/stuck` (reliable, volatile) and without them
  it does not; the start line names them as the ROS 1 node does; `aerial/stuck` gives the events `stuck` and `stuck_end`;
  every round's line is followed by `dropped_groups`; the fence's four points arrive in the start frame with the
  expected values (decimals and integers); a fence of two points, of seven values, or without the start pose ends the
  node with the ROS 1 message; and `coop_node.launch.py` sets each parameter from its `SKID_*` variable only when that is
  `on`, takes x and y of a point with a height and refuses a malformed fence file. Not covered: that cells outside the
  fence are dropped in a round of the node (`cells_outside_fence` stays 0 here; the rule is SKiD core's). The give-back rules behind these parameters are
  SKiD core's and are tested there (`skid_coop_tests`), not here.
- `test/test_coop_launch_file_launch.py`: `coop_node.launch.py` itself is included for a Scout, an ANYmal and a
  drone, with no `config_dir` from the test: each node writes its start line and stays alive. (The other launch tests
  give the node the ROS 1 source folder as `config_dir`.) With `SKID_COOP_REGION_FENCE=on`, `ros2 launch` without
  `fence_file:=` or without a start pose ends with the reason and starts no node; with the campus file and the pose
  (as an argument, or from `SKID_R1_X`, `_Y`, `_YAW`) the node's start line has the fence's six points; a file of
  four points with a height gives the node four points with their x and y.
- `test/test_ask_missing_wiring_launch.py`: coop_node and coop_view of one robot, each started by its launch file
  with `SKID_COOP_ASK_MISSING=on`. In the graph of the running nodes coop_node publishes `coop/terrain_out` and
  nobody publishes `skid/out/coop_terrain`, and coop_view reads `coop/terrain_out`, has `ask_missing` and publishes
  `skid/out/coop_parts`. Not covered: a terrain message going through both nodes.
- `test/test_ask_missing_launch.py`: `ask_missing` (SKID_COOP_ASK_MISSING, default off) in coop_view and the link relay.
  coop_view of one robot and the relay, each started by its launch file with the variable on; the test is the teammate, with
  the same `coop_parts.Parts` class, on the teammate's outbox and delivered topics. The robot's map and terrain reach
  the teammate numbered and whole; of three map announcements of the teammate the second is never put on the link, the
  robot asks for it, gets it as a piece, and its planner has every cell; the teammate's terrain comes out on
  `skid/link/<mate>/coop_terrain`; `coop_node.launch.py` moves coop_node's terrain output to `coop/terrain_out` only
  with the variable on. The rules are the common `coop_parts.py`; its `test_coop_parts.py` runs in place.
  Not covered: a link that is really down (the relay in `rssi` mode), coop_node in the same graph, more than one
  teammate, and ROS 1 and ROS 2 robots on one link.
- `test/test_coop_view_launch.py`: coop_view on a scripted merge and link. It checks the latched join flags, the
  backlog sent at the join, the increments after it, the teammate's frame and pose in this robot's frame, the
  outbox, and the logs. The common python tests (`exploration/common/skid_coop/test`: `test_coop_logic`, `test_release_trigger`,
  `test_teammate_crop`, `test_coop_recorded`) run in place; the recorded-run tests skip without their recordings.
- `test/test_qos_pairs_launch.py`: the ported nodes of all packages started together as two robots; publisher and
  subscription of every shared topic must have the same reliability and durability (`exploration/ros2/QOS.md`).
- `test/test_slow_log_launch.py`: the log file is a named pipe that is not read until the end, so that its writes block
  as on a stalled disk. The node must still answer a parameter service call (the same two executor threads), and
  every state line must be in the file, in order, once per simulated second. It fails with the log written in the
  callback.
- `test/test_crop_dump_launch.py`: teammate_crop cuts a teammate's body out of a cloud and passes the rest; a second
  instance with `whole_body`, `transform_tolerance_s` 0.15 and `log_name` (as ROS 1 starts it for the height map with
  `SKID_MASK_TEAMMATES_HEIGHT`; nothing starts it in ROS 2 yet) also cuts under the body and takes an older transform;
  map_dump opens its file at the release and writes the scans within `radius_m`.
- `test/replay/`: A/B replay of a stored run against the ROS 1 node, without a simulator. `coop_timeline.py`
  rebuilds each robot's inputs from a run folder: `coop_known_<robot>.bin`, the `coop_cbba`/`coop_view`/`coop_status`
  logs and `scene_profile_env.txt`. The teammates' team_known messages come from the common `coop_logic.py`
  (CoopView). `drive_ros1.py` (rospy, ROS 1 `coop_node`) and `drive_ros2.py` (rclpy, this node) start three nodes
  and step `/clock` in 0.2 s slots: the timers fire, then the inputs and the link messages arrive. They wait until
  the nodes are idle after every step (no CPU time used over three polls and no thread waiting on the disk), so the
  result does not depend on the machine's speed. `compare.py` compares
  the two `coop_cbba_<robot>.jsonl` outputs (`plan_ms` and the start line's stamp are not compared).

  The ROS 2 driver also waits until every message it published has been through its callback: the nodes run with
  their callback trace on (`<out>/trace/cb_trace_<robot>.csv`) and the driver counts the lines per topic, checks the
  last `/clock` time and the tick it made due. `summary.json` lists under `late` every message that was still out when
  the nodes already looked idle. Not covered: a message from a node to the driver (`skid/out/*`), and the ROS 1 driver,
  which has the idle test only.

  Replace mode, 2026-12-25: `anchor_run_NSnxEE` 400-560 s three times and `anchor_run_wv6I2V` 250-410 s once, all lines
  of all robots equal to the ROS 1 node's (the start line aside), no message late, no timeout.

  Add mode against the present ROS 1 node (which adds up too), 2026-12-28, with the parameters of
  `test_coop_options_launch.py` in the node but off, as the timeline does not know them: `anchor_run_4vUfpr` (campus)
  200-360 s, each side twice. Each side gives the same lines both times; no message late, no timeout. Between the sides
  623 of 629 lines are equal (the start line aside). **Missed:** in the second auction (340.7 s) three of robot3's 25
  regions differ: the region at (-13.2, 5.2) is `robot3:2:6` with 2614.78 m3 in ROS 1 and `robot3:2:8` with 2728.96 m3 in
  ROS 2, and robot3 values `robot2:2:3` at 2769.41 against 2783.23 m3 (two `bids` lines of robot2, four of robot3; the
  winners are the same). The ROS 2 node as it was before these parameters gives the same lines as with them. The first
  auction (256 s) and all state lines are equal.

  Cause, shown: not the nodes and not the replay's inputs, but SKiD core's split of a frontier group
  (`RegionPlanner::plan` in `core/src/coop/regions.cpp`), which both nodes compile. It cuts a group at the median along
  its main axis, the axis comes from Eigen's eigen solver, and a cell goes to one half by `t > median` exactly. For
  groups of grid cells the axis differs by a rounding residue (about 1e-16) or by its sign between Eigen 3.3.7 with
  gcc 9 (Noetic) and Eigen 3.4.0 with gcc 13 (Jazzy), so cells on the median change sides and the two halves change
  places: the regions get other numbers and slightly other volumes. The split alone on 3000 made groups of grid cells
  gives another partition in 2 of them. With an axis and a tie rule that do not depend on the residue (an experiment
  in copies of both nodes, not in the repository) the same replay is equal in all 629 lines. The timeline is the same
  in both drivers, byte for byte (4858 messages), and the ROS 1 node of 25 December against replace mode is equal on
  this window too. The core was not changed: that would change the regions of ROS 1 as well. Until it is, a replay in
  add mode can differ from ROS 1 in the numbering and the volumes of split regions.

  This replay shows agreement with ROS 1 on the same inputs. It waits for the nodes, so it says nothing about
  real-time behaviour.

```bash
# ROS 1 (Noetic, roscore with /use_sim_time true), the ROS 1 coop_node built from the ROS 1 package
python3 drive_ros1.py <run folder> 400 560 out_ros1 --coop-node <devel>/lib/skid_coop/coop_node
# ROS 2: --replace = the test-only test_replace_mate_map:=true (the ROS 1 node of 388f144); without it, the messages add up
python3 drive_ros2.py <run folder> 400 560 out_ros2_replace --replace
python3 drive_ros2.py <run folder> 400 560 out_ros2_add
python3 compare.py out_ros1 out_ros2_replace
```

## Open

- **`SKID_ROUTE_RECHECK=on` sets this node's half only.** `no_route_giveback` is set by `coop_node.launch.py`; the
  planner's `PlanningParams/route_recheck`, which makes it publish `gbplanner/no_route`, is set by ROS 1's
  `gbplanner.launch` and by no ROS 2 launch file, because the planner has none yet.
- **One teammate frame applied 2 s late, once, cause not found.** Replace-mode replay `F_ros2_replace_1` of
  `anchor_run_NSnxEE` 400-560 s: robot3 applied the teammates' frames sent at 422.61 s only at the 2 s resend. The log
  that shows it is `F_ros2_replace_1/coop_cbba_robot3.jsonl` (first `team` event at 424.61 s; 422.61 s in every other
  replay and in ROS 1, for example `F_ros1_1/coop_cbba_robot3.jsonl`); it has 209 lines instead of 210. That replay ran
  before the callback trace existed, so there is no trace of it. Its ticks ran meanwhile.
  It was not reproduced in 20 traced replays of 400-560 s, 14 of 415-430 s and 6 after the log got its own thread, nor
  in 3 replays of 400-560 s that waited for every message (`Q_1` to `Q_3`: equal to ROS 1, `late` empty); the
  slowest delivery in those three was 12.4 ms. A message still in flight when the
  nodes looked idle would match it, and the old driver could not see one; the driver now waits for each message, so a
  replay can no longer move on past one. That does not show that this was the cause, and a run without the driver has no
  such wait.
