# skid_coop (ROS 2)

ROS 2 Jazzy port of `exploration/ros1/skid_coop`: `coop_node`, the region agreement (CBBA) after
the merge, one node per robot, and `coop_view.py`, one robot's view of the cooperative stage (join, teammate
frames, the teammates' cells and poses). `coop_view.py` is an rclpy wrapper of the ROS-free
`coop_logic.py` (`exploration/common/skid_coop/python`, one copy for ROS 1 and ROS 2), which is installed from that directory. `teammate_crop.py` and `map_dump.py` are rclpy twins of
the ROS 1 scripts on the same installed modules (`teammate_crop`, `release_trigger`).

`coop_node` is a thin wrapper of SKiD core's coop library (`core/src/coop`), which is
built here from the same sources as for ROS 1. The ROS-free headers `meeting_coordinator.hpp` and
`first_auction.hpp` are read from `exploration/common/skid_coop`, `wait_excursion.hpp` from `exploration/common/skid_rendezvous`.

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
| `gbplanner/coop/team_known`: the node adds the messages up | The same; no parameter, launch argument or `SKID_*` variable changes it | The sender (`coop_view.py`) sends the backlog at the join, then only the cells that became known since, so replacing would keep only the last increment. |
| Latched topics | `transient_local`, depth as the ROS 1 queue size; the subscriptions of latched topics (`rf_arrival_hold`, `rssi_post_join_guidance`, `rssi_guidance_active`) are `transient_local` too | ROS 2 equivalent of latching: only a `transient_local` subscription gets the last message when it starts later. All topics and their QoS: `exploration/ros2/QOS.md` |
| `ros::Timer` on ROS time | `rclcpp::create_timer` on the node clock | Same simulated-time behaviour with `use_sim_time` |
| `AsyncSpinner(2)` | `MultiThreadedExecutor` with two threads and one reentrant callback group | Same concurrency; the node's mutex guards the state |
| `ros::Time::toSec()` | `sec + 1e-9 * nsec` of the same stamp | Keeps ROS 1's floating-point time, so time comparisons fall as in ROS 1 |
| `~mates` as a string | A string array or a comma-separated string | ROS 2 parameters are typed |
| `~fence_area` as a list of points `[[x, y], ...]`, loaded by the scene's launch file | A flat array `x0, y0, x1, y1, ...` (integers are taken too); `coop_node.launch.py` reads it from a scene file given as `fence_file:=` and the start pose from `fence_spawn:="x y yaw"` or, without that, from `SKID_R<index>_X`, `_Y`, `_YAW`, with `SKID_COOP_REGION_FENCE=on`. With the variable on and no file or no pose the launch is refused and no node starts (ROS 1 always loads the scene's fence with the variable; `campus.env` and `city.env` set it) | A ROS 2 parameter has no nested list, and there is no ROS 2 scene launch file yet. The launch file takes x and y of every point, as the ROS 1 node does (a third value is left out), and refuses a file with fewer than three points or a point without x and y. The node ends with the ROS 1 message (`fence_area needs at least three points and the start pose`) for fewer than three points, an odd count or no `fence_spawn_x`; an empty array in a hand-written parameter file is stopped by rcl before the node reads it, with rcl's message. The node prints the fence in its start frame once on the console (not in ROS 1, not in the log file) |
| coop_view: `rospy.Timer(0.5)`, `rospy.get_time()`, `Time.from_sec` / `to_sec` | `create_timer(0.5)` on the node clock; the same second arithmetic as rospy | Same stamps in the logs and messages |
| `ROS_WARN_THROTTLE(5, ...)` | `RCLCPP_WARN_THROTTLE(..., 5000, ...)` on the node clock | ROS 2 logging |
| `coop_cbba_<robot>.jsonl` written and flushed in the callback, under the node's mutex | The callback queues the line; a thread of the node's own writes the lines in order and flushes when its queue runs empty | A write to a slow disk (an append to an ext4 file on a busy hard disk can block for tens of milliseconds or longer) would hold the mutex, so the other executor thread and the timer would wait too. Same file, same lines, same order |

The node has one TEST ONLY parameter, `test_replace_mate_map` (default false, set by no launch file or profile, a
warning at start when set, not in the start line): each team_known message replaces the teammate's cells. It is for the
A/B replay (`drive_ros2.py --replace`) against a ROS 1 node built with that rule.

Everything else (parameters, topics, the JSON events and `coop_cbba_<robot>.jsonl`) is the same.

## Debugging: per-callback timing

`SKID_COOP_CALLBACK_TRACE=<dir>` (an environment variable, for debugging only; not a run option) makes the node write
`<dir>/cb_trace_<robot>.csv`: one line per callback with `name` (topic, `tick` or `clock`), `group`, `tid` (thread
id), `wall_start_ns`/`wall_end_ns` (steady clock), `sim_start_s`/`sim_end_s` (node clock) and `note`. The note gives
for a subscription the transport delay (`pub_to_rcv_ms`, source to received timestamp) and the wait in the executor
(`rcv_to_cb_ms`); for a tick why it returned early (`no_pose`, `no_team`); for a `clock` line (written from the clock's
jump callback on the time source's thread) `until_ns`, the time left until the tick timer is due. Put the directory on
a fast disk: it is written through the same queued writer as the log.

## Tests

`colcon test --packages-select skid_coop` runs SKiD core's coop gtests (`skid_coop_tests`, built with
`-DSKID_COOP_BUILD_TESTS=ON`), the common python tests in place (`exploration/common/skid_coop/test`; the recorded-run
tests skip without their recordings) and the launch tests in `test/`:

| Test | What it checks | Not covered |
| --- | --- | --- |
| `test_coop_node_launch.py` | two nodes get a join and two team_known messages of 100 and 50 cells: the messages add up (100, then 150), or with the test-only parameter each replaces the one before (100, then 50); the meeting's auction starts after `fusion_wait_s`; one state line per simulated second | |
| `test_coop_options_launch.py` | `no_route_giveback`, `ignore_empty_ok`, `no_motion_giveback`, `log_dropped`, `stuck_word`, `fence_area` (all off by default): the start line, the subscriptions each one adds, the events, the fence in the start frame, the refusal of a bad fence, and which `SKID_*` variable sets each parameter; every profile in `configs/` passes the launch file's checks | the give-back rules and the dropping of cells outside the fence: they are SKiD core's (`skid_coop_tests`) |
| `test_coop_launch_file_launch.py` | `coop_node.launch.py` starts the node for a Scout, an ANYmal and a drone from the install space; with `SKID_COOP_REGION_FENCE=on` it refuses to start without a fence file or a start pose | |
| `test_ask_missing_launch.py` | `SKID_COOP_ASK_MISSING` in coop_view and the link relay: map and terrain reach the teammate numbered and whole; an announcement that was lost is asked for and comes back | a link that is really down (the relay in `rssi` mode), more than one teammate, ROS 1 and ROS 2 robots on one link |
| `test_ask_missing_wiring_launch.py` | with the variable on, coop_node and coop_view started by their launch files are connected through `coop/terrain_out` | a terrain message going through both nodes |
| `test_coop_view_launch.py` | coop_view on a scripted merge and link: the join flags, the backlog at the join, the increments after it, the teammate's frame and pose, the outbox, the logs | |
| `test_crop_dump_launch.py` | teammate_crop cuts a teammate's body out of a cloud; the second instance for the height map (`SKID_MASK_TEAMMATES_HEIGHT`, which no ROS 2 launch file starts yet) also cuts under the body; map_dump writes the scans after the release | |
| `test_qos_pairs_launch.py` | the ported nodes of all packages, started together as two robots, agree on the QoS of every shared topic (`exploration/ros2/QOS.md`) | |
| `test_slow_log_launch.py` | the node answers while its log file blocks as on a stalled disk, and no log line is lost | |

`test_slow_log_launch.py` and `test_coop_node_launch.py` step the clock without waiting for the node, so on a heavily
loaded machine they can fail on the times of the state lines.

## Replay against ROS 1

`test/replay/` runs the ROS 1 and the ROS 2 `coop_node` on the same inputs, taken from the folder of a stored run, without
a simulator. `coop_timeline.py` rebuilds each robot's inputs from `coop_known_<robot>.bin`, the `coop_cbba`, `coop_view` and
`coop_status` logs and `scene_profile_env.txt`. `drive_ros1.py` (rospy) and `drive_ros2.py` (rclpy) start three nodes and
step `/clock` in 0.2 s slots: the timers fire, then the inputs and the link messages arrive. After every step they wait
until the nodes are idle, so the result does not depend on the machine's speed. The ROS 2 driver also waits until every
message it published has been through its callback (it reads the nodes' callback trace); `summary.json` lists under `late`
the messages that were still out when the nodes already looked idle. `compare.py` compares the two
`coop_cbba_<robot>.jsonl` outputs (`plan_ms` and the start line's stamp are not compared). Because the replay waits for the
nodes, it says nothing about real-time behaviour.

```bash
# ROS 1 (Noetic, roscore with /use_sim_time true), the ROS 1 coop_node built from the ROS 1 package
python3 drive_ros1.py <run folder> 400 560 out_ros1 --coop-node <devel>/lib/skid_coop/coop_node
python3 drive_ros2.py <run folder> 400 560 out_ros2
python3 compare.py out_ros1 out_ros2
```

On a campus run (200-360 s) 623 of 629 lines are equal. The six others are bids of one auction, in which three of one
robot's 25 regions have another number or a slightly different volume (for example 2614.78 against 2728.96 m3); the
winners are the same. The cause is SKiD core's split of a frontier group (`RegionPlanner::plan` in
`core/src/coop/regions.cpp`), which both nodes compile. It cuts a group at the median along its main axis. That axis comes
from Eigen's eigen solver and differs by a rounding residue (about 1e-16) or by its sign between Eigen 3.3.7 with gcc 9
(Noetic) and Eigen 3.4.0 with gcc 13 (Jazzy), so cells exactly on the median can change sides. A replay can therefore
differ from ROS 1 in the numbers and volumes of split regions.

## Known limits

- **`SKID_ROUTE_RECHECK=on` sets this node's half only.** `no_route_giveback` is set by `coop_node.launch.py`; the
  planner's `PlanningParams/route_recheck`, which makes it publish `gbplanner/no_route`, is set by ROS 1's
  `gbplanner.launch` and by no ROS 2 launch file, because the planner has none yet.
- In one of more than 40 replays a robot applied its teammates' frames 2 s late, at the next resend. The cause is not
  known; a message still on its way when the driver moved the clock on would explain it, and the driver now waits for
  every message.
