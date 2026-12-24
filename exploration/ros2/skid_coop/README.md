# skid_coop (ROS 2)

ROS 2 Jazzy port of `exploration/envs/common/ros1/skid_coop`: `coop_node`, the region agreement (CBBA) after
the merge, one node per robot, and `coop_view.py`, one robot's view of the cooperative stage (join, teammate
frames, the teammates' cells and poses). `coop_view.py` is an rclpy wrapper of the ROS 1 package's ROS-free
`coop_logic.py`, which is installed from that directory. `teammate_crop.py` and `map_dump.py` are rclpy twins of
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

## Differences from ROS 1

| ROS 1 | ROS 2 | Why |
| --- | --- | --- |
| `gbplanner/coop/team_known`: each message replaced the teammate's cells (6b88be5..388f144); since "Region agreement: always keep the teammates' whole announced map, no switch" the messages add up, no switch | The messages always add up; no parameter, launch argument or `SKID_*` variable | Same as ROS 1 now. The sender (`coop_view.py`) sends the backlog at the join, then only the cells that became known since; replacing kept only the last increment. |
| Latched topics | `transient_local`, depth as the ROS 1 queue size; the subscriptions of latched topics (`rf_arrival_hold`, `rssi_post_join_guidance`, `rssi_guidance_active`) are `transient_local` too | ROS 2 equivalent of latching: only a `transient_local` subscription gets the last message when it starts later. All topics and their QoS: `exploration/ros2/QOS.md` |
| `ros::Timer` on ROS time | `rclcpp::create_timer` on the node clock | Same simulated-time behaviour with `use_sim_time` |
| `AsyncSpinner(2)` | `MultiThreadedExecutor` with two threads and one reentrant callback group | Same concurrency; the node's mutex guards the state as before |
| `ros::Time::toSec()` | `sec + 1e-9 * nsec` of the same stamp | Keeps ROS 1's floating-point time, so time comparisons fall as in ROS 1 |
| `~mates` as a string | A string array or a comma-separated string | ROS 2 parameters are typed |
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
- `test/test_coop_view_launch.py`: coop_view on a scripted merge and link. It checks the latched join flags, the
  backlog sent at the join, the increments after it, the teammate's frame and pose in this robot's frame, the
  outbox, and the logs. The ROS 1 package's python tests (`test_coop_logic`, `test_release_trigger`,
  `test_teammate_crop`, `test_coop_recorded`) run in place; the recorded-run tests skip without their recordings.
- `test/test_qos_pairs_launch.py`: the ported nodes of all packages started together as two robots; publisher and
  subscription of every shared topic must have the same reliability and durability (`exploration/ros2/QOS.md`).
- `test/test_slow_log_launch.py`: the log file is a named pipe that is not read until the end, so that its writes block
  as on a stalled disk. The node must still answer a parameter service call (the same two executor threads), and
  every state line must be in the file, in order, once per simulated second. It fails with the log written in the
  callback.
- `test/test_crop_dump_launch.py`: teammate_crop cuts a teammate's body out of a cloud and passes the rest;
  map_dump opens its file at the release and writes the scans within `radius_m`.
- `test/replay/`: A/B replay of a stored run against the ROS 1 node, without a simulator. `coop_timeline.py`
  rebuilds each robot's inputs from a run folder: `coop_known_<robot>.bin`, the `coop_cbba`/`coop_view`/`coop_status`
  logs and `scene_profile_env.txt`. The teammates' team_known messages come from the ROS 1 package's `coop_logic.py`
  (CoopView). `drive_ros1.py` (rospy, ROS 1 `coop_node`) and `drive_ros2.py` (rclpy, this node) start three nodes
  and step `/clock` in 0.2 s slots: the timers fire, then the inputs and the link messages arrive. They wait until
  the nodes are idle after every step (no CPU time used over three polls and no thread waiting on the disk), so the
  result does not depend on the machine's speed. `compare.py` compares
  the two `coop_cbba_<robot>.jsonl` outputs (`plan_ms` and the start line's stamp are not compared).

  Open: in one earlier replace-mode replay (of 4), robot3 applied the teammates' frames of the 422.5 s join only at
  the 2 s resend (team at 424.61 s instead of 422.61 s) while its ticks ran. It did not come back in 20 traced
  replays of 400-560 s, 14 of 415-430 s and 6 after the change above (all equal to ROS 1); the traces showed no
  delivery slower than 13 ms. A delivery that the middleware repairs late would match it, and the idle test cannot
  see a message in flight; this is not shown.

```bash
# ROS 1 (Noetic, roscore with /use_sim_time true), the ROS 1 coop_node built from the ROS 1 package
python3 drive_ros1.py <run folder> 400 560 out_ros1 --coop-node <devel>/lib/skid_coop/coop_node
# ROS 2: --replace = the test-only test_replace_mate_map:=true (the ROS 1 node of 388f144); without it, the messages add up
python3 drive_ros2.py <run folder> 400 560 out_ros2_replace --replace
python3 drive_ros2.py <run folder> 400 560 out_ros2_add
python3 compare.py out_ros1 out_ros2_replace
```
