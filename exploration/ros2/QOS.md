# QoS of the ROS 2 exploration packages

Every topic that the ported packages under `exploration/ros2/` publish or subscribe, with its QoS and why. `<r>` is a
robot namespace (`robot1`, ...), `<m>` a teammate. R = reliable, BE = best effort, V = volatile, TL =
transient_local; depth is the keep-last depth. "pub" / "sub" name the ported node; a topic whose other end is not
ported yet (planners, odometry, the merge node, the simulator) shows only the ported side.

## The rules

| Rule | ROS 1 | ROS 2 | Why |
| --- | --- | --- | --- |
| Q | a topic with queue size N | R, V, depth N | TCPROS delivers every message in order to the subscribers that are connected; reliable + volatile is the same contract. The queue size becomes the depth on the same side. |
| L | a latched topic (publisher queue N) | publisher R, TL, depth N; **its subscriptions in the ported nodes R, TL** | ROS 1 hands a latched topic's last message to every subscriber, also one that connects later. In ROS 2 only a TL subscription gets it; a V subscription of a TL publisher connects but misses what was sent before it. A TL subscription does not connect to a V publisher, so a test or tool that publishes such a topic must publish TL as well. |
| S | `/gazebo/model_states`, queue 1 | BE, V, depth 1 | Simulator pose stream: only the latest pose matters, and BE connects to both reliable and best-effort pose publishers (a bridge). |
| D | depth differs between publisher and subscriber | allowed | Each side's own queue, as in ROS 1 (publisher and subscriber queue sizes were independent there too). |

`test/test_qos_pairs_launch.py` (in `skid_coop`) starts the ported nodes together as two robots and checks, from the
ROS graph, that publisher and subscription of every topic they share have the same reliability and durability. The
one exception it allows is listed under "Exceptions" with its reason.

## Topics

### skid_coop

| Topic | Type | Pub | Sub | Rel | Dur | Depth (pub / sub) | Rule, why |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/<r>/coop/joined` | std_msgs/Bool | coop_view | rendezvous inlet (own and teammates'), Rerun logger | R | TL | 1 / 1, logger 2 | L (latched in ROS 1) |
| `/<r>/skid/mates/<m>/joined` | std_msgs/Bool | coop_view | (not ported) | R | TL | 1 | L |
| `/<r>/gbplanner/coop/mate_frame` | geometry_msgs/TransformStamped | coop_view | coop_node | R | V | 20 / 20 | Q |
| `/<r>/gbplanner/coop/team_known` | sensor_msgs/PointCloud2 | coop_view | coop_node | R | V | 200 / 200 | Q |
| `/<r>/gbplanner/coop/mate` | nav_msgs/Odometry | coop_view | coop_node, teammate_crop, inlet | R | V | 20 / 20 | Q |
| `/<r>/skid/out/coop_known`, `/<r>/skid/out/coop_self` | PointCloud2, Odometry | coop_view | link relay | R | V | 200, 20 / relay 100 | Q (D) |
| `/<r>/skid/out/coop_auction`, `coop_terrain`, `coop_epoch` | std_msgs/UInt8MultiArray | coop_node | link relay | R | V | 50 / 100 | Q (D) |
| `/<r>/skid/link/<m>/coop_known`, `coop_self` | PointCloud2, Odometry | link relay | coop_view (200, 20); coop_node `coop_self` (20, with `meet_mate_proximity_m`) | R | pub TL, sub V | 100 / as listed | Exception (below) |
| `/<r>/skid/link/<m>/coop_auction`, `coop_terrain`, `coop_epoch` | UInt8MultiArray | link relay | coop_node | R | pub TL, sub V | 100 / 50 | Exception (below) |
| with `ask_missing` (SKID_COOP_ASK_MISSING): `/<r>/skid/out/coop_parts`, `coop_ask_to_<m>`, `coop_piece_to_<m>` (in place of `coop_known`) | UInt8MultiArray | coop_view | link relay | R | V | 200, 50, 50 / relay 100 | Q (D) |
| with `ask_missing`: `/<r>/skid/link/<m>/coop_parts`, `coop_ask_to_<r>`, `coop_piece_to_<r>` | UInt8MultiArray | link relay | coop_view (200) | R | pub TL, sub V | 100 / 200 | Exception (below) |
| with `ask_missing`: `/<r>/coop/terrain_out` (coop_node's `skid/out/coop_terrain`, remapped by `coop_node.launch.py`) | UInt8MultiArray | coop_node | coop_view | R | V | 50 / 200 | Q |
| with `ask_missing`: `/<r>/skid/link/<m>/coop_terrain` | UInt8MultiArray | coop_view (in place of the relay) | coop_node | R | V | 200 / 50 | Q |
| `/<r>/skid/map_merge/state` | skid_msgs/CommergeMapMergeState | (merge node, not ported) | coop_view 2, coop_node 5, gradient node 5 (V); Rerun logger 5 (TL) | R | V / TL | | Q; open: the subscriptions disagree with each other, to be settled with the merge node's port (its ROS 1 publisher decides) |
| `/<r>/gbplanner/coop/known`, `/<r>/gbplanner/coop/self`, `/<r>/gbplanner/coop/status` | PointCloud2, Odometry, String | (planner, not ported) | coop_view (200, 20, 100); coop_node `known` 200, `self` 5 | R | V | | Q |
| `/<r>/registered_scan`, `/<r>/gbplanner/odometry` | PointCloud2, Odometry | (odometry, planner) | coop_node 5, 20; map_dump `odometry` 5 | R | V | | Q |
| `/<r>/sensor_scan` | PointCloud2 | (odometry) | map_dump (only in its window) | R | V | 2 | Q |
| `/<r>/rf_arrival_hold`, `/<r>/rssi_post_join_guidance` | std_msgs/Bool | inlet | coop_node 2, map_dump 2 (TL); Rerun logger `rf_arrival_hold` 2 (TL); gradient node `rf_arrival_hold` 1 (TL, independent RSSI) | R | TL | 1 / as listed | L |
| `/<r>/rssi_guidance_active` | std_msgs/Bool | inlet | coop_node | R | TL | 1 / 2 | L |
| `/<r>/rendezvous/wait_phase`, `/<r>/planner_adapter/status`, `/<r>/gbplanner_status` | String, String, Bool | (not ported) | coop_node (5, 20, 20; the last two with `unreachable_giveback`, `gbplanner_status` also with `no_route_giveback`) | R | V | | Q |
| `/<r>/gbplanner/trajectory` | trajectory_msgs/MultiDOFJointTrajectory | (planner control interface, upstream) | coop_node 5 (`ignore_empty_ok`) | R | V | | Q; the publisher is upstream's and was not looked at in a ROS 2 run |
| `/<r>/aerial/stuck` | std_msgs/Bool | (flight layer, not ported) | coop_node 5 (`stuck_word`) | R | V | | Q |
| `/<r>/coop/meet_register` → `/<r>/skid/meet_registered` | String | coop_node → (merge node) → coop_node | | R | V | 10 / 10 | Q |
| `/sionna_observation/links` | skid_rf_sim/SionnaLinkObservation | RF observer | coop_node 200 (`meet_mate_register_at:=rssi`), gradient node 100 | R | V | 100 / as listed | Q |
| `/<r>/gbplanner/coop_target`, `/<r>/gbplanner/coop_assign`, `/<r>/coop/assigned`, `/<r>/coop/meet_state` | PointStamped, PointCloud2, String, String | coop_node | (planner, merge node) | R | TL | 2 | L |
| `/<r>/gbplanner/coop/cbba_enabled` | Bool | coop_node | (planner) | R | TL | 1 | L |
| `/<r>/coop/cbba_status` | String | coop_node | | R | V | 50 | Q |
| `<ns>/teammate_crop/cloud_out`, `cloud_in`, `transform` | PointCloud2, PointCloud2, TransformStamped | teammate_crop (out) | teammate_crop (in) | R | V | 4, 4, 50 | Q |

### skid_link_relay

| Topic | Type | Pub | Sub | Rel | Dur | Depth | Rule, why |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/<a>/skid/out/<name>` (every outbox: keyframe, transform, coop_*, meet_state, scan_req_to_<b>, ...) | the publisher's type (generic) | robot nodes | relay | R | V | `queue_size` (100) | Q |
| `/<b>/skid/link/<a>/<name>` | the outbox's type (generic) | relay | the robot's nodes | R | TL (`latch`, default true) | `queue_size` (100) | L, with the exception below |
| `/skid/model_poses` (`model_poses_topic`, rssi mode) | tf2_msgs/TFMessage | (simulator bridge) | relay | BE | V | 1 | S (as the RF observer and the Rerun logger) |

### skid_rf_sim

| Topic | Type | Pub | Sub | Rel | Dur | Depth | Rule, why |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/sionna_observation/links` | SionnaLinkObservation | RF observer | coop_node, gradient node | R | V | 100 | Q |
| `/sionna_observation/status` | SionnaObservationStatus | RF observer | | R | TL | 2 | L |
| `/sionna_observation/radio_markers` | visualization_msgs/MarkerArray | RF observer | | R | TL | 1 | L |
| `/skid/model_poses` (or `/gazebo/model_states`) | TFMessage (or ModelStates) | (simulator) | RF observer | BE | V | 1 | S |

### skid_rendezvous

| Topic | Type | Pub | Sub | Rel | Dur | Depth (pub / sub) | Rule, why |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/<r>/rssi_viewpoint_cue`, `/<r>/rssi_anchor_estimate` | String | gradient node | inlet | R | TL | 1 / 5, 2 | L |
| `/<r>/gradient_only_premerge_active` | Bool | gradient node | inlet, Rerun logger | R | TL | 1 / 1, logger 2 | L |
| `/<r>/rf_arrival_sample` | String | gradient node | inlet 512, Rerun logger 20 | R | V | 64 / as listed | Q (D) |
| `/<r>/rssi_gradient/events`, `/rssi_gradient/<r>/markers`, `/<r>/rssi_gradient/selected_path`, `/<r>/rssi_gradient/status` | String, MarkerArray, Path, String | gradient node | | R | V, TL, TL, TL | 100, 1, 1, 1 | Q, L, L, L |
| `/<r>/start_exploration`, `/<r>/final_stop`, `/fleet/map_merge/registration_locked`, `/fleet/mtare/gradient_retired` | Bool, Int8, Bool, Bool | gradient node | (planners, not ported) | R | TL | 1 | L |
| `/<r>/gradient_nominal_waypoint` | PointStamped | gradient node | (waypoint mux when so remapped) | R | V | 10 | Q |
| `/<r>/way_point_selected`, `/<r>/way_point`, `/<r>/way_point_raw` | PointStamped | waypoint mux (`way_point_selected`) | gradient node | R | V | 5 / 10 | Q (D) |
| other gradient-node inputs (`state_estimation` 100, `terrain_map` 2, `pose_reference_status` 10, `gradient_base_stop` 10, `energy_return_active` 10, `mtare/*_authorized` 1, `sensor_coverage_planner/*` 3, `radio_map_patch` 2, `/fleet/commerge_transport/*` 30, `/fleet/map_merge/*` 5, 2, `aerial/status` 10, `descriptors_out` 50, `/fleet/mtare/retire_gradient` 1) | | (not ported) | gradient node | R | V | as listed | Q |
| `/<r>/gbplanner/rssi_cue`, `/<r>/rssi_guidance_active`, `/<r>/rf_arrival_hold`, `/<r>/rssi_post_join_guidance` | Vector3Stamped, Bool, Bool, Bool | inlet | coop_node, map_dump, gradient node, Rerun logger (see skid_coop) | R | TL | 1 | L |
| `/<r>/rf_arrival_retreat`, `/<r>/gbplanner/rssi_target` | PointStamped | inlet | (planner) | R | V | 1 | Q |
| `/<r>/coop/joined`, `/<m>/coop/joined` | Bool | coop_view | inlet | R | TL | 1 | L |
| other inlet inputs (`state_estimation` 5, `gbplanner/rssi_status` 50, `gbplanner/coop/mate` 20, `skid/mate_anchor_level` 50) | | | inlet | R | V | as listed | Q |

### skid_keyframe

| Topic | Type | Pub | Sub | Rel | Dur | Depth | Rule, why |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/<r>/commergepp/uplink` | UInt8MultiArray | adapter | | R | V | 100 | Q |
| `/<r>/commergepp/descriptors_out`, `/<r>/official_keyframe_adapter/unused/descriptors` | CommergeDescriptor | adapter | | R | V | 100 | Q |
| `/<r>/skid/scan_resp`, `/<r>/skid/scan_req` | CommergeScanResponse, CommergeScanRequest | adapter (resp) | adapter (req) | R | V | 20, 100 | Q |
| `/<r>/skid/map_updates` (launch `map_updates_topic`) | CommergeMapUpdate | adapter | Rerun logger | R | V | 5 / 30 | Q (D) |
| `/<r>/pose_reference_status` | PoseReferenceStatus | (not ported) | adapter TL 3; gradient node V 10 | R | TL / V | 3, 10 | open: the two subscriptions disagree; to be settled with the publisher's port |
| `/<r>/registered_scan`, `/<r>/state_estimation` | PointCloud2, Odometry | (odometry) | adapter (message_filters, approximate time) | R | V | 5, 30 | Q |

### skid_energy

| Topic (default name) | Type | Pub | Sub | Rel | Dur | Depth | Rule, why |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `way_point_selected` | PointStamped | waypoint mux | gradient node | R | V | 5 / 10 | Q (D) |
| `way_point_raw`, `energy_return_waypoint`, `energy_return_active`, `state_estimation`, `mtare/waypoint` | | | waypoint mux | R | V | 5 | Q |
| `mtare/waypoint_mux_switched` | Bool | waypoint mux | (cooperative planner) | R | TL | 1 | L |
| `/fleet/mtare/commit` | std_msgs/Header | (cooperative planner) | waypoint mux | R | TL | 1 | L |
| `final_stop` | Int8 | stop arbiter | | R | TL | 2 | L |
| `stop`, `battery_stop_request`, `operator_stop_request` | Int8 | | stop arbiter | R | V | 5 | Q |
| `final_speed` | Float32 | speed arbiter | | R | V | 5 | Q |
| `speed`, `battery_speed_limit` | Float32 | | speed arbiter | R | V | 5 | Q |
| `registered_scan_tare` | PointCloud2 | input gate | | R | V | 2 | Q |
| `registered_scan`, `energy_exploration_suspended` | PointCloud2, Bool | | input gate | R | V | 2 | Q |

### skid_rerun (subscriptions only)

`/<r>/state_estimation` 20, `gbplanner/planned_path` 1, `rf_arrival_sample` 20, `travel_map` / `art_planner/map` 1,
`aerial/*` 1, `skid/map_updates` 30, the planner's `vis/*` markers 1, `/tf` 200: R, V (Q). `coop/joined`,
`gradient_only_premerge_active`, `rf_arrival_hold` 2, `skid/map_merge/state` 5, `robot_description` 1, `/tf_static`
50: R, TL (L). Model poses 1: BE, V (S). `test_logger_contract.py` checks these names, depths and durabilities; the
QoS pair test does not start the logger (it needs rerun-sdk).

### skid_exploration (odometry backends)

| Topic | Type | Pub | Sub | Rel | Dur | Depth (pub / sub) | Rule, why |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/<r>/fastlio/imu` | Imu | (cloud filter, not ported) | FAST-LIO 2000, BIEVR-LIO 2000, bievr_odom_relay 2000, KISS-IMU 2000, lio_odom_adapter 400 | R | V | as listed | Q; FAST-LIO and BIEVR-LIO keep 200000 and 100000 in ROS 1: 2000 is 10 s at 200 Hz. Their upstream ROS 2 depths (10 R; 5 BE) hold 50 and 25 ms, less than one slow scan |
| `/<r>/fastlio/points` | PointCloud2 | (cloud filter, not ported) | FAST-LIO 200, KISS-IMU 20, bievr_odom_relay 50, lio_odom_adapter 20 | R | V | as listed | Q; 200 scans = 20 s at 10 Hz (200000 in ROS 1) |
| `/<r>/lio_core/points_timed` | PointCloud2 | bievr_odom_relay | BIEVR-LIO | R | V | 50 / 200 | Q (D) |
| `/<r>/lio_core/bievr_lio/odom` (and its other outputs) | Odometry, ... | BIEVR-LIO | bievr_odom_relay (`odom`) | R | TL | 10 / 100 | L: advertised with the first message, so a V subscription loses the first pose |
| `/<r>/lio_core/odometry` | Odometry | FAST-LIO 20, KISS-IMU 100, bievr_odom_relay 50 | lio_odom_adapter | R | V | as listed / 50 | Q (D) |
| `/<r>/fastlio/odometry`, `/<r>/fastlio/gravity` | Odometry, Vector3Stamped | lio_odom_adapter | (gravity adapter, not ported) | R | V | 20 | Q |
| `/<r>/internal_tf/fastlio`, `/<r>/internal_tf/bievr` | TFMessage | FAST-LIO, BIEVR-LIO | nobody | R | V | tf2's | the backend's own `camera_init` TF stays off `/tf`, as in ROS 1 |

### GBPlanner 3 / CUTE (our patches, `patches/after_cute_ros2/`)

The planner's ROS 2 tree subscribes everything best effort and volatile (its `ros1_compat` layer: "best effort accepts both
reliable and best-effort publishers"). For the inputs our patches add, that would differ from ROS 1 in two ways: a
`team_known` increment lost under load is never sent again, so the teammates' map would keep a hole; and a latched message
sent before the planner subscribed (a target, the agreement's switch, the hold) would be missed. So these use rclcpp directly
(`gbplanner/reliable_subscribe.h`), with rules Q and L. Upstream's own inputs are unchanged.

| Topic | Type | Pub | Sub | Rel | Dur | Depth (sub) | Rule |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `/<r>/gbplanner/coop/mate_frame` | TransformStamped | coop_view | planner | R | V | 20 | Q |
| `/<r>/gbplanner/coop/team_known` | PointCloud2 | coop_view | planner | R | V | 200 | Q |
| `/<r>/gbplanner/coop/mate` | Odometry | coop_view | planner | R | V | 20 | Q |
| `/<r>/rf_arrival_hold` | Bool | inlet | planner | R | TL | 2 | L |
| `/<r>/gbplanner/coop_target`, `/<r>/gbplanner/coop_assign` | PointStamped, PointCloud2 | coop_node | planner | R | TL | 2 | L |
| `/<r>/gbplanner/coop/cbba_enabled` | Bool | coop_node | planner | R | TL | 2 | L |
| `/<r>/coop/assigned` | String | coop_node | planner | R | TL | 5 | L |
| the RSSI cue (`rssi_cue_topic`; `/<r>/gbplanner/rssi_cue`) | Vector3Stamped | inlet | planner | R | TL | 1 | L |
| the RSSI target (`rssi_target_topic`; `/<r>/gbplanner/rssi_target`) | PointStamped | inlet | planner | R | V | 1 | Q |
| `/<r>/rssi_post_join_guidance` (`rssi_whole_team_topic`) | Bool | inlet | planner | R | TL | 2 | L |
| `/<r>/gbplanner/coop/known`, `self`, `status`; the RSSI status; `/<r>/gbplanner/rssi_release_abort` | PointCloud2, Odometry, String | planner | coop_view, coop_node, inlet | R | V | 50, 5, 20; 20; 2 (pub) | Q |
| `/<r>/gbplanner/no_route` (with `PlanningParams/route_recheck`) | Bool | planner | coop_node (with `no_route_giveback`) | R | V | 5 (pub), 5 (sub) | Q |

A TL subscription does not connect to a volatile publisher: a tool that publishes one of the TL topics must publish TL.

## Python nodes and a fast `/clock`

rclpy handles every `/clock` message in python, so `use_sim_time` costs a python node CPU at the clock's rate. The rates
our simulators give, from their sources: HERCULES 200 Hz (its 5 ms lockstep step), MARE at most 200 Hz
(`simclock.MaxRateHz` 200 in its UnrealSimClock plugin, one message per world tick), MarsLab 60 Hz (one per 1/60 s step).
Gazebo Classic (ROS 1) gives 1000 Hz.

Measured 2026-12-25 at 200 Hz in real time, 20 s each, synthetic input at the node's usual rates, `nice 19`, host load 7 to 9
on 20 threads. Lag: answer time of the node's own parameter service, asked at 20 Hz, which its callback thread serves.

| Node | Reads the clock for | CPU | Lag p95 / max |
| --- | --- | --- | --- |
| `coop_view` | its 0.5 s timer, log stamps | 37 % | 2.8 / 5.1 ms (at 1000 Hz: 86 %, 3.0 / 24 ms) |
| `teammate_crop` | log stamps | 26 % | 7.9 / 10.4 ms; cloud in to cloud out at most 9.4 ms |
| `map_dump` | its 1 s timer | 24 % | 4.0 / 6.6 ms |
| `sionna_observation` | the observations' stamps | 23 % | 2.4 / 3.4 ms |
| `skid_rerun_logger` | the time axis of the recording | 67 % | 5.7 / 8.6 ms |
| `lio_odom_adapter`, `bievr_odom_relay`, KISS-IMU | nothing | | `use_sim_time` not set (`lio_backend.launch.py`) |

No node falls behind at 200 Hz, so nothing was changed.

## Exceptions

- **The relay's delivered topics (`/<b>/skid/link/<a>/<name>`) are TL, their subscriptions V.** In ROS 1 the relay
  latched them, which keeps the last message only; a TL publisher of depth `queue_size` (100) keeps up to 100. The
  consumers (coop_node, coop_view, the merge node) read them as a stream: auction rounds, map increments, poses. A TL
  subscription that starts late would get up to 100 old messages, which no ROS 1 node ever got, so they stay V. The
  QoS pair test allows exactly this pattern (`ALLOWED`).

## Open

- `/<r>/skid/map_merge/state` and `/<r>/pose_reference_status`: the ported subscriptions disagree with each other
  (V and TL); their publishers are not ported. When they are, their ROS 1 latch decides, and the subscriptions follow.
- `rf_arrival_hold` may also be published by the planner (TARE) in configurations that do not use the inlet; that
  publisher must be TL when it is ported, or it will not connect to the TL subscriptions.
