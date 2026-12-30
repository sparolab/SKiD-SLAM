# Glossary

[← exploration README](../README.md)

Names that you meet in this code, one line each.

## This project

| Name | Meaning |
|---|---|
| SKiD-SLAM | the multi-robot mapping of this repository: SOLiD, KISS-Matcher and distributed map fusion (`core/`, `ros1/`, `ros2/`) |
| SKiD-SLAM++ | SKiD-SLAM with a heterogeneous team that explores together (`exploration/`) |
| `skidpp`, `skid_*` | short forms of the two in names of packages, settings (`SKID_*`) and folders |
| robot1, robot2, robot3 | wheeled robot, legged robot, drone |
| scene | a place with its settings: `campus`, `mine`, `indoor`, `tunnel` (Gazebo), `town`, `city` (HERCULES) |
| profile | the file of a scene in `configs/`; all profiles build on `flow.env`, and that on `skidpp.env` |
| `campus_basic` | the campus with a simpler cooperation: a robot keeps its region until the next auction |
| `anchor_run_XXXXXX` | folder of a run in a Gazebo scene, named after the radio anchor; it is not about one kind of run |
| `hercules_run_XXXXXX` | folder of a run in town or city |
| slot | number that shifts the ports of ROS and Gazebo (`SKID_SLOT`) |
| `*_three.launch` | launch file of a team of three robots |

## Robots and simulators

| Name | Meaning |
|---|---|
| Scout, Husky | wheeled robots of AgileX and Clearpath. The Scout runs in Gazebo, the Husky in HERCULES |
| ANYmal C, ANYmal D, Go2 | legged robots of ANYbotics and Unitree. The ANYmal D runs in Gazebo, the Go2 in HERCULES; the ANYmal C only on request |
| OS1, Avia, Mid-360 | LiDARs of Ouster (Scout) and Livox (ANYmal, drone) |
| HERCULES | simulator on Unreal Engine and MuJoCo, used for town and city |
| tbai | control framework for legged robots; it runs the walking policy of the ANYmal |
| CHAMP | controller for quadrupeds, the alternative to tbai (`SKID_ANYMAL_CONTROLLER=champ`) |
| AEDE | Autonomous Exploration Development Environment: the scenes campus, indoor and tunnel, and the local planner of the wheeled robot |

## Odometry and matching

| Name | Meaning |
|---|---|
| FAST-LIO, BIEVR-LIO, KISS-IMU | LiDAR-inertial odometry of the wheeled robot, the legged robot and the drone |
| keyframe | a scan with its pose that is kept for matching, one per simulated second |
| descriptor | a short summary of a scan, to find places that were seen before |
| SOLiD | the descriptor used by default (`SKID_MATCHER=solid`) |
| InLiER | another descriptor, an option (`SKID_MATCHER=inlier`) |
| `InLiER++`, `inlierpp` | the message in which a robot sends InLiER descriptors to its teammates |
| Commerge++ | selects and checks registrations between robots; a worker process of each robot (`core/commergepp`) |
| KISS-Matcher, small_gicp | registration of two scans: first without a starting guess, then refined |
| PCM | pairwise consistency maximization: keeps the largest set of registrations that agree with each other |
| level gate | refuses a registration that would tilt one robot's ground against the other's |
| own loops, intra | loop closures inside the map of one robot (`skid_intra`) |
| join | two robots' maps become one; from then on each knows the frame of the other |
| `official_keyframe_adapter`, `official_*` | the node that makes keyframes. "official" only says that the descriptor comes from its authors' own code, not from a copy |
| kfdump | file with the keyframe scans of a robot, for the evaluation |

## Exploration

| Name | Meaning |
|---|---|
| GBPlanner 3 | graph-based exploration planner of every robot |
| CUTE, CUTE-Planner | adds uneven ground to GBPlanner: an elevation map that says where the wheeled robot can drive |
| ART | planner for legged robots; it leads robot2 along the path of GBPlanner |
| flight layer | `skid_aerial_navigation`: flies the drone to one goal at a time through space that it has seen to be free |
| FUEL | the drone planner from which the flight layer takes its map and trajectory code |
| frontier | border between known free space and unknown space |
| region | a group of frontiers that the team hands to one robot |
| CBBA | consensus-based bundle algorithm: the auction in which the robots agree on the regions without a server |
| give back | a robot that cannot reach its region, or has reached it, returns it to the team |
| homing | the planner sends the robot back to its start, for example when its time is used up |

## Radio and meetings

| Name | Meaning |
|---|---|
| anchor | a fixed radio transmitter near which the robots gather at the start. They measure how strong it is, not where it is |
| RSSI | received signal strength, in dBm |
| cue | the direction in which the signal of the anchor grows |
| hold level | level at which a robot counts as arrived and holds near the anchor (`SKID_ARRIVAL_DBM`) |
| whole team | every robot holds the frames of all teammates |
| release | the end of the hold at the anchor, or of an assigned region on arrival (`SKID_COOP_RELEASE_ON_ARRIVAL`) |
| proximity meeting | two robots that come near each other register once more and hold an auction |
| link relay | `skid_link_relay`: passes messages between robots while the radio level allows it |
| `sionna_*` | names of the simulated radio (`skid_rf_sim`). It computes the level from distance alone; Sionna, a ray tracer, is not used |
| fence | outline of the test area that planners and region agreement get in campus and city (`SKID_SCENE_FENCE`) |
| ground truth, GT | poses from the simulator: for radio, logs, viewer and evaluation only |
