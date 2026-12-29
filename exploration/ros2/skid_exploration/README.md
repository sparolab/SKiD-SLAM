# skid_exploration (ROS 2), first part: the odometry backends

Twin of `exploration/ros1/skid_exploration`. Ported so far: `lio_backend.launch` with its FAST-LIO parameters, and
the two nodes of ours around the backends. The ROS-free logic of both nodes is the ROS 1 scripts' own code, installed from
that directory as python modules.

```bash
exploration/scripts/setup/setup_odometry_ros2.sh <workspace>     # FAST-LIO, BIEVR-LIO, KISS-IMU at their pinned commits, patched
colcon build --packages-up-to skid_exploration --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=$ROS_DISTRO
ros2 launch skid_exploration lio_backend.launch.py robot:=robot2 sensor:=avia backend:=fastlio
```

| `backend` (or `SKID_R<n>_LIO_BACKEND`, `SKID_LIO_BACKEND`) | ROS 2 |
| --- | --- |
| `fastlio` | FAST-LIO, branch ROS2 `cc3c9e8` + `patches/fast_lio_ros2.patch` |
| `kissimu` | KISS-IMU `ros-wrappers` `d76083b`, its `kiss_imu_ros2`, unmodified |
| `bievr` (ANYmal C only) | BIEVR-LIO `c604b70` through `bievr_lio_ros2`, and `bievr_odom_relay.py` |
| `kissicp` | **KISS-ICP is not ported to ROS 2** and is left out; the launch file refuses it with a message (ROS 1: `kiss_odom.py`) |
| `gt` (the default) | **not ported**, refused with a message: its bridges read Gazebo Classic's model states |

The other refusals are those of `run_scene.sh` and `load_scene_profile.py`: `bievr` on another platform or fleet-wide,
`fastlio_hf`, an unknown value, a missing build, config or python package.

The planner (GBPlanner 3 / CUTE) is set up by `exploration/scripts/setup/setup_planner_ros2.sh`; its replay against ROS 1 is in
`test/planner_replay/`. Its launch files, the terrain nodes and `gbplanner_elevation_map.py` are not ported yet.

## Differences from ROS 1

| ROS 1 | ROS 2 | Why |
| --- | --- | --- |
| FAST-LIO `preprocess/lidar_type: 4` (MARSIM) | `preprocess.lidar_type: 104` | 4 is MID360 in FAST-LIO's ROS 2 branch, and stays so |
| FAST-LIO main loop at 5 kHz | a 100 Hz timer on the node clock (upstream), one scan per tick | Upstream's ROS 2 node; a pose comes up to 10 ms of simulated time later |
| `lio_backend.launch` is not loaded for `gt` | the launch file refuses `gt` | No ground-truth bridge exists yet; nothing would publish the odometry |
| refusals in `run_scene.sh` | in the launch file | The ROS 2 side has no run script yet |
| `required="true"`; a failed BIEVR-LIO start ends the run with exit code 3 | the node's exit shuts the launch down; the code 3 is the relay's own | `ros2 launch` does not pass a node's exit code on |
| `SKID_KISSIMU_PYTHONPATH` default `/kiss/.pydeps38` | `/kiss/.pydeps312` (`docker/kiss_pydeps312.txt`) | Python 3.12 |
| every node follows `/use_sim_time` | FAST-LIO and BIEVR-LIO only | rclpy handles each `/clock` message in python; KISS-IMU fell behind real time with it (Results). The python nodes read no clock: every time is a message's stamp |
| relay and adapter: one thread per subscriber | one thread | rclpy; the order of messages of one topic is the same |

QoS: `exploration/ros2/QOS.md`. No gravity value was changed in any backend (all assume 9.8 m/s^2).
Not ported: `fastlio_cloud_filter` (the gated streams `/<robot>/fastlio/points` and `imu`), the gravity adapter, and everything
else of the ROS 1 package.

## Checks

- `colcon test --packages-select skid_exploration`: parameter files against the ROS 1 ones; the launch file's nodes,
  parameters, remaps and refusals; both nodes on synthetic messages (twins of the ROS 1 rostests); the ROS 1 package's
  ROS-free tests in place; and `test_backends_synthetic.py`: each backend that is built, on a **synthetic** room.
- `test/replay/`: the same recorded input through the ROS 1 launch file and this one.

## Results (2026-12-25)

Input: robot2 (ANYmal C, avia) of the kept run `anchor_run_wv6I2V`, `robot2_sensors.bag`: 5961 scans at 10 Hz, IMU at about 198 Hz, 132 m.
The raw cloud and IMU went through the cloud filter's rules offline (`make_input.py`), because the filter is not ported.
KISS-IMU: the first 300 s (3000 scans, 54 m). It is robot2's data only; pp runs KISS-IMU on the drone.

**Agreement with ROS 1**, lockstep: the replay waits for the pose of each scan, so this says nothing about real-time
behaviour. Limits written down before the first run, on `/robot2/fastlio/odometry`, scan by scan, without alignment: S = the
difference of two ROS 1 runs; at most max(2 S, 0.05 m) and max(2 S, 0.20 deg) at every scan; the same scans have a pose.
S is 0 (KISS-IMU: 2e-9 m), so the limits are 0.05 m and 0.20 deg.

| Backend | position rms / max | rotation rms / max | Limits | Error against the simulator, ROS 1 / ROS 2 (rmse) |
| --- | --- | --- | --- | --- |
| FAST-LIO | 0.009 m / **0.165 m** | 0.033 / **0.238 deg** | **not met**: 23 of 5958 scans over 0.05 m, all in one 2.3 s stretch | 0.374 and 0.333 / 0.333 m |
| BIEVR-LIO | 0.004 m / 0.034 m | 0.030 / **0.479 deg** | position met, **rotation not met**: 6 of 5959 scans over 0.20 deg | 0.117 / 0.124 m |
| KISS-IMU | 3e-10 m / 9e-9 m | 6e-10 / 2e-9 deg | met | 0.422 / 0.422 m |

The FAST-LIO row was measured with the Avia values both sides had then (`acc_cov`, `gyr_cov` 0.1, filter sizes 0.5 m).
Since 2026-12-28 both files have 0.001 and 0.25 m (`test_lio_config_parity.py`); the comparison was not made again with
them (the recorded input was not at hand).

The two errors of FAST-LIO in ROS 1 are of two runs with the same trajectory, whose first published pose differs by one scan
(the error is aligned at the first pose). ROS 2 repeats itself exactly as well.

What the missed limits are (a diagnosis; the limits stay): the spread of ROS 1 against itself from rounding alone. Five more
replays of each ROS 1 node over the full length, every x, y and z of every point moved by -1, 0 or +1 float32 step (at most
0.015 mm), seeds 11 to 15, each compared with the unmoved ROS 1 run. The reading was written down before the runs: ROS 2
inside the range = no evidence of a port error, outside = look for one.

| | largest position difference | largest rotation difference | rmse against the simulator, same scans |
| --- | --- | --- | --- |
| FAST-LIO, seeds 11 to 15 | 0.313, 0.108, 0.313, 0.312, 0.316 m | 0.975, 0.328, 1.027, 0.891, 0.977 deg | 0.437, 0.333, 0.438, 0.437, 0.439 m |
| range | 0.108 to 0.316 m | 0.328 to 1.027 deg | 0.333 to 0.439 m (unmoved: 0.333) |
| ROS 2 | 0.165 m | 0.238 deg | 0.333 m |
| BIEVR-LIO, seeds 11 to 15 | 0.042, 0.043, 0.032, 0.037, 0.042 m | 0.485, 0.491, 0.490, 0.485, 0.387 deg | 0.121, 0.121, 0.124, 0.117, 0.122 m |
| range | 0.032 to 0.043 m | 0.387 to 0.491 deg | 0.117 to 0.124 m (unmoved: 0.117) |
| ROS 2 | 0.034 m | 0.479 deg | 0.124 m |

ROS 2 is inside the range in every number but one: FAST-LIO's rotation difference is below it, so ROS 2 is closer to ROS 1
there than any of the moved ROS 1 runs. No evidence of a port error. FAST-LIO's result on this recording is itself unstable:
four of the five moved runs end up on another solution, with a third more error.

BIEVR-LIO also differs by 2.7 mm at its second pose, where moved points give only 0.03 mm. That is not a port error
either. With both libraries instrumented (temporary builds), everything up to the first registration is bit-identical over
the first scans: IMU samples (20, 22, 22 per scan, stamps and values), scan stamps, per-point times, points after the range
filter, start biases, scale and rotation, predicted state, undistorted points, downsampled points, and the two sets the
registration uses. The first quantity that differs is the map built from the first scan, in 4 of its 321 voxels, and then the
first registration (0.01 mm). Two operations cause it:
1. `BIEVRMap::updateNormal` takes a voxel's normal from Eigen's `SelfAdjointEigenSolver`. The sign of an eigenvector is
   arbitrary, and it came out opposite in those 4 voxels (Eigen 3.3.7 with GCC 9, 3.4.0 with GCC 13). The sign fixes the axes
   of the voxel's image, so its pixels fall differently.
2. The order of equal elements in `tbb::parallel_sort` (TBB 2020.1, 2021.11), from the second registration on: voxels are
   ranked by a score that is often 0.
With a stable sort and a fixed sign convention in both test builds, ROS 1 and ROS 2 agree within 1e-10 m for the first 189
scans; over the whole recording rounding then separates them by at most 0.039 m and 0.121 deg. The library itself is not
changed: these builds only show the cause, and the missed rotation limit above stays the result.

**At normal speed** (rate 1.0, nothing waits, first 120 s = 1200 scans; one backend at a time, `nice 19`, at most 3 to 3.6
cores, 1-minute host load 3 to 7 on 20 threads): scans without a pose after the first pose, and the time from publishing a
scan to receiving its pose on `lio_core/odometry`.

| Backend | ROS 1: no pose, mean / p95 / max | ROS 2: no pose, mean / p95 / max |
| --- | --- | --- |
| FAST-LIO | 0, 19 / 28 / 86 ms | 0, 23 / 33 / 62 ms |
| BIEVR-LIO | 0, 32 / 42 / 103 ms | 0, 32 / 42 / 54 ms |
| KISS-IMU | 0, 81 / 132 / 184 ms | 0, 89 / 159 / 387 ms |

FAST-LIO's and BIEVR-LIO's poses are identical to the lockstep ones (KISS-IMU: within 1e-9 m), so no IMU sample was lost
either. KISS-IMU has little room at 10 Hz (p95 above the 100 ms scan period) in both. With `use_sim_time` and a 500 Hz
`/clock` its ROS 2 node did not keep up: 643 of 1190 poses after 120 s, more than 70 s behind; hence the launch file does not
set it.

KISS-IMU over 300 s (3000 scans, rate 1.0, one side at a time, at most 3 cores, `nice 19`; i9-10900X, 20 threads, 1-minute
host load 12 (at most 16) for ROS 1 and 11 (at most 14) for ROS 2):

| | ROS 1 | ROS 2 |
| --- | --- | --- |
| scan to pose, mean / p95 / max | 82 / 113 / 192 ms | 75 / 115 / 238 ms |
| CPU per scan | 158 ms | 139 ms |
| largest backlog: scans waiting, age of the oldest | 1, 0.10 s | 2, 0.20 s |
| delay per 30 s, first to last | 81 ... 85 ms (76 to 87) | 66 ... 80 ms (66 to 86) |
| growth of the delay over the run (line fit) | 0.03 ms per minute | 0.8 ms per minute |
| scans without a pose | 0 | 0 |

The backlog is measured by the replay itself, from the times at which it published each scan and received its pose
(`lio_replay.py`, `backlog`): at each publication, the earlier scans that have no pose yet, and the age of the oldest. It
includes the transport both ways. The delay does not build up in either.

Not covered: robot1 (os1) and robot3 (mid360) have no recorded input; all backends together, or beside the simulator and
planners; warm-start learning; the re-level on recorded data.

```bash
python3 make_input.py <robot2_sensors.bag> <input>                    # ROS 1 (rosbag)
python3 drive_ros1.py fastlio <input> <out1>                          # ROS 1, with a roscore; the ROS 1 lio_backend.launch
python3 drive_ros2.py fastlio <input> <out2> [--realtime] [--seconds 120]
python3 compare_odom.py <input> <out1> <out2>
```

A replay in a container that is paused for more than 20 s loses messages after it: Fast DDS drops peers it has not heard from.
`test/replay/fastdds_no_lease.xml` prevents that (replays only).
