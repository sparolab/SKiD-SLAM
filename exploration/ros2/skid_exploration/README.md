# skid_exploration (ROS 2): the odometry backends

Twin of `exploration/ros1/skid_exploration`. Ported: `lio_backend.launch` with its FAST-LIO parameters, and the two nodes
of this repository around the backends. The ROS-free logic of both nodes is the ROS 1 package's own code, installed from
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
| every node follows `/use_sim_time` | FAST-LIO and BIEVR-LIO only | rclpy handles each `/clock` message in python; KISS-IMU falls behind real time with it (Real time, below). The python nodes read no clock: every time is a message's stamp |
| relay and adapter: one thread per subscriber | one thread | rclpy; the order of messages of one topic is the same |

QoS: `exploration/ros2/QOS.md`. No gravity value was changed in any backend (all assume 9.8 m/s^2).
Not ported: `fastlio_cloud_filter` (the gated streams `/<robot>/fastlio/points` and `imu`), the gravity adapter, and everything
else of the ROS 1 package.

## Checks

- `colcon test --packages-select skid_exploration`: parameter files against the ROS 1 ones; the launch file's nodes,
  parameters, remaps and refusals; both nodes on synthetic messages (twins of the ROS 1 rostests); the ROS 1 package's
  ROS-free tests in place; and `test_backends_synthetic.py`: each backend that is built, on a **synthetic** room.
- `test/replay/`: the same recorded input through the ROS 1 launch file and this one.

## Agreement with ROS 1

`test/replay/` sends one recorded input through `lio_backend.launch` of ROS 1 and `lio_backend.launch.py` of ROS 2 and
compares `/robot2/fastlio/odometry` scan by scan, without alignment. The input is an ANYmal C with an Avia in the simulated
campus: 5961 scans at 10 Hz, IMU at about 198 Hz, 132 m (KISS-IMU: the first 3000 scans, 54 m). The cloud filter is not
ported, so `make_input.py` applies its rules to the raw cloud and IMU offline. The replay waits for the pose of each
scan, so these numbers do not depend on the machine's speed. The limits are 0.05 m and 0.20 deg at every scan.

| Backend | position rms / max | rotation rms / max | Limits | Error against the simulator, ROS 1 / ROS 2 (rmse) |
| --- | --- | --- | --- | --- |
| FAST-LIO | 0.009 m / **0.165 m** | 0.033 / **0.238 deg** | **not met**: 23 of 5958 scans over 0.05 m, all in one 2.3 s stretch | 0.333 to 0.374 (two runs) / 0.333 m |
| BIEVR-LIO | 0.004 m / 0.034 m | 0.030 / **0.479 deg** | position met, **rotation not met**: 6 of 5959 scans over 0.20 deg | 0.117 / 0.124 m |
| KISS-IMU | 3e-10 m / 9e-9 m | 6e-10 / 2e-9 deg | met | 0.422 / 0.422 m |

The FAST-LIO row was measured with `acc_cov` and `gyr_cov` 0.1 and filter sizes of 0.5 m on both sides. The Avia files now
have 0.001 and 0.25 m in ROS 1 and ROS 2 (`test_lio_config_parity.py`); there is no comparison with these values.

The differences that miss a limit are no larger than what rounding alone does to ROS 1. When every coordinate of every point is
moved by at most one float32 step (0.015 mm), ROS 1 differs from its own unmoved replay by:

| Five moved replays each | largest position difference | largest rotation difference | rmse against the simulator |
| --- | --- | --- | --- |
| FAST-LIO | 0.108 to 0.316 m | 0.328 to 1.027 deg | 0.333 to 0.439 m |
| BIEVR-LIO | 0.032 to 0.043 m | 0.387 to 0.491 deg | 0.117 to 0.124 m |

FAST-LIO is itself unstable on this recording: four of the five moved replays end up on another solution, with a third
more error. In BIEVR-LIO two operations depend on the library versions: the sign of the voxel normal that Eigen's
`SelfAdjointEigenSolver` returns in `BIEVRMap::updateNormal` (Eigen 3.3.7 against 3.4.0), and the order of equal elements
in `tbb::parallel_sort` (TBB 2020.1 against 2021.11). With a fixed sign and a stable sort ROS 1 and ROS 2 agree within
1e-10 m for the first 189 scans. The library is not changed here.

There is no such comparison for the Scout (os1) and the drone (mid360), or for the re-level option.

## Real time

The same input at normal speed, nothing waits: the first 120 s (1200 scans), one backend at a time, on at most 3 to 3.6
cores. No scan after the first pose stays without a pose. Time from publishing a scan to receiving its pose on
`lio_core/odometry`:

| Backend | ROS 1: mean / p95 / max | ROS 2: mean / p95 / max |
| --- | --- | --- |
| FAST-LIO | 19 / 28 / 86 ms | 23 / 33 / 62 ms |
| BIEVR-LIO | 32 / 42 / 103 ms | 32 / 42 / 54 ms |
| KISS-IMU | 81 / 132 / 184 ms | 89 / 159 / 387 ms |

KISS-IMU has little room at 10 Hz (p95 above the 100 ms scan period), but over 300 s its delay does not build up in either
version (at most two scans waiting). With `use_sim_time` and a 500 Hz `/clock` its ROS 2 node does not keep up: 643 of 1190
poses after 120 s, more than 70 s behind. The launch file therefore does not set it.

These numbers are for one backend alone, not beside the simulator and the planners.

## Run the replay

In `test/replay/`:

```bash
python3 make_input.py <robot2_sensors.bag> <input>                    # ROS 1 (rosbag)
python3 drive_ros1.py fastlio <input> <out1>                          # ROS 1, with a roscore; the ROS 1 lio_backend.launch
python3 drive_ros2.py fastlio <input> <out2> [--realtime] [--seconds 120]
python3 compare_odom.py <input> <out1> <out2>
```

A replay in a container that is paused for more than 20 s loses messages after it: Fast DDS drops peers it has not heard from.
`test/replay/fastdds_no_lease.xml` prevents that (replays only).
