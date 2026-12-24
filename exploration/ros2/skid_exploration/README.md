# skid_exploration (ROS 2), first part: the odometry backends

Twin of `exploration/envs/common/ros1/skid_exploration`. Ported so far: `lio_backend.launch` with its FAST-LIO parameters, and
the two nodes of ours around the backends. The ROS-free logic of both nodes is the ROS 1 scripts' own code, installed from
that directory as python modules.

```bash
exploration/scripts/setup_odometry_ros2.sh <workspace>     # FAST-LIO, BIEVR-LIO, KISS-IMU at their pinned commits, patched
colcon build --packages-up-to skid_exploration --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=$ROS_DISTRO
ros2 launch skid_exploration lio_backend.launch.py robot:=robot2 sensor:=avia backend:=fastlio
```

| `backend` (or `SKID_R<n>_LIO_BACKEND`, `SKID_LIO_BACKEND`) | ROS 2 |
| --- | --- |
| `fastlio` | FAST-LIO, branch ROS2 `cc3c9e8` + `patches/fast_lio_ros2.patch` |
| `kissimu` | KISS-IMU `ros-wrappers` `d76083b`, its `kiss_imu_ros2`, unmodified |
| `bievr` (ANYmal C only) | BIEVR-LIO `c604b70` through `bievr_lio_ros2`, and `bievr_odom_relay.py` |
| `kissicp` | **not ported**, refused with a message (ROS 1: `kiss_odom.py`) |
| `gt` (the default) | **not ported**, refused with a message: its bridges read Gazebo Classic's model states |

The other refusals are those of `run_scene.sh` and `load_scene_profile.py`: `bievr` on another platform or fleet-wide,
`fastlio_hf`, an unknown value, a missing build, config or python package.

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

The two errors of FAST-LIO in ROS 1 are of two runs with the same trajectory, whose first published pose differs by one scan
(the error is aligned at the first pose). ROS 2 repeats itself exactly as well.

What the missed limits are (a diagnosis; the limits stay): both ROS 1 nodes were run again for 200 s with every input
coordinate moved by at most one float32 step. Against its own unchanged run, ROS 1 FAST-LIO then differs by up to 0.141 m /
0.18 deg and 0.211 m / 1.11 deg (two seeds), ROS 1 BIEVR-LIO by up to 0.039 m / 0.490 deg and 0.051 m / 0.233 deg; the
0.49 deg is at the same scan as the ROS 2 peak. So differences of this size come from rounding alone, and the ROS 2 build has
another compiler, Eigen, PCL and TBB. BIEVR-LIO also differs by 2.7 mm at its second pose, where the rounding test gives only
0.03 mm. Most of that is the order of equal elements in its `tbb::parallel_sort` calls, which depends on the TBB version (it
ranks voxels by a score that is 0 for all of them at the start): with a stable sort in a test build of the library on both
sides, the second pose differs by 0.48 mm. ROS 1 with the stable sort differs from ROS 1 without it by up to 0.023 m / 0.498 deg.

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
