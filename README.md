# marslab_exploration

Autonomous exploration on [MarsLab](https://github.com/kimhoyun-robotair/MarsLab) (NVIDIA Isaac Sim 5.x, ROS 2 Jazzy) with [GBPlanner](https://github.com/ntnu-arl/gbplanner_ros) (`gbplanner3`, ROS 1 Noetic), unmodified.

MarsLab and GBPlanner run in separate containers. A small TCP relay connects them: ROS 2 topics go to ROS 1 and velocity commands come back.

```
MarsLab (Isaac Sim, ROS 2)                         GBPlanner (ROS 1 Noetic)
 /rover/GT_Trajectory ─┐                          ┌─ /gt_odom, TF world→Body_Chassis
 /rover/lidar/points  ─┼─ bridge/ros2_side.py ⇄ bridge/ros1_side.py ─┼─ /input_pointcloud (rover body removed)
 /clock               ─┘        (TCP)                                └─ /clock
 /rover/cmd_vel ◄──────────────────────────────── /cmd_vel ◄─ bridge/follower.py ◄─ /gbp/trajectory (PCI)
                                                  bridge/elevation_map.py ─► /elevation_map (ground mode)
```

## Layout

| Path | What |
|---|---|
| `thirdparty/MarsLab` | MarsLab, pinned |
| `thirdparty/gbplanner/*` | GBPlanner and its non-simulator dependencies, pinned to `packages_exact.repos` (`config/gbplanner/deps.txt`) |
| `bridge/` | ROS 2 / ROS 1 relay, elevation map, pure-pursuit follower |
| `config/gbplanner/` | GBPlanner ground-mode settings for the Perseverance rover |
| `config/marslab/perseverance_lidar.patch` | LiDAR minimum range 1.0 m and vertical FOV 90 deg |
| `launch/gbplanner_marslab.launch` | GBPlanner + PCI (+ rosbag) |
| `scripts/` | `setup.sh`, `run.sh`, `capture.sh`, `stop.sh` |
| `tools/` | Track logger, top-down snapshot, camera grab, video |

## Run

```bash
git clone --recursive git@github.com:sparolab/marslab_exploration.git && cd marslab_exploration
ACCEPT_EULA=Y scripts/setup.sh   # set ACCEPT_EULA only after reading the Isaac Sim licence
scripts/run.sh                   # MarsLab, relay, GBPlanner; starts automatic exploration
scripts/capture.sh               # optional: frames every 10 s → runs/explore.mp4
scripts/stop.sh
```

What you need:
- an RTX GPU with the NVIDIA container runtime;
- the `nvcr.io/nvidia/isaac-sim:5.1.0` image;
- about 1 GB for the Jezero Plain scene, which `setup.sh` downloads from the MarsLab scene folder.

Logs and outputs go to `runs/`.

## Changes needed to make it work

1. **LiDAR vertical FOV.** The stock 3D LiDAR sits 2.2 m up with ±22.5 deg, so ground is first seen 5.3 m from the rover. The patch widens this to ±45 deg, so ground is seen from 2.2 m.
2. **World origin.** The relay moves the world origin to the rover's start pose. Jezero ground is at z ≈ 17 m, but the GBPlanner configs assume ground near z = 0.
3. **Ground mode needs `/elevation_map`.** `elevation_map.py` keeps the lowest LiDAR z per 1 m cell.
   - Cells under the rover are filled with the rover's own ground height, since the LiDAR never sees them.
   - Gaps between LiDAR rings are filled from at least 2 measured neighbours.
4. **Final heading.** GBPlanner often picks a nearby viewpoint with a new heading, because the rear 140 deg of the LiDAR is blind. `follower.py` turns in place to the path's final yaw; otherwise the rover keeps re-planning the same short path.
5. **Build fixes.**
   - Dependencies are pinned to `packages_exact.repos`, because current `kindr` master needs CMake ≥ 3.28.
   - The build uses the system CMake 3.16.
   - Simulator packages are blacklisted, and `manhole_detector_ros` is left out.

## ROS 2 port of GBPlanner (no ROS 1 needed)

`ros2/` holds a ROS 2 Jazzy port of GBPlanner (`gbplanner3`), PCI, voxblox (NTNU fork) and the planner
messages. The algorithm sources are unchanged; only the ROS API is ported:

- `ros2/ros1_compat/` is a header-only shim for what the planner uses hundreds of times with one-to-one
  rclcpp equivalents: logging, the global parameter getter, `ros::Time`/`Duration`, `tf` math, a
  NodeHandle-style publisher/subscriber/service/timer wrapper and `tf::TransformListener`.
- Execution model as in ROS 1: subscriptions, services and timers are processed one at a time inside
  `spin()`/`spinOnce()`; service-client responses arrive on a separate thread.
- Messages renamed for rosidl (`pci_geofence.srv` -> `PciGeofence.srv`, `kManual` -> `K_MANUAL`).
- voxblox_ros: ported from the NTNU fork used by GBPlanner (ESDF/TSDF servers, transformer only), using
  the voxblox ROS 2 work in ethz-asl/voxblox#413 as reference. `mav_msgs` is the official `ros2` branch.
- Fix: `Gbplanner::odometryCallback`/`processPose` left the pitch `state[4]` uninitialised; it now starts
  at zero (the ROS 1 original gives build-dependent gains because of this).

MarsLab is ROS 2, so the port runs without any bridge: `nodes/` (start-pose world origin + TF + LiDAR
body filter, elevation map, pure-pursuit follower) and `launch/gbplanner_marslab.launch.py`.

```bash
# inside a ROS 2 Jazzy container with this repo at /ws
cd /ws && mkdir -p port_ws && ln -sfn ../ros2 port_ws/src && cd port_ws && colcon build
source install/setup.bash && ROS_DOMAIN_ID=42 ros2 launch /ws/launch/gbplanner_marslab.launch.py
ros2 service call /planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger
```

### Equivalence with the ROS 1 original (`tests/`)

| Test | Result |
|---|---|
| Same input bag (60 s, 877 clouds) into both: voxblox TSDF | Same cloud sequence integrated; voxels bit-identical 85.8 % (ROS 1 vs ROS 1 rerun: 86.5 %, the `fast` integrator is not deterministic); observed voxels 206,134 vs 206,126 |
| Same map, elevation map, pose and sampler seed (`GBPLANNER_SEED`), 3 seeds | Graph (vertices, edges), best-path gain and path bit-identical for all seeds |

`tests/gbplanner_seed_ros1.patch` and `tests/gbplanner_state_zero_ros1.patch` apply the same seed hook
and pitch initialisation to the ROS 1 original for these comparisons.

## Current limitations

- Odometry is ground truth (`/rover/GT_Trajectory`). Wheel odometry (`/rover/odom`) or LiDAR odometry is the next step.
- MarsLab renders with ray tracing at about 0.4× real time on an RTX A6000.
- Only one rover, Perseverance, is tested.

## Available in MarsLab

- **Rovers:**
  - Perseverance: 3D LiDAR (Ouster OS1-128 profile, 220 deg horizontal), 2D LiDAR, RGB/depth.
  - Curiosity (16 cameras), Opportunity and Spirit (8 cameras each): no LiDAR in the stock profiles.
- **Sensors:** RGB, depth, camera point cloud, 2D/3D LiDAR, IMU (raw/noisy), wheel odometry, ground truth.
- **Scenes:** prebuilt USDZ, downloaded separately.

  | Scene | Size |
  |---|---|
  | Jezero Plain | 0.87 GB |
  | Main Crater | 0.66 GB |
  | Grand Canyon | 0.98 GB |
  | Mars Base | 1.9 GB |

- **Environment settings:** gravity, sun position and intensity, dust optical depth, fog, sky dome.
