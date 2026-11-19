# marslab_exploration

Autonomous exploration on [MarsLab](https://github.com/kimhoyun-robotair/MarsLab) (NVIDIA Isaac Sim 5.x, ROS 2 Jazzy) with
[GBPlanner](https://github.com/ntnu-arl/gbplanner_ros) (`gbplanner3`), ported to ROS 2 Jazzy in `ros2/`.
Everything runs on ROS 2; the ROS 1 original is kept only for equivalence tests (`legacy_ros1/`).

```
MarsLab (Isaac Sim, ROS 2)            ROS 2 Jazzy container
 /rover/GT_Trajectory  ──► nodes/marslab_adapter.py ─► /gt_odom, TF world→Body_Chassis(→lidar_link)
 /rover/lidar/points   ──►                          ─► /input_pointcloud (rover body removed)
                             nodes/elevation_map.py ─► /elevation_map ─┐
                             gbplanner_node + pci_general_ros_node ◄───┘ ─► /gbp/trajectory
 /rover/cmd_vel        ◄── nodes/follower.py ◄──────────────────────────────┘
```

Upstream PRs for the port: ntnu-arl/gbplanner_ros#73, ntnu-arl/voxblox#1, ntnu-arl/pci_general#2,
ntnu-arl/adaptive_obb_ros#2.

## Layout

| Path | What |
|---|---|
| `ros2/` | ROS 2 port: GBPlanner, planner_common, map_manager, adaptive_obb, PCI, pci_general, voxblox, messages, `ros1_compat`, `mav_msgs` (ethz `ros2`) |
| `nodes/` | MarsLab adapter, elevation map, pure-pursuit follower (rclpy); `lidar_rt.py` for FAST-LIO input |
| `launch/gbplanner_marslab.launch.py` | Whole stack on MarsLab |
| `config/gbplanner_ros2/` | GBPlanner ground-mode settings for the Perseverance rover |
| `config/marslab/perseverance_lidar.patch` | LiDAR minimum range 1.0 m and vertical FOV 90 deg |
| `config/odometry/` | sparo-fast-lio settings (odometry integration not tested yet) |
| `thirdparty/` | MarsLab, GBPlanner ROS 1 original and dependencies (pinned), sparo-kiss-icp, sparo-fast-lio |
| `tests/` | Equivalence tests against the ROS 1 original, closed-loop trials |
| `tools/ros2_port/` | Scripts used for the mechanical part of the port |
| `legacy_ros1/` | ROS 1 original driven through a TCP relay (for comparisons) |

## Run

```bash
git clone --recursive git@github.com:sparolab/marslab_exploration.git && cd marslab_exploration
ACCEPT_EULA=Y scripts/setup.sh   # set ACCEPT_EULA only after reading the Isaac Sim licence; APT_MIRROR=... if needed
scripts/run.sh                   # MarsLab + ROS 2 GBPlanner stack; starts automatic exploration
scripts/stop.sh
```

What you need:
- an RTX GPU with the NVIDIA container runtime;
- the `nvcr.io/nvidia/isaac-sim:5.1.0` image;
- about 1 GB for the Jezero Plain scene, which `setup.sh` downloads from the MarsLab scene folder.

`LEGACY_ROS1=1 scripts/setup.sh` also builds the ROS 1 original (`legacy_ros1/run_ros1.sh` runs it).

## Changes needed to make it work

1. **LiDAR vertical FOV.** The stock 3D LiDAR sits 2.2 m up with ±22.5 deg, so ground is first seen 5.3 m from the rover. The patch widens this to ±45 deg, so ground is seen from 2.2 m.
2. **World origin.** `nodes/marslab_adapter.py` moves the world origin to the rover's start pose. Jezero ground is at z ≈ 17 m, but the GBPlanner configs assume ground near z = 0.
3. **Ground mode needs `/elevation_map`.** `nodes/elevation_map.py` keeps the mean LiDAR z per 0.5 m cell (the minimum underestimates ground on slopes and puts the collision box into the terrain).
   - Cells under the rover are filled with the rover's own ground height, since the LiDAR never sees them.
   - Gaps between LiDAR rings are filled from at least 2 measured neighbours.
4. **Final heading.** GBPlanner often picks a nearby viewpoint with a new heading, because the rear 140 deg of the LiDAR is blind. `nodes/follower.py` turns in place to the path's final yaw; otherwise the rover keeps re-planning the same short path.
5. **ROS 1 build fixes (legacy).**
   - Dependencies are pinned to `packages_exact.repos`, because current `kindr` master needs CMake ≥ 3.28.
   - The build uses the system CMake 3.16.
   - Simulator packages are blacklisted, and `manhole_detector_ros` is left out.

## The ROS 2 port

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


### Equivalence with the ROS 1 original (`tests/`)

| Test | Result |
|---|---|
| Same input bag (60 s, 877 clouds) into both: voxblox TSDF | Same cloud sequence integrated; voxels bit-identical 85.8 % (ROS 1 vs ROS 1 rerun: 86.5 %, the `fast` integrator is not deterministic); observed voxels 206,134 vs 206,126 |
| Same map, elevation map, pose and sampler seed (`GBPLANNER_SEED`), 3 seeds | Graph (vertices, edges), best-path gain and path bit-identical for all seeds |

`tests/gbplanner_seed_ros1.patch` and `tests/gbplanner_state_zero_ros1.patch` apply the same seed hook
and pitch initialisation to the ROS 1 original (`thirdparty/gbplanner`) for these comparisons.

## Current limitations

- Odometry is ground truth (`/rover/GT_Trajectory`). sparo-kiss-icp / sparo-fast-lio are built in the same Jazzy container but not wired in yet.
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
