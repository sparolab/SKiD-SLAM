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
