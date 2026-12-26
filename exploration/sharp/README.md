<div align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="../../assets/logo_sharp_dark.svg" />
    <img src="../../assets/logo_sharp_light.svg" alt="SKiD-SLAM#: SKiD-SLAM + Humanoids + Planetary Exploration" width="600" />
  </picture>
  <br />
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS2-Jazzy-blue" /></a>
</div>

______________________________________________________________________

Wheeled rovers and humanoids explore a planetary surface together and build one map. SKiD-SLAM# runs on ROS 2 Jazzy only
(both simulators speak Jazzy; there is no ROS 1 version) and uses the map fusion of this repository (`core/`, `ros2/`). It is built on SKiD-SLAM++ (branch
`skid-slam-pp`); everything outside this folder, `../envs/isaac_sim` and `../envs/unreal` is SKiD-SLAM++'s.

![A Leo_Raph rover and two Unitree H1 humanoids on MARE's lunar terrain](assets/mare_leo_two_h1.jpg)

*Leo_Raph and two Unitree H1s in MARE (Unreal Engine), captured from the running simulator; the robots were placed 4 m apart for the picture.*

| Path | What |
|---|---|
| [`fleet/`](fleet/README.md) | Parts both simulators share: run and robot configuration, planner adapter, path follower, evaluation, FAST-LIO build |
| `humanoid/` | Unitree H1's walking policy: download (`h1_policy.sh`), fine-tuning (`h1_finetune.sh`, `finetune/`), fall tests |
| [`../envs/isaac_sim/marslab`](../envs/isaac_sim/marslab/README.md) | MarsLab: Isaac Sim 5.1, Mars terrain, 3.72 m/s^2 |
| [`../envs/unreal/mare`](../envs/unreal/mare/README.md) | MARE: Unreal Engine 5.7, lunar terrain; H1 walks on MuJoCo at 9.81 m/s^2 |

## Quick start

```bash
git clone -b skid-slam-sharp https://github.com/sparolab/SKiD-SLAM.git && cd SKiD-SLAM

# MarsLab (setup: its README)
cd exploration/envs/isaac_sim/marslab
FLEET_ROBOTS=perseverance,h1,h1 START="0,0,0;1,-11,30;13,-7,-15" scripts/run.sh
SKID=1 SKID_ODOM=fastlio/odometry FLEET_ROBOTS=perseverance,h1,h1 scripts/explore.sh my_run 300

# MARE (setup: its README)
cd exploration/envs/unreal/mare
FLEET_ROBOTS=leo_raph,h1,h1 scripts/run.sh
FLEET_ROBOTS=leo_raph,h1,h1 SKID=1 scripts/explore.sh my_run 150
```

## How one robot works

Lidar and IMU -> FAST-LIO -> elevation and travel maps -> CUTE-Planner -> path follower -> `cmd_vel`. SKiD-SLAM fuses the
robots' maps from their keyframes. An H1 can carry an OS1 or a Livox Mid-360 pattern. A level Mid-360 on its head sees no
ground nearer than 14 m, so it has to be mounted upside down to explore.

## State (2026-12-26)

Simulator runs, one rover and two H1s, all three robots exploring and in one map:

| | MarsLab, 300 s | MARE, 150 s |
|---|---|---|
| Runs that met our limits | 2 of 3 (the first failed before the starts and the pose input were changed) | 3 of 3, conditional: real-time factor 0.60, our limit was 0.7; the runs were checked for lost sensor data instead |
| Travelled, rover / H1s | 95-99 m / 94-95 m | 31-35 m / 47-62 m |
| Fused position error (RMSE) | 0.05-0.38 m | 0.04-0.25 m |

Known limits:

- **Walking policy.** These runs used a policy fine-tuned with `humanoid/`, which is not part of this repository. The
  published one falls in about 8 % of walk-and-turn trials at 3.72 m/s^2 and can fall while it stands on a side slope.
  Either policy reads its base velocity and the ground height from the simulator, not from the sensors.
- After one of the MARE runs an H1 fell while it stood on a slope without commands.
- The setup scripts were run on machines that already had the containers and planner workspaces; a complete installation from
  nothing is not tested in this folder layout.
- One terrain per simulator. MarsLab with three robots runs at about 0.12 of real time.
- In fleets the fusion reads FAST-LIO's pose, without SOLiD's loop closing within a robot.
