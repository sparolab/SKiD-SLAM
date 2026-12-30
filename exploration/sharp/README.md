<div align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="../../assets/logo_sharp_dark.svg" />
    <img src="../../assets/logo_sharp_light.svg" alt="SKiD-SLAM#: SKiD-SLAM + Humanoids + Planetary Exploration" width="600" />
  </picture>
  <br />
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
  <a href="https://github.com/sparolab/SKiD-SLAM"><img src="https://img.shields.io/badge/ROS2-Jazzy-blue" /></a>
  <a href="#package-installation"><img src="https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white" /></a>
</div>

______________________________________________________________________

<table>
  <tr>
    <th width="50%">MarsLab (Isaac Sim)</th>
    <th width="50%">MARE (Unreal Engine)</th>
  </tr>
  <tr>
    <td><img src="assets/marslab_perseverance_two_h1.jpg" alt="The Perseverance rover and two Unitree H1 humanoids in MarsLab's Main Crater" /></td>
    <td><img src="assets/mare_leo_two_h1.jpg" alt="A Leo_Raph rover and two Unitree H1 humanoids on MARE's lunar terrain" /></td>
  </tr>
</table>

*One rover and two Unitree H1s, captured from the running simulators. The robots were placed for the pictures; MarsLab's sun was raised to 38 degrees.*

<div align="center">
  <img src="assets/mare_mission_rocks.webp" alt="MARE: the rover maps and registers rocks, two H1s walk to their unseen sides; below, the map with the sides seen and the unseen outline over time" width="90%" />
</div>

*Mission rocks in MARE, 310 s at 18 times real time: Leo_Raph registers rocks, the two H1s share out their unseen sides and walk there. One run, not part of the comparison below; "unseen" is what the robots themselves computed.*

______________________________________________________________________

A wheeled rover and humanoids explore a planetary surface together, recognize places the others have seen, and fuse their maps without a central server:

- :robot: **Fleet**: NASA rovers (MarsLab) or Leo_Raph and Yutu (MARE) with walking [Unitree H1](https://www.unitree.com/h1) humanoids.
- :satellite: **Odometry**: each robot runs [FAST-LIO](https://github.com/hku-mars/FAST_LIO), built for the simulator's gravity.
- :mag: **Place recognition**: keyframes carry [SOLiD](https://github.com/sparolab/SOLiD) descriptors, computed here from the terrain's surface height instead of the raw scan.
- :jigsaw: **Registration**: [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) aligns submaps of 11 keyframes without an initial guess; [small_gicp](https://github.com/koide3/small_gicp) refines the result.
- :shield: **Outlier rejection**: pairwise consistency maximization (PCM) keeps only mutually consistent registrations.
- :world_map: **Map fusion**: [SKiD-SLAM](../../README.md) (`core/`, `ros2/`) estimates the transforms between the robots' frames.
- :footprints: **Exploration**: the rover explores with [CUTE-Planner](https://github.com/sparolab/CUTE-Planner) and registers rocks on its map; every robot can explore as well.
- :dart: **Task allocation**: the humanoids share out view points that show the unseen sides of the rover's rocks, in an auction without a server, and walk there along the rover's track.
- :chains: **Team pose graph**: once fused, the keyframes of all robots and the loops between them are optimised together.

SKiD-SLAM# builds on [SKiD-SLAM++](../README.md) and runs on ROS 2 Jazzy only, in two simulators:

| | [MarsLab](../envs/isaac_sim/marslab/README.md) | [MARE](../envs/unreal/mare/README.md) |
|---|---|---|
| Engine | Isaac Sim 5.1 | Unreal Engine 5.7, MuJoCo |
| Terrain | Mars, 3.72 m/s² | Moon; the H1s walk at 9.81 m/s² |

______________________________________________________________________

## :package: Installation

```bash
git clone -b skid-slam-sharp https://github.com/sparolab/SKiD-SLAM.git
cd SKiD-SLAM
```

Everything runs in Docker and needs an NVIDIA GPU. `setup.sh` starts the containers and builds the workspaces. It also downloads the H1's walking policy.

### MarsLab

```bash
cd exploration/envs/isaac_sim/marslab
ACCEPT_EULA=Y scripts/setup.sh      # read the Isaac Sim licence before setting ACCEPT_EULA
```

### MARE

```bash
cd exploration/envs/unreal/mare
scripts/setup.sh                    # needs access to Epic's Unreal Engine images, about 90 GB
```

Requirements and options: [MarsLab](../envs/isaac_sim/marslab/README.md#1-requirements) · [MARE](../envs/unreal/mare/README.md#1-requirements).

______________________________________________________________________

## :rocket: Run

One rover and two H1s explore and fuse their maps. Run the commands from the simulator's folder; the last argument of `explore.sh` is the simulated time in seconds.

### MarsLab

```bash
FLEET_ROBOTS=perseverance,h1,h1 START="0,0,0;1,-11,30;13,-7,-15" scripts/run.sh
SKID=1 FLEET_ROBOTS=perseverance,h1,h1 scripts/explore.sh my_run 300
scripts/stop.sh
```

### MARE

```bash
FLEET_ROBOTS=leo_raph,h1,h1 scripts/run.sh
FLEET_ROBOTS=leo_raph,h1,h1 SKID=1 scripts/explore.sh my_run 150
scripts/stop.sh
```

______________________________________________________________________

## :gear: Configuration

Every script reads `config/run.yaml` of its simulator; environment variables in upper case win over it. Every robot is a file in `config/robots/`.

| Path | What |
|---|---|
| [`fleet/`](fleet/README.md) | Shared by both simulators: run and robot configuration, planner adapter, path follower, evaluation, FAST-LIO build |
| `humanoid/` | The H1's walking policy: download (`h1_policy.sh`) and fine-tuning (`h1_finetune.sh`); `stand_mode/`: standing without the policy |
| [`../envs/isaac_sim/marslab`](../envs/isaac_sim/marslab/README.md) | MarsLab: options, robots, troubleshooting |
| [`../envs/unreal/mare`](../envs/unreal/mare/README.md) | MARE: options, robots, troubleshooting |

`MISSION=rocks scripts/explore.sh ...` lets the rover explore and the humanoids look at its rocks (default: every robot explores).

**Stand mode (off by default).** `stand_mode: true` under `model:` in an H1's robot file lets a controller without learning
(`humanoid/stand_mode/`, the same code for both simulators) hold the robot on a zero command; the policy only walks. In MARE also set `noslip_iterations: 20`,
else MuJoCo's soft friction lets a standing robot creep downhill.

An H1 can carry an OS1 or a Livox Mid-360. A level Mid-360 on its head sees no ground nearer than 14 m, so it has to be mounted upside down to explore.

______________________________________________________________________

## :bar_chart: Results

> The comparison of the three ways (2026-12-29) was driven with the code of this branch **after** the merge with the restructured SKiD-SLAM++ code
> (`skid-pp-refactoring`). The two tables before it and the film are from **before** the merge. MarsLab has not been run since the merge.
> The ROS 1 part of this branch belongs to SKiD-SLAM++ and is not started by SKiD-SLAM#.

One rover and two H1s, three runs per simulator (2026-12-26). Position errors are against the simulator's ground truth, which the map fusion does not use.
The fused errors were scored again on 2026-12-26: before, the tilt of the first robot at its start was ignored, which made them too large.

| | MarsLab, 300 s | MARE, 150 s |
|---|---|---|
| Runs that met our limits | 2 of 3 (the first failed before the starts and the pose input were changed) | 3 of 3, conditional: real-time factor 0.60, our limit was 0.7; the runs were checked for lost sensor data instead |
| Travelled, rover / H1s | 95-99 m / 94-95 m | 31-35 m / 47-62 m |
| Fused position error (RMSE) | 0.01-0.23 m | 0.01-0.09 m |

Rover explores, humanoids look at the unseen sides of its rocks (`MISSION=rocks`, 300 s, six conditions set before: fused, view point reached,
sides seen, no fall, no contact, nothing died):

| | MarsLab, run 1 | MarsLab, run 2 | MARE, run 1 |
|---|---|---|---|
| Conditions met | 5 of 6 (the rover touched the outline of a rock) | 6 of 6 | 6 of 6 |
| Fused position error (RMSE) | 0.01-0.02 m | 0.03-0.05 m | 0.01-0.02 m |
| Rock outline left unseen, rover alone / with the humanoids | 36.6 / 8.3 m | 17.5 / 7.3 m | - / 3.4 m |

Does it matter how the humanoids choose their view points? Three ways in MARE on three routes, 500 s each (2026-12-29, 9 runs, after the merge, with the stand mode):

- `outline` (the default): an auction that weighs the unseen outline a view point shows against the way to it.
- `distance`: the same auction, the shortest way wins.
- `nearest`: no agreement, every humanoid goes to the view point nearest to it.

Share of the rocks' true outline seen by any robot's lidar. Leo_Raph drove the same recorded route in all runs of a row; alone it saw 75, 60 and 71 %.

| | Mean over 0-500 s (main figure): `outline` | `distance` | `nearest` | After 500 s: `outline` | `distance` | `nearest` |
|---|---|---|---|---|---|---|
| Route 1 (20 rocks) | 79.4 % | 77.6 % | 77.9 % | 93.2 % | 95.2 % | 95.3 % |
| Route 2 (12 rocks) | 65.1 % | 60.3 % | 58.4 % | 95.8 % | 93.6 % | 90.2 % |
| Route 3 (19 rocks) | 75.9 % | 74.2 % | 71.9 % | 94.4 % | 94.8 % | 93.9 % |

- **No clear difference between the three ways yet.** The mean share of `outline` is the highest on all three routes, by 1.4 to 6.7 points, but equal
  runs already lie up to 1.9 points apart: five runs of `outline` on route 3 gave 74.6 to 76.5 % (standard deviation 0.7), and 94.4 to 96.6 % after
  500 s. With one run per cell, only its leads on route 2 (4.8 and 6.7 points) and over `nearest` on route 3 (4.0) are larger than twice the spread
  expected between two single runs (2.0 points).
- Corrected on 2026-12-30: this page called the lead a tendency, by the rule set before these runs (more than 1.0 point on every route) and from two
  equal runs that differed by 0.9 points. A later pair of equal runs differed by 1.3, so that limit was too small. The numbers in the table are unchanged.
- A second calculation from the same runs, from geometry instead of lidar points, gives the same nine orders for the mean share (differences 1.5 to 6.2
  points for `outline`). It checks the scoring and is no new evidence. After 500 s it differs in one of nine: `distance` before `outline` on route 2.
- After 500 s no order is shown, and none is shown between `distance` and `nearest`.
- The humanoids added 18 to 36 points to what the rover saw alone.
- All nine runs count: no fall, no contact with a rock, none repeated.
- An earlier series (2026-12-26/27, 12 runs, before the merge, without the stand mode) had 5 runs that did not count because a humanoid fell, and
  showed no difference between the three ways. After it, and before the new runs, the main figure was changed from the share after 500 s to the mean
  share, and the stand mode was added. The two series are not pooled.
- The new series ran on another computer (i9-14900K, RTX A6000) at real time, with the processor's clock capped at 65 % against overheating.

### Known limits

- **Walking policy.** These runs used a policy fine-tuned with `humanoid/`, which is not part of this repository. The
  published one falls in about 8 % of walk-and-turn trials at 3.72 m/s^2 and can fall while it stands on a side slope.
  Either policy reads its base velocity and the ground height from the simulator, not from the sensors.
- **Standing.** The policy also has to stand, and it does not do so reliably: H1s without a task fell in 5 of the 12 runs of the earlier series. With the
  stand mode there was no fall in the 9 new runs. Before them it held in MARE on slopes up to 11.8 degrees: at most 0.011 m of drift in 300 s, and 0.009 m
  in the 60 s after a walk. In the 9 runs the H1s stood on slopes up to 11.9 degrees, and in 4 of the runs the stand mode gave one H1 back to the
  policy, six times in all, on 3.2 to 10.6 degrees. In these stops it moved 0.01, 0.24, 0.46 and 1.23 m, counted from the stop command; it did not fall, and the cause is not known yet. **Keep it below 12 degrees**, as `max_slope_deg` in MARE's `h1.yaml` does (MarsLab's paths allow 15): a first test on 13.1 degrees failed (0.112 m in 60 s, limit 0.05 m, no fall),
  and the tests were then moved to spots inside 12 degrees. In MuJoCo alone six falls remained on 0 to 15 degrees; five were one case in which
  the walking policy fell before the stand mode was ever on. The stand mode cannot take a step to catch a strong push. This version has not run in Isaac Sim yet.
- **Mission rocks**: the table of conditions is from single runs. Its "unseen" is computed from where the robots stood; on rocks of 0.25 m the lidar
  did not always see what was counted. In MarsLab's run 2 the rover passed a rock with 1 cm to spare. The two map
  fusion fixes that these runs used are in this repository now. The fine-tuned walking policy is not, so the numbers cannot be reproduced exactly from here. The team pose graph changed little, because FAST-LIO was already accurate to centimetres.
- The setup scripts were run on machines that already had the containers and planner workspaces; a complete installation from
  nothing is not tested in this folder layout.
- One terrain per simulator. MarsLab with three robots runs at about 0.12 of real time.
- The fusion of these runs read FAST-LIO's pose, without SOLiD's loop closing within a robot. On MarsLab it reads SOLiD's now (one run of
  150 s: all three robots fused within 0.03-0.05 m).
- All fused runs had the OS1 on the humanoids. Fusing the rover's OS1 with a humanoid's Mid-360 is not shown.

______________________________________________________________________

## Citation

SKiD-SLAM# is unpublished work in progress. Its map fusion is SKiD-SLAM; if you use this code in your research, please cite the SKiD-SLAM paper: [IEEE T-FR](https://doi.org/10.1109/TFR.2026.3721725) · [arXiv:2610.38141](https://arxiv.org/abs/2610.38141).

```bibtex
@article{kim2026skidslam,
  author  = {Kim, Hogyun and Kim, Juwon and Cho, Dongjin and Choi, Jiwon and Yang, Geonmo and Jeong, Seokhwan and Lee, Jiyun and Park, Miryeong and Lim, Hyungtae and Cho, Younggun},
  title   = {{SKiD-SLAM}: Resource-Aware Distributed Multi-Robot {LiDAR} {SLAM} for Planetary Missions with Field Deployments at Analog Sites},
  journal = {IEEE Transactions on Field Robotics},
  volume  = {3},
  pages   = {813--841},
  year    = {2026},
  doi     = {10.1109/TFR.2026.3721725},
  eprint  = {2610.38141},
  archivePrefix = {arXiv},
}
```

## Acknowledgements

SKiD-SLAM# builds on [SKiD-SLAM](../../README.md), [SKiD-SLAM++](../README.md), [MarsLab](https://github.com/kimhoyun-robotair/MarsLab), [MARE](https://github.com/raulcastar/MARE-Lunar-Simulator), [GNC-Moon-Simulator](https://github.com/raulcastar/GNC-Moon-Simulator), [FAST-LIO](https://github.com/hku-mars/FAST_LIO), [SOLiD](https://github.com/sparolab/SOLiD), [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher), [small_gicp](https://github.com/koide3/small_gicp), [GBPlanner](https://github.com/ntnu-arl/gbplanner_ros), [CUTE-Planner](https://github.com/sparolab/CUTE-Planner), [Isaac Lab](https://github.com/isaac-sim/IsaacLab) and [MuJoCo](https://github.com/google-deepmind/mujoco). We thank the authors for open-sourcing their work.
