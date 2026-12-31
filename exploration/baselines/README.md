# Baseline planners

Other exploration planners in this environment's place for a planner, to compare with: the same robots, sensors,
odometry, navigation, link, scene fence and evaluation, with the baseline in the place of our planner and without
our cooperative stage. Nothing here runs, and no run changes, unless `--method` or a robot's planner asks for it
(`SKID_R<n>_PLANNER=mgg|heha|tare`). `tare` means the planner of the two TARE teams: it needs
`SKID_BASELINE_TEAM=mtare` or `muitare`. TARE without a team is not offered.

| Method | Package | Source, pinned commit | What is patched | What differs from the method as published | Profile |
|---|---|---|---|---|---|
| MGGPlanner (distributed, graphs shared between robots) | [`skid_mgg`](skid_mgg/README.md) | [MISTLab/MGGPlanner](https://github.com/MISTLab/MGGPlanner) `e571ad8`; ntnu-arl/pci_general `152eb2d`; ntnu-arl/adaptive_obb_ros `7dc24c9` | packages renamed (`mgg_*`) to build beside GBPlanner 3; this environment's robot and sensor geometry; unseen ground under the robot filled as for GBPlanner 3, for a Scout only in its first 2 m (`SKID_MGG_FILL_START_ONLY`); two fixes to upstream (side rays of the ground projection, the ray start grid); teammate frames from the map merge; the scene fence; a guard for a box fit with fewer than 3 points | plans the two ground robots only (the drone flies GBPlanner 3 alone); graphs go through this environment's link (`SKID_MGG_LINK`); teammate frames from the merge or given (`SKID_MGG_FRAMES`) | `configs/campus_mgg.env` |
| HEHA (one central planner) | [`skid_heha`](skid_heha/README.md) | [rap-lab-org/public_HEHA_exploration](https://github.com/rap-lab-org/public_HEHA_exploration) `1a17791` | one planner parameter (`start_height`, upstream a constant); its ROS 2 nodes are compiled unchanged for ROS 1 through a small layer of ours | runs on one robot, the others reach it through the link (`SKID_HEHA_LINK`); the team frame from the map merge or given (`SKID_HEHA_FRAMES`); its own area box, not the scene fence; its local planning period `local.period` is 10 s by our launch file, upstream 2.5 s (`SKID_HEHA_LOCAL_PERIOD`), the one planner setting changed; the drone flies GBPlanner 3 alone | `configs/campus_heha.env` |
| M-TARE (a team of TARE planners) | [`skid_mtare`](skid_mtare/README.md) | [caochao39/mtare_planner](https://github.com/caochao39/mtare_planner) `57b0a18` | the package name; one grid centre for all robots; names inside the robot's namespace; a log line per planning cycle | "M-TARE's public global solver and pursuit strategy on this environment's robots": a Scout and a slower legged robot that the routing takes as equal; start poses given; messages through this environment's link | `configs/campus_mtare.env` |
| MUI-TARE (re-implemented) | [`skid_muitare`](skid_muitare/README.md) | no public code: written from the paper (RA-L 2023). TARE from `caochao39/tare_planner` `4450059` on each robot; the sequence selection from [sparolab/Commerge](https://github.com/sparolab/Commerge) `9a9e354` | TARE gets a team interface (`patches/tare_team.patch`) and the same block for `SKID_TARE_END` | every result is named "MUI-TARE (re-implemented)"; what the paper leaves open and what is ours is listed in the package; registration and descriptors are this environment's; one safety fix that is not in the paper (`SKID_BASELINE_TEAM_CELL_BLOCK`) | `configs/campus_muitare.env` |

Common to all: [`evaluation/`](evaluation/README.md) reads a run of any method in one way; `setup_baselines.sh`
fetches the sources at the pinned commits, applies the patches and links a workspace; the options are described at
the top of `exploration/scripts/run_scene.sh` (their lines begin with "baseline") and checked in a started run by
`exploration/scripts/run/check_start.sh`.

## Build and run

```bash
./skid setup baselines               # once, after ./skid setup campus: fetches the sources and builds an image
./skid run campus --method mgg       # mgg, heha, mtare or mui_tare
```

The image is the exploration image with a second workspace, `/baseline_ws`, on top
([`docker/Dockerfile.baselines`](../docker/Dockerfile.baselines)). `setup_baselines.sh` fetches each source from its authors
at the pinned commit and applies the patches; no upstream source is part of this repository. Read the licences below before
you pass the image on.

Inside the container the same run is `roslaunch skid_slam run.launch mode:=exploration config:=campus exploration:=mgg`.
`exploration:=skidpp` is our own planner, the same as leaving it out. An unknown name is refused with the list.

Where the settings of a method in a scene come from:

- **campus**: the method's own profile, `configs/campus_<method>.env` (`mui_tare`: `campus_muitare.env`), unchanged.
  `config:=campus exploration:=mgg` starts the command and environment of `config:=campus_mgg`
  (`scripts/test/test_run_mode_exploration.py`).
- **another scene**: the scene's own profile (`configs/mine.env`) read under the method's overlay
  [`methods/<method>.env`](methods): the 27 to 29 lines by which the method's campus profile differs from `campus.env`
  (our cooperative stage, meeting and RSSI guidance off; the planner, its team, frames and link). An overlay holds no
  scene value: start poses, the planning box, the drone's heights and the robots are the scene's.
  `scripts/test/test_method_overlays.sh` holds campus.env under an overlay equal to the campus profile of the method,
  `scripts/test/test_method_scene_settings.sh` takes every pair through the checks of `run_scene.sh`.

[`scenes.txt`](scenes.txt) says what is known of each pair, and the run says it:

| | campus | mine | indoor | tunnel | town, city |
|---|---|---|---|---|---|
| `mgg` | ran on an earlier version | not yet run | not yet run | not yet run | refused |
| `heha` | ran on an earlier version | not yet run | not yet run | not yet run | refused |
| `mtare` | ran on an earlier version | not yet run | not yet run | not yet run | refused |
| `mui_tare` | ran on an earlier version | not yet run | not yet run | not yet run | refused |

"Not yet run": the run starts with one warning line; nothing but the settings and the launch files' expansion has
been checked for the pair. "Refused": before anything starts, with the reason (the baselines are not connected to the HERCULES scenes' robots and launch path; there a baseline planner given by `SKID_R<n>_PLANNER` is
refused by name as well, `envs/hercules/ros1/settings.sh`).

Scene values of ours, not the authors': M-TARE and MUI-TARE read upstream's environment file of the scene's name
(`campus`, `indoor`, `tunnel`). Upstream has none for a mine; there `tunnel.yaml` is read, the nearest by kind
(`SKID_TARE_ENVIRONMENT`, which can name another of upstream's files).

HEHA needs two Python packages (`pybind11` 2.13.6, `pyrch` 0.2.1); `./skid setup baselines` installs them by their hashes.

## Licences as found

Read in each upstream at the pinned commit; nothing is concluded here.

| Upstream | Licence text in the repository | `package.xml` of what is built | Our patch |
|---|---|---|---|
| MGGPlanner | `LICENSE`: BSD 3-Clause (MIST Lab 2025; UNR Autonomous Robots Lab 2020) | None / TODO / TBD | 876 added lines, 322 of them the rename; the bundled kdtree (its own BSD-style notice) by the rename only |
| pci_general | `LICENSE`: BSD 2-Clause (UNR Autonomous Robots Lab 2019) | None | the rename only (15 lines) |
| adaptive_obb_ros | none | TODO | 241 added lines, 153 of them a test of ours |
| public_HEHA_exploration | none | planner: "TODO: License declaration" | 7 added lines |
| tare_planner | none; its files carry "Copyright (c) 2021" without a licence; it bundles or-tools (Apache-2.0 and the licences of its parts) | BSD | `tare_team.patch`, 280 added lines |
| mtare_planner | none for its own code; Apache-2.0 for the bundled or-tools | `tare_planner` BSD, `tare_msgs` TODO | 86 added lines |
| Commerge | `LICENSE`: BSD 3-Clause (SPARO LAB 2025) | - | not patched, Python read only |

The patches are differences against the upstream files: no copyright, author or licence line of an upstream is added,
removed or changed by them.

## State of the runs

On an earlier version of this code, in the campus scene with a Scout, an ANYmal D and a drone, link `relay`. No
result is given here.

| Method | Runs |
|---|---|
| MGGPlanner | 3 runs of 1000 s (seeds 103, 105, 107) |
| HEHA | 3 runs of 1000 s (the same seeds) |
| M-TARE | 2 starts of 600 s |
| MUI-TARE (re-implemented) | 1 start of 600 s; 1 start of 400 s with `SKID_TARE_EXTEND_WAYPOINT=auto` and `SKID_BASELINE_TEAM_CELL_BLOCK=on` |

The present version has only had starts of 100 s, one for each pair: HEHA, M-TARE and MUI-TARE in the campus, MGGPlanner in
the mine. Every start check passed and every robot moved. MUI-TARE passed with its present end rule `guard`; with TARE's own
rule, tried before, its Scout's planner declared the exploration complete after 13 s. A start of 100 s shows that a method
runs, not how it explores.
