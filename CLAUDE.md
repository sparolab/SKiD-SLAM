# SKiD-SLAM / SKiD-SLAM++: notes for Claude

Read this before working in the repository. `AGENTS.md` is the step-by-step setup guide for the mapping part; this file is the map of the whole repository and its rules.

## What is here

| Part | What it is | Where | ROS |
| --- | --- | --- | --- |
| **SKiD-SLAM** | Distributed multi-robot LiDAR SLAM on recorded LiDAR/IMU data | `core/`, `ros1/`, `ros2/` | Noetic, Humble |
| **SKiD-SLAM++** | SKiD-SLAM + a heterogeneous fleet + cooperative exploration in Gazebo and in the HERCULES simulator | `exploration/` | Noetic |

This branch, `skid-pp-refactoring`, is the restructured SKiD-SLAM++; `skid-slam-pp` holds the version before it, merged in here up to 7cb0172a. No run has been made since that merge. It is unpublished work in progress.

One launch file starts either part:

```bash
roslaunch skid_slam run.launch config:=majang                            # mapping on a bag
roslaunch skid_slam run.launch mode:=exploration config:=campus          # three robots explore the campus scene (or config:=mine, indoor, tunnel)
bash docker/run.sh town                                                  # on the host: town or city, starts the HERCULES simulator too
```

## Layout

| Path | Contents |
| --- | --- |
| `core/` | ROS-independent library: map fusion, retrieval, registration, `src/coop/` (regions and the CBBA auction), `src/link/`, `src/intra/`, tests in `core/test/` |
| `ros1/`, `ros2/` | The `skid_slam` package for each ROS version (native code in both; no compatibility shim) |
| `exploration/README.md` | Start here for SKiD-SLAM++ |
| `exploration/CLAUDE.md` | Hand-over notes: what was run and what that shows, open problems with their causes, how a run is judged |
| `exploration/configs/` | `flow.env` (settings common to all scenes), profiles `campus.env`, `mine.env`, `indoor.env`, `tunnel.env`, `town.env`, `city.env`, `campus_basic.env` (older flow), `skidpp.env` (base condition); `known_options.txt` lists every option |
| `exploration/docs/` | `GUIDE_run_all.md` (start here to run), `GUIDE_install.md`, `GUIDE_config.md`, `GUIDE_outputs.md`, `KNOWN_ISSUES.md` |
| `exploration/ros1/`, `exploration/ros2/` | The exploration packages (`skid_*`) for ROS 1, which run, and their ROS 2 port; `exploration/common/<package>/` is the code without ROS that both use (headers, Python modules and their tests) |
| `exploration/envs/` | What belongs to one simulator: the Gazebo scenes (`gazebo/ros1`) and HERCULES (`hercules/{ros1,sim}`) |
| `exploration/scripts/` | What a person types (`setup.sh`, `run_scene.sh`, ...); `setup/` and `run/` hold their helpers, `test/` the tests ([README](exploration/scripts/README.md)) |
| `exploration/patches/`, `exploration/thirdparty/` | Third-party planners and odometry, and the patches applied to them |
| `docker/` | `run.sh`, Dockerfiles for the mapping images; the exploration image is in `exploration/docker/` |
| `thirdparty/` | Git submodules (use `git submodule update --init`, not `--recursive`) |

## The exploration system in one page

Three robots start at unknown poses, with a range-limited robot-to-robot link and no central server. The table is the fleet of the Gazebo scenes; in town and city robot1 is a Husky and robot2 a Go2.

| Robot | LiDAR | Odometry | Planner |
| --- | --- | --- | --- |
| robot1 Scout (wheeled) | OS1 | FAST-LIO | GBPlanner 3 + CUTE traversability |
| robot2 ANYmal D (legged; its files are fetched once) | Livox Avia | BIEVR-LIO (default) or FAST-LIO | GBPlanner 3 + ART navigation, tbai gait |
| robot3 drone | two Mid-360 | KISS-IMU | GBPlanner 3 aerial |

1. Each robot runs its own odometry and makes keyframes with SOLiD descriptors, for its teammates and for its own loops (own loops: KISS-Matcher and small_gicp).
2. Before the first fusion, the signal strength of a fixed RF anchor guides the robots toward one place.
3. SOLiD and KISS-Matcher (`SKID_MATCHER=inlier`: InLiER and Commerge++) register overlapping keyframes of two robots that are near by their radio level. A result must pass a dense two-way check, a level gate (tilt of the inter-robot transform at most 1 degree) and PCM.
4. Each robot's SKiD-SLAM back end optimizes the robot-frame graph and keeps its own estimate of its teammates' frames. There is no merged point cloud; robots exchange keyframe poses, auction messages and coarse explored cells.
5. A consensus-based bundle auction (CBBA) between the fused robots assigns regions of unknown space. Each robot values a region with its own sensor model, reachable path and speed.
6. All profiles but `campus_basic` add: release the region on arrival, free exploration, and a meeting when teammates come within range (register, optimize, exchange, one auction).

Ground truth from the simulator is used for evaluation only. Options that would feed it into a run are refused.

## Build, run, test

- Build and run: `exploration/README.md` and `exploration/docs/GUIDE_install.md`. The one-step path is `SKID_OUTPUTS=<outputs> bash docker/run.sh --exploration` (image about 17 GB, 80 GB of free disk for the build, 1 to 1.5 hours the first time).
- A full run takes hours: 1000 s of simulated time at a capped real-time factor. Do not start one to check a small change; use the tests.
- Each run writes one folder (`anchor_run_XXXXXX/`, in town and city `hercules_run_XXXXXX/`) with JSON-lines logs and, in the Gazebo scenes, a Rerun recording. `exploration/docs/GUIDE_outputs.md` explains the main files.

Tests that need no simulation, from the repository root:

```bash
bash exploration/scripts/test/test_known_options.sh
bash exploration/scripts/test/test_flow_profile.sh
bash exploration/scripts/test/test_run_scene_removed_names.sh
cmake -S core -B build -DSKID_CORE_BUILD_TESTS=ON && cmake --build build && ctest --test-dir build -j1
cd exploration/common/skid_coop && python3 -m pytest test
```

The list is under "Tests" in `exploration/docs/GUIDE_install.md`; the packages have more in their `test/` folders.

## Conventions

- **Names**: `skidpp`, `SKIDPP_*`, `SKID_*`, packages `skid_*`. Third-party names stay as they are.
- **Options**: every setting is a `SKID_*` variable set in a profile. A new option goes into `configs/known_options.txt` and `docs/GUIDE_config.md` in the same change; `test_known_options.sh` checks this.
- **Profiles**: an algorithm setting goes into `configs/flow.env`, a scene file holds only what belongs to its scene (`test_flow_profile.sh`). Add a new behaviour behind a switch that is off by default.
- **Docs**: when behaviour changes, update the matching guide and `KNOWN_ISSUES.md` in the same change. State what was verified and what was not.
- **Language**: code, comments, commits and docs in English.

## Rules

- SKiD-SLAM++ work goes on branch `skid-pp-refactoring`. Never commit it to `main`, and never rewrite published history.
- Do not push, tag or open a pull request unless the user asks for it.
- Do not loosen a check to make a run pass (the level gate, the dense check and PCM limits). If a check blocks a run, report it.
- Do not edit a workspace, script or container that a running simulation is using. Build in a separate checkout.
- Keep secrets out of the repository, the Dockerfiles and the image history.
- Do not add generated-by or co-author lines for an AI tool to commits or pull requests.
- Report results as measured. A replay or a unit test is not a full run; say which one a number comes from.

## Known limits

See `exploration/docs/KNOWN_ISSUES.md`. In short: exploration runs on ROS 1 only (the ROS 2 port is not complete); the GPU build has not been verified; a meeting with no accepted registration still runs its auction.
