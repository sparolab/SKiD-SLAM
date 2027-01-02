# Configuration guide

[← exploration README](../README.md)

A scene runs without any setting: `./skid run campus`. This guide is for changing one. It explains the settings that a
person running the scenes is likely to change. The list of all settings is one table, [`configs/options.tsv`](../configs/options.tsv), and `./skid options` reads it:

```bash
./skid options              # the settings meant to be changed
./skid options matcher      # those with "matcher" in their name or meaning, research switches included
./skid options --all        # all of them, also those that the scripts set for themselves
```

- [Give a setting](#give-a-setting)
- [Where a value comes from](#where-a-value-comes-from)
- [Add a profile or a scene](#add-a-profile-or-a-scene)
- [What a run does](#what-a-run-does)
- [Machine and run](#machine-and-run)
- [Robots and odometry](#robots-and-odometry)
- [Mission box](#mission-box) and [simulation geofence](#simulation-geofence)
- [The way to the anchor](#the-way-to-the-anchor)
- [Joining maps](#joining-maps)
- [Dividing the area and meeting](#dividing-the-area-and-meeting)
- [Functions of single robots](#functions-of-single-robots)
- [Heights of the drone over objects](#heights-of-the-drone-over-objects)
- [What differs between the scenes](#what-differs-between-the-scenes)
- [Combinations that are refused](#combinations-that-are-refused)

## Give a setting

Settings are `NAME=VALUE` behind the scene:

```bash
./skid run campus SKID_MATCHER=inlier
./skid run campus --stop 300 SKID_GB_BOUND_XY=80 SKID_ART_LOOK_FIRST=off
```

- Switches take `on` and `off`; a few take `true` and `false`. `./skid options NAME` shows which, with NAME or a part of it.
- To switch something off, write `off` (or `0`, where the table says so). An empty value means "the default".
- A name that does not exist is refused. A value that is not allowed, or a [combination](#combinations-that-are-refused) that is not, stops the run at the start with one line that names it.
- `--dry-run` prints the commands without starting anything. It does not check the values.
- **Some settings are fixed by the profile.** `./skid options` marks them "fixed by the profile". A value that you give for one of these has no effect, and there is no message. To change one, use [a profile of your own](#add-a-profile-or-a-scene).
- The folder of a run holds the settings that it really used, in `scene_profile_env.txt` ([outputs](GUIDE_outputs.md)).
- `./skid check` compares a run with the settings of its scene, so it reports a value that you changed. Tell it with `./skid check --require NAME=VALUE`.

Two runs with the same scene and seed are not identical. One run does not show that a setting is better.

## Where a value comes from

Each scene has a **run profile**, `configs/<scene>.env`. It holds only what belongs to the place. Everything common to all scenes stands in the profile's base.

| File | Holds |
|---|---|
| `configs/campus.env`, `mine.env`, `indoor.env`, `tunnel.env` | a Gazebo scene: start poses, size of the box, limits of speed and height |
| `configs/town.env`, `city.env` | a HERCULES scene: map, seed and length of the run. Its other settings are in `envs/hercules/ros1/config`: `run.env` for both, then `town.env` or `city.env`; `robots.env` describes the robots |
| `configs/campus_basic.env` | the campus with the later stages of the cooperation and the [functions of single robots](#functions-of-single-robots) switched off, for comparison |
| `configs/flow.env` | the base of all of them: how the team cooperates, and which functions act |
| `configs/skidpp.env` | the base condition: planners, start poses on the campus, merging |

For one name, the first of these that has a value wins:

1. a line `NAME=VALUE` of the profile or of its base (fixed);
2. your value;
3. a line `NAME?=VALUE` of the profile, then of its base (default);
4. `configs/skidpp.env`;
5. `ros1/skid_exploration/config`: `rssi_common.yaml`, then `scenes/<scene>.yaml`, then `fleets/<fleet>.yaml`;
6. the default of the script or launch file that reads the name.

So `=` means "the run needs exactly this", and `?=` means "this unless somebody says otherwise". If the profile and its base both have a line for a name, only the profile's line counts, whichever sign the two use.

`campus_basic` is not a scene name of `./skid run`. Start it in the container:

```bash
./skid shell
roslaunch skid_slam run.launch mode:=exploration config:=campus_basic     # in the container; stop:=300 for a shorter run
```

## Add a profile or a scene

### A profile for a scene that exists

Use this for a set of values that you want to keep, or to change a fixed setting. Write `configs/<name>.env`:

```bash
# exploration/configs/my_campus.env
PROFILE_BASE=flow
SKID_SCENE=campus
SKID_GB_BOUND_XY?=80
# fixed in flow.env; the line here wins over it
SKID_RSSI_GB_WEIGHT_MAX=0.85
```

- One setting per line, `NAME=VALUE` or `NAME?=VALUE`. The value is taken as written, to the end of the line: no quotes, no `$variables`, no comment behind it.
- A name may stand only once in a file. `PROFILE_BASE` names a file of `configs/`; a base has no base of its own.
- `SKID_SCENE` is `campus`, `mine`, `indoor` or `tunnel`. Copy the start poses and heights from the profile of that scene, best by starting from a copy of the file.

`./skid run` knows the six scenes only, so start your profile in the container, as `campus_basic` above, with `config:=my_campus`.
The container has its own copy of the repository, in `/opt/skid-slam`. Write the file there (`./skid shell`), or commit it and run `./skid setup --rebuild`, which builds the image from your last commit. A file written in the container is gone when the container is removed.

### Another place in Gazebo

This needs more than a profile:

| What | Where, with the indoor scene as the example |
|---|---|
| world, and the place of the radio anchor | `envs/gazebo/ros1/launch/indoor_three.launch`, which names a world file and a file of `skid_rf_sim/config` |
| presets of the scene | `ros1/skid_exploration/config/scenes/indoor.yaml` |
| the profile | `configs/indoor.env`: start poses, `SKID_GB_BOUND_XY`, height limits of the drone, `SKID_ANYMAL_D_SPAWN` |
| the lists of scene names | `scripts/run_scene.sh` (accepted names and mesh), `ros1/skid_exploration/scripts/load_scene_profile.py`, `../ros1/scripts/run_mode.py`, `../cli/lib/common.sh`; for the evaluation `evaluation/gazebo/mesh.py` |
| values that `./skid check` expects | `scripts/run/start_check/indoor.env` |

Start the robots far from each other and from the anchor, on ground that the ANYmal can stand on. `SKID_ANYMAL_D_SPAWN` is the pose of its body when it stands there.
Then run `scripts/test/test_flow_profile.sh`. It refuses a scene file that sets one of the common settings: those belong in `flow.env`.

The HERCULES maps are described in [their README](../envs/hercules/ros1/README.md).

## What a run does

The robots start apart and do not know each other's poses. Many settings belong to one of these stages:

1. **Way to the anchor.** Each robot explores with its own planner. The signal strength (RSSI) of a fixed radio anchor draws it there, and it waits near the anchor.
2. **Joining.** Robots that are close register their maps. An accepted registration joins them. Each robot keeps its own estimate of where its teammates' maps lie in its own.
3. **First auction.** When the whole team is joined, the robots divide the unexplored regions among themselves by an auction (CBBA, a consensus-based bundle auction).
4. **Travel** to the region.
5. **Release.** On arrival the robot gives the region up.
6. **Free exploration** with its own planner.
7. **Meeting.** When two joined robots come close, they register once more, correct their maps and hold an auction. A robot that is stuck or has nothing left to explore also asks for one.

In `campus_basic` a robot keeps its region until the next auction, and there are no meetings by distance (stages 5 to 7).

## Machine and run

| Setting | Default | What it does |
|---|---|---|
| `SKID_OUTPUTS` | `~/skid_slam_data/outputs` | folder of the results on the host |
| `SKID_ASSETS_DIR` | `~/skid_slam_data/assets` | folder of the downloaded files on the host |
| `SKID_DATA` | none | your folder of bags, for `./skid shell mapping` |
| `SKID_USER` | your user number | your name, when several people share one account; it keeps containers and results apart |
| `SKID_GPUS` | none | GPUs of the container. The Gazebo scenes need none |
| `SKID_IMAGE` | `skid-slam:exploration` | the image that is built and used |
| `SKID_PULL`, `SKID_JOBS` | `0`, `4` | for `./skid setup`: pull the image instead of building it; number of build jobs |
| `SKID_SLOT` | `43` | ports of the run. Two runs at the same time need two slots |
| `SKID_SIM_RTF_MAX` | `0.2` | speed limit of Gazebo, x real time; `0` = none |
| `SKID_GAZEBO_SEED` | `103` | the same as `--seed` |
| `SKID_RERUN` | `true` | record `skid.rrd` for the viewer |

The settings down to `SKID_JOBS` belong to the host. Put them in front of the command, for example `SKID_OUTPUTS=/data/runs ./skid run campus`, or export them in your shell.

**Speed.** A higher `SKID_SIM_RTF_MAX` helps only if the machine can follow. When it cannot, the simulated LiDARs lose scans, and the run is worse without saying so. In HERCULES this setting is off, and `HERCULES_MAX_RTF` limits the simulator ([HERCULES](GUIDE_run_all.md#hercules)).

## Robots and odometry

| Robot | Gazebo | LiDAR | Odometry | Planner | Walks, drives or flies with |
|---|---|---|---|---|---|
| `robot1` | Scout | OS1-64 | FAST-LIO | GBPlanner 3 with CUTE | AEDE local planner |
| `robot2` | ANYmal D | Livox Avia, looks forward | BIEVR-LIO | GBPlanner 3 | ART Planner, tbai controller |
| `robot3` | drone | Livox Mid-360 | KISS-IMU | GBPlanner 3, aerial mode | flight layer of this repository |

In town and city, robot1 is a Husky and robot2 a Go2 with a LiDAR that sees all round.

| Setting | Default | What it does |
|---|---|---|
| `SKID_FLEET` | `heterogeneous` | the team: the three above; `scouts`: three Scouts; `heterogeneous_four`: a second Scout as `robot4` |
| `SKID_SOLO` | none | start only this robot, for example `robot2` |
| `SKID_R1_LIO_BACKEND`, `_R2_`, `_R3_` | see the robots | odometry: `fastlio`, `kissicp`, `kissimu`; `bievr` for an ANYmal only; `gt` is the simulator's true pose, for tests |
| `SKID_R1_PLANNER`, `_R2_`, `_R3_` | see the robots | `gbplanner`, or `cute`: GBPlanner 3 with learned traversability. A drone takes `gbplanner` only |
| `SKID_R1_MAX_SPEED`, `_R2_` | platform; ANYmal on the campus 0.5 m/s | largest speed, for planner, navigation and controller together |
| `SKID_ART_SLOPE_ALONG_DEG`, `SKID_ART_SLOPE_CROSS_DEG` | `12`, `10` | steepest ground the ANYmal walks on, along and across its way |
| `SKID_R2_ROBOT` | `auto` | the ANYmal D, or a stop at the start when [its files](GUIDE_install.md#anymal-d) are missing. `anymal_c` does not start reliably ([known issues](KNOWN_ISSUES.md)) |
| `SKID_ANYMAL_CONTROLLER` | `tbai` | `champ` is a simple open-loop trot, for the ANYmal C only |
| `SKID_DRONE_MIN_AGL`, `SKID_DRONE_MAX_AGL` | `0.8`, `5.0` | height range of the drone above the ground, m |
| `SKID_BATTERY` | `off` | a battery model of the Scout, with provisional values |

- **Speed and slope belong together.** A slope limit holds for the speed at which it was walked. The mine allows 14 and 12 deg at 0.3 m/s; with 15 and 15 deg the ANYmal fell there. At 0.5 m/s only 10 deg across was walked, by the ANYmal C. Nobody has measured the ANYmal D on slopes at that speed.
- **Four robots** run on the campus only: `./skid run campus SKID_FLEET=heterogeneous_four`. There is one simulated run, with other settings. Four is the most that the launch file starts. `robot4` has no defaults in the launch files: the fleet file (`fleets/<fleet>.yaml`) and the start pose (`fleets/<fleet>_<scene>.yaml`, both in `ros1/skid_exploration/config`) must give everything.
- **Three Scouts** also need another odometry and navigation, because the profile's belong to an ANYmal and a drone: `./skid run campus SKID_FLEET=scouts SKID_R2_LIO_BACKEND=fastlio SKID_R3_LIO_BACKEND=fastlio SKID_R2_NAV=default`. There is no verified run of it.
- **Tilt of the ANYmal's odometry.** `SKID_R2_RELEVEL=on` corrects its roll and pitch from the mean acceleration over `SKID_R2_RELEVEL_TAU_S` (20 s). It writes `robot2_relevel_status.jsonl`.
- The true poses of the simulator are recorded for the evaluation. No robot gets them, unless you choose `gt`.
- Start poses are `SKID_R1_X`, `_Y`, `_Z`, `_YAW` and so on. `./skid options R1_` lists what can be set for one robot.

## Mission box

GBPlanner explores inside a box around each robot's own start. Make it smaller to keep the robots, above all the drone, over the area you want.

| Setting | Campus | What it is |
|---|---|---|
| `SKID_GB_BOUND_XY` | `150` | half the width, m |
| `SKID_GB_BOUND_Z` | `65` | half the height for the ground robots, m |
| `SKID_GB_AERIAL_Z_MIN`, `SKID_GB_AERIAL_Z_MAX` | `-6`, `8` | bottom and top for the drone, m against its start |
| `SKID_GB_TIME_BUDGET_S` | `4800` | time after which the planner sends a robot home for good, s |

```bash
./skid run campus SKID_GB_BOUND_XY=80 SKID_GB_AERIAL_Z_MAX=6
```

- The box is centred on each start, so it must be wide enough to reach the anchor and the far side of the place.
- Without the line in the profile the campus uses its preset, 460 m. A scene that names no box gets 1000 m, 30 m and -10 to 10 m.
- In town and city the four numbers are fixed by the profile.
- `SKID_GB_TIME_BUDGET_S` also changes how frontiers are ranked: the planner weighs the time left after the way home. Keep it well above the length of the run, or the robots go home early.

### Simulation geofence

`SKID_SCENE_FENCE=on` keeps the robots inside a polygon given for the scene. The campus needs it: its terrain is a finite mesh, from -219 to 132 m in x and from -181 to 163 m in y. Beyond the edge there is no ground and nothing for a LiDAR to see.
The polygon runs 10 m inside that edge ([`scene_fence.yaml`](../envs/gazebo/ros1/config/scene_fence.yaml)). `SKID_COOP_REGION_FENCE=on` gives the same area to the auctions, so that no region outside it is offered.

- Only campus and city have a fence. Walls close the other scenes.
- The fence is knowledge of the simulator, not something a robot finds out. Only the planners and the auctions get it. Mapping, registration and merging do not.
- The mission box still applies.
- The planner still counts unknown space beyond the fence as worth seeing, so a robot can stay near the fence and look outward.
- In city only the drone's planner gets the fence. The border there is 1 m high: it stops the ground robots, but not the drone.

## The way to the anchor

| Setting | Default | What it does |
|---|---|---|
| `SKID_RSSI_ADAPTIVE` | `on` | change the weights of exploration and signal by what the guidance has achieved (below) |
| `SKID_WHOLE_TEAM_MAX_WAIT_S` | `10000` | longest wait at the anchor for the whole team, s. The default is longer than any run, so the robots always wait. `campus_basic` has 200 |

`SKID_RSSI_GB_WEIGHT_MAX` (1.0, fixed by the profile) is the largest weight that the signal can get against exploration. At 1.0 a clear signal can leave exploration no weight at all.

### Weights that follow what the radio guidance achieves

The guidance knows no walls. Behind a building it can hold a robot where the signal is strongest. With `SKID_RSSI_ADAPTIVE=on`, the default, a robot on its first way to the anchor ranks its local paths and the goals of its global steps by

```
U = w_E * exploration + (1 - w_E) * expected level - w_C * travel
```

- *exploration*: the planner's own gain, divided by the largest one among the candidates.
- *expected level*: 1 for the rise in signal of a straight drive to the anchor, 0.5 for none, 0 for a drive straight away from it. In a local step it counts less while the direction is uncertain, and exploration has the rest.
- *travel*: the time a local path takes, or the length of the way to a global goal, divided by the longest one among the candidates.

`w_E` is chosen at every local step from the last 12 m driven. `effect` is how much the best signal rose in these 12 m, against the rise that 12 m straight to the anchor would bring. `repeat` is the share of them within 3 m of the robot's own earlier way.

| State | When | `w_E` |
|---|---|---|
| rising | `effect` at least 0.5, or nothing judged yet | 0.3 |
| stalled | `effect` below 0.5, `repeat` below 0.5 | 0.4 |
| repeating | `effect` below 0.5, `repeat` at least 0.5 | 0.5, and the next step is a global one among all stored frontiers; places already tried come last |

`w_C` is 0.1. `SKID_RSSI_ADAPTIVE_WEIGHTS=<rising>,<stalled>,<repeating>,<w_C>` sets other values.

- It ends for good when the robot has reached the hold level of the anchor (`SKID_ARRIVAL_DBM`) once.
- While it acts, `SKID_RSSI_GB_WEIGHT_MAX` does nothing, and `SKID_RSSI_GB_FRONTIER_LAMBDA` counts only while the place of the anchor is uncertain. The ordinary rule, which sends a robot to a known place nearer to the anchor after 96 s without progress (drone 80 s), does not act either; only while nothing can be judged does such a wait still call a global step.
- Not ranked by U: the last metres at a strong signal, a step in which no path reaches a frontier, the way of a robot that waits for the rest of the team while its signal rises, the way to an assigned region, and a global step without a certain estimate of the anchor.
- When only part of the team is joined, a global step is also called if no path leads toward the anchor and the map knows a place at least 6 m nearer to it than the robot has ever been.

Every judgement is written to [`robot<n>_rssi_inlet.jsonl`](GUIDE_outputs.md#weights-of-the-radio-guidance).

State: on in every scene, off in `campus_basic` and with a [method to compare with](#methods-to-compare-with). In city the whole team was joined within 600 s in 10 of 12 runs with it and in 1 of 12 without it ([comparison](RUNS.md#does-skid_rssi_adaptive-bring-the-team-together-city-24-runs)). In campus and mine it had one run each, which do not show whether it helps there. `SKID_RSSI_ADAPTIVE=off` gives fixed weights. Two weak points are in the [known issues](KNOWN_ISSUES.md).

## Joining maps

| Setting | Default | What it does |
|---|---|---|
| `SKID_MATCHER` | `solid` | what matches two robots' maps. `solid`: SOLiD finds the places, KISS-Matcher aligns the scans. `inlier`: InLiER descriptors and Commerge++ |
| `SKID_MEET_BEFORE_JOIN` | `on` | robots that are not joined and come close try at once. Close means -48 dBm, about 10 m, for 3 s; again every 30 s |
| `SKID_RELAY_THRESHOLD_DBM` | `-70` | the link between two robots is up above this level. -70 dBm is 125 m in free space |
| `SKID_RELAY_LINK_MODE` | `rssi` | `ideal`: the link is always up. Fixed by the profile |

After the alignment a registration has to pass more tests: enough matched points, the same result in both directions, robots on the same level, a pair that is near by its radio level (before a join), and agreement with the other registrations of the pair (pairwise consistency).

### How a registration between robots is judged

`SKID_CROSS_CONTRADICTION=on` (the default) replaces one test, the limit on the mean error of the alignment (GICP). That error misleads: where one robot sees a surface that the other does not, it is high although the registration is right.

Instead, the two maps are laid on each other as registered. Each point of one robot is looked up in the scans of the other. If the other robot's beams went through the place where the point is, the point is *contradicted*: the other robot saw that place empty. The registration passes if **less than 5 % of the points are contradicted, in both directions**.

The details:

- Compared are points more than 0.3 m above the ground around them, one per cube of 0.4 m, at 1 to 60 m from the other robot's LiDAR.
- A beam that ended within 0.5 m + 1 % of the range of the point agrees. If all beams of that direction (1 deg and its neighbours) went farther, the scan contradicts. If they ended before the point, or there are too few, the scan says nothing. The majority of the scans decides.
- With fewer than 500 compared points in one direction, the limit on the error (0.5) must hold as well.
- A robot's own loops do not use this test.

What the test cannot tell:

- two places that look alike except for something small;
- a building from a teammate's body: where a teammate stood, its own later scans see an empty place. In small rooms and narrow corridors right registrations are refused for that;
- a small error: registrations that are 0.5 to 2 m off pass more often than with the limit on the error.

`skid_merge/events_robot<n>.jsonl` has the result of each registration: `contradiction` (the two shares), `compared` (the number of points) and `reason`.

### A robot's own loops

Each robot also corrects its own map when it comes back to a place. SOLiD finds the loop, and KISS-Matcher and small_gicp register it. The loop must agree with the odometry: 30 deg and 2 m, among places within 10 m.

- `SKID_INTRA_ODOM_SIGMA_M` (0.01) and `SKID_INTRA_ODOM_SIGMA_DEG` (0.02) are the noise of the odometry per keyframe, as seen in simulated runs. A noisier odometry needs larger values; otherwise its loops correct too little.
- InLiER and GICP need all of their values together:

```bash
./skid run campus SKID_INTRA_DESCRIPTOR=inlier SKID_INTRA_REGISTRATION=gicp SKID_INTRA_ODOM_EDGE=plain \
  SKID_INTRA_ODOM_SIGMA_M=0.1 SKID_INTRA_ODOM_SIGMA_DEG=1.0 SKID_INTRA_OWN_THREAD=off
```

Loops do not repair every slip of the odometry ([known issues](KNOWN_ISSUES.md)).

### 4-DoF intra-robot loops

`SKID_INTRA_4DOF` (default `robot2`) names the robots whose loops correct only x, y, z and yaw. A slightly tilted loop then cannot tilt the robot's map.

- It relies on an odometry that is level. A tilted odometry is not repaired.
- It repairs less drift in height. In a calculated drive of 80 m with one loop at its end, the height error of the map was (rms, m):

  | Drift of the odometry in height | 0 | 0.2 | 0.4 | 0.8 |
  |---|---|---|---|---|
  | right loop, 6 DoF | 0.00 | 0.02 | 0.05 | 0.09 |
  | right loop, 4 DoF | 0.00 | 0.03 | 0.07 | 0.15 |
  | loop tilted by 0.85 deg, 6 DoF | 0.11 | 0.12 | 0.14 | 0.18 |
  | loop tilted by 0.85 deg, 4 DoF | 0.00 | 0.04 | 0.07 | 0.15 |

- On recorded runs it lowered the height error of the ANYmal and raised that of most Scout and drone maps, so those keep six degrees of freedom.
- The transform between two robots keeps six degrees of freedom, so a teammate's map can still tilt.

## Dividing the area and meeting

| Setting | Default | What it does |
|---|---|---|
| `SKID_COOP_RELEASE_ON_ARRIVAL` | `on` | give the region up on arrival and explore freely. `off`: keep it until the next auction |
| `SKID_COOP_AUCTION_MIN_GAP_S` | `60` | shortest time between two auctions, s |
| `SKID_COOP_FREE_EXPLORE_S` | `0` | ask for an auction after this long in free exploration, s; `0`: only for the other reasons |
| `SKID_MEET_MATE_PROXIMITY_M` | `30` | joined robots closer than this hold a meeting, m; `0`: no such meetings |
| `SKID_MEET_MATE_REGISTER` | `on` | the meeting registers the two maps first and then holds its auction. `off`: the auction only |

- **When a meeting registers.** `SKID_MEET_MATE_REGISTER_AT=distance`: when the two are within `SKID_MEET_MATE_REGISTER_M` (5 m), or when they part again; `rssi` uses the radio level instead, `closest` only when they part. After `SKID_MEET_MATE_REGISTER_TIMEOUT_S` (60 s) the auction is held without it.
- **To switch the meetings off** three settings have to change: `SKID_MEET_MATE_PROXIMITY_M=0 SKID_MEET_MATE_REGISTER=off SKID_MEET_MATE_REGISTER_AT=closest`.
- **To switch the release off**, the settings that build on it must go off as well: `SKID_COOP_GIVEBACK_ZONE`, `SKID_COOP_MEETING_JOIN`, `SKID_COOP_TARGET_SPACING`, `SKID_COOP_HEARD_ONLY` and `SKID_COOP_CONSUMED_SEEN`. `campus_basic` does all of this.
- `SKID_MEET_MAX_GAP_S` (720 s) is the longest time to a planned meeting. The first join ends planned meetings. A line at the start says that 720 is not the design value (360); this is no error.

## Functions of single robots

These act on what one robot sees, looks at and drives. All are on in every scene, and `campus_basic` has them off. Each one asks what a robot is, not which scene it is in, and does nothing on a robot it is not for.

| Function | Acts on | What it does |
|---|---|---|
| `SKID_ART_LIVE_OBSTACLES` | ANYmal, Go2 | go round, or stop for, what the scans of the last second show and the averaged height map does not |
| `SKID_ART_LOOK_FIRST` | ANYmal | turn and look along a path before walking on it, and walk only as far as it has looked |
| `SKID_ANYMAL_START_LOOK_AROUND` | ANYmal | turn once in place before the planners start |
| `SKID_ART_KEEP_WAY` | ANYmal, Go2 | stay on the present way while it is good ([rule](#when-a-robot-that-art-guides-changes-its-way)) |
| `SKID_GB_EDGE_ENDS_ON_MAP` | ground robots | judge both ends of an edge of the planner's graph on the map, so that a robot's own track is connected to the ways beside it |
| `SKID_LOCAL_NAV_FOLLOW_PATH` | `robot1` | follow the global path directly where the local graph has no place on it, as in a narrow lane |
| `SKID_SCOUT_BODY_CHECK_M` | Scout, Husky | keep the outline of the body, not a circle, this far from what the scan shows |
| `SKID_SCOUT_BODY_ROOM_M` | Scout, Husky | prefer paths with this much room, and slow down below half of it |
| `SKID_SCOUT_MATE_AHEAD_S` | Scout, Husky | take no path that would meet a walking teammate within this time |
| `SKID_MEET_DIRECT_RETRY_S` | all | a pair that did not join tries again after this time without having moved, at most 5 times |
| `SKID_AERIAL_ESCAPE_BY_TIME` | drone | ask for a way out also after some time without one; a drone stuck for 10 s gives its region back |
| `SKID_AERIAL_COMMAND_LOG` | drone | write every command to `robot3_aerial_commands.jsonl`; changes nothing else |
| `SKID_DRONE_NEARBY_GROUND` | drone | count heights over a car or a roof from the ground beside it ([how](#heights-of-the-drone-over-objects)) |

One more is off in every scene, because it has not run in a simulator yet: with `SKID_ART_TURN_ROOM=on` the ANYmal turns in place only where its walking legs have room. Else it turns the other way round, walks up to 0.4 m on and tries again, or stands; after 8 s its goal counts as unreachable. It does not check the turn at the start or curves while walking.

To run without one, give it as `off`; `SKID_MEET_DIRECT_RETRY_S` takes `0`:

```bash
./skid run campus SKID_LOCAL_NAV_FOLLOW_PATH=off
```

Some functions need another one. Switch them off together:

| Without | also switch off |
|---|---|
| `SKID_ART_LIVE_OBSTACLES` | `SKID_ART_LOOK_FIRST`, `SKID_ART_KEEP_WAY` |
| `SKID_ART_LOOK_FIRST` | `SKID_ART_TURN_ROOM`, if you switched it on |
| `SKID_SCOUT_BODY_CHECK_M` | `SKID_SCOUT_BODY_ROOM_M` |
| `SKID_AERIAL_RIM_ESCAPE` | `SKID_AERIAL_ESCAPE_BY_TIME` |

State: runs of 1000 s with all of them on were judged in campus, mine, town and city ([runs](RUNS.md)). In town and city some of them [never had to act](KNOWN_ISSUES.md#functions-that-never-had-to-act-in-town-and-city). Indoor and tunnel have no full run.
What they did in a run is in `robot2_art_nav.jsonl`, `robot2_start_look_around.jsonl`, `coop_status_robot1.jsonl` (`follow`), `skid_merge/events_robot<n>.jsonl` (`retries`) and `robot3_aerial_events.jsonl`. The body checks of the Scout write no log.

### When a robot that ART guides changes its way

ART Planner is asked once a second and answers each time with a different way, because it plans with random samples. A robot that takes every answer can keep turning toward ways that are replaced before it has walked on them. With `SKID_ART_KEEP_WAY=on` it checks each answer in this order:

| Case | The robot |
|---|---|
| the goal is more than 1 m from the one that its way was planned for | takes the new way |
| it is farther beside its way than its room to the side: 0.49 m for the Go2, 0.60 m for the ANYmal | takes the new way |
| the ground within 0.35 m of the rest of its way has changed by more than 0.10 m, or is no longer measured | takes the new way |
| the live scans show something on the rest of its way | takes the new way (*) |
| its way is older than 10 s, or less than 1.35 m of it are left | takes the new way (*) |
| it arrives sooner on the new way, turning included | takes the new way (*) |
| none of these | stays |

(*) If the live scans show something on the new way too, it stays until 0.35 m of its way are left.

- A stop for something in the next metre, and a look that has begun, come before all of this.
- *Arrives sooner* is calculated with the speed, look-ahead and turning rate of the path follower. There is no least gain, so many changes lead along nearly the same line. `deviation_m` in the log shows the difference.
- ART plans at most 5 m ahead. The straight line from the end of a way to the goal counts only if the map shows nothing closed on it; ground that nobody has measured counts as free. Two ways that both fail this are not compared, and the robot stays.
- Ground that ART did not know at all when it planned is not compared later.

The reason for every decision is in [`robot2_art_nav.jsonl`](GUIDE_outputs.md#answers-of-art). The runs so far do not show that the rule helps. Its limits are in the [known issues](KNOWN_ISSUES.md).

## Heights of the drone over objects

The drone keeps its body between `SKID_DRONE_MIN_AGL` and `SKID_DRONE_MAX_AGL` above the ground. If the surface straight below counted as the ground, a drone 0.7 m above a van would be too low: every goal would be refused, and it would stay there.
With `SKID_DRONE_NEARBY_GROUND=on` its map keeps two heights, the surface below and the ground around it. A surface more than 0.25 m higher than that ground, and not joined to it, is a *top*.

| Below the drone | Lowest height | Highest height |
|---|---|---|
| ground | ground + `SKID_DRONE_MIN_AGL` | ground + `SKID_DRONE_MAX_AGL` |
| a top | top + `SKID_DRONE_MIN_AGL` | the ground beside it + `SKID_DRONE_MAX_AGL` |
| a top higher than the difference of the two (4.2 m on the campus, 3.3 m in town and city) | no goal and no path above it | |

- The ground around is remembered up to 6 m from the drone. A ramp, or 6 m without sight of the old ground, leads to a new one.
- Goals keep 0.3 m to both ends of the range. So a narrow range leaves little: with 0.8 and 2.4 m, as in the tunnel, goals lie between 1.1 and 2.1 m.
- A drone at rest outside its range goes back by itself, straight up or down, through space it has seen free. This also acts when `SKID_AERIAL_BELOW_BAND_CLIMB` and `SKID_AERIAL_INFLIGHT_HEIGHT` are `off`.
- It cannot go back if a wall reaches into its body volume, or if part of that volume was never seen.
- Where no ground is known, the heights are not limited. The drone can then be higher than its limit.

State: in Gazebo runs the drone went back into its range by itself over ground. A flight over a car, a container or a roof has been calculated with the drone's own flight programs, but not seen in a simulator run.
The code is described in [the README of the flight layer](../ros1/aerial/skid_aerial_navigation/README.md#heights-over-objects-skid_drone_nearby_ground).

## What differs between the scenes

| Setting | campus | mine | tunnel | indoor | town, city |
|---|---|---|---|---|---|
| `SKID_GB_BOUND_XY` | 150 | 335 | 325 | 135 | 205, 265 |
| `SKID_GB_BOUND_Z` | 65 | 20 | 30 | 30 | 30 |
| `SKID_GB_AERIAL_Z_MIN` to `_MAX` | -6 to 8 | -20 to 20 | -10 to 0.9 | -10 to 1 | -1 to 6 |
| `SKID_SCENE_FENCE`, `SKID_COOP_REGION_FENCE` | on | off | off | off | off, on |
| `SKID_DRONE_ALT` (first climb) | 2 | 2 | 1.5 | 2 | 2.1, a value of its own |
| `SKID_DRONE_MIN_AGL` to `_MAX_AGL` | 0.8 to 5 | 0.8 to 5 | 0.8 to 2.4 | 0.8 to 3 | 1.7 to 5 |
| `SKID_DRONE_FLOOR_RANGE_M` | 6 | 6 | 6 | 6 | 10 |
| `SKID_R2_MAX_SPEED` | 0.5 | platform, 0.3 | platform, 0.3 | platform, 0.3 | 0.5 (Go2) |
| `SKID_ART_SLOPE_ALONG_DEG`, `_CROSS_DEG` | 12, 10 | 14, 12 | 12, 10 | 12, 10 | 12, 10 from the Go2's own file |
| `SKID_R2_ART_SLOPE_FIT` | all | all | all | all | footprint, all |
| `SKID_AERIAL_EARLY_BRAKING` | off | off | off | off | on |
| `SKID_AERIAL_BODY_RADIUS_M` | 0.55 | 0.55 | 0.55 | 0.55 | 0.70 |
| `SKID_SIM_RTF_MAX`, `SKID_RERUN` | 0.2, true | 0.2, true | 0.2, true | 0.2, true | 0, false |

Lengths are in m, speeds in m/s, slopes in deg. Start poses and the place of the anchor differ too. Why:

- **Heights in tunnel and indoor.** The walls there are 2.55 and 3.79 m high and have no ceiling, so the drone must stay below their top.
- **1.7 m in town and city** keeps the drone's body out of the Go2's ground map, where it would stay as a hill ([more](../envs/hercules/ros1/README.md)). The other scenes keep 0.8 m: tunnel and indoor have no room for more.
- **`SKID_DRONE_FLOOR_RANGE_M`** is how far from measured ground a goal may lie. 10 m is right on level ground only.
- **`SKID_R2_ART_SLOPE_FIT`.** Between the walls of town, one plane through all points around the body comes out tilted; `footprint` uses the points under the feet. It lets some ground pass that is too steep, so do not use it on hills.
- **`SKID_AERIAL_EARLY_BRAKING`.** The drone of HERCULES follows a sideways command 0.7 to 0.8 s late. Gazebo's does not, and a Gazebo run refuses the setting.
- **Radio.** The model, the power (12 dBm) and the height of the anchor (2 m) are the same everywhere. The antennas are 0.80 m above the base of a robot in Gazebo and 0.90 m above the ground on the ground robots of HERCULES.
- **`HERCULES_DRONE_REGISTRATION_FULL_VIEW`** (`on`): the drone's maps are registered with all rings of its LiDAR, because the part used by the odometry sees little ground. It is set in `configs/town.env` and `city.env`; a value given to `./skid run` does not reach the run.

More about each place: [mine](../envs/gazebo/ros1/docs/mine.md), [indoor](../envs/gazebo/ros1/docs/indoor.md), [tunnel](../envs/gazebo/ros1/docs/tunnel.md), [town and city](../envs/hercules/ros1/README.md).

## Methods to compare with

`./skid run campus --method mgg` puts another planner in the place of ours on the ground robots (`mgg`, `heha`, `mtare`,
`mui_tare`), without our cooperative stage; `run_scene.sh` refuses the two together. On campus the method has a profile of
its own, `configs/campus_<method>.env`. In another scene the scene's profile is read under the method's overlay,
`baselines/methods/<method>.env`: a name that the overlay sets keeps its line, every other name is the scene's. Their
settings begin with `SKID_MGG_`, `SKID_HEHA_`, `SKID_BASELINE_` and `SKID_TARE_`. The methods, their sources, and which
scenes each one takes: [baselines/README.md](../baselines/README.md).

## Combinations that are refused

The run stops at the start, with one line that names the setting. These are the cases that you can meet by changing a setting of a scene:

| Setting | Needs, or is limited to |
|---|---|
| `SKID_SCENE_FENCE=on` | campus or city, and `gbplanner` or `cute` as the planner |
| `SKID_COOP_REGION_FENCE=on` | `SKID_SCENE_FENCE=on` |
| `SKID_COOP_GIVEBACK_ZONE`, `_MEETING_JOIN`, `_TARGET_SPACING`, `_HEARD_ONLY`, `_CONSUMED_SEEN` | `SKID_COOP_RELEASE_ON_ARRIVAL=on` |
| `SKID_MEET_MATE_REGISTER=on` | `SKID_MEET_MATE_PROXIMITY_M` above 0 |
| `SKID_MEET_MATE_REGISTER_AT=distance` or `rssi`, `SKID_MEET_APPROACH=on` | `SKID_MEET_MATE_REGISTER=on` |
| `SKID_ART_LOOK_FIRST`, `SKID_ART_KEEP_WAY` | `SKID_ART_LIVE_OBSTACLES=on` |
| `SKID_ART_TURN_ROOM=on` | `SKID_ART_LOOK_FIRST=on` |
| `SKID_SCOUT_BODY_CHECK_M` | 0 to 0.3 m |
| `SKID_SCOUT_BODY_ROOM_M` | larger than `SKID_SCOUT_BODY_CHECK_M`, at most 1 m |
| `SKID_SCOUT_MATE_AHEAD_S` | above 0, at most 10 s |
| `SKID_AERIAL_ESCAPE_BY_TIME=on` | `SKID_AERIAL_RIM_ESCAPE=on` |
| `SKID_AERIAL_EARLY_BRAKING=on` | town or city |
| `SKID_AERIAL_BODY_RADIUS_M` | 0.4 to 1.5 m |
| `SKID_SIM_RTF_MAX` | 0 to 10 |
| `SKID_RSSI_ADAPTIVE_WEIGHTS` | four numbers from 0 to 1, with commas |
| the slope settings of ART | the Gazebo scenes |
| `bievr` as odometry | an ANYmal |
| a drone (`robot3`) | `gbplanner` with `SKID_DRONE_MODE=aerial`; no ART |
| `SKID_R2_ROBOT=anymal_d` | `SKID_ANYMAL_CONTROLLER=tbai` |
| tbai | one ANYmal per run |
| `SKID_R4_...` | a fleet of four robots |
| `SKID_INITIAL_MEETING=on`, `fastlio_hf` as odometry | not supported |

A profile of your own that changes the fixed lines of `flow.env` can meet more:

| Setting | Needs |
|---|---|
| `SKID_MEET=periodic` | `SKID_COOP_CBBA=on` and `SKID_GB_COOP=on` |
| `SKID_COOP_IDLE_ROUND`, `SKID_COOP_FIRST_AUCTION_WHOLE_TEAM` | `SKID_COOP_CBBA=on` |
| `SKID_COOP_RELEASE_ON_ARRIVAL`, `_KEEP_TARGET`, `_FREE_LOCAL`, `_IDLE_GAP`, `SKID_MEET_COPRESENCE` and the other meeting rules | `SKID_MEET=periodic` |
| `SKID_COOP_REASSIGN_CLEAR=on` | `SKID_COOP_AGREED_REGION=on` |
| `SKID_WHOLE_TEAM_RENDEZVOUS=true` | `SKID_RSSI_GBPLANNER=true`, and `SKID_GB_COOP` `on` or `release` |
| `SKID_RSSI_ADAPTIVE=on` | `SKID_RSSI_GBPLANNER=true` and `SKID_RSSI_ANCHOR_ESTIMATE=true` |

Variables named `SKID_HF_...` have no effect and give a warning.
