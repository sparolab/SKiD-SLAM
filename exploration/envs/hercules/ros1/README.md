# HERCULES simulator: Husky, Go2 and drone (ROS 1)

SKiD-SLAM++ on the HERCULES simulator (Unreal + MuJoCo, one 5 ms clock) in place of Gazebo. The robots take the roles of the campus fleet:

| robot | campus role | odometry | planner | local navigation |
|---|---|---|---|---|
| robot1 Husky | Scout | FAST-LIO | GBPlanner 3 + CUTE | AEDE local planner |
| robot2 Go2 | ANYmal D | BIEVR-LIO | GBPlanner 3 | ART Planner |
| robot3 drone | drone | KISS-IMU | GBPlanner 3, aerial | flight layer (`aerial/`) |

Everything of this simulator is in this folder and in the settings files `hercules_husky` / `hercules_go2` of `skid_hardware/config`. Two shared files changed:
`robot.launch` has the argument `hardware` (default true = as before; false: no Gazebo robot), and `teammate_crop.py` knows the two new bodies.

## Files

- `launch/hercules_three.launch` all robots; `launch/hercules_robot.launch` one robot: the common `robot.launch`, then this simulator's values
- `config/run.env` what belongs to this simulator, on the common settings `configs/flow.env`; `config/<map>.env` what belongs to a map; `config/robots.env` the robots; `settings.sh` works them out with the checks of `scripts/run_scene.sh`
- `scripts/hercules_bridge_node.py` simulator to ROS topics; `start_signal.py` in place of the spawner; `drone_command.py` take-off and flight commands
- `scripts/truth_subscribers.py`, `checks/truth_sources.py` who reads ground truth; `scripts/pose_logger.py` poses for the tilt report; `scripts/goal_test.py` goal test
- `maps/`: `town.json` (200 m x 200 m) and `city.json` (about 230 m x 150 m), the two scenes of the runs, and `wiring.json` (120 m x 120 m) for wiring and the goal test; frozen by `maps/SHA256.txt`.
  What depends on the map: `config/<map>.env`, `config/rf_<map>.yaml` (radio), `config/fence_<map>.yaml`. `city` is a city block of boxes rebuilt from the City Block recording of the public HERCULES
  dataset (CC BY 4.0; origin, changes and accuracy in `maps/NOTICE_city.md`)
- `run_hercules.sh` one run inside the container; needs the package `msgpack` for the system's Python 3

## Start

On the host, one command starts the simulator and the stack and ends both: `bash docker/run.sh town` or `city` ([guide](../../../docs/GUIDE_run_all.md#hercules)). The simulator is built once:
[../sim/README.md](../sim/README.md). On a shared server without a display, step by step from the clone: [guide](../../../docs/GUIDE_run_all.md#on-a-shared-server-from-the-clone-to-a-run).

The same by hand, for a map or a value of your own: the simulator on the host, then the stack in the exploration container (started with `--network host`), here for the wiring map:
```
exploration/envs/hercules/sim/launch.sh --map exploration/envs/hercules/ros1/maps/wiring.json --noise-preset exploration/envs/hercules/ros1/presets/noise_accbias0.json --seed 1 \
  --robot-bodies --max-rtf 0.2 --scan-buffer-s 30 --lidar-drone channels=70,elev_min_deg=-52.38461538,elev_max_deg=52
MAP=wiring.json STOP=600 bash /opt/skid-slam/exploration/envs/hercules/ros1/run_hercules.sh
```
`--robot-bodies` makes the robots see each other; without it the ground robots are invisible. (A robot never sees itself, with or without it.) The simulator does not wait for the stack, so the speed cap must
leave the stack enough time.

## Tests without the simulator

`test/stand_in_simulator.py` gives the bridge the same calls with robots that just follow their commands and rays cast against the map file. It is no physics
simulation. In the exploration container, the whole stack against it for 60 s:

```bash
M=/opt/skid-slam/exploration/envs/hercules/ros1
python3 $M/test/stand_in_simulator.py --map $M/maps/town.json --port 41461 --rtf 0.2 --drone-channels 70 &
HERCULES_PORT=41461 STOP=60 HERCULES_DRONE_REGISTRATION_FULL_VIEW=on MAP=town.json bash $M/run_hercules.sh
```

## Robots

Measured values are from tests in this simulator.

| | Husky (robot1) | Go2 (robot2) | drone (robot3) |
|---|---|---|---|
| body length x width x height | 0.99 x 0.67 x 0.39 m | 0.70 x 0.31 x 0.40 m | 0.98 x 0.98 x 0.30 m |
| body origin above ground | 0.124 m | 0.317 m standing | 0.193 m on the ground |
| LiDAR over the origin | 0.45 m; 64 rings, +-22.5 deg | 0.15 m; 40 rings, -7 .. 52 deg | 0.15 m; 70 rings, -52.4 .. 52 deg, the upper 40 (-7 .. 52 deg) for odometry |
| IMU from the origin (forward, left, up) | 0.19, 0, 0.149 m | -0.026, 0, 0.042 m | 0, 0, 0 |
| commanded speed here | 0.5 m/s, 20 deg/s | 0.5 m/s, 20 deg/s | 0.6 m/s, 34 deg/s |
| what it follows (measured) | 97 % forward up to 1.0 m/s; turning 98 to 100 % up to 1.0 rad/s | 89 to 92 % forward from 0.5 to 1.0 m/s, 55 % below 0.3 m/s; backward 61 to 70 %; turning 100 % up to 1.0 rad/s | 96 % up to 1.0 m/s |
| ground it manages (measured) | step 0.07 m, slope 28 deg | step 0.17 m, slope 15 deg (18 deg: one fall in 6) | - |
| command | `/robot1/cmd_vel` forward, turn | `/robot2/cmd_vel` forward, turn | `/robot3/cmd_vel` from the flight tracker, 3 axes and turn |
| stop | zero command; without a command for 0.5 s it stops. Creeps 65 mm in 20 s on a 10 deg slope; drifts forward 0.09 m/s while turning on the spot | the same; stands again 0.3 s after zero, walks only above 0.05 m/s or 0.1 rad/s | the same; keeps its place. The motors start at the first command |

## What differs from the campus, and why

All common settings are equal (`configs/flow.env`), and so are the functions that act; `test/test_settings.sh` and `test/test_launch.py` check it. Nine functions of single robots are new here since 29 December 2026
([which one acts on which robot](../../../docs/GUIDE_config.md#functions-of-single-robots)), and so is the test of the registrations between robots (`SKID_CROSS_CONTRADICTION`); one run of 1000 s in city and one in town with all of them are judged ([what they show](../../../CLAUDE.md#3-what-was-run-and-what-that-shows)); each setting that differs is listed with its reason [there](../../../docs/GUIDE_config.md#what-stays-different-and-why).

- **Sensors.** The IMU is not at the LiDAR: `imu_to_lidar_odometry.py` moves the odometry to the LiDAR, which the rest of the stack expects. A scan is taken at one
  instant (no motion distortion).
- **Husky.** Body size and heights. `obstacleHeightThre` stays at the campus value 0.15 m although this Husky climbs only 0.07 m: both maps are flat and have nothing lower
  than 1.3 m. It must be lowered before a map with kerbs is used.
  The body options (`SKID_SCOUT_BODY_CHECK_M`, `SKID_SCOUT_BODY_ROOM_M`, `SKID_SCOUT_MATE_AHEAD_S`) act on it with its own size (`skid_hardware/config/navigation/hercules_husky.yaml`).
- **Go2, blind ring.** Its lowest ray meets the ground 3.8 m away (campus ANYmal: about 1.1 m ahead). Ground nearer than 4 m that was never measured is taken as lying on
  the plane the robot stands on (`footprint_radius_m`). A low step nearer than that, never seen from afar, stays unseen.
- **Go2, what stands in its way.** `SKID_ART_LIVE_OBSTACLES` checks its way against the live scan with its own body (`skid_hardware/config/art/hercules_go2/adapter.yaml`, with the reasons). The look along a path and the
  turn at the start (`SKID_ART_LOOK_FIRST`, `SKID_ANYMAL_START_LOOK_AROUND`) are for a LiDAR that looks forward only and do nothing here: this one sees all round.
- **Go2, planner view.** GBPlanner takes only a view symmetric about the horizon; +-22.5 deg is set. Ground 1.1 to 3.8 m from a place can count as unseen there.
- **Go2, gait.** The rules made for the ANYmal's simulated gait (slower turning while walking, slow-down with body roll) are left out. The stop above 20 deg tilt is kept.
- **Drone, LiDAR.** The campus drone has one Mid-360 under the body looking down and one on top. The simulator's drone has one on top, -7 .. 52 deg; it would see the ground only
  16 m away and farther, and the flight layer and the start of the radio guidance need measured ground under the body. So 30 rings are added below, from the same point.
  They are rings of the same simulated LiDAR (`--lidar-drone`): cast in the same scan, from the same pose, with the same stamp and range noise. They go only to
  the flight layer and the planner. Odometry and map registration get the 40 rings of the odometry tests (`test/test_drone_lines.sh`). The simulator does not let
  the drone's own body shadow any ray.
- **Drone, registration.** On the campus the maps are built from the lower LiDAR; here from the upper view, which sees walls well and little ground.
  The descriptor needs the ground height, which the drone takes from its own scan; from the upper view it is wrong in most keyframes. The switch
  `HERCULES_DRONE_REGISTRATION_FULL_VIEW=on` (default off) gives the registration all 70 rings (`scripts/registration_view.py`); odometry keeps its 40.
- **Drone, body.** The flight layer keeps an upright cylinder free. This drone is 0.98 m square and its corners reach 0.69 m from the centre, so the radius is 0.70 m
  (`SKID_AERIAL_BODY_RADIUS_M`, campus drone 0.55 m). With 0.55 m a corner came to 0 to 3 mm from a wall or a car in three of six recorded runs.
- **Drone, walls.** `SKID_AERIAL_RIM_ESCAPE` and `SKID_AERIAL_RETREAT_OWN_WAY` are on: the way out when the body volume touches a blocked voxel, and the return over its own way. With `SKID_AERIAL_ESCAPE_BY_TIME` the way out is also asked for by time. All three are on in the Gazebo scenes too.
- **Drone, braking.** The simulated drone answers a velocity command about 0.7 s late and runs 0.25 to 0.4 m past the end of a path. `SKID_AERIAL_EARLY_BRAKING=on` (on in town and city, off for other maps)
  adds the path's acceleration times 0.7 s to the command (`scripts/drone_command.py`); the limits of the tracker hold after it. This is a value of this drone, not of a map: fitted to the recorded runs it follows 0.75 to 0.80 s late sideways and within 0.1 s in height.
- **Merging.** SOLiD proposes the places, and only robots that are near by their radio level can join (`SKID_MATCHER`, `SKID_JOIN_CLOSE`, `SKID_MEET_BEFORE_JOIN*`).
- **Time budget.** `SKID_GB_TIME_BUDGET_S=4800` for all robots: with the 2400 s of the ground robots' planner configuration one of them was sent home for good inside a run of 1700 s.
  The budget also weighs in the planner's own choice of the next frontier (see `docs/GUIDE_config.md`).
- **city, border.** It is 1.0 m high and a drone can fly over it, so the drone's planner and the region agreement know the test area (`SKID_SCENE_FENCE`, `SKID_COOP_REGION_FENCE`).
- **town, Go2.** ART fits the ground under the feet only (`SKID_R2_ART_SLOPE_FIT=footprint`): between the walls one plane over all points around the body comes out tilted.
- **Drone, take-off.** It starts on the ground and climbs as soon as its odometry runs: `SKID_DRONE_MIN_AGL` + 0.4 m, so 2.1 m here (1.8 m with a lower limit of 1.4 m or less).
- **Drone, height.** Its lower limit is 1.7 m above measured ground (`SKID_DRONE_MIN_AGL`, campus 0.8 m). The Go2's ground map takes in points up to 1.3 m above the ground when the Go2 stands level (more when it leans: 1.5 m
  at 5 m distance for 2.6 deg), and by recomputation a drone that hovered beside the Go2, its middle 1.1 to 1.5 m above the ground, stayed there as a hill that nothing cleared: the ground near the Go2 is in its blind ring, so ART found no way on open road
  (city, seed 921). The limit is for the origin of the body, whose underside is 0.19 m lower. Recomputed for 735 moments of that run, false hill cells within 3 m of the Go2 were in 262 maps as flown, in 261 with a limit of 1.5 m,
  in 94 with 1.55 m and in none from 1.6 m on; 1.7 m leaves 0.1 m to spare. Flown five times for 1000 s in city (twice with seed 921, three times with 922) and once in town. In the first run the drone was within 3 m of the Go2 for 314 s, false hill cells within 3 m were in 0 of 712 recomputed maps, and none of the Go2's 510 path requests
  after the start failed (66 of 529 in the run with 0.8 m; in the other three long runs with 0.8 m the drone was hardly ever near the Go2, and 7 of 918, 13 of 998 and 8 of 972 failed, beside a ramp's edge, a parked car and a kiosk).
  In the second it was there for 130 s, its underside never below 1.78 m, and the 16 of 877 requests after the start that failed were made between parked cars or beside a lamp, where it had never been. In the third (seed 922) it was there for 30 s, and 3 of 886 requests after the start failed, where it had never been nearer than 30 m. In the fourth (seed 922, `SKID_RSSI_ADAPTIVE` off) the drone hung from 92 s on (below), so it says nothing here. In the fifth (seed 922, the present programs) it was there for 40 s, and none of the Go2's requests after 19 s failed. In town (seed 911, the present programs) the drone was never nearer than 16 m to the Go2, and none of its requests after 19 s failed either.
  Goals are kept above the limit up to 10 m from the last measured ground (`SKID_DRONE_FLOOR_RANGE_M`, else 6 m), because most of the drone's goals lie up to 8 m away (53 of 1,308 farther, at most 10.9 m, in the eleven runs before) and the ground here is level.
  The price: where the drone measures a car or a roof as ground it is below its limit and every goal is refused. A climb by itself is offered only when at most 0.6 m is missing (`SKID_AERIAL_BELOW_BAND_MAX_DEFICIT`), and then it does not always start; with more missing the drone stays there. This has happened: town, seed 911, above a parked van 2.8 m high from 94 s until the run was stopped at 463 s, with 0.92 to 0.98 m missing. And in the fourth city run, above a container 2.4 m high from 92 s to the end, with 0.78 to 0.80 m missing.
  Earlier runs had eleven such places in 6 of 11 runs; at the heights flown there, nine lie below 1.7 m and six of them by more than 0.6 m (calculated).
  `SKID_DRONE_NEARBY_GROUND=on` (so in every scene since 29 December 2026) is written against this: heights over a car count from the road beside it, and the drone climbs or descends back into its range by itself ([how, and what was calculated](../../../docs/GUIDE_config.md#heights-of-the-drone-over-objects)). In one run of 1000 s in city it crossed ten vehicles and other things up to 2.37 m high and came down behind each; it was never above a container or a roof, and in one in town its middle was never above an object of the scene.
- **Radio.** Antennas of the ground robots at 0.90 m above ground, as the campus Scout's, so that the arrival levels mean the same distances.

## Ground truth

The bridge publishes the true poses on `/gazebo/model_states`, the name the radio simulation reads. Allowed readers: radio simulation, link relay, scoring log, viewer.
`run_hercules.sh` asks the ROS master every 10 s who reads it and writes `truth_subscribers.jsonl`; anything else is an error of the run.
The stamped truth goes to `truth.bin` for scoring.
