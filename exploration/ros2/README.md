# Exploration on ROS 2 (Jazzy): work in progress

Native ROS 2 ports of the ROS 1 exploration packages, with the same package names. **No scene has been run with ROS 2 yet, in no simulator:** what stands below was compiled and tested, and in part compared with ROS 1 on recorded input.
To run the exploration stack, use the ROS 1 version ([exploration/README.md](../README.md)).
The mapping part of SKiD-SLAM for ROS 2 is separate, in [`ros2/`](../../ros2) at the root.

| Part | Where | State |
| --- | --- | --- |
| Messages | `skid_msgs`, `skid_rf_sim`, `skid_aerial_navigation` (messages only) | ported |
| Multi-robot coordination | `skid_coop` | ported. Replay of one recorded run against ROS 1: **not equal to the present ROS 1 node** (623 of 629 lines; one auction gives robot3 other regions). The cause is in the shared core, not in the node: its region split depends on the Eigen and compiler version, and nothing is changed for it yet. Equal in all lines to the ROS 1 node of 2026-12-25 with that day's rule, see [skid_coop](skid_coop/README.md) |
| Link model, keyframes, rendezvous, Rerun viewer | `skid_link_relay`, `skid_rf_sim`, `skid_keyframe`, `skid_rendezvous`, `skid_rerun` | ported; unit and launch tests |
| Energy | `skid_energy` | messages, arbiters, waypoint mux, input gate; the battery model (`ros1/skid_energy_model`) is not ported, its ROS-free core is built for its unit tests only |
| Robot configurations | `skid_hardware` | configuration files only, no simulator parts |
| Odometry | `skid_exploration`, `bievr_lio_ros2`, [`setup_odometry_ros2.sh`](../scripts/setup/setup_odometry_ros2.sh) | FAST-LIO, BIEVR-LIO and KISS-IMU run; two limits against ROS 1 are missed, see [skid_exploration](skid_exploration/README.md) |
| Planner | [`setup_planner_ros2.sh`](../scripts/setup/setup_planner_ros2.sh), [patches/after_cute_ros2](../patches/after_cute_ros2/README.md) | all nineteen patches of ROS 1, compiled, 100 gtests pass (2026-12-28). The replay against ROS 1 was made on 2026-12-25 with the first twelve: it plans on recorded input, one limit is missed, see [planner_replay](skid_exploration/test/planner_replay/README.md); the seven patches since were not replayed and not run |

Not ported yet: the terrain and elevation-map nodes, the planner's launch files and robot bridge, the run scripts and an image to run in,
the simulators and the ground-truth odometry, the battery model (`skid_energy_model`), the rest of `skid_hardware`, and flight control.
KISS-ICP is left out.

With no run script, the launch files of `skid_coop` and `skid_link_relay` check the `SKID_*` values themselves and
refuse what ROS 1's `run_scene.sh` refuses, with its sentences ([skid_coop](skid_coop/README.md)); `shared_solid`
of `skid_keyframe`'s `adapter.launch.py` takes `true`, `1`, `false`, `0` as roslaunch does and refuses another word.
Not checked in this way: `relevel` of `skid_exploration`'s `lio_backend.launch.py` (a word other than `on` is off),
and what the run script checks for nodes that have no ROS 2 launch file yet.

Known limits:

- `SKID_ROUTE_RECHECK=on` is half of ROS 1 here: `coop_node.launch.py` sets `coop_node`'s `no_route_giveback`, but
  the planner has no ROS 2 launch file, so nothing sets its `PlanningParams/route_recheck` (ROS 1:
  `gbplanner.launch`). Without that parameter the planner never publishes `gbplanner/no_route`, and the option does
  nothing unless the planner is started with the parameter by hand.
- The ROS 2 `route_recheck.patch` leaves out the comment line the ROS 1 patch puts above the test in
  `gbplanner/CMakeLists.txt` ([patches/after_cute_ros2](../patches/after_cute_ros2/README.md)); the code is the same.

## Build environment

[`exploration/docker/Dockerfile.jazzy`](../docker/Dockerfile.jazzy) holds the dependencies only (from `ros:jazzy-ros-base`,
pinned by digest; the apt packages are not pinned, so a later build can differ from the checked one; 3.7 GB); the repository is mounted and the colcon workspace lies outside it:

```bash
docker build -f exploration/docker/Dockerfile.jazzy -t skidpp-ros2:dev exploration/docker
git submodule update --init thirdparty/SOLiD thirdparty/InLiER        # skid_keyframe builds against them
exploration/scripts/setup/setup_planner_ros2.sh <workspace>           # the planner's sources, on the host
docker run --rm -it -v "$PWD":/repo:ro -v <workspace>:/ws skidpp-ros2:dev
# inside, after `source /opt/ros/jazzy/setup.bash`, in /ws:
colcon build --packages-up-to gbplanner pci_general height_mapping terrain_travel --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon build --base-paths /repo/exploration/ros2 --packages-skip skid_exploration bievr_lio_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DSKID_COOP_BUILD_TESTS=ON
colcon test --base-paths /repo/exploration/ros2 --packages-skip skid_exploration bievr_lio_ros2
```

`colcon test` does not run the script test of the planner's setup: `bash exploration/scripts/test/test_planner_ros2_pin.sh`
(on the host, no ROS needed) compares the pinned commit and the patch order of `setup_planner_ros2.sh` with the
submodule and with ROS 1's `setup.sh`. It is listed with the other script tests in
[GUIDE_install](../docs/GUIDE_install.md); no script runs them all.

Checked in that image on 2026-12-28 (one build, 4 cores of a loaded machine):

- the planner tree (19 packages) compiles; the gtests of `gbplanner`, `planner_common` and `adaptive_obb` pass (100 in 8
  programs, with all nineteen patches on CUTE-Planner `90b2b31`);
- the ten packages above compile; of their 716 tests 704 pass and 5 skip (recordings that are not in the repository).
  **Missed:** `skid_coop`'s `test_slow_log_launch.py` (one state line 1.2 s after the one before, allowed 0.9 to 1.1 s;
  missed again when run alone) and `test_coop_node_launch.py` (one gap of 0.7 s, allowed from 0.8 s; passed when run
  alone): both step the clock without waiting for the node, on a machine with a load of 60 to 80. `skid_rerun`'s
  `test_smoke_launch.py` needs the Rerun SDK, which is not in the image.

After the coop_node parameters of 2026-12-28 (`no_route_giveback`, `ignore_empty_ok`, `no_motion_giveback`,
`log_dropped`, `stuck_word`, `fence_area`): `skid_coop` compiled and tested again, its new `test_coop_options_launch.py`
passes (4 tests), `test_coop_node_launch.py` passes, `test_slow_log_launch.py` misses in the same way. The A/B replay
against the present ROS 1 node misses in three regions of one auction: SKiD core's region split depends on the Eigen
and compiler version in its last digit, see [skid_coop](skid_coop/README.md).

Later on 2026-12-28, in the same image and under the same load (only the named tests were run again, not all ten
packages):

- `coop_node.launch.py` starts `coop_node` from the install space for a Scout, an ANYmal and a drone (it could not
  before: the installed `skid_hardware` lacked two files the coop settings name), refuses `SKID_COOP_REGION_FENCE=on`
  without the scene's fence, and takes x and y of each fence point; `test_coop_launch_file_launch.py` (5 tests) and
  `test_coop_options_launch.py` (6 tests) pass;
- `skid_keyframe` has `descriptor_voxel_m` and the launch argument `shared_solid` (the SOLiD settings of
  `SKID_MATCHER=solid`), 22 test results, none failed; nothing passes `shared_solid` yet;
- `teammate_crop.py` has `whole_body`, `transform_tolerance_s`, `log_name`; `coop_view.py`, the link relay and the
  launch files of coop_node, coop_view and the relay have `SKID_COOP_ASK_MISSING` (`test_ask_missing_launch.py`: the
  link was ideal and the loss made by the test; `test_ask_missing_wiring_launch.py`: coop_node and coop_view of one
  robot through their launch files with the variable on);
- the two timing tests were run five times each, in turn with a build of the node of 2026-12-25: with a load of 43 to
  67 `test_slow_log_launch.py` missed 5 of 5 and `test_coop_node_launch.py` 4 of 5 with the present node, and both
  missed 2 of 2 with the node of 2026-12-25 (its other three rounds do not count). So the misses are not from the
  changes of 2026-12-28. Whether they pass on a quiet machine is not shown; the tests are left as they are.

Not in the image: the odometry backends and Livox-SDK2 (so `skid_exploration` and `bievr_lio_ros2` are not built in it;
[`setup_odometry_ros2.sh`](../scripts/setup/setup_odometry_ros2.sh) names what they need), KISS-IMU's Python packages, the Rerun
SDK, and what the mapping package of `ros2/` needs (GTSAM, rviz2).

QoS of every topic: [QOS.md](QOS.md).
