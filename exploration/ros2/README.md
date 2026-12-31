# Exploration on ROS 2 (Jazzy): work in progress

Native ROS 2 ports of the ROS 1 exploration packages, with the same package names. **No scene has been run with ROS 2 yet, in no simulator:** what stands below is compiled and tested, and in part compared with ROS 1 on recorded input.
To run the exploration stack, use the ROS 1 version ([exploration/README.md](../README.md)).
The mapping part of SKiD-SLAM for ROS 2 is separate, in [`ros2/`](../../ros2) at the root.

| Part | Where | State |
| --- | --- | --- |
| Messages | `skid_msgs`, `skid_rf_sim`, `skid_aerial_navigation` (messages only) | ported |
| Multi-robot coordination | [`skid_coop`](skid_coop/README.md) | ported. A replay of a recorded run gives almost the same log as ROS 1 (623 of 629 lines); the rest comes from the region split of the shared core, which depends on the Eigen and compiler version |
| Link model, keyframes, rendezvous, Rerun viewer | [`skid_link_relay`](skid_link_relay/README.md), [`skid_rf_sim`](skid_rf_sim/README.md), `skid_keyframe`, [`skid_rendezvous`](skid_rendezvous/README.md), [`skid_rerun`](skid_rerun/README.md) | ported; unit and launch tests |
| Energy | `skid_energy` | messages, arbiters, waypoint mux, input gate; the battery model (`ros1/skid_energy_model`) is not ported, its ROS-free core is built for its unit tests only |
| Robot configurations | [`skid_hardware`](skid_hardware/README.md) | configuration files only, no simulator parts |
| Odometry | [`skid_exploration`](skid_exploration/README.md), [`bievr_lio_ros2`](bievr_lio_ros2/README.md), [`setup_odometry_ros2.sh`](../scripts/setup/setup_odometry_ros2.sh) | FAST-LIO, BIEVR-LIO and KISS-IMU run on recorded input; FAST-LIO and BIEVR-LIO each miss one or more of the limits set for agreement with ROS 1, see [skid_exploration](skid_exploration/README.md) |
| Planner | [`setup_planner_ros2.sh`](../scripts/setup/setup_planner_ros2.sh), [patches/after_cute_ros2](../patches/after_cute_ros2/README.md) | GBPlanner 3 / CUTE with the patches of ROS 1 except `rssi_adaptive` (`SKID_RSSI_ADAPTIVE`); compiled, its gtests pass. Only the first twelve patches were [replayed against ROS 1](skid_exploration/test/planner_replay/README.md), with one limit missed; the later ones were compiled, not run |

Not ported yet: the terrain and elevation-map nodes, the planner's launch files and robot bridge, the run scripts and an image to run in,
the simulators and the ground-truth odometry, the battery model (`skid_energy_model`), the rest of `skid_hardware`, and flight control.
KISS-ICP is left out.

With no run script, the launch files of `skid_coop` and `skid_link_relay` check the `SKID_*` values themselves and
refuse what ROS 1's `run_scene.sh` refuses, with its sentences ([skid_coop](skid_coop/README.md)); `shared_solid`
of `skid_keyframe`'s `adapter.launch.py` takes `true`, `1`, `false`, `0` as roslaunch does and refuses another word.
Not checked in this way: `relevel` of `skid_exploration`'s `lio_backend.launch.py` (a word other than `on` is off),
and what the run script checks for nodes that have no ROS 2 launch file yet.

Known limit: `SKID_ROUTE_RECHECK=on` is half of ROS 1 here. `coop_node.launch.py` sets `coop_node`'s
`no_route_giveback`, but the planner has no ROS 2 launch file, so nothing sets its `PlanningParams/route_recheck`
(ROS 1: `gbplanner.launch`). Without that parameter the planner never publishes `gbplanner/no_route`, and the option does
nothing unless the planner is started with the parameter by hand.

## Build and test

[`exploration/docker/Dockerfile.jazzy`](../docker/Dockerfile.jazzy) holds the dependencies only (from `ros:jazzy-ros-base`,
pinned by digest; the apt packages are not pinned; 3.7 GB). The repository is mounted, and the colcon workspace lies
outside it:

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

What to expect from the tests in that image:

- tests that need recordings which are not in the repository are skipped;
- `skid_rerun`'s `test_smoke_launch.py` needs the Rerun SDK, which is not in the image: it skips itself, and
  `colcon test-result` counts that as 3 failures;
- `skid_coop`'s `test_slow_log_launch.py` and `test_coop_node_launch.py` step the clock without waiting for the node and
  can miss their time limits on a heavily loaded machine.

`colcon test` does not run the script test of the planner's setup: `bash exploration/scripts/test/test_planner_ros2_pin.sh`
(on the host, no ROS needed) compares the pinned commit and the patch order of `setup_planner_ros2.sh` with the
submodule and with ROS 1's `setup.sh`. It is listed with the other script tests in
[GUIDE_install](../docs/GUIDE_install.md).

Not in the image: the odometry backends and Livox-SDK2 (so `skid_exploration` and `bievr_lio_ros2` are not built in it;
[`setup_odometry_ros2.sh`](../scripts/setup/setup_odometry_ros2.sh) names what they need), KISS-IMU's Python packages, the Rerun
SDK, and what the mapping package of `ros2/` needs (GTSAM, rviz2).

QoS of every topic: [QOS.md](QOS.md).
