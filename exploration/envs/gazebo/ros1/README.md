# Gazebo scenes (ROS 1 Noetic)

The package `skidpp_gazebo`: `launch/campus_three.launch` starts the whole stack (the heterogeneous fleet: Scout + CUTE, ANYmal D +
GBPlanner 3 + ART under tbai, drone + aerial GBPlanner 3; each robot with its own SKiD-SLAM map fusion and no central server) in
AEDE's outdoor campus. The launch files of the other scenes include it with their own world (`worlds/`) and RF anchor:
[mine](docs/mine.md), [indoor](docs/indoor.md), [tunnel](docs/tunnel.md). Install and run: [exploration README](../../../README.md).

`scripts/setup/setup_workspace.sh --env campus-ros1` prepares the sources of this environment only: its submodules (art_planner,
aede, ugv_gazebo_sim, livox_laser_simulation, champ, champ_robots, husky, yocs_velocity_smoother, CUTE-Planner), its
patch set (`patches/*.patch`, and on CUTE-Planner's ROS 1 GBPlanner 3 tree CUTE's own patch followed by
`patches/after_cute/*.patch`) and the AEDE scenes. A second run changes nothing. The workspace `SKIDPP_WS` gets links
to exactly this environment's packages:

| `src/` link | Source |
|---|---|
| `SKiD-SLAM/{ros1,core,thirdparty}` | SKiD-SLAM's ros1 package, with `core/` and the root `thirdparty/` beside it |
| `exploration/{aede,champ,champ_robots,livox_laser_simulation,ugv_gazebo_sim,yocs_velocity_smoother}` | the whole submodule |
| `exploration/husky_description` | only Husky's description |
| `exploration/{art_planner,art_planner_ros,art_planner_msgs,ode}` | ART Planner without the learned motion cost |
| `cute_planner` | `CUTE-Planner/ros1/src` (GBPlanner 3 + CUTE) |
| `exploration/envs_common_ros1`, `exploration/gazebo_ros1` | this repository's ROS 1 packages in `exploration/ros1`, and this folder |
| `tbai_ros_msgs` | tbai's messages, when `setup_tbai.sh` has been run |

The workspace never links the repository root, and setup writes no marker files into the submodules.
