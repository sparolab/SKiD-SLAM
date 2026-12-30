# Gazebo scenes (ROS 1 Noetic)

[← exploration README](../../../README.md)

The package `skidpp_gazebo` holds the scenes `campus`, `mine`, `indoor` and `tunnel`. Start one on the host:

```bash
./skid setup campus      # once
./skid run campus        # or: mine, indoor, tunnel
```

Step by step: [run the scenes](../../../docs/GUIDE_run_all.md). About the places: [mine](docs/mine.md), [indoor](docs/indoor.md), [tunnel](docs/tunnel.md); the campus is the outdoor campus of AEDE.

| | |
|---|---|
| `launch/campus_three.launch` | the whole stack in the campus: Scout, ANYmal D and drone, each with its own map fusion. The launch files of the other scenes include it with their own world and radio anchor |
| `worlds/` | the world of each scene |
| `config/scene_fence.yaml` | outline of the campus, for the planners and the evaluation |

## The workspace

The image has a built workspace. To make one yourself, `exploration/scripts/setup/setup_workspace.sh --env campus-ros1` prepares the sources of this environment only: its submodules (art_planner, aede, ugv_gazebo_sim,
livox_laser_simulation, champ, champ_robots, husky, yocs_velocity_smoother, CUTE-Planner), its [patches](../../../patches/README.md) and the AEDE scenes. A second run changes nothing. The workspace
(`SKIDPP_WS`) gets links to exactly the packages that this environment needs:

| `src/` link | Source |
|---|---|
| `SKiD-SLAM/{ros1,core,thirdparty}` | SKiD-SLAM's ros1 package, with `core/` and the root `thirdparty/` beside it |
| `exploration/{aede,champ,champ_robots,livox_laser_simulation,ugv_gazebo_sim,yocs_velocity_smoother}` | the whole submodule |
| `exploration/husky_description` | only Husky's description |
| `exploration/{art_planner,art_planner_ros,art_planner_msgs,ode}` | ART Planner without the learned motion cost |
| `cute_planner` | `CUTE-Planner/ros1/src` (GBPlanner 3 + CUTE) |
| `exploration/envs_common_ros1`, `exploration/gazebo_ros1` | this repository's ROS 1 packages in `exploration/ros1`, and this folder |
| `tbai_ros_msgs` | tbai's messages, when `exploration/scripts/setup/setup_tbai.sh` has been run |

The workspace never links the repository root, and the setup writes no marker files into the submodules.
