# Exploration on ROS 2 (Jazzy): work in progress

Native ROS 2 ports of the ROS 1 exploration packages, with the same package names. **There is no complete ROS 2 run yet.**
To run the exploration stack, use the ROS 1 version ([exploration/README.md](../README.md)).
The mapping part of SKiD-SLAM for ROS 2 is separate, in [`ros2/`](../../ros2) at the root.

| Part | Where | State |
| --- | --- | --- |
| Messages | `skid_msgs`, `skid_rf_sim`, `skid_aerial_navigation` (messages only) | ported |
| Multi-robot coordination | `skid_coop` | ported; compared with ROS 1 on recorded runs |
| Link model, keyframes, rendezvous, Rerun viewer | `skid_link_relay`, `skid_rf_sim`, `skid_keyframe`, `skid_rendezvous`, `skid_rerun` | ported; unit and launch tests |
| Energy | `skid_energy` | messages, arbiters, waypoint mux, input gate; the battery model (`ros1/skid_energy_model`) is not ported, its ROS-free core is built for its unit tests only |
| Robot configurations | `skid_hardware` | configuration files only, no simulator parts |
| Odometry | `skid_exploration`, `bievr_lio_ros2`, [`setup_odometry_ros2.sh`](../scripts/setup/setup_odometry_ros2.sh) | FAST-LIO, BIEVR-LIO and KISS-IMU run; two limits against ROS 1 are missed, see [skid_exploration](skid_exploration/README.md) |
| Planner | [`setup_planner_ros2.sh`](../scripts/setup/setup_planner_ros2.sh), [patches/after_cute_ros2](../patches/after_cute_ros2/README.md) | plans on recorded input; one limit against ROS 1 is missed, see [planner_replay](skid_exploration/test/planner_replay/README.md) |

Not ported yet: the terrain and elevation-map nodes, the planner's launch files and robot bridge, the run scripts and Docker image,
the simulators and the ground-truth odometry, the battery model (`skid_energy_model`), the rest of `skid_hardware`, and flight control.
KISS-ICP is left out.

QoS of every topic: [QOS.md](QOS.md).
