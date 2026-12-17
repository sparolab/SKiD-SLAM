# Exploration (SKiD-SLAM++)

Heterogeneous multi-robot exploration on top of SKiD-SLAM, each robot merging on its own: Gazebo scenes
(`envs/gazebo/`), the robots' ROS 1 packages (`envs/common/ros1/`), the RSSI rendezvous logic
(`envs/common/rendezvous/`), our patches to third-party projects (`patches/`), the image (`docker/`), setup and run
scripts (`scripts/`) and run conditions (`configs/`). Campus: `envs/gazebo/campus/ros1/README.md`.

Provenance: the robot packages, launch files, run script and patches here (called "the source stack" in their
comments) are taken from Hexplore (sparolab/Hexplore, commit 8cd9999) and renamed (`hexplore_*` → `skid_*`, `HEX_*` → `SKID_*`).
