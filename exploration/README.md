# Exploration (SKiD-SLAM++)

Heterogeneous multi-robot exploration on top of SKiD-SLAM, each robot merging on its own: Gazebo scenes
(`envs/gazebo/`), the robots' ROS 1 packages (`envs/common/ros1/`), the RSSI rendezvous logic
(`envs/common/rendezvous/`), our patches to third-party projects (`patches/`), the image (`docker/`), setup and run
scripts (`scripts/`) and run conditions (`configs/`). Campus: `envs/gazebo/campus/ros1/README.md`.

Provenance: the robot packages, launch files, run script and patches here (called "the source stack" in their
comments) are taken from Hexplore (sparolab/Hexplore, commit 8cd9999) and renamed (`hexplore_*` → `skid_*`, `HEX_*` → `SKID_*`).

## Install and run

Use a ROS 1 Noetic + Gazebo environment. From the repository root, build the
standard ROS 1 image if needed:

```bash
docker build -f docker/Dockerfile.noetic -t skid-slam:noetic .
```

Prepare an exploration environment and its catkin workspace:

```bash
export SSPP_WS=/sspp_ws
export SKID_WS=/sspp_ws
export SKID_OUTPUTS=/sspp_outputs

bash exploration/scripts/setup.sh --env campus-ros1
```

Run the ordinary scene launcher from the exploration directory:

```bash
cd exploration
SKID_CONFIG=sspp T=10000 DLIM=10000 \
  bash scripts/run_scene.sh
```

Useful optional variables include `STOP=<sim_seconds>` for an automatic stop,
`SKID_GAZEBO_SEED=<integer>` for a repeatable Gazebo seed,
`SKID_RVIZ=true` for RViz, and `SKID_RERUN=true` for recording a Rerun log.
The launcher writes each run's logs and artifacts below `SKID_OUTPUTS`.

## Changes

- 2026-12-22: Holistic Fusion (HF) removed: the backend value `fastlio_hf`, every `SKID_HF_*` variable, `hf_odom_fuser.py`,
  `hf_node.sh`, `tools/hf/`, the `thirdparty/holistic_fusion` submodule and the GTSAM 4.3 build in `docker/Dockerfile.run13`.
  HF died during runs with `gtsam::IndeterminateSystemException` and needed a start-of-run anchor procedure; the ANYmal
  (robot2) runs FAST-LIO (`SKID_R2_LIO_BACKEND=fastlio`), and SPARO-Odom is being wired as an optional backend.
  `fastlio_hf` now exits with "removed 2026-12-22 (Holistic Fusion); use fastlio"; a `SKID_HF_*` variable that is still
  set is named in a warning and has no effect.
