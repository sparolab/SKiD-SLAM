# Exploration (SKiD-SLAM++)

Heterogeneous multi-robot exploration on top of SKiD-SLAM, each robot merging on its own: Gazebo scenes
(`envs/gazebo/`), the robots' ROS 1 packages (`envs/common/ros1/`), the RSSI rendezvous logic
(`envs/common/rendezvous/`), our patches to third-party projects (`patches/`), the image (`docker/`), setup and run
scripts (`scripts/`) and run conditions (`configs/`). Campus: `envs/gazebo/campus/ros1/README.md`.

Provenance: the robot packages, launch files, run script and patches here (called "the source stack" in their
comments) are taken from Hexplore (sparolab/Hexplore, commit 8cd9999) and renamed (`hexplore_*` → `skid_*`, `HEX_*` → `SKID_*`).

## Run 13: install and run

Run 13 is the three-robot Campus configuration. The normal entry point is
`scripts/run_scene.sh`; the run is not tied to a special Run13 launcher or a
fixed Gazebo seed.

### Install / prepare

Use a ROS 1 Noetic + Gazebo container. The reproducible image recipe pins the
KISS-IMU and Holistic-Fusion revisions and builds the Holistic-Fusion workspace:

```bash
docker build -f docker/Dockerfile.run13 \
  -t sparolab/skid-slam-run13:20261219 .
```

Inside the container, prepare the Campus sources and workspace:

```bash
export SSPP_WS=/sspp_ws
export SKID_WS=/sspp_ws
export SKID_OUTPUTS=/sspp_outputs
export SSPP_KISS_IMU=/kiss
export KISS_IMU_ROOT=/kiss
export SKID_KISSIMU_PYTHONPATH=/kiss/.pydeps38
export SKID_HF_WS=/hf_ws
export SKID_HF_SRC=/hf_src
export SKID_HF_LIB=/hf_rt/lib
export SSPP_TBAI_ENV=/tmp/tbai_env
export SKID_TBAI_ENV=/tmp/tbai_env
export SSPP_AEDE_ASSETS=/aede_mesh

bash exploration/scripts/setup.sh --env campus-ros1
```

The runtime mounts must provide the AEDE meshes, the prepared TBAI
environment, the KISS-IMU checkout/dependencies, and the built Holistic-Fusion
workspace.

### Run

Run the ordinary scene launcher with the Run13 robot backends:

```bash
cd exploration
SKID_CONFIG=sspp \
T=10000 DLIM=10000 STOP=1700 \
SKID_R1_LIO_BACKEND=fastlio \
SKID_R2_LIO_BACKEND=fastlio_hf \
SKID_R3_LIO_BACKEND=kissimu \
bash scripts/run_scene.sh
```

The Gazebo seed is optional and defaults to the value used by
`run_scene.sh`. To reproduce a particular reference trajectory, set
`SKID_GAZEBO_SEED` explicitly. A compatibility run is successful when all
three backends start, simulation time advances, the requested stop condition
is reached, and the run directory contains the logs and output artifacts.

Pinned inputs and the reference-run details are documented in
[`../docs/reproducibility/RUN13.md`](../docs/reproducibility/RUN13.md).
