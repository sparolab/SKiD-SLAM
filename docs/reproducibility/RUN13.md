# Run 13 compatibility and reproducibility

This document separates two goals that are easy to confuse:

1. **Run13 compatibility:** the current code must build and execute the
   three-robot Campus configuration, including KISS-IMU and Holistic Fusion.
2. **Reproduction of one recorded run:** optional values such as the Gazebo
   seed, stop time, and meeting gap can be supplied when an identical run is
   wanted.

A different seed does **not** make the code incompatible with Run13. The
   compatibility check is about the code path and runtime dependencies, not
   about forcing one random trajectory.

## Locked inputs

| input | value |
|---|---|
| SKiD-SLAM source snapshot | `8e14fe7c45852c2f746cad7abd95aee4180cbe0e` |
| KISS-IMU | `d76083be402f817951c57f57711e64ee39bbc7b5` (`ros-wrappers`) |
| Holistic Fusion | `6e2b3a8841d022552f83cfa90149ff2044645723` |
| scene | `campus` |
| reference Gazebo seed | `103` (optional) |
| reference stop time | `1700 s` |
| reference meeting gap | `720 s` |
| robot 1 | `fastlio` |
| robot 2 | `fastlio_hf` |
| robot 3 | `kissimu` |
| Rerun | enabled, no live viewer required |
| simulation real-time cap | `0.2` |

The source snapshot identifies the code used for the recorded reference run.
The compatibility check may be run from a newer commit, provided the pinned
KISS-IMU and Holistic-Fusion interfaces still pass the preflight checks.

## Checkout

```bash
git clone --branch codex/run13-reproducible \
  https://github.com/sparolab/SKiD-SLAM.git SKiD-SLAM
cd SKiD-SLAM
git submodule update --init --recursive
git submodule status -- thirdparty/KISS-IMU thirdparty/holistic_fusion
```

The last command must show `d76083be...` and `6e2b3a88...`. Do not use a
moving `main` checkout of either dependency.

## Runtime requirements

The simulation must run in a ROS 1 Noetic environment with Gazebo, catkin,
TBAI messages, FAST-LIO, Rerun, and the Campus AEDE meshes. In addition to the
tracked sources, mount or build these runtime inputs:

* `KISS_IMU_ROOT`: the checked-out `thirdparty/KISS-IMU` directory;
* `SKID_KISSIMU_PYTHONPATH`: the KISS-IMU Python dependency directory (the
  original run used `/kiss/.pydeps38`; it is deliberately not committed);
* `SKID_HF_WS`: a built Holistic Fusion catkin workspace;
* `SKID_HF_SRC`: the Holistic Fusion source directory;
* `SKID_HF_LIB`: the GTSAM 4.3 runtime extracted from the `kissimu-hf:noetic`
  image;
* `SSPP_TBAI_ENV`: the prepared TBAI environment;
* `SSPP_AEDE_ASSETS`: the AEDE scene archive, or allow `setup.sh` to download
  it once.

### Build the Run 13 image

The repository also contains a Docker recipe that pins the KISS-IMU and
Holistic Fusion commits and prebuilds the Holistic Fusion Noetic workspace:

```bash
docker build -f docker/Dockerfile.run13 \
  -t sparolab/skid-slam-run13:20261219 .
```

The image is large because the KISS-IMU base includes CUDA/PyTorch. It still
needs the SKiD-SLAM checkout and the AEDE meshes mounted at runtime; those are
project data, not hidden image state.

The Holistic Fusion workspace must be built from the pinned
`thirdparty/holistic_fusion` checkout. The GTSAM runtime is an ABI/runtime
input, not a Git submodule, so the launcher refuses to start when it is absent.

## Run

Inside the Noetic container, from the repository root:

```bash
export SSPP_WS=/sspp_ws
export SKID_WS=/sspp_ws
export SKID_OUTPUTS=/sspp_outputs
export SSPP_KISS_IMU="$PWD/thirdparty/KISS-IMU"
export KISS_IMU_ROOT="$SSPP_KISS_IMU"
export SKID_KISSIMU_PYTHONPATH="$KISS_IMU_ROOT/.pydeps38"
export SKID_HF_WS=/hf_ws
export SKID_HF_SRC=/hf_src
export SKID_HF_LIB=/hf_rt/lib
export SSPP_TBAI_ENV=/tmp/tbai_env
export SKID_TBAI_ENV="$SSPP_TBAI_ENV"

bash exploration/scripts/setup.sh --env campus-ros1
# Compatibility run: uses run_scene.sh's normal seed default.
bash exploration/scripts/run_run13.sh run13
```

For a short smoke check, use:

```bash
bash exploration/scripts/run_run13.sh run13-smoke 560 "" 300
```

To reproduce the recorded reference configuration, pass the optional seed
explicitly:

```bash
bash exploration/scripts/run_run13.sh run13-reference 1700 103 720
```

The launcher first performs the compatibility preflight, then starts the same
Run13 code path. A successful check requires the simulation to start, all
three robot backends to launch, the run to reach its requested stop condition,
and the expected run directory/logs to be written. It does not require the
trajectory or meeting timestamps to equal the reference run unless the
reference seed and all other inputs are deliberately reproduced.

The launcher records the resolved source and dependency SHAs in the run
directory before starting Gazebo. It exits before launching if any required
runtime or pinned submodule is missing.

## Important interpretation

The Campus seed does not create an RSSI outage: the communication link stays
up in the recorded run. Run 13 therefore evaluates the meeting policy and map
fusion behavior, not intermittent-link recovery.
