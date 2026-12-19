# Run 13 reproducibility

This is the locked recipe for the three-robot Campus run used on 2026-12-19.
It is intentionally explicit: a run with a different source commit, KISS-IMU
commit, Holistic Fusion build, seed, or meeting policy is not Run 13.

## Locked inputs

| input | value |
|---|---|
| SKiD-SLAM source snapshot | `8e14fe7c45852c2f746cad7abd95aee4180cbe0e` |
| KISS-IMU | `d76083be402f817951c57f57711e64ee39bbc7b5` (`ros-wrappers`) |
| Holistic Fusion | `6e2b3a8841d022552f83cfa90149ff2044645723` |
| scene | `campus` |
| Gazebo seed | `103` |
| stop time | `1700 s` |
| meeting gap | `720 s` |
| robot 1 | `fastlio` |
| robot 2 | `fastlio_hf` |
| robot 3 | `kissimu` |
| Rerun | enabled, no live viewer required |
| simulation real-time cap | `0.2` |

The source snapshot is the parent of the reproducibility commit. The
reproducibility commit adds only the two pinned submodules and this recipe.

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
bash exploration/scripts/run_run13.sh run13
```

For a short smoke check that reaches the second meeting earlier, use:

```bash
bash exploration/scripts/run_run13.sh run13-smoke 560 103 300
```

The launcher records the resolved source and dependency SHAs in the run
directory before starting Gazebo. It exits before launching if any required
runtime or pinned submodule is missing.

## Important interpretation

The Campus seed does not create an RSSI outage: the communication link stays
up in the recorded run. Run 13 therefore evaluates the meeting policy and map
fusion behavior, not intermittent-link recovery.
