# Exploration (SKiD-SLAM++)

Heterogeneous multi-robot exploration on top of SKiD-SLAM, each robot merging on its own: Gazebo scenes
(`envs/gazebo/`), the robots' ROS 1 packages (`envs/common/ros1/`), the RSSI rendezvous logic
(`envs/common/rendezvous/`), our patches to third-party projects (`patches/`), the image (`docker/`), setup and run
scripts (`scripts/`) and run conditions (`configs/`). Campus: `envs/gazebo/campus/ros1/README.md`.

Provenance: the robot packages, launch files, run script and patches here (called "the source stack" in their
comments) are taken from Hexplore (sparolab/Hexplore, commit 8cd9999) and renamed (`hexplore_*` → `skid_*`, `HEX_*` → `SKID_*`).

## Install and run

One step, from the repository root (builds the image `skid-slam:exploration` with everything in it, starts a
container and opens a shell there):

```bash
bash docker/run.sh --exploration
roslaunch skid_slam run.launch mode:=exploration config:=campus     # inside
```

What the image holds and where it comes from (`docker/Dockerfile.noetic` here, one stage each; every source pinned):

| Part | In the image | Source |
|---|---|---|
| repository + submodules | `/opt/skid-slam` | git bundle of your checkout's HEAD; submodules at the commits it pins |
| catkin workspace | `/sspp_ws` | `scripts/setup.sh --env campus-ros1`, `catkin build` (merge and intra nodes on) |
| Gazebo scenes | `/opt/aede_mesh` (linked into `thirdparty/aede`) | AEDE's own download script (about 1 GB, Google Drive) |
| ANYmal C model | `/opt/anymal_c_generated`, `envs/common/ros1/skid_hardware/generated` | `scripts/setup_anymal_c.py` from ntnu-arl/gbplanner_ros f9904bb |
| KISS-IMU | `/opt/kiss` | `thirdparty/KISS-IMU` d76083b |
| KISS-IMU Python deps | `/opt/kiss_pydeps38` | `docker/kiss_pydeps38.txt` (torch 2.4.1+cpu, numpy 1.24.4, scipy 1.10.1, ...); `--build-arg KISS_PYDEPS=kiss_pydeps38_cu121.txt` for the CUDA 12.1 build of torch |
| tbai controller | `/opt/tbai` | `scripts/setup_tbai.sh` (tbai_ros 95896b5, tbai e97306e, conda lock) |
| Commerge++ interpreter | `/opt/sspp_commergepp` | `core/commergepp/setup_env.sh` (CPython 3.11, requirements.txt) |
| Rerun interpreter | `/opt/skid_rerun` | `scripts/setup_rerun.sh` (CPython 3.12, rerun-sdk 0.46.1) |

Size (target `env`, built 2026-12-22 with the CUDA torch: 18.2 GB): ROS Noetic desktop-full and the build
packages 5.1 GB, tbai 5.3 GB, KISS-IMU's Python deps 5.4 GB with the CUDA build of torch (about 1 GB with the CPU
build, the default now), Rerun 1.0 GB, Commerge++ 0.45 GB, scenes 0.84 GB. `exploration` adds the repository and
its built workspace.

`/opt/skid_env/MANIFEST.txt` in the image lists what it is made of (commits, the packages of every Python
environment and of the tbai environment, system packages, checksums of the scene and robot model files); `docker/manifest.sh` writes the same list for any other environment, for a `diff`.

No GPU is needed and none is used unless the container is given one: Gazebo renders the camera-type sensors with
Mesa on a headless X display, the Livox sensors are CPU rays, and KISS-IMU's torch runs its denoiser only when
`SKID_KISSIMU_WARMSTART` is set (then on `cuda` if torch sees one, else on the CPU).

### A checkout of your own in the environment (target `env`)

The `env` target is the image above without the repository and its built workspace. Its workspace `/sspp_ws`
holds links into `/opt/skid-slam`, so the checkout mounted there is what gets built and run. A run then needs
three things: the image, the checkout, an outputs folder.

```bash
git bundle create /tmp/ctx/skid-slam.bundle HEAD        # the setup scripts and pins of this commit
docker buildx build -f exploration/docker/Dockerfile.noetic --target env -t skid-slam:exploration-env /tmp/ctx
docker run -d --name skid-env --init --shm-size 2g \
  -v /path/to/checkout:/opt/skid-slam -v /path/to/outputs:/sspp_outputs skid-slam:exploration-env
docker exec -it skid-env bash
git submodule update --init                             # once per checkout: the mapping submodules (KISS-Matcher, ...)
bash exploration/scripts/setup.sh --env campus-ros1     # once per checkout: exploration submodules, patches, links
skid-build-ws                                           # catkin build of /sspp_ws (JOBS=<n>, default 4)
```

A git worktree as the checkout also needs its main repository's `.git` folder mounted at the path it has on the
host (`-v /path/to/main/.git:/path/to/main/.git`), because the worktree's `.git` file names that path.

### Development setup (repository mounted, workspace built by hand)

The `base` target of the same Dockerfile is the image with Gazebo and the build dependencies only:

```bash
docker build --target base -f exploration/docker/Dockerfile.noetic -t sspp-explore:noetic exploration/docker
```

Prepare an exploration environment and its catkin workspace inside such a container (the submodules of
exploration are `update = none`: `setup.sh` fetches them with `--checkout`):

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

The Run13 Campus run has one profile, `configs/campus.env` (every `SKID_*` setting of the run, on top of the base
condition `configs/sspp.env`), and two ways to start it. Both read the same profile:

```bash
bash scripts/run_run13.sh run13 1700                              # own ROS master on the slot's port (SKID_SLOT)
roslaunch skid_slam run.launch mode:=exploration config:=campus   # on that roslaunch's master (SKID_MASTER_PORT)
```

Useful optional variables include `STOP=<sim_seconds>` for an automatic stop,
`SKID_GAZEBO_SEED=<integer>` for a repeatable Gazebo seed,
and `SKID_RERUN=true` for recording a Rerun log. Runs are headless: no RViz or Gazebo window.
The launcher writes each run's logs and artifacts below `SKID_OUTPUTS`.

## Changes

- 2026-12-22: Holistic Fusion (HF) removed: the backend value `fastlio_hf`, every `SKID_HF_*` variable, `hf_odom_fuser.py`,
  `hf_node.sh`, `tools/hf/`, the `thirdparty/holistic_fusion` submodule and the GTSAM 4.3 build of the Run 13 image.
  HF died during runs with `gtsam::IndeterminateSystemException` and needed a start-of-run anchor procedure; the ANYmal
  (robot2) runs FAST-LIO (`SKID_R2_LIO_BACKEND=fastlio`).
  `fastlio_hf` now exits with "removed 2026-12-22 (Holistic Fusion); use fastlio"; a `SKID_HF_*` variable that is still
  set is named in a warning and has no effect.
- 2026-12-23: `docker/Dockerfile.run13` and `docker/run13-image-build.sh` removed: the exploration image is built from
  `exploration/docker/Dockerfile.noetic` (`bash docker/run.sh --exploration`, or `--target env`).
