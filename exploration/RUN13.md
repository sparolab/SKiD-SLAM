# Run 13

Run 13 is the three-robot Campus configuration used to check that the current
SKiD-SLAM++ code path works with FAST-LIO, Holistic-Fusion, and KISS-IMU.

This is a compatibility check, not a requirement to force one trajectory. The
Gazebo seed is optional; seed `103` is only the reference value for reproducing
the recorded run.

## Build

```bash
docker build -f docker/Dockerfile.run13 \
  -t sparolab/skid-slam-run13:20261219 .
```

## Run

Inside the prepared ROS 1 Noetic runtime:

```bash
bash exploration/scripts/setup.sh --env campus-ros1
bash exploration/scripts/run_run13.sh run13-compat
```

The launcher verifies the pinned KISS-IMU and Holistic-Fusion commits, then
starts the three-robot Campus scene. A successful compatibility check means
that the three robot backends start, the simulation advances, it reaches its
requested stop condition, and the run logs/output files are written.

For the recorded reference configuration, pass the optional seed explicitly:

```bash
bash exploration/scripts/run_run13.sh run13-reference 1700 103 720
```

Detailed pinned inputs and runtime requirements are in
[`docs/reproducibility/RUN13.md`](../docs/reproducibility/RUN13.md).
