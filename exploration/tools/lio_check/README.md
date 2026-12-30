# lio_check

Checks LiDAR-inertial odometry outside a run: records the raw sensors of all three robots in a Gazebo scene, runs FAST-LIO and KISS-ICP on the recording, and compares both with the ground truth. It is for people who change the odometry or the simulated sensors; a normal run does not need it.

All commands are typed in the exploration container (`./skid shell`), in `/opt/skid-slam`.

**1. Record.** Start this in the container and then the run on the host. It waits for the next new run, stops by itself, and only listens:

```bash
SLOT=43 STOP=600 exploration/tools/lio_check/record_lio.sh
```

| Variable | Default | |
|---|---|---|
| `STOP` | 600 | end of the recording, simulated seconds |
| `SLOT` | 0 | port slot of the run; the scene profiles use 43 |
| `OUT` | `$SKID_OUTPUTS/lio_check` | output folder; the bags are `bags/<run>_lio_<i>.bag` in it |
| `SPLIT_S` | 300 | length of one bag, simulated seconds |
| `CORES` | `18,19` | processor cores for the recorder; on a machine with fewer cores name others |
| `LIGHT` | | `1`: odometry and ground truth only |

**2. Check.**

```bash
exploration/tools/lio_check/run_all.sh <bag> <output folder>
```

KISS-ICP is not in the image. Install `kiss-icp==1.3.0` into a folder and name it with `KISS_PY=<folder>`. `SETTLE` (default 3) is the time in seconds between the first scan and the earliest start; use 0 for a bag that begins after the robots have been spawned.

The result is a table with the errors of both methods for each robot. It is also in `summary.md` in the output folder, beside the files that it is made of.

| File | What it does |
|---|---|
| `imu_check.py` | IMU against the ground truth: is an error in the sensor, the physics, the frame or the time? |
| `prep.py`, `cloud_io.py` | the same filter and start gate as in a run, written into one bag for each robot |
| `run_fastlio.sh`, `fastlio/`, `odom_to_tum.py` | FAST-LIO on such a bag, with the settings for OS1, Avia and Mid-360 |
| `kiss_run.py` | KISS-ICP on such a bag, LiDAR only |
| `eval_traj.py`, `summarize.py` | error of one trajectory; the table |
| `lio_common.py` | reading of ground truth and IMU; where the LiDAR sits on each robot. The ROS 2 replay tests use it too |
