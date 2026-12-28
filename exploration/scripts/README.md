# Scripts

What a person types is in this folder; what those scripts call is in the folders below.

| Where | What is in it |
| --- | --- |
| `scripts/` | `setup.sh`, `fetch_assets.sh`, `run_scene.sh`, `run_hercules_host.sh`, `check_start.sh`; `run_run13.sh`, which `run.launch` starts for the Gazebo scenes |
| `scripts/setup/` | one part of the installation each: `setup_rerun.sh`, `setup_odometry_ros2.sh`, `setup_planner_ros2.sh`, `setup_anymal_c.py` |
| `scripts/run/` | helpers of a run: profile loading, the check before a start, the option list, `start_check/` (decided values for `check_start.sh`), `scene_runs/` (loggers and guards) |
| `scripts/test/` | tests of the scripts and settings; none starts a simulation |

`setup_tbai.sh` with `tbai_env.lock` and `setup_bievr_lio.sh` belong in `setup/` too. They are in `scripts/` for now, because
moving them makes the next image build compile the ANYmal controller and Ceres again.

## The three commands to begin with

```bash
bash docker/run.sh campus                         # on the host: builds the image if there is none and starts the scene
bash exploration/scripts/fetch_assets.sh check    # in the container: which files of which scene are missing
bash exploration/scripts/check_start.sh           # in the container, in the first minute of a run: are the settings the decided ones?
```

The way from a clone to a run: [GUIDE_run_all.md](../docs/GUIDE_run_all.md).
