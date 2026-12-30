# Scripts

The scripts you start yourself are in this folder. The folders below hold what those scripts call.

| Where | What is in it |
| --- | --- |
| `setup.sh` | prepares submodules, patches, scene meshes and the catkin workspace (ROS 1) |
| `setup_tbai.sh`, `setup_bievr_lio.sh` | build the locomotion controller of the ANYmal C (packages pinned in `tbai_env.lock`) and the BIEVR-LIO library; the exploration image runs both |
| `fetch_assets.sh` | downloads the files that are not in this repository: the mine scene and the ANYmal D |
| `run_scene.sh` | runs one Gazebo scene; its settings come from a run profile |
| `hercules_host.sh` | runs `town` or `city` from the host: the HERCULES simulator and the stack together |
| `check_start.sh` | compares the settings of a running simulation with the expected ones |
| `setup/` | one part of the installation each: `setup_rerun.sh` (Rerun logger), `setup_odometry_ros2.sh` and `setup_planner_ros2.sh` (ROS 2 workspace), `setup_anymal_c.py` (model of the ANYmal C) |
| `run/` | helpers of a run: `run_profile.sh`, which `run.launch` starts for a Gazebo scene, `load_profile.sh`, `preflight.sh` (the check before a start), `host_settings.sh`, `known_options.sh` (writes the option list), `start_check/` (expected values for `check_start.sh`), `scene_runs/` (loggers and guards) |
| `test/` | tests of the scripts and settings; none starts a simulation |

Each script explains its arguments and environment variables in the comment at its top.

## The three commands to begin with

```bash
bash docker/run.sh campus                         # on the host: builds the image if there is none and starts the scene
bash exploration/scripts/setup/fetch_assets.sh check    # in the container: which files of which scene are missing
bash exploration/scripts/run/check_start.sh           # in the container, about 5 minutes after the start: are the settings the expected ones?
```

From a clone to a run, step by step: [GUIDE_run_all.md](../docs/GUIDE_run_all.md).
