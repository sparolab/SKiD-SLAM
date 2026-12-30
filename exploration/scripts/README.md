# Scripts

[← exploration README](../README.md)

To set up, run, check, judge and test, use [`./skid`](../docs/GUIDE_run_all.md) at the root of the repository. It calls the scripts of this folder; you need them directly only inside the container or when you change something.
Each script explains its arguments and environment variables in the comment at its top.

| Folder | File | What it does |
|---|---|---|
| `./` | `run_scene.sh` | runs one Gazebo scene: checks the settings, starts the launch files, stops at the set time, writes the run folder. The comment at its top describes the `SKID_*` settings |
| `setup/` | `setup_workspace.sh` | prepares submodules, patches, scenes and the catkin workspace (ROS 1); the image build runs it |
| | `setup_tbai.sh`, `setup_bievr_lio.sh`, `setup_rerun.sh`, `setup_anymal_c.py` | controller of the ANYmal (its packages are pinned in `tbai_env.lock`), BIEVR-LIO library, Rerun logger, model of the ANYmal C; the image build runs them |
| | `fetch_assets.sh` | downloads what is not in the repository: the map of the mine, the ANYmal D. `fetch_assets.sh check` says what is there |
| | `setup_odometry_ros2.sh`, `setup_planner_ros2.sh` | workspace of the [ROS 2 port](../ros2/README.md) |
| `run/` | `run_profile.sh`, `load_profile.sh` | start a Gazebo scene from its profile in `configs/`; `run.launch` calls the first |
| | `hercules_host.sh` | runs town or city from the host: the simulator and the robots' programs together |
| | `preflight.sh` | the check of disk, memory and files before a start |
| | `check_start.sh`, `start_check/` | compares a run that is going on with the settings of its scene; the expected values |
| | `host_settings.sh`, `known_options.sh` | which settings go from the host into the container; writes the list of known options |
| | `scene_runs/` | loggers and guards that run beside a scene |
| `test/` | `run_all.sh` and one file per test | tests of the scripts and settings; `./skid test` runs them. None starts a simulation |
