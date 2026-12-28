# Shared parts of the fleet environments

Everything that does not depend on a simulator, used by every environment (`../../envs/isaac_sim/marslab`, `../../envs/unreal/mare`). Robot- and simulator-specific values come from each environment's `config/`
(overview: [`../README.md`](../README.md)).

| Path | What |
|---|---|
| `config.py` | Run options (`config/run.yaml` < `$CONFIG` < environment variables) and robot configs (`config/robots/<robot>.yaml`): `shell` for the scripts, `Robot(...).node()` / `.file()` for the launch files, `dump` (the options of a run), `file` (a component setting with the robot's overrides) |
| `nodes/planner_adapter.py` | Simulator -> planner inputs: odometry in a world frame at the start (ground truth or an estimator, with an optional loop-closing correction), the planner's TF tree, the lidar as xyz |
| `nodes/elevation_map.py` | Elevation map for GBPlanner ground mode: mean lidar z per cell, the rover footprint filled with its own ground height |
| `nodes/travel_fill.py` | CUTE travel map: never-seen cells under the rover get a fixed cost |
| `nodes/follower.py` | Pure-pursuit path follower (PCI trajectory -> cmd_vel); discrete arcs (rocker-bogie) or a continuous law (skid-steer) |
| `nodes/cmd_limit.py` | Acceleration limits between the follower and the rover (step commands tip small rovers over) |
| `nodes/rock_map.py`, `nodes/rocks.py` | Rocks from the lidar, registered on the robot's map while it explores (`rocks: 1` on MarsLab) |
| `nodes/rock_alloc.py`, `nodes/allocate.py` | Shares out the unseen sides of the rover's rocks among the robots that do not explore: an auction without a server over the fused maps (`mission: rocks`) |
| `nodes/goto.py`, `nodes/route.py` | Walks a robot without its own planner to a given point over the ground it knows and along the rover's track |
| `nodes/drive_route.py` | Drives a recorded route at its recorded pace instead of exploring (`rover_route`), for comparisons |
| `nodes/team_graph.py`, `nodes/pose_graph.py` | One pose graph over the keyframes of all robots and the loops map fusion holds; gives a correction per keyframe (`mission: rocks`) |
| `nodes/ground_tangent.py` | Smooth ground surface under a scan (GSAT's input, rocks) |
| `launch/skid_fleet.launch.py` | SKiD-SLAM map fusion over a fleet whose rovers run FAST-LIO + SOLiD (`explore.sh` with `skid: 1`) |
| `tools/explore_check.py` | Exploration metrics per rover: travel, farthest from the start, odometry error, tilt (`explore.sh`) |
| `tools/odom_check.py` | A fixed drive comparing odometry estimates with ground truth (`odometry.sh`) |
| `tools/gt_record.py` | Ground truth of every rover (TUM), for `eval_fused.py` |
| `tools/make_route.py` | Route for `drive_route.py` from a recorded run |
| `tools/scan_rec.py`, `tools/rocks_seen.py` | Records every robot's scans at their true poses; share of the true rocks' outline they show |
| `tools/eval_fused.py` | SKiD-SLAM fused keyframes vs ground truth per robot |
| `build_fastlio.sh`, `fast_lio_*.patch` | SOLiD's FAST-LIO for the environment's gravity, with an IMU queue that does not lose samples and a start that averages 2 s of IMU samples |
