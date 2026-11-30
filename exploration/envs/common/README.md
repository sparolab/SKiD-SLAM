# Shared environment nodes

Nodes that do not depend on a simulator, used by several environments (`../isaac_sim/marslab`, `../unreal/mare`, `../gazebo/benchmark_lunar`); each environment
sets their parameters in its own launch files.

| Node | What |
|---|---|
| `nodes/elevation_map.py` | Elevation map for GBPlanner ground mode: mean LiDAR z per cell, the rover footprint filled with its own ground height |
| `nodes/travel_fill.py` | CUTE travel map: never-seen cells under the rover get a fixed cost |
| `nodes/planner_adapter.py` | Simulator -> planner inputs: odometry in a world frame at the start (ground truth or an estimator, with an optional loop-closing correction), the planner's TF tree, the lidar as xyz |
| `nodes/cmd_limit.py` | Acceleration limits between the follower and the rover (step commands tip small rovers over in lunar gravity) |
| `nodes/follower.py` | Pure-pursuit path follower (PCI trajectory -> cmd_vel); discrete arcs for MarsLab, a continuous law elsewhere |
