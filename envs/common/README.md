# Shared environment nodes

Nodes that do not depend on a simulator, used by several environments (`../isaac_sim/marslab`, `../unreal/mare`); each environment
sets their parameters in its own launch files.

| Node | What |
|---|---|
| `nodes/elevation_map.py` | Elevation map for GBPlanner ground mode: mean LiDAR z per cell, the rover footprint filled with its own ground height |
| `nodes/travel_fill.py` | CUTE travel map: never-seen cells under the rover get a fixed cost |
| `nodes/follower.py` | Pure-pursuit path follower (PCI trajectory -> cmd_vel); discrete arcs for MarsLab, a continuous law elsewhere |
