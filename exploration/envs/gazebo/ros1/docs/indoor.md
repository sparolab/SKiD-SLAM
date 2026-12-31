# AEDE indoor (Gazebo, ROS 1 Noetic)

The indoor mesh of the AEDE scenes (`scripts/setup/setup_workspace.sh` puts it in `thirdparty/aede`) with one RF anchor, the heterogeneous
fleet of the campus scene and its whole stack: `indoor_three.launch` includes `campus_three.launch` with
this world and `skid_rf_sim/config/indoor_far_anchor_three.yaml` (distance-only RF).

The ANYmal's position can jump here while it turns at the start: do not count or compare runs of this scene
([more](../../../../docs/KNOWN_ISSUES.md#indoor-tunnel-the-anymals-position-jumps-during-its-turn-at-the-start)).

## Run

```bash
./skid run indoor
```

`configs/indoor.env` is the common flow (`configs/flow.env`) with the robots far from the anchor and from each other. World
coordinates, m:

| | x | y | Horizontal distance to the anchor |
|---|---|---|---|
| anchor_1 | 23.3 | -6.5 | |
| robot1 (Scout) | 6 | 43 | 52.4 |
| robot2 (ANYmal) | 74 | -6.8 | 50.7 |
| robot3 (drone) | 56 | 62 | 75.9 |

Another start: `SKID_R<n>_X`, `_Y`, `_Z`, `_YAW` in the environment. Another anchor: `fixed_position` in the RF
configuration and the pose of `anchor_1` in the world, both the same.
