# AEDE tunnel (Gazebo, ROS 1 Noetic)

The tunnel mesh of the AEDE scenes (`scripts/setup/setup_workspace.sh` puts it in `thirdparty/aede`) with one RF anchor, the heterogeneous
fleet of the campus scene and its whole stack: `tunnel_three.launch` includes `campus_three.launch` with
this world and `skid_rf_sim/config/tunnel_far_anchor_three.yaml` (distance-only RF).

The ANYmal's position can jump here while it turns at the start: do not count or compare runs of this scene
([more](../../../../docs/KNOWN_ISSUES.md#indoor-tunnel-the-anymals-position-jumps-during-its-turn-at-the-start)).

## Run

```bash
./skid run tunnel
```

`configs/tunnel.env` is the common flow (`configs/flow.env`) with the robots far from the anchor and from each other. World
coordinates, m:

| | x | y | Horizontal distance to the anchor |
|---|---|---|---|
| anchor_1 | 162.6 | -137.6 | |
| robot1 (Scout) | 72.6 | -181.1 | 100.0 |
| robot2 (ANYmal) | 213.6 | -80.1 | 76.9 |
| robot3 (drone) | 221.4 | -193.9 | 81.4 |

Another start: `SKID_R<n>_X`, `_Y`, `_Z`, `_YAW` in the environment. Another anchor: `fixed_position` in the RF
configuration and the pose of `anchor_1` in the world, both the same.
