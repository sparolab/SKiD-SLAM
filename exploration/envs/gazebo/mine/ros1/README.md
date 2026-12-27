# Mine (Gazebo, ROS 1 Noetic)

The large-scale mine of [engcang/gazebo_maps](https://github.com/engcang/gazebo_maps) (BSD-3-Clause, commit `6ecf68c`)
with one RF anchor, the heterogeneous fleet of the campus scene and its whole stack: `mine_three.launch` includes
`skidpp_campus`'s `campus_three.launch` with this world and `skid_rf_sim/config/mine_fixed_anchor_three.yaml`.

## Map

The meshes are not in the repository. In the exploration container, started with `SKID_ASSETS_DIR=<host folder>` ([guide](../../../../docs/GUIDE_run_all.md)):

```bash
bash exploration/scripts/fetch_assets.sh mine
```

It downloads `large_mine_abandoned` and `common_models` of that commit, checks them and unpacks them into `$SKID_ASSETS_DIR/gazebo_maps`
(another folder: `SKIDPP_GAZEBO_MAPS`).

## Run

```bash
roslaunch skid_slam run.launch mode:=exploration config:=mine
```

`configs/mine.env` is the common flow (`configs/flow.env`) with the robots far from the anchor and from each
other. World coordinates, m:

| | x | y | Horizontal distance to the anchor |
|---|---|---|---|
| anchor_1 | 57.5 | 0 | |
| robot1 (Scout) | 6 | 1 | 51.5 |
| robot2 (ANYmal) | 140 | 3 | 82.6 |
| robot3 (drone) | -28 | -40 | 94.4 |

Another start: `SKID_R<n>_X`, `_Y`, `_Z`, `_YAW` in the environment. Another anchor: `fixed_position` in the RF
configuration and the pose of `anchor_1` in the world, both the same.
