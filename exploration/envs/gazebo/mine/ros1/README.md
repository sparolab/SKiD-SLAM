# Mine (Gazebo, ROS 1 Noetic)

The large-scale mine of [engcang/gazebo_maps](https://github.com/engcang/gazebo_maps) (BSD-3-Clause, commit `6ecf68c`)
with one RF anchor, the heterogeneous fleet of the campus scene and its whole stack: `mine_three.launch` includes
`skidpp_campus`'s `campus_three.launch` with this world and `skid_rf_sim/config/mine_fixed_anchor_three.yaml`.

## Map

The meshes are not in the repository. Unpack them once and mount the folder at `/opt/gazebo_maps` in the container (or
name it with `SKIDPP_GAZEBO_MAPS`):

```bash
mkdir -p <maps> && cd <maps>
for a in large_mine_abandoned common_models; do
  curl -fL https://github.com/engcang/gazebo_maps/raw/6ecf68cf659e122be58fc09c7a2af61b956c3301/$a.tar.xz | tar xJ
done
```

## Run

```bash
roslaunch skid_slam run.launch mode:=exploration config:=mine
```

`configs/mine.env` is the designed flow (`campus_flow`) with the robots far from the anchor and from each
other. World coordinates, m:

| | x | y | Horizontal distance to the anchor |
|---|---|---|---|
| anchor_1 | 57.5 | 0 | |
| robot1 (Scout) | 6 | 1 | 51.5 |
| robot2 (ANYmal C) | 140 | 3 | 82.6 |
| robot3 (drone) | -28 | -40 | 94.4 |

Another start: `SKID_R<n>_X`, `_Y`, `_Z`, `_YAW` in the environment. Another anchor: `fixed_position` in the RF
configuration and the pose of `anchor_1` in the world, both the same.
