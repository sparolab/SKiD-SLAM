# skid_exploration

Puts one robot's stack together: odometry, frames, planner, navigation and map merging. `./skid run <scene>` starts it
once per robot.

| Launch file (`launch/include/`) | What it starts |
|---|---|
| `robot.launch`, parts in `robot/` | one robot: platform, odometry, frames, local navigation |
| `skid_robot.launch` | keyframes, map merging and the team part of that robot |
| `lio_backend.launch` | the odometry: FAST-LIO, BIEVR-LIO or KISS-IMU |
| `gbplanner.launch`, `gbplanner_aerial.launch` | GBPlanner for a ground robot or a drone |
| `gbplanner_rssi.launch`, `rssi_gradient_exploration.launch` | following the radio signal |
| `art_nav.launch` | ART Planner for the walking robots |

`scripts/planner`, `scripts/art` and `scripts/odometry` hold the bridge nodes, `src/` the C++ ones, `config/` the scenes, fleets and
odometry settings.

Tests: gtests and rostests with the command below; the other Python tests in `test/` run with `python3 -m pytest`, in the container.

```bash
./skid shell      # then, inside:
cd /skidpp_ws && catkin build skid_exploration --no-deps --catkin-make-args run_tests && catkin_test_results build/skid_exploration
```
