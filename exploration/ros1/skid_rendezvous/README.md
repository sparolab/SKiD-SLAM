# skid_rendezvous

Brings the robots together before their maps are joined: each robot follows the radio level of the anchor (the signal
source of the scene) until it arrives. The levels come from [`skid_rf_sim`](../skid_rf_sim). The part without ROS is in
[`common/skid_rendezvous`](../../common/skid_rendezvous).

| Node | What it does | Started by (in `skid_exploration/launch/include/`) |
|---|---|---|
| `rssi_gradient_exploration_node` | estimates the direction in which the level rises, and publishes the cue and the arrival samples | `rssi_gradient_exploration.launch` |
| `rssi_planner_inlet_node` | checks the cue, hands it to GBPlanner, and decides when the robot has arrived and has to hold | `gbplanner_rssi.launch` |

Settings: `SKID_RSSI_*` and `SKID_WHOLE_TEAM_*` (`./skid options SKID_RSSI`).

Tests (gtest, no simulator):

```bash
./skid shell      # then, inside:
cd /skidpp_ws && catkin build skid_rendezvous --no-deps --catkin-make-args run_tests && catkin_test_results build/skid_rendezvous
```

`test/rssi_planner_inlet_offline.py` and the `test/test_*_ros.py` files are not part of these: start them by hand with the workspace
sourced. They bring their own ROS master.
