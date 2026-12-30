# skid_energy

Four small nodes between the planner, the local navigation and the wheels, and the messages of the battery model. The
nodes run with and without a battery; the battery model itself is [`skid_energy_model`](../skid_energy_model/README.md).

| Node | What it does |
|---|---|
| `stop_arbiter_node` | joins all stop requests into `final_stop`, 20 times per second |
| `speed_arbiter_node` | passes `speed` on as `final_speed` |
| `energy_waypoint_mux` | passes on the planner's waypoint, or the one of the way back to the charger |
| `tare_exploration_input_gate` | passes the scans to the planner and holds them back while exploration is suspended |

`launch/_scout_energy_nodes.launch` starts them, included by `skid_exploration`'s `robot.launch`. The word "tare" in
names stands for the TARE planner, which used the same topics; it is not part of this stack.

Tests (gtest and rostest, no simulator):

```bash
./skid shell      # then, inside:
cd /skidpp_ws && catkin build skid_energy --no-deps --catkin-make-args run_tests && catkin_test_results build/skid_energy
```
