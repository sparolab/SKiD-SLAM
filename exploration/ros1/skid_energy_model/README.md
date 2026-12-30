# skid_energy_model

An experimental battery for the simulated Scout: it estimates the power from the motion and the terrain, keeps the state of
charge, and asks the robot to return or to stop. Switch it on with `SKID_BATTERY=on` (default off, on in no scene):

```bash
./skid run campus SKID_BATTERY=on
```

**Limits**

- The battery values in `config/scout_v2_sim_energy.yaml` are placeholders (`scientific_use_ready: false`). Do not use its numbers as
  results.
- The way back to the charger does not work: `tare_graph_return_planner` needs a keypose graph that no planner of this
  repository publishes.
- It reads the robot's motion and masses from the simulator. No full run with it has been judged.

Nodes: `energy_system_node` (power, charge, requests) and `tare_graph_return_planner` (route back), started by
`launch/_scout_energy_model.launch`. Messages and services are in [`skid_energy`](../skid_energy/README.md).

Tests (gtest and rostest, no simulator):

```bash
./skid shell      # then, inside:
cd /skidpp_ws && catkin build skid_energy_model --no-deps --catkin-make-args run_tests && catkin_test_results build/skid_energy_model
```
