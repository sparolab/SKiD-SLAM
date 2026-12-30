# skid_link_relay (ROS 1)

The simulated radio link between robots. Everything one robot sends to another goes through this node, which delivers it
only while the two are in contact.

- Node `skid_link_relay_node`, one per simulation, started by `launch/skid_link_relay.launch`.
- It passes `/<a>/skid/out/<name>` on as `/<b>/skid/link/<a>/<name>`.
- `SKID_RELAY_LINK_MODE`: `ideal` (always in contact, the default of the launch file) or `rssi` (contact by radio level, set by
  the scenes). `SKID_RELAY_THRESHOLD_DBM` is the lowest level of a contact (-70).
- While a link is down a message is held for 30 s, then dropped.
- Log files: `link_log.csv` (messages), `link_drops.csv` (dropped ones), `link_state.csv` (contacts).

The part without ROS is in [`common/skid_link_relay`](../../common/skid_link_relay).

Tests (gtest and rostest, no simulator):

```bash
./skid shell      # then, inside:
cd /skidpp_ws && catkin build skid_link_relay --no-deps --catkin-make-args run_tests && catkin_test_results build/skid_link_relay
```
