# skid_link_relay (no ROS)

Headers of the simulated radio link, one copy for ROS 1 and ROS 2:

- `relay.hpp`: which message goes to which robot, and the log
- `hold.hpp`: holds messages for a topic until its receiver is there
- `positions.hpp`: antenna positions of the robots

Whether two robots are in contact is decided by the link model of the core library (`core/src/link`).

Users: [`ros1/skid_link_relay`](../../ros1/skid_link_relay) and [`ros2/skid_link_relay`](../../ros2/skid_link_relay).

Tests: `test/relay_core_test.cpp` and `test/relay_rssi_test.cpp`, built and run by those two packages.
