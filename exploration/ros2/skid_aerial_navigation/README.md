# skid_aerial_navigation (ROS 2): messages only

This ROS 2 package contains **only the messages** of the ROS 1 package
`exploration/envs/common/ros1/aerial/skid_aerial_navigation`:

| Message | Change from ROS 1 |
| --- | --- |
| `AerialStatus` | `time` fields (`origin_source_stamp`, `last_scan_stamp`, `arrival_stamp`, `lower_scan_stamp`, `upper_scan_stamp`) are `builtin_interfaces/Time` |
| `PlanningScanOrigin` | none |

Names, field names, field order and the other types are those of ROS 1. `test/test_msg_parity.py`
(ament_cmake_pytest) compares the generated classes with the ROS 1 `.msg` files.

The package exists so that ROS 2 nodes can read an aerial robot's status: `skid_rendezvous`'s
`rssi_gradient_exploration_node` subscribes `/<robot>/aerial/status` when `<robot>.aerial_mode` is true.

## Not ported

| ROS 1 part | Why it is not here |
| --- | --- |
| `srv/QueryPaths.srv`, `srv/QueryState.srv` | Only the flight backend serves and calls them. They are ported together with the backend. |
| The flight backend (`src/`, `include/`, `vendor/`, `launch/`, `config/`, `test/`) | It depends on PCL, `pcl_ros`, `message_filters` and the vendored FUEL planner, and runs against Gazebo Classic. It moves with the simulation layer, in a later step. |
