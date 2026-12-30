# skid_link_relay (ROS 2)

ROS 2 Jazzy port of `exploration/ros1/skid_link_relay`: one relay per simulation forwards every
`/<a>/skid/out/<name>` to `/<b>/skid/link/<a>/<name>` through SKiD core's `LinkModel` and writes `link_log.csv`
(and, with `SKID_RELAY_LINK_MODE=rssi`, `link_drops.csv` and `link_state.csv` beside it). Routing, the hold of new topics
and the log rows are ROS-free headers in `exploration/common/skid_link_relay/include/skid_link_relay/`
(`relay.hpp`, `hold.hpp`, `positions.hpp`), one copy for ROS 1 and ROS 2. The node's parameters are listed at the head of
`src/skid_link_relay_node.cpp`.

```bash
ros2 launch skid_link_relay skid_link_relay.launch.py robots:="[robot1, robot2, robot3]"
```

With `SKID_COOP_ASK_MISSING=on` the launch file sets the parameter `ask_missing` (default false), and the relay also
forwards coop_view's numbered announcements and requests: `coop_parts` to every teammate, `coop_ask_to_<b>` and
`coop_piece_to_<b>` to b only (`routes()` of the common header). Every robot's coop_view and the relay need the same
setting. Tested with coop_view in `skid_coop`'s `test_ask_missing_launch.py`.

## Bytes in link_log.csv: not comparable between ROS 1 and ROS 2

The `bytes` column (in `link_log.csv` and `link_drops.csv`) is the size of the message **as the relay received it**:

| | `bytes` is |
| --- | --- |
| ROS 1 | the ROS 1 wire size (`topic_tools::ShapeShifter::size()`: the ROS 1 serialization) |
| ROS 2 | the ROS 2 serialized size (`rclcpp::SerializedMessage::size()`: CDR with its 4-byte encapsulation header and alignment padding) |

The two serializations differ (CDR aligns fields and pads strings and arrays; ROS 1 does not), so **the byte numbers
of a ROS 1 run and a ROS 2 run must not be compared or summed**: compare bytes only between runs of the same ROS
version. Message counts, times, sources, destinations and the delivered flag are comparable.

So that a file cannot be taken for the other kind, the ROS 2 node writes one comment line before the CSV header:

```
# skid_link_relay (ROS 2): bytes = ROS 2 serialized (CDR) size of each message as received; not comparable with the bytes of a ROS 1 run (ROS 1 wire size)
t,src,dst,name,bytes,delivered
...
```

Read it with `csv.DictReader(l for l in f if not l.startswith('#'))` or `pandas.read_csv(path, comment='#')`. The
ROS 1 files have no comment line.

## Other differences from ROS 1

| ROS 1 | ROS 2 | Why |
| --- | --- | --- |
| `topic_tools::ShapeShifter` | `rclcpp::SerializedMessage` with a generic subscription and publisher | ROS 2 has no ShapeShifter; an outbox topic is subscribed once a publisher of it shows up in the graph (checked every `discovery_period_s`), with that publisher's type |
| Latched delivered topics | `transient_local`, depth `queue_size` (default true, `latch`) | ROS 2 equivalent of latching |
| rssi positions from `/gazebo/model_states` | `tf2_msgs/TFMessage` of model poses on `model_poses_topic` | Gazebo Classic does not exist on Jazzy |
| RF settings from the ROS 1 parameter server | read from the RF sim node (`rf_config`) through its parameter service | ROS 2 parameters belong to nodes |

## Checks

`colcon test --packages-select skid_link_relay`: the ROS-free gtests of the common folder (`relay_core_test`,
`relay_rssi_test`) on the same headers, and two launch tests (`test_relay_launch.py`: fan-out, nothing else
forwarded, `link_log.csv` with its comment line and the CDR sizes; `test_burst_launch.py`: a burst on a new topic
arrives whole).
