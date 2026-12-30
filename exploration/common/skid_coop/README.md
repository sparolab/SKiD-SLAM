# skid_coop (no ROS)

The logic of a robot's view of its team, one copy for the ROS 1 and ROS 2 packages of the same name.

- `python/skid_coop/coop_logic.py`: who has joined, teammate frames, cells that teammates know
- `python/skid_coop/coop_parts.py`: numbered announcements, to ask for lost ones again (`SKID_COOP_ASK_MISSING`)
- `python/skid_coop/teammate_crop.py`: removes teammates from a scan
- `python/skid_coop/release_trigger.py`: when a robot is released from the first meeting (starts the dump of `map_dump.py`)
- `include/skid_coop/`: `first_auction.hpp` and `meeting_coordinator.hpp`, used by `coop_node`

Users: [`ros1/skid_coop`](../../ros1/skid_coop) and [`ros2/skid_coop`](../../ros2/skid_coop).

Tests: `./skid test eval` runs the Python ones, `./skid test core` those of the two headers. Tests that need a recorded run are
skipped; the recording is not in the repository.
