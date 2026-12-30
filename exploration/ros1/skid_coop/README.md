# skid_coop (ROS 1)

The team part of exploration: who explores which region, and what a robot knows of its teammates.

| Program | What it does | Switched on by |
|---|---|---|
| `coop_node` | robots agree on regions by an auction (CBBA) when they meet; also handles the meetings | `SKID_COOP_CBBA=on` |
| `coop_view.py` | a robot's own view of the team: who has joined, teammate frames, cells that teammates know; `launch/coop_view.launch` | `SKID_GB_COOP=on` |
| `teammate_crop.py` | removes teammates from a robot's scans | `SKID_MASK_TEAMMATES=on` |
| `map_dump.py` | writes maps to files for diagnosis | `SKID_COOP_MAPDUMP=on` |

`coop_node` wraps the ROS-free library in `core/src/coop`. The Python logic is in
[`common/skid_coop`](../../common/skid_coop) (`src/skid_coop` is a link to it). Log files in the run folder:
`coop_cbba_robot<n>.jsonl`, `coop_status_robot<n>.jsonl`, `coop_view_robot<n>.jsonl`.

The package has no tests of its own. `./skid test eval` includes the tests of the Python logic, `./skid test core` those of the library.
