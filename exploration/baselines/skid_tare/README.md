# skid_tare: what the two TARE teams share

M-TARE ([`../skid_mtare`](../skid_mtare/README.md)) and MUI-TARE ([`../skid_muitare`](../skid_muitare/README.md)) both
run a planner of the TARE family (C. Cao et al.) on every ground robot. This package holds what connects such a planner
to the robots here. It holds no planner, and TARE alone is not one of the methods.

| File | What it does |
|---|---|
| `scripts/tare_inputs.py` | gives the planner the scene fence as its viewpoint boundary, and its scan and pose |
| `scripts/exploration_end_log.py` | writes down when a planner says that its exploration is over |
| `test/waypoint_relay.launch`, `test/relay_line.py`, `test/alone_inputs.py` | stand-in inputs for the node tests of both methods, without a simulator |

## What a robot of either team gets

The same as a robot on our planner: odometry (`state_estimation_at_scan`), the gated scan (`registered_scan_tare`),
terrain maps, and the navigation below the waypoint (`way_point_raw_frame_raw` and the chain after it).

- **Fence** (`SKID_SCENE_FENCE=on`): the scene's keep-in polygon, turned into the robot's own frame, is the planner's
  viewpoint boundary. GBPlanner 3 gets the outside of the same polygon as areas it must not plan into.
- **Teammate crop** (`SKID_BASELINE_MASK_TEAMMATES=on` with `SKID_MASK_TEAMMATES=on`): teammates are taken out of the
  planner's scan.
- **No-go discs** (`SKID_ART_TARE_BLOCK`, on by default): when the ANYmal's navigation (ART) finds no way to a waypoint,
  it adds a disc around it to the planner's no-go boundary, an input that upstream has. MGGPlanner and HEHA get no such
  message from ART: name this difference where the methods are compared.

## Settings

**`SKID_TARE_VIEWPOINT_HEIGHT=auto|config`**: the height above the ground at which viewpoints are placed. `auto` (default)
is the height of the LiDAR of an ANYmal: 1.04 m for the ANYmal D (`skid_hardware/config/anymal_d/geometry.yaml`), 1.00 m
for the ANYmal C. Other robots, and every robot with `config`, keep the 0.75 m of upstream's file.

**`SKID_TARE_ENVIRONMENT`**: the planner reads one of upstream's files `config/<name>.yaml` (campus, forest, garage,
indoor, matterport, tunnel), by default the one with the scene's name. Upstream has none for a mine: M-TARE and MUI-TARE
read `tunnel.yaml` there, the nearest by kind: our choice, not the authors'.

**`SKID_TARE_TERRAIN_HEIGHT=true|false`**: whether viewpoints follow the height of the ground (`kUseTerrainHeight`). Unset: the
value of the file that is read. In the mine, when no file is named, it is true, where `tunnel.yaml` says false: the reason is in
`../skid_mtare/README.md`, "Viewpoint height in the mine".

**`SKID_TARE_EXTEND_WAYPOINT=auto|true|false`** (unset: the planner's file, which says true): upstream pushes its lookahead
point out to 8 m along the line from the robot, because its own local planner takes a waypoint as a direction. ART plans
*to* the point, and a point pushed through a wall is a goal inside a building. `auto` gives a robot on ART the lookahead
point itself and leaves every other robot its file. This is the interface to the navigation and not the planning, and it
is a difference to name in a comparison.

**`SKID_TARE_END=upstream|guard|never`** (MUI-TARE; M-TARE has its own rule and refuses the other two):

| Value | When the planner says that its exploration is over |
|---|---|
| `upstream`, or unset | upstream's rule: no cell left to explore and no viewpoint selected, 5 s after the start at the earliest. It is never taken back, and the robot drives home and stops |
| `guard`: MUI-TARE's default, set by its profiles | M-TARE's rule: the same two conditions, 300 s after the start at the earliest, and taken back when they no longer hold. The first condition is TARE's `IsReturningHome()`, because this TARE does not have M-TARE's `NoExploringCells()` |
| `never` | never |

`guard` is our choice, not a setting of MUI-TARE's or TARE's authors: with TARE's own rule the Scout's planner often ends its
exploration 5 s after its start ([known issue](../../docs/KNOWN_ISSUES.md#mui-tare-with-tares-own-end-rule-the-scout-stops-after-5-s)). Name it in a comparison.

## Records of a run

- `<robot>_exploration_end.jsonl`: each change of the planner's own flag, with the distance driven until then. A file
  without a `completed` line means that the planner never said so. The first waypoint that passed the frame relay is
  there too (event `waypoint`); without it no waypoint reached the robot's navigation.
- `<robot>_lookahead.jsonl`, once a second: the lookahead point, the waypoint, and their distances from the robot.
- `<robot>_planner_cycle.jsonl`, once a second: how many uncovered points, selected viewpoints and cells to visit the
  planner reports. It shows how near a cycle was to the end rule.

## Tests

`test/test_tare_inputs.py` and `test/test_exploration_end.py` run without ROS nodes. `scripts/test/test_run_scene_baselines.sh`
and `scripts/test/test_check_start_baseline.sh` in `exploration/` check the settings and the check of a started run. `SKID_TARE_END` in the
planner itself: [`end_rule.test`](../skid_muitare/test/end_rule.test) of MUI-TARE.
