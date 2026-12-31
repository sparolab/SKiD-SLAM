# skid_mtare: M-TARE as a baseline

M-TARE (C. Cao et al., `caochao39/mtare_planner`, branch `noetic`,
commit `57b0a18`) plans the ground robots named `SKID_R<n>_PLANNER=tare` as a team when
`SKID_BASELINE_TEAM=mtare`: one planner per robot, each solving the team's routing problem for itself and
exchanging its cells, roadmap and position with the others, as upstream does. No coordinator.

What to call it: **M-TARE's public global solver and pursuit strategy on this environment's robots**, not "M-TARE
as published": the rows of "What differs" below are the reasons.

| Part | Where |
|---|---|
| M-TARE itself | `thirdparty/mtare_planner` (fetched by `../setup_baselines.sh mtare`, not in the repository) with `patches/mtare_planner.patch`; packages `mtare_planner` (upstream's `tare_planner`, renamed) and `tare_msgs` |
| Launch of one planner | `launch/mtare.launch`, included by `skid_exploration`'s `include/robot.launch` |
| Shared frame, fence, range check | `scripts/mtare_frame.py` |
| Profile | `exploration/configs/campus_mtare.env` |

## What an M-TARE robot gets from the environment

As every robot of a TARE team (`../skid_tare/README.md`): odometry (`state_estimation_at_scan`, this stack's LIO), the gated scan
(`registered_scan_tare`), terrain maps, the navigation below the waypoint (`way_point_raw_frame_raw`), the scene
fence as viewpoint boundary, the teammate crop on the scan, and the no-go polygons of the ANYmal's navigation (ART,
`SKID_ART_TARE_BLOCK`) on upstream's own no-go input. `SKID_ART_TARE_RESET` is refused: it uses upstream TARE's
reset input, which upstream M-TARE does not have.

On top of that, and **not given to our method**:

- **The poses the robots start at.** M-TARE assumes one world frame. `mtare_frame.py` turns a robot's odometry, scan
  and terrain maps from its own frame into the scene's frame by the pose the simulator spawned it at (x, y, yaw,
  read from the parameters of the robot's `scene_fence` node on campus; in a scene without a fence from the run's own
  `SKID_R<n>_X`, `_Y`, `_YAW`, which the scene's profile sets and without which the run is refused), and the
  planner's waypoint back. No ground truth and no result of the map merge is read. The waypoint goes out labelled
  `map` (`~waypoint_frame`): the environment's frame relay at the head of the waypoint chain takes that name only
  and gives the waypoint the robot's frame name. With the robot's frame name written here
  the relay dropped every waypoint and both robots stood for a whole 600 s start while every node ran.
- **One height for the team.** The planners' cells are 3 m high,
  and each robot's own frame starts at the origin of its model where the robot stands (Campus: 0.33 m apart between
  the Scout and the ANYmal D). `mtare_frame.py` gives every robot z = height above the ground under its own start
  point, plus the height of that ground in the scene (next point): own z - the LiDAR's height above the model origin (what its odometry starts with) + the LiDAR's height above
  the ground when the robot stands, both from the robot's model (Scout 0.4877 and 0.7225 m; ANYmal D 0.45 and
  1.04 m, the second from `skid_hardware/config/anymal_d/geometry.yaml`; ANYmal C under tbai 1.00 m). On Campus the
  ground under the two start points differs by 0.03 m (heights the robots rest at in a recorded start, minus the
  models). The scene's spawn heights are not used: the Scout is dropped from 0.5 m above where it rests. A robot whose two heights are not known (an ANYmal under
  CHAMP, any other platform) stops the run.

- **The height of the ground under the start points, where it differs** (`config/places.yaml`, `start_ground`). Campus,
  indoor, tunnel, town and city are not in it: their ground is taken as level under the start points, z = 0. In the mine the two
  robots start on ground 1.47 m apart (Scout -0.734 m, ANYmal 0.739 m in the scene's frame, read from the scene's mesh
  below the start points of `configs/mine.env`), and the shared z is the scene's own. Without it the ANYmal's map would
  lie half a cell too low for the Scout's planner. The heights hold for these start points only: the frame node stops
  a run in the mine whose robots start elsewhere (more than 0.1 m), until the ground there is given. A recorded mine run
  of another method (simulator's poses against the odometry, at rest) needs -0.742 and 0.726 m. For a new scene: the
  start points' ground by the same reading, or no line when they are level.

The team's messages (`tare_msgs/ExplorationInfo`, a position) travel as our method's do:

| `SKID_BASELINE_TEAM_LINK` | A planner's messages | The range the planner is told (`kTestID`) |
|---|---|---|
| `relay` | through `skid_link_relay` under `SKID_RELAY_LINK_MODE=rssi` (names `mtare_exploration_info`, `mtare_position`; in `link_log.csv`); neighbours only | the relay's free-space range in whole metres (`SKID_BASELINE_TEAM_RANGE_M`, default 124; the run stops when the relay's own number differs) |
| `ideal` | every message arrives | 999 m |

Upstream does not learn from the transport whether a teammate is in reach. A planner takes a teammate to be in
communication when the last message it heard is at most 10 s old (`kLostCommsSecThr`) **and** the two positions are
within the range of `kTestID`, extended over teammates in between. That code is not changed. Over the relay the two
can differ (the relay's link is the RF simulation's; the planner's is a distance): how often is counted per run
from `<robot>_mtare_cycle.jsonl` (the planner's own flags, each planning cycle) and `link_state.csv`; it is not tuned.

## What differs from upstream M-TARE

| What | Here | Upstream |
|---|---|---|
| World frame | the scene's in x, y and heading, from the given start poses; in z the scene's too, from the given ground under the start points (mine), or the height above it where it is taken as level (campus, indoor, tunnel) | one frame from its own simulator |
| Odometry | this stack's LIO of each robot | its simulator's state estimation |
| LiDAR | the Scout's looks all round (OS1, 360 x 45 deg), the ANYmal's only forward (Avia, 70.4 x 77.2 deg), the same for every method. M-TARE takes what no scan has shown as free: it can set the ANYmal a goal inside a building that it has seen from one side only. In two Campus runs of 400 and 294 s 4 of 63 and 3 of 37 of the ANYmal's goals lay in one. Replayed with a 360 deg scan the planner had no such viewpoint, except once the robot stood at the wall: there upstream's own heights and terrain memory gave them too (one of two replays). Nothing is changed for it | made for a LiDAR that looks all round |
| Robots | a Scout and an ANYmal (legged, slower); the planners are told nothing of that: `kHeterogeneous` false and `kRobotSpeed` as in upstream's file (the routing does not know the ANYmal is slower) | identical wheeled robots |
| Third robot | the drone flies GBPlanner 3 alone; M-TARE does not know what it has covered, and the drone is no hop for M-TARE's messages | every robot runs M-TARE |
| Link | `relay` (above) or `ideal` | within a distance, over several hops (`kTestID`) |
| Scenes | upstream's files: campus, forest, garage, indoor, matterport, tunnel. Upstream has none for a mine, a town or a city: `tunnel.yaml` is read in the mine, with one value of ours (`kUseTerrainHeight: true`, below), and `campus.yaml` in the town and city of HERCULES as it is, as for MUI-TARE (`SKID_TARE_ENVIRONMENT`). It is the nearest by kind: long, narrow passages under a ceiling, with the same short sensor range and small cells; our choice, not the authors' setting for a mine | its own |
| Middle of the cell grid (`kGridWorldCenterX/Y/Z`, patch) | one given point for all robots (`SKID_BASELINE_TEAM_GRID_CENTER`, default 0,0,0); `mtare_frame.py` stops the run when the grid (121 x 121 cells of 9.6 m on Campus) does not hold the scene fence | each robot's own first position: the same grid only for robots that start together |
| Viewpoint boundary | Campus: the scene's keep-in polygon. A scene without a fence for the ground robots (indoor, tunnel, mine, town, city): none, as in upstream's own `explore_indoor.launch` and `explore_tunnel.launch`; `mtare_frame.py` then stops the run when the cell grid does not hold the place (`config/places.yaml`: the extent of the scene's mesh). The other baselines have no boundary there either; our planner has its GBPlanner box, which reaches past the walls on every side | none on Campus |
| Viewpoint height (`kViewPointHeightFromTerrain`) | the file's 0.75 m; for an ANYmal under tbai and the Husky and Go2 of HERCULES the height of the LiDAR (`SKID_TARE_VIEWPOINT_HEIGHT=auto`: ANYmal D 1.04 m from `skid_hardware/config/anymal_d/geometry.yaml`, Husky 0.574 m, Go2 0.467 m; `config` = the file) | 0.75 m |
| Topic names | each planner's names stay inside its robot (upstream runs one ROS master per robot) | global names |
| Log (patch) | one line per planning cycle: the planner's communication flags and the positions it holds | none |

Not changed: `config/campus.yaml` and `config/coordination.yaml` as they are (candidate viewpoints, thresholds,
`kAutoStart`, pursuit on, rendezvous off, no time budget), the routing solver (upstream's bundled or-tools), the
exploration's end (upstream ends the exploration and sends the robot home). Of the `SKID_TARE_*` settings only those named in
this file reach M-TARE.

For the first seconds of a run a planner takes every teammate to be in communication, whatever it has heard
(upstream's start state, about 6 planning cycles in a two-planner check); in the count of planner belief against the
relay's link those cycles are counted separately.

What the ANYmal's navigation (ART) tells the planner: its no-go discs (`../skid_tare/README.md`);
MGG and HEHA get no message from ART. The route sampling of upstream draws from `std::random_device`: `SKID_GAZEBO_SEED` does not fix it.

Safety fixes to upstream's code: none so far. Each one added later is listed here with how often it acted in a run.

## Viewpoint height in the mine: a value of ours

In the mine the planner reads upstream's `tunnel.yaml` with one value changed: `kUseTerrainHeight: true`, the file says
false (`SKID_TARE_TERRAIN_HEIGHT`; the file itself is not touched). This is a mixed setting, ours and not the authors'.

- **Why.** With false a candidate viewpoint keeps the height the robot had when that part of the planner's grid came into
  reach, and never follows the floor. The mine's floor rises: 13 to 19 m ahead of the Scout's start the viewpoints lie 0.1 to
  0.3 m below it (computed from the scans of a run). With true each viewpoint stands above the terrain map, as in the authors' own
  files `campus.yaml` and `garage.yaml`.
- **Why not `garage.yaml` as it is.** Neighbouring viewpoints connect only when their heights differ by less than 0.25 m
  (`kConnectivityHeightDiffThr`, the same in all three files). At its spacing of 1.2 m that is about 12 deg of slope, at the 0.6 m
  of `tunnel.yaml` about 22 deg. Share of the mine's ground within 2 m of a viewpoint that is connected to the start:

| Ground up to | `tunnel.yaml`, terrain height on (used) | `garage.yaml` |
|---|---|---|
| 15 deg | 100 % | 98 % |
| 20 deg | 100 % | 75 % |
| 30 deg | 73 % | 55 % |

  Computed from the mine's mesh for a map that is seen completely, without a run. `tunnel.yaml` as it is has no such number:
  its viewpoints do not follow the floor.
- **Decided before any run with it**, and not changed by what the runs show. `SKID_TARE_TERRAIN_HEIGHT=false` is the file as
  it is. Every other scene keeps its file's value.

## When M-TARE ends its exploration

Upstream's rule, unchanged: no exploring cell and local coverage complete, and not before 300 s after the planner's
start; the flag can go back. So a run of 300 s cannot show an M-TARE robot ending. Each change of the planner's flag
is written with the time and the distance driven (`skid_tare/scripts/exploration_end_log.py`, see `skid_tare/README.md`).
`SKID_TARE_END` (MUI-TARE) does not reach M-TARE: `guard` there is this rule, and `guard` and `never`
are refused with `SKID_BASELINE_TEAM=mtare`. `<log_dir>/<robot>_planner_cycle.jsonl` has, once a second, the size of
the planner's uncovered surface and frontier points, of its selected-viewpoint cloud and of the cells on its routes.

## Open

- A decided condition (the table above is what a table in the paper has to say next to the name).
- Upstream's source carries no licence file (`package.xml`: `tare_planner` BSD, `tare_msgs` TODO): `../README.md`.
- Runs: `../README.md`.

## Checks

- `test/test_mtare_frame.py` (frame change there and back, clouds and their height, the ground under the start
  points, grid against the fence, the relay's range), `test/test_mtare_launch.py` (team numbers, `kTestID`, whose messages a planner reads, viewpoint
  height, the two heights of the shared frame per robot),
  `exploration/scripts/test/test_run_scene_baselines.sh` (the switch, its refusals, what is derived).
- The start check (`exploration/scripts/run/check_start.sh`) compares each planner's number, team size, `kTestID`, grid
  middle, inputs and link with the run's settings, and counts the planners' own "Comms config", "Comms Range" and
  "Grid world centre given" lines in the run's log. For every baseline planner it also asks that the frame relay
  refused no waypoint (`Rejected PointStamped on /<robot>/way_point_raw_frame_raw` in the run's log), and for the
  TARE family it says whether the first waypoint after the relay has arrived (`<robot>_exploration_end.jsonl`).
- `test/pair.test` sends both planners' waypoints through the environment's frame relay, started with the waypoint
  line of `include/robot.launch` itself (`skid_tare/test/waypoint_relay.launch`), and asks for them after it.
- `test/pair_mine.test`: the same two planners started as in the mine, on ground of different heights.
- After or during a run: `python3 exploration/scripts/check_moved.py <run folder>` says for each robot when it was
  1 m from its first position (the simulator's poses) and warns about one that was not by 60 s of simulation.

## TARE's waypoint and a goal planner

`SKID_TARE_EXTEND_WAYPOINT=auto|true|false` (unset = upstream's file, true) acts on M-TARE's
planners: `auto` gives a robot on ART the lookahead point itself instead of the point pushed out to
8 m, and leaves the Scout upstream's value. Reason, what is known and the sentence for the comparison:
`../skid_tare/README.md`. `<log_dir>/<robot>_lookahead.jsonl` records the lookahead point and the waypoint once a second.
