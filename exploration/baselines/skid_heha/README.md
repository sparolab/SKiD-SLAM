# skid_heha: HEHA as a central baseline planner (ROS 1)

[HEHA](https://github.com/rap-lab-org/public_HEHA_exploration) (rap-lab; ROS 2) is one central planner for a team of
ground robots with different abilities: it builds one voxel map from every robot's scans and gives each robot a
route. Here it plans the ground robots whose planner is `heha` (`SKID_R<n>_PLANNER=heha`; robot1 Scout, robot2
ANYmal) in GBPlanner 3's place; the drone keeps GBPlanner 3 aerial (HEHA plans on terrain only). Everything below
the planner is this stack's: robots, sensors, odometry, navigation, the waypoint chain, the link. Options: the top
of `exploration/scripts/run_scene.sh` (`SKID_HEHA_*`); the campus profile: `exploration/configs/campus_heha.env`.

```
skid_heha/
  thirdparty/heha           clone, main 1a17791 (not in the repository: exploration/baselines/setup_baselines.sh heha
                            fetches it, applies the patch and links the workspace; needs pip pybind11 2.13.6 and
                            pyrch 0.2.1, which the planner embeds and imports)
  patches/heha.patch        the whole change to HEHA: the planner parameter start_height (upstream a constant 0.2 m)
  shim/                     a small rclcpp-on-roscpp layer: HEHA's three nodes are compiled unchanged for ROS 1
  config/campus.yaml        HEHA's parameter file for the campus scene (robots, map box, terrain, frontiers)
  launch/heha.launch        one HEHA instance: mapping_node, planner_node, waypoint_converter
  launch/heha_team.launch   the team instance, the single-robot instances before the merge, the server's link node
                            (included once by the scene's launch file)
  launch/heha_robot.launch  one robot's bridge (included by skid_exploration/launch/include/robot.launch)
  scripts/heha_robot_bridge.py  the robot's side: frame, scans and odometry to HEHA, HEHA's waypoints to the robot
  scripts/heha_team_link.py     the server's side of the link; with SKID_HEHA_LINK=ideal also the link itself
  scripts/heha_link.py, team_frames.py, teammate_mask.py, waypoint_owner.py, heha_instance.py   their parts without ROS
```

## In this stack

| | How HEHA gets it | Same as our planners? |
|---|---|---|
| Odometry, scans | each robot's bridge reads `/<robot>/state_estimation` and `/<robot>/registered_scan` and sends them in the team frame (every scan, as it comes) | the robot's own odometry backend. HEHA's map only accumulates: nothing re-registers it when odometry drifts or a transform changes |
| LiDAR | the robot's own: the Scout's looks all round (OS1, 360 x 45 deg), the ANYmal's only forward (Avia, 70.4 x 77.2 deg). HEHA's own simulator gives every robot one that looks all round (360 x 90 deg). Ground HEHA has not seen is unknown to it, not free; its goals are free cells beside unknown ones | yes: the same LiDARs for every method |
| Goals | HEHA's waypoint (every 0.2 s) into `/<robot>/way_point_raw_frame_raw`; AEDE local planner (Scout) or ART (ANYmal) | yes |
| Speed | `SKID_HEHA_SPEED=env` (default): HEHA's speed of a robot is the run's `SKID_R<n>_MAX_SPEED` where one is set (campus: the ANYmal 0.5 m/s), else its file's (0.5 and 0.3 m/s). `config`: the file's for every robot | env: yes |
| Body | HEHA's own file (`config/<scene>.yaml`: radius, step height, stairs) | its own model |
| ANYmal's sensor height | `SKID_HEHA_TBAI_SENSOR_HEIGHT=auto`: 1.00 m for the ANYmal C, 1.04 m for the ANYmal D, this stack's numbers | the D's value comes from `skid_hardware/config/anymal_d/geometry.yaml` |
| Area | the box of HEHA's file (`mapping_node.bounds`, world frame; seen from the server's start pose with `SKID_HEHA_FRAMES=merge`, and then 2 m wider on every side). `SKID_HEHA_BOX=file` (default), campus: x -210 .. 130, y -155 .. 160 m | no: the scene fence (`SKID_SCENE_FENCE`) is not given to HEHA, which has no such input. The campus box reaches past the fence (x -209 .. 122, y -171 .. 140 m, south-east corner cut) in the north (20 m), the east (8 m) and the south-east corner, and stays inside it in the south-west. HEHA plans only on terrain it has mapped. See "The box" |
| Team frame | `SKID_HEHA_FRAMES=merge` (default): the map of the server robot; a robot is in it once its own `/<robot>/skid/map_merge/state` has the server. `gt`: the world, each robot's frame fitted once to the simulator at the start | merge: the same per-robot merging |
| A robot the server has not heard | HEHA assumes that every robot is always heard, and plans only once every robot has a pose. Until the first message of a robot arrives, the server side gives the team HEHA a parking pose for it (`heha_link.parking`), beside the box and made of the box alone; the server robot can start meanwhile. HEHA itself is not changed | - |
| Team planner's place | on one robot, the server (`SKID_HEHA_SERVER`, default the first HEHA robot); its own data does not cross a link | - |
| Link | `SKID_HEHA_LINK`, by default `relay`; the paper assumes `ideal`. `relay`: the other robots' odometry and scans to the server and HEHA's waypoints back go through `skid_link_relay` (directed names `heha_odom_to_<b>`, `heha_scan_to_<b>`, `heha_wp_to_<b>`; `SKID_RELAY_EXTRA_DIRECTED`), bytes in `link_log.csv`. `ideal`: every message arrives at once (HEHA's own assumption), bytes in `heha_link_log.csv` (same columns); a lower bound of what `ideal` exchanges, because the teammates' poses for the mask are read directly there and not counted | relay: the same link rule |
| Teammates in the scans | `SKID_HEHA_MASK_TEAMMATES=on`: the bridge drops the points on teammates. Their poses: with `relay` over the link (every HEHA robot, and the robots HEHA does not plan as "beacons", `SKID_HEHA_BEACONS`); with `ideal` read directly (simulator poses with `gt`, the teammate's odometry topic with `merge`), no bytes logged for that | - |
| Not used | our cooperative stage (`coop_node`), RSSI guidance, region agreement: `run_scene.sh` refuses them beside a baseline | - |

What happens around the link (`relay`), as the code is, without anything added for it:

- The link model knows connected and not connected; it has no bandwidth limit. Full scans at the sensor's rate
  go through whenever the link is up; the cost shows only as bytes in `link_log.csv`.
- While the link is down the relay holds messages (dropped after `max_queue_delay_s`, 30 s) and delivers them in
  order when it is up again. Scans are already in the team frame, so they land where they were taken. HEHA's
  mapping takes the ray origin of a scan from the pose nearest in time among the last 400 odometry messages of
  that robot (`mapping_node.cpp`); after a long burst an old scan can get a later pose as its ray origin. Read from
  the source, not measured.
- A waypoint stamped earlier than one the bridge already used is dropped (`heha_link.Newest`). In a burst the
  held waypoints arrive in order and the robot ends on the newest.
- A robot that does not hear the server keeps its last waypoint: it goes there and stands. HEHA's own nodes do
  the same when no new route comes; nothing was added.
- `SKID_HEHA_FRAMES=merge`, before a robot is aligned with the server: it explores with a HEHA of its own on board
  (`/heha_solo/<robot>`), nothing crosses the link but a parking pose that the
  team HEHA needs to start planning (it plans only once every robot has a pose). Until the first message of a robot has reached the server,
  `heha_team_link.py` gives the team HEHA the same pose, which is made of the box alone: otherwise the server robot stands where the robots start
  out of reach of each other (town). On the campus the link is up from the start and nothing changes. There is no meeting stage: robots merge only if they come near each other.
  At the merge the bridge replays the robot's keyframes (1 m apart, 0.3 m cells, 15 m) to the server at 20 Hz.
- A robot that turns once in place before the planners start (`SKID_ANYMAL_START_LOOK_AROUND=on`: the ANYmal) stands for
  more than 20 s, and HEHA gives a goal up after 15 s without progress. The planner of its own HEHA therefore gets the
  robot's odometry only from the start signal on that the other planners wait for; the scans of the turn are in its map.
  `<robot>_heha_bridge.jsonl` has the moment (`planner_started`). A server robot that turns, and `SKID_HEHA_FRAMES=gt`,
  are not held: one HEHA plans all robots there and would hold the others too. With the profiles here the server is robot1,
  the Scout, which does not turn at the start.

`heha_planner_status.csv` has, for every planning cycle of the team HEHA, the wall time its last map message took
(`perception_ms`), the wall time of the cycle (`planning_ms`) and the age of the map (`map_age_s`, run time).

The bridge and the changes to HEHA were first made and measured before this repository (ground-truth odometry, a
central merge server, every message delivered). Runs here: `../README.md`.

## The box

HEHA is given the extent of the place. It has no other limit of the area, and its map is dense: the box sets the
memory. The files' boxes are this stack's numbers (upstream publishes only `hall.yaml`); every other value but the robots of town and city is the same
in all of them (`test/test_config_files.py`). Ground below is what a robot can reach by slope and step, computed from the
scene's mesh without a check of the robot's width.

| File | x, m | y, m | z, m | Million cells | Against the ground |
|---|---|---|---|---|---|
| `campus.yaml` (default) | -210 .. 130 | -155 .. 160 | -21 .. 15 | 143 (162 with the 2 m) | inside the fence, the ground south of y -155 is outside the box, and about a tenth of the ground lies above its top (up to z 22, in the west) |
| `campus_fence.yaml` (`SKID_HEHA_BOX=fence`) | -209 .. 122 | -171 .. 140 | -20.4 .. 23 | 166 (no 2 m) | holds all the ground inside the fence |
| `indoor.yaml` | -2.1 .. 127.6 | -29.2 .. 70.1 | -1.25 .. 3.8 | 2 (5) | the scene's whole mesh |
| `mine.yaml` | -32.8 .. 149.5 | -73.7 .. 9.9 | -2.7 .. 15.3 | 10 (13) | the mine's whole mesh; the grass plane outside its closed openings is not in it |
| `hercules_town.yaml` | -100.5 .. 100.5 | -100.5 .. 100.5 | -1.1 .. 13.7 | 22 (29) | the whole map, walls round it |
| `hercules_city.yaml` | -220.7 .. 19.2 | -50.4 .. 109.4 | -1.2 .. 15.6 | 24 (36) | inside the border, a wall no ground robot crosses; buildings reach 70 m, a scan ends 15 m from the LiDAR |
| `tunnel.yaml` | -22.0 .. 230.3 | -234.8 .. 92.5 | -1.25 .. 2.8 | 13 (26) | the scene's whole mesh |

A map message holds 1 byte per cell and 5 more per occupied cell, and roscpp refuses one over 1e9 bytes. `run_scene.sh`
refuses a box of more than 1e9 / 6 = 167 million cells, counted in the frames the run uses, before anything starts. On a
made-up scene (one robot, 40 s, no simulator) the two campus files cost the same: map message 162 and 166 MB, one every
0.8 to 0.9 s of wall time, up to 2.9 GB in the mapping node and 3.8 GB in the planner node. No run has used
`SKID_HEHA_BOX=fence`, `indoor.yaml`, `mine.yaml`, `tunnel.yaml` or the two of HERCULES yet. These two also hold the bodies of the Husky
and the Go2 (radius, sensor height, speed, step), in place of the Scout's and the ANYmal's; the reasons stand in the files.

**The Scout in the mine.** HEHA lets a robot without `stairs` walk only where the ground is flatter than `stairs_slope`,
0.17 rad (9.7 deg). Both are upstream's values for a wheeled robot, and they are the same here in every scene; nothing is
set for the mine. The mine's side galleries begin with steeper ramps. By HEHA's slope and step rules on the scene's mesh
the Scout can reach about 300 m2, the main gallery, and the ANYmal about 3240 m2, the whole mine (a mesh estimate: HEHA
judges the ground from its scans, and the robots' width is not in it). A comparison in the mine has to say so.

## Not done yet

- Which conditions a comparison uses (frames given or merged, the link, the odometry, where the server is) is not
  decided here: `configs/campus_heha.env` holds one choice of them; the others are options.
- Our rendezvous before the merge with the team HEHA after it (`premerge=rssi` in the bridge) is not connected: `run_scene.sh` refuses `SKID_HEHA_PREMERGE=rssi`.
- A robot whose transform to the server changes after its join (the merging node improves it) sends its later
  scans with the new transform; what HEHA already mapped stays where it was put.
