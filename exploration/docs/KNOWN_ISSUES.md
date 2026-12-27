# Known issues and limits (SKiD-SLAM++ exploration)

[← exploration README](../README.md)

- The default profile `campus` is the older flow: a robot keeps its assigned region until the next auction.
  `campus_flow` selects the designed flow (release on arrival, free exploration, proximity meetings). The default
  will change.
- Both profiles set `SKID_MEET=periodic` with `SKID_MEET_MAX_GAP_S=720`. The planned meeting serves only the first
  gathering: `coop_node` switches it off when the anchor hold or the post-join guidance is released after a join,
  or at the first fusion of a natural meeting (event `meet_disabled_after_first_release` in
  `coop_cbba_robot<n>.jsonl`). There is no second scheduled meeting, and `SKID_MEET_MAX_GAP_S` has no effect after
  that. Not verified by a run for the default profile.
- Without a [mission box](GUIDE_config.md#mission-box) nothing keeps a robot inside the area of interest. This
  matters most for the drone: over empty space its LiDAR odometry diverges. `campus_flow` sets a 150 m box.
- Keyframes sent while a robot-to-robot link is down are held for 30 s and then dropped; the teammate never
  receives them.
- The simulated IMU of the LiDAR-inertial odometry reads the physics engine's velocities (Gazebo with ODE). At wheel contact they
  contain contact corrections that the body does not follow. Measured on the Scout, over 1 s: up to 33 deg of false rotation while it turns on
  uneven rock, 6 deg on level mine floor, 0.1 to 0.5 deg/s standing still. FAST-LIO can take over such a rotation and tilt for good (once 14 deg in a
  1700 s mine run). The ANYmal D on easy ground and the hovering drone showed less than 0.1 deg. `SKID_IMU_MODEL=pose_steps` (default
  `velocities`) measures from the link's poses instead; rate and noise are the same. Do not compare runs with different values.
- `SKID_IMU_FROM_POSE` must not be used. It returns exactly zero for every rotation slower than about 0.4 rad/s (at 200 Hz ignition's
  `ToAxis` takes the small turn between two samples for none) and smooths the accelerometer. It stays only so that old runs can be read.
- The simulated IMU is far quieter than a real one: white noise of 0.0002 rad/s and 0.0002 m/s² per sample at 200 Hz, no bias.
- An odometry divergence guard is not included yet: a diverged odometry is not detected or contained.
- The registration of an assigned region is a single attempt.
- A proximity-meeting registration rarely succeeds when the robots are more than about 20 m apart.
  `SKID_MEET_MATE_REGISTER_AT=distance|rssi` (default `closest`) delays the meeting's one request until the pair is
  close, parts again or a maximum wait has passed. In one staged campus simulation with `distance` one pair
  registered at about 5 m; the others parted before that and asked at parting, 14 to 35 m apart. `rssi` has only its unit tests; with
  it `coop_node` reads the simulated link observations (`/sionna_observation/links`), so `skid_coop` depends on
  `skid_rf_sim`.
- `SKID_MEET_APPROACH` (default off) has not yet brought two robots together in a simulation. In its first staged run every
  approach ended before the robots moved: the teammate found no way to any proposed point (it planned without the
  other's map, see above), or did not answer because its own meeting was already open with the third robot (a
  robot that joins an open meeting is not approached).
- From 2026-12-22 to 2026-12-24 the region agreement knew only the last 2 s of each teammate's map: regions that a
  teammate had mapped were auctioned again (in a campus run the ANYmal won three that were 96 to 100 % mapped by its
  teammates), and ways through ground that only a teammate had seen were missing. The whole map is kept now, as before.
  Auctions and explored areas of runs in between are not comparable with later ones. The fix has not been used in a
  simulation yet.
- Until 2026-12-25 a robot whose own map held no frontier stood still when it was given a region: the planner's global
  step ended before it looked for the way to the region, and the region was given back only after a minute or more. Seen
  for 328 s of a campus run with a small mission box and for 58 s in the mine, not in two campus runs with the 150 m
  box. The step no longer needs a frontier (`coop_target_no_frontier.patch`); not used in a simulation yet.
- A registration between two robots that are already joined is given to PCM only when Commerge++'s graph check accepts
  it (`cross_dropped` in `skid_merge/fusion_robot<n>.jsonl` lists the others). Before, a rejected one was used too, and
  two of them that agreed with each other could move a robot's frame by tens of metres. In six logged
  runs the check rejected 7 such registrations, all wrong by 215-223 m at the keyframe, and no correct one. A
  registration made before the join has no verdict when it is used; there PCM alone decides, as before.
- Before two robots are joined, two wrong registrations that agree with each other pass PCM and give a wrong first
  frame. The rotation limit of PCM (3.3 deg, `pcm_max_rotation_deg` in `skid_merge.launch`) splits a right and a wrong
  registration that differ in rotation; it does not stop wrong ones that agree. Waiting for Commerge++'s join verdict
  would stop them, but in one of 15 recorded runs the whole team would then not have joined, so it is not done.
- A robot publishes the frame of a teammate, and its own place in the first robot's map, only when registrations tie
  the two together, directly or through other robots. Before, with four robots or more that had joined as two
  separate pairs, each pair also published the other pair's frames, wrong by tens of metres, and the team counted as
  complete. Three robots are not affected. Unit tests with four robots: `core/test/test_merge_connected.cpp`; one
  campus simulation with four robots so far. What remains:
  - a group without the fleet's first robot has no frames while it receives no estimate that involves the first robot;
  - an estimate is sent once, when it is made: groups that joined out of range of each other learn each other's
    estimates only when a new registration renews them;
  - in the mapping nodes (`mapFusion`, ROS 1 and ROS 2) a robot that is not tied to the first one publishes no
    `trans_map`; its `map` -> `odom` transform stays the identity until then, as before its first join.
- `coop_node` may exit with a segmentation fault when the run shuts down; the outputs are not affected.
- One ANYmal C per run (tbai). The scenes are `campus` and `mine`.
- The normal Livox scanner of the simulation (the ANYmal's Avia; a Mid-360 without `raw_beam_status`) gave every range
  0.1 m short until 2026-12-24. Fitted to the campus mesh: ANYmal 0.094 m short, Scout 0.005 m, drone 0.000 m. The
  patch adds the missing minimum range. Numbers of the ANYmal from runs before and after must not be mixed.
- Exploration is ROS 1 only.
- Not verified yet: the one-step `bash docker/run.sh --exploration` from a clean clone (the image was last built
  from `exploration/docker/Dockerfile.noetic` stage by stage, and both run commands of the
  README were started in it); a simulation with `SKID_R2_LIO_BACKEND=bievr` in that image (the node is built and
  the launch checks pass); the GPU build of KISS-IMU's torch.
