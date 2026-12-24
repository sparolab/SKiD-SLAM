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
- An odometry divergence guard is not included yet: a diverged odometry is not detected or contained.
- The registration of an assigned region is a single attempt.
- A proximity-meeting registration rarely succeeds when the robots are more than about 20 m apart.
  `SKID_MEET_MATE_REGISTER_AT=distance|rssi` (default `closest`) delays the meeting's one request until the pair is
  close, parts again or a maximum wait has passed. Not verified: the code is not compiled, its unit tests
  (`core/test/test_coop_meeting_coordinator.cpp`, `MeetingCoordinatorRegisterAt`) are not run, and no simulation
  has used it; only the option checks (`test_run_scene_meet_register_at.sh`) are run. With `rssi`, `coop_node`
  reads the simulated link observations (`/sionna_observation/links`), so `skid_coop` now depends on
  `skid_rf_sim`.
- A registration between two robots that are already joined is given to PCM only when Commerge++'s graph check accepts
  it (`cross_dropped` in `skid_merge/fusion_robot<n>.jsonl` lists the others). Before, a rejected one was used too, and
  two of them that agreed with each other could move a robot's frame by tens of metres. In six logged
  runs the check rejected 7 such registrations, all wrong by 215-223 m at the keyframe, and no correct one. A
  registration made before the join has no verdict when it is used; there PCM alone decides, as before.
- Before two robots are joined, two wrong registrations that agree with each other pass PCM and give a wrong first
  frame. The rotation limit of PCM (3.3 deg, `pcm_max_rotation_deg` in `skid_merge.launch`) splits a right and a wrong
  registration that differ in rotation; it does not stop wrong ones that agree. Waiting for Commerge++'s join verdict
  would stop them, but in one of 15 recorded runs the whole team would then not have joined, so it is not done.
- `coop_node` may exit with a segmentation fault when the run shuts down; the outputs are not affected.
- One ANYmal C per run (tbai), and `campus` is the only scene.
- Exploration is ROS 1 only.
- Not verified yet: the one-step `bash docker/run.sh --exploration` from a clean clone (the image was last built
  from `exploration/docker/Dockerfile.noetic` stage by stage, and both run commands of the
  README were started in it); a simulation with `SKID_R2_LIO_BACKEND=bievr` in that image (the node is built and
  the launch checks pass); the GPU build of KISS-IMU's torch.
