# Known issues and limits (SKiD-SLAM++ exploration)

[← exploration README](../README.md)

- The default profile `campus` is the older flow: at each whole-team meeting the team plans its next meeting
  (`SKID_MEET=periodic`, `SKID_MEET_MAX_GAP_S=720`: 720 s after the agreement) and a robot keeps its region until the
  next auction. `campus_flow` selects the designed flow (release on arrival, free exploration, proximity meetings).
  The default will change.
- `campus_flow` leaves `SKID_MEET=periodic` and the 720 s gap as they are in `campus`; how the planned meeting
  interacts with release on arrival has not been checked in a full run.
- Without a [mission box](GUIDE_config.md#mission-box) nothing keeps a robot inside the area of interest. This
  matters most for the drone: over empty space its LiDAR odometry diverges. `campus_flow` sets a 150 m box.
- Keyframes sent while a robot-to-robot link is down are held for 30 s and then dropped; the teammate never
  receives them.
- An odometry divergence guard is not included yet: a diverged odometry is not detected or contained.
- The registration of an assigned region is a single attempt.
- A proximity-meeting registration rarely succeeds when the robots are more than about 20 m apart.
- `coop_node` may exit with a segmentation fault when the run shuts down; the outputs are not affected.
- One ANYmal C per run (tbai), and `campus` is the only scene.
- Exploration is ROS 1 only.
