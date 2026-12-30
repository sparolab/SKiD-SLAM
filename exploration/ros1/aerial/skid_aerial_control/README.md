# skid_aerial_control

Trajectory tracker and Gazebo actuator of the simulated drone. The drone flies in 3-D with `SKID_DRONE_MODE=aerial`
(`robot.launch`, `aerial_mode`); in the other mode, `planar`, it is moved by `gazebo_ros_planar_move` and this package is not used.

| Part | File | What it does |
|---|---|---|
| node `aerial_tracker` | `src/aerial_trajectory_tracker.cpp` | turns the set-points of `skid_aerial_navigation` into body velocity commands at 50 Hz |
| Gazebo plugin `libskid_aerial_actuator.so` | `src/gazebo_aerial_actuator.cpp` | applies force and torque to the body so that it follows the command |
| node `aerial_command_log` | `scripts/aerial_command_log.py` | logs set-points and commands (`SKID_AERIAL_COMMAND_LOG=on`, default off) |
| launch | `launch/tracker.launch` | starts the tracker with `config/tracker.yaml`; arguments `robot`, `log_dir` |

The actuator is a simple, fully actuated rigid body with force and torque feedback. It is **not** a rotor, motor or
aerodynamic model. Collisions are Gazebo's; neither the tracker nor the actuator sets a pose or a velocity directly. The drone
spawns at its hover height; taking off from the ground is not modelled.

## Body and sensors

The model is `skid_hardware/urdf/drone.urdf.xacro`: a box of 0.50 x 0.50 x 0.12 m and 1.5 kg with a rotor guard of 0.40 m
radius and 0.12 m height, and two Livox MID360:

| | Lower | Upper |
|---|---|---|
| Position in the body frame | (0, 0, -0.20) m, upside down (roll pi) | (0, 0, +0.20) m, upright |
| Raw points | `velodyne_points`, frame `<robot>/mid360_optical` | `mid360_top/points`, frame `<robot>/mid360_top_optical` |
| Elevation in the body frame | -52.164 to +7.2123 deg | -7.2123 to +52.164 deg |
| Used for | localization, registration, joint map, planning | planning only |

The IMU and the estimator use the level frame `<robot>/velodyne` at the lower sensor's origin. The cloud filter turns the raw
points into it once (Rx(pi), no translation) and passes on physical hits only. From this frame to the body it is (0, 0, +0.20) m.

- Each sensor gives 10,000 rays at 10 Hz over 360 deg of azimuth, from 0.1 to 200 m. The 200 m are the simulator's limit, not a
  calibrated range of the device. The planning map uses the first 16 m.
- The field `beam_status` tells physical hits (1), completed rays without a hit (2) and invalid rays (0) apart.
- With the body 2 m above a flat floor, the lower sensor sees the floor from about 1.40 m of horizontal distance on. Straight above
  and straight below the drone neither sensor sees anything.
- Each sensor housing is 0.09 x 0.09 x 0.06 m and 0.5 kg. In the body frame they lie at z -0.195 to -0.135 m and +0.135 to
  +0.195 m. The actuator reads mass and inertia of the whole model, housings included.

## Tracker

All topics are under `/<robot>`.

| Topic | Type | |
|---|---|---|
| in `aerial/body_odometry` | `nav_msgs/Odometry` | estimated body pose in `<robot>/map`; the sensor offset is already applied |
| in `aerial/setpoint` | `trajectory_msgs/MultiDOFJointTrajectory` | exactly one point: body position and yaw, velocity, acceleration, yaw rate and acceleration (`angular.z`); `time_from_start` at most 0.05 s |
| in `final_stop` | `std_msgs/Int8` | 0 permits tracking; any other level holds the position |
| in `aerial/events` | `std_msgs/String` | events of `skid_aerial_navigation`, used only for `aerial/tracker_timing` |
| out `aerial/body_command` | `skid_aerial_control/BodyCommand` | velocity, feedforward acceleration, yaw rate and yaw acceleration in `<robot>/drone_body` axes |
| out `aerial/tracker_status`, `aerial/tracking_error`, `aerial/tracker_timing` | | state, position error, latency from the activation of a trajectory to its first command |

`config/tracker.yaml` limits speed to 0.6 m/s, acceleration to 0.8 m/s², yaw rate to 0.6 rad/s and yaw acceleration to 1 rad/s².

When something is missing the drone hovers:

- set-point older than 0.3 s: the tracker holds the present estimated position;
- `final_stop` not 0, never received or older than 1.5 s: it holds the position at which the stop came, in height as well;
- odometry older than 0.6 s: it sends no commands, and the actuator holds the drone with the simulator's own state. The actuator does
  the same before the first command.

The tracking error alone does not say that a goal is reached; `skid_aerial_navigation` decides that from the odometry.

## Actuator

Gravity is compensated at every physics tick. The attitude feedback uses the cross product of the body's up axis with the
world's, world angular velocity and world torques. Taking roll and pitch as world x and y torques instead would reverse the
restoring torque at a yaw near 180 deg. The model's full inertia gives the feedforward of the yaw acceleration and the gyroscopic
term. `aerial/actuator_status` says whether commands are followed. The simulator state used here is not published to mapping or planning.

With ground-truth odometry (`SKID_LIO_BACKEND=gt`) the model also publishes the body pose at 200 Hz on
`aerial/ground_truth/body_odometry` (`gazebo_ros_p3d`, no noise). `aerial_gt_odom_bridge` of `skid_exploration`
interpolates it at the time of each LiDAR scan and applies the sensor offset. Ground height, free space and obstacles come from the
measured LiDAR points in this mode too.

## Test

`aerial_attitude_test` (gtest) checks the attitude law:

```bash
cd /skidpp_ws && catkin build skid_aerial_control --no-deps --catkin-make-args all tests
devel/lib/skid_aerial_control/aerial_attitude_test
```
