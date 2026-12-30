# Aerial actuator and trajectory tracker

This opt-in simulator branch replaces only the drone's `gazebo_ros_planar_move`.
The legacy branch remains selected by default (`aerial_mode:=false`). It is a
simple fully actuated rigid body with force and torque feedback, **not** a rotor,
motor, or aerodynamic flight dynamics model. Collisions are handled by Gazebo
physics; neither the tracker nor actuator teleports pose or velocity.

The body is a 0.50 × 0.50 × 0.12 m, 1.5 kg box with a radius 0.40 m,
height 0.12 m rotor guard. Aerial mode uses **two MID360s**. The lower mapping
sensor is at BODY `(0,0,-0.20)` m, optical roll π, pitch/yaw zero. Its optical frame is
`<robot>/mid360_optical`; the co-located level IMU/estimator reference is
`<robot>/velodyne`. Raw optical-to-IMU rotation is Rx(π), translation zero.
The filter applies this rotation once, keeps only physical hits, and publishes
the level frame. Sensor-reference-to-BODY translation is `(0,0,+0.20)` m.
The upper sensor is upright at BODY `(0,0,+0.20)` m, frame
`<robot>/mid360_top_optical`, topic `mid360_top/points`. Both sensors feed TARE
and its flight collision checks; **only the lower sensor feeds localization,
registration and joint mapping**. No second IMU or localization source is added.

The modeled housing is 0.09 × 0.09 × 0.06 m, 0.5 kg, centred at native
z=-0.035 m. After inversion it occupies BODY z=-0.195..-0.135 m and
|x|,|y|<=0.045 m, below the guard. The optical origin sits 5 mm clear of
its own housing. Planning retains the conservative radius 0.55 m,
half-height 0.27 m envelope, without lowering collision margins.
The upper housing occupies BODY z=+0.135..+0.195 m. The actuator reads the
complete URDF mass/inertia, including both 0.5 kg modeled housings.

The finite CSV pattern has mounted elevation -52.164..+7.2123° and 360°
azimuth. At nominal BODY AGL 2 m, the optical origin is 1.8 m above the
floor; the nearest flat-floor intersection is about 1.40 m horizontally
away. The upright upper sensor has elevation -7.2123..+52.164°. The combination
observes both sides of the body but retains zenith/nadir blind cones.

Exactly 10,000 CSV/ODE rays are acquired per 10 Hz update, range 0.1..200 m,
on each sensor topic. The 200 m simulator cap preserves the prior registration
range; it is not a hardware reflectivity/range calibration. Occupancy rays remain
clipped to 16 m by the mapper. `raw_beam_status` distinguishes physical hits (1),
completed no-hit rays (2), and invalid rays (0), retaining acquisition time.
The planning occupancy node consumes the lower stream at its exact estimator
stamp and the upper stream using bounded pose interpolation at its source time.
Registration consumes only real lower hits, never the finite maximum-range
endpoints of misses. Near-body occlusions are not skipped: contacts before
0.1 m are invalid; free rays stop at their physical measured endpoints.
The raw branch also retains the existing ODE box-contact consistency check.
No synthetic free-space bubble or supplemental GPU band is generated.

The planar branch retains its original 0.12 m mount and sensor processing;
the standalone drone xacro defaults to MID360 rather than inheriting OS1.
Earlier side-mounted dual-MID360 results are historical. The current upper/lower
mounts and separated mapping/TARE inputs are documented in
the handoff notes of the earlier exploration code (not in this repository).

## Interface

All topics are relative to `/<robot>`. `aerial_trajectory_tracker` consumes:

- `aerial/body_odometry`: `nav_msgs/Odometry`, estimator-derived BODY origin in
  `<robot>/map`. The backend owns sensor-to-body conversion; the tracker does not
  apply a second offset.
- `aerial/setpoint`: `trajectory_msgs/MultiDOFJointTrajectory`, current timestamp,
  `<robot>/map`, exactly one sampled point. `transforms[0]` is body position/yaw,
  `velocities[0]` and `accelerations[0]` carry linear derivatives and angular.z yaw
  rate/acceleration. `time_from_start` is 0 (at most 0.05 s tolerated).

At 50 Hz it outputs `aerial/body_command` (`skid_aerial_control/BodyCommand`) in
`<robot>/drone_body` axes, including desired velocity, feedforward acceleration,
yaw rate, and yaw acceleration. Defaults limit speed to 0.6 m/s, acceleration to
0.8 m/s², yaw rate to 0.6 rad/s, and yaw acceleration to 1 rad/s².

On a stale setpoint (0.3 s) the tracker continually commands hover at the current
estimated position. On stale odometry (0.6 s) it stops sending commands. The
actuator then continuously stabilizes its current hover using internal simulator
feedback, as it also does during startup before odometry is available. Gravity
compensation runs every physics tick. The actuator does not publish its internal
world pose to mapping/planning. This preserves the existing spawn-at-hover
initialization; it does not claim a ground takeoff maneuver.

Attitude feedback uses the BODY-up cross WORLD-up vector, WORLD angular
velocity, and WORLD-frame torque throughout. Gazebo's full composite inertia
(including the fixed MID360 mount) supplies yaw-acceleration feedforward and
gyroscopic compensation. This avoids treating BODY Euler roll/pitch as WORLD
X/Y torques, which previously reversed the restoring response near 180° yaw.
`test/aerial_attitude_test.cpp` checks the attitude law.

The user-requested GT localization mode adds a separate `gazebo_ros_p3d`
source only when `aerial_mode` and `gt_odometry` are both true. It publishes the
physical `drone_body` link pose at 200 Hz, with Gazebo's source simulation stamp,
zero noise/offset, `world` parent frame and `drone_body` child frame, on
`aerial/ground_truth/body_odometry`. A dedicated bridge interpolates bracketed
poses at each original LiDAR scan stamp and applies the physical sensor offset.
This supplies **online GT pose**, explicitly distinct from earlier KISS trials;
ground height, free space and obstacles still come only from measured LiDAR.
Neither the world mesh nor known floor height is supplied to navigation.
The tracker independently subscribes to `final_stop` (`std_msgs/Int8`). It starts
in HOLD; only a fresh level 0 permits tracking. Any nonzero level or a stop
message older than 1.5 s maintains hover at a captured estimated body position.
This includes all vertical motion, rather than applying a ground-only XY stop.

`aerial/tracker_status`, `aerial/tracking_error`, and `aerial/actuator_status`
separate command tracking, stale-input hover, and actuator activation. Tracking
error alone is not an arrival/new-observation event; the exploration backend
must establish those using measured odometry and a later original scan.
