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
`docs/handoff/2026-11-23/dual_mid360_planning.md` in Miryeong's multi_robot_tare repository.

## Interface

All topics are relative to `/<robot>`. `aerial_trajectory_tracker` consumes:

- `aerial/body_odometry`: `nav_msgs/Odometry`, estimator-derived BODY origin in
  `<robot>/map`. The backend owns sensor-to-body conversion; the tracker does not
  apply a second offset.
- `aerial/setpoint`: `trajectory_msgs/MultiDOFJointTrajectory`, current timestamp,
  `<robot>/map`, exactly one sampled point. `transforms[0]` is body position/yaw,
  `velocities[0]` and `accelerations[0]` carry linear derivatives and angular.z yaw
  rate/acceleration. `time_from_start` is 0 (at most 0.05 s tolerated).

At 50 Hz it outputs `aerial/body_command` (`hexplore_aerial_control/BodyCommand`) in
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
`scripts/test_aerial_attitude_gazebo.py` exercises startup, translation, turning,
stopping and stale-command hover at 0°, ±90°, 180° and −161.87°. Its component
fixture retains the real merged mass/inertia/collisions but omits sensor updates;
full sensing and TARE are validated separately by `test_tare_aerial_flight.py`.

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

## Small fixture

`worlds/aerial_fixture.world` contains a flat floor, a 1:6 slope (x≈2..8, rising
1 m), a 2.1666 m tall partial wall at x=4.2, y∈[−1,1], side walls and a 5.5 m
ceiling, plus asymmetrical LiDAR landmarks. It is a simulation asset and must
never be provided to the online ground/occupancy estimator. It is suitable for a
small single-drone trajectory with actual changing altitude and a side/upper
detour; merely building or loading it does not establish flight validation.

`worlds/aerial_slope_fixture.world` is a second physical test asset: a 1:6 ramp
from x=0 to x=6, a 4.4 m wide corridor, and a partial-height wall at x=3.6.
The runner's `--fixture slope` spawns at `(0.5,0,2.0833)` and lets the unchanged
TARE selector choose all goals. Known world geometry is used only afterward to
assess whether the recorded flight traversed changing ground. Pose input is
selected independently by `--lio-backend gt|kiss` (current requested default GT).

`--fixture barrier` uses the same ramp, spawn, sensors and controller, with only
the partial wall widened from 0.6 m to 4.2 m inside the 4.4 m corridor. The
remaining 0.1 m side gaps cannot fit the physical body; the 2.45 m wall top
leaves a real upper passage. TARE still chooses all goals. This fixture adds
an actual safe upper crossing plus a completed goal/arrival/new-scan chain to
the acceptance criteria; known geometry is used only for offline evaluation.
`--fixture lower_barrier` is a separate asset with the same 4.2 m width and
1.75 m wall top. The taller 2.45 m barrier trial did not cross the wall; its
peak-viewpoint ground support was not recorded, so the cause remains unverified.
The lower-wall trial established far-side ground and an actual upper crossing
using measured rays, with unchanged mapping and collision checks.

Inside the existing Noetic container, with the workspace overlay sourced and
the existing `DISPLAY=:98` available, the focused runner is:

```bash
python3 ros1/robot/aerial/hexplore_aerial_control/scripts/test_tare_aerial_flight.py \
  --fixture slope --lio-backend gt --duration 120 \
  --output-dir outputs/tare_aerial_unique_run
```

It uses private ROS/Gazebo ports 15301/15302, starts only a single drone, sends
only the exploration-start Bool, and stops only processes with its own run
marker. It never creates or restarts Xvfb. Each output path must be new. JSONL
telemetry records TARE goals, path/trajectory commands, actual actuator commands,
pose-source body odometry, arrivals, later original scans, and separately labeled
Gazebo evaluation poses. GT mode also records the stamped online pose source.
Figures include UNKNOWN ground gaps and full-run actual AGL, including HOLD.
The slope result requires a matched goal flight/arrival/new-scan chain (exact
same selected viewpoint may continue across replans),
physical AGL within 1–3 m, and actual traversal of more than 0.25 m ground rise
with same-time measured AGL error p95 below 0.20 m. Nominal 2 m is a preference:
intentional higher or lower exploration layers within the hard bounds are valid;
their deviation from 2 m remains reported and is not an independent failure.
A vertical flight in the room fixture alone
does not establish slope validation.

`--fixture campus` loads the actual `campus_fixed_anchor_three.world` and the
fleet drone spawn `(5.756645,-1.666221,3.683664)`, yaw `-2.825170`. Its offline
plots include the initial yaw alignment; no analytic floor or true campus AGL
is inferred from the simple slope fixture. `--mapping-only` excludes TARE and
goal publishers, records both raw streams, lower registration and dual TARE hits, and checks continued planning-map
updates, measured ground and current body FREE state while hovering. Select
unused ports when another experiment exists, for example:

```bash
python3 ros1/robot/aerial/hexplore_aerial_control/scripts/test_tare_aerial_flight.py \
  --fixture campus --lio-backend gt --mapping-only --ros-port 15311 \
  --duration 25 --output-dir outputs/aerial_dual_mid_campus_unique
```

The component result checks the final two seconds. Separate
`sustained_mapping_evidence` counts UNKNOWN states over the whole recorded
postwarmup interval; a component PASS alone does not establish continuous flight
readiness. The runner retains the final four seconds of received raw scans and
up to three UNKNOWN transitions, including four seconds before and two seconds
after each transition. These records preserve source timestamps and beam status;
they do not claim to reproduce the mapper's coalesced integration sequence.
