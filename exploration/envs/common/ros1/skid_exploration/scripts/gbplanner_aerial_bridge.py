#!/usr/bin/env python3
"""The drone's GBPlanner 3 adapter (SKID_R<n>_PLANNER=gbplanner on a drone with SKID_DRONE_MODE=aerial).

GBPlanner 3 runs in its aerial mode (RobotParams/type kAerialRobot) and plans a 3D path of body positions in
its voxblox map; its planner_control_interface (PCI) expects a trajectory tracker. Here the drone's own flight
backend flies (skid_aerial_navigation: it takes one body goal on /<robot>/way_point, searches its own route to
it through the space it has observed free, checks the whole trajectory and hands it to the tracker), exactly as
it does for TARE. This node stands where gbplanner_robot_bridge.py stands for a ground robot and

  - gives gbplanner_node and PCI the body odometry (/<robot>/aerial/body_odometry: body centre in <robot>/map),
  - starts exploration (PCI's automatic_planning Trigger) once the fleet controller has released the robot
    on /<robot>/start_exploration AND the drone is airborne and ready: the backend reports its map ready and
    the body in observed free space. The simulated drone is spawned hovering (SKID_DRONE_ALT above the spawn
    height) and holds that hover until then; there is no take-off from the ground in this simulator,
  - follows PCI's trajectory (the planner's vertices, interpolated here) hop by hop: the backend flies to one
    goal, stops there and ignores every other waypoint on the way, so the bridge chooses the next goal only
    while the backend is not flying: the point hop_m along the path from the nearest path point (3D arc length),
    or the end of the path when that is within 1.5 hop_m,
  - asks the backend first (aerial_navigation/query_state) and sends only a goal whose body volume the backend
    has observed free inside its height band: where the backend knows the ground and the path point is outside
    SKID_DRONE_MIN_AGL..SKID_DRONE_MAX_AGL above it, the height of the goal is moved into the band; a goal in
    space the backend has not observed is replaced by a nearer one on the path (hop_m / 2, / 4),
  - with SKID_DRONE_NEARBY_GROUND=on (a switch of the backend, which says so in its status) takes the heights a goal may
    have from the backend's answer: over a car or a container they count from the ground it stands on (goal_heights),
  - gives the path back to the planner (PCI stop + automatic planning again) when no point of it can be flown
    for reject_restart_s, when the end of the path is reached and no new path came for end_wait_s (the end was
    moved in height, so PCI does not see it reached), when neither a new path nor any motion was seen for
    stall_s, and planner_retry_s after a planning call failed without a path,
  - sends nothing while the backend is held from outside (/<robot>/final_stop not 0: it hovers and takes no
    goal) and does not count that time against the path,
  - with RSSI guidance (SKID_RSSI_GBPLANNER=true; the guidance itself is inside the planner): while
    rssi_planner_inlet asks for the return to the arrival point (/<robot>/rf_arrival_retreat) that point is the
    goal in place of the planner's path, as a body position checked with the backend like any other goal (a hop
    in flight is finished first: the backend takes a goal only between flights); and with
    stop_planner_when_held PCI is stopped once the robot is held (final_stop, the controller's hold, or the
    arrival judge's own /<robot>/rf_arrival_hold: in a fleet nobody turns that hold into final_stop, TARE holds
    itself there), so that the hold is a hover with no path waiting, and planning is asked for again if the
    robot is released,
  - with ~merge_verification (SKID_MERGE_VERIFY=on with the Commerge++ merge server; interface:
    skid_keyframe/README.md, "Active verification") follows the merge server's verification drive, by the
    ground bridge's rule (its class VerificationDrive: /<robot>/merge_verification/active true and goals no older
    than 1 s). PCI is stopped and the drone flies along the server's path of the present leg
    (/<robot>/merge_verification/path: its own track and another robot's, in <robot>/map; x and y only), never
    farther along it than the server's goal, at the height the body had when the drive took it; each goal is
    asked of the backend like any other (observed free, moved into the height band where the ground asks for
    it). A goal is the farthest point of that path to which a straight flight from the body stays on it (no
    point of the path in between farther than chord_tolerance_m from that line), with flight_mode hop not more
    than hop_m ahead; with continuous the next goal is handed over in flight where the path allows it by the
    same rule. Without a path the goals lie on the line to the server's goal. "unreachable" goes out
    on /<robot>/merge_verification/feedback, once per goal, when no point was flown for reject_restart_s (none
    observed free, or the backend refused the flight). A backend held from outside (/<robot>/final_stop) takes
    no goal; that is not reported, the server ends a drive without progress itself. When the drive ends, a drone
    that hovered in a hold when it was taken flies back to that hover point (the server has brought it near)
    and is held again; any other plans again,
  - publishes the goal where TARE publishes its aerial waypoint (/<robot>/way_point_raw, <robot>/map, body centre),
    so the waypoint mux, the stop arbitration and the guard in front of /<robot>/way_point stay in the chain,
  - writes <log_dir>/<robot>_gbplanner_waypoints.jsonl (same events as the ground bridge, plus the backend's
    answers).

What differs from the ground bridge: 3D distances everywhere; the odometry is the body, not a LiDAR ahead of
it; no look-ahead point that slides while the robot moves (one goal per hop); the goal is checked against
the flight backend's own map and height band before it is sent; no start_forward_m (the two Mid-360 see all
round); the waypoint is not relabelled (TARE's aerial waypoint is already in <robot>/map).
"""
import json
import math
import os
import re
import sys
import threading

# catkin's devel relay of this script puts the devel lib dir first on sys.path, where coop_assign_restart.py is a
# relay too (no class): import the helper from this file's own (source) directory, as art_nav_adapter.py does.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coop_assign_restart import CoopAssignRestart  # noqa: E402
from retreat_own_way import OwnWay  # noqa: E402
import rospy
from geometry_msgs.msg import Point, PointStamped
from skid_aerial_navigation.msg import AerialStatus
from skid_aerial_navigation.srv import QueryState
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Int8, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import MultiDOFJointTrajectory

FREE = 1          # skid_aerial_navigation ObservedMap::State
AGL_INVALID = 3


def measurable_agl(sensor_below_body, fit_radius, ground_resolution, blind_half_angle_deg):
    """Highest body AGL at which the backend can still fit the ground from the lower LiDAR's present scan: its blind
    ground disk ((AGL - sensor_below_body) tan(blind half angle)) leaves a ring of half a ground cell inside the
    largest fit radius. Defaults 0.20 m, 3.0 m, 0.6 m, 37.8 deg: 3.68 m (see AerialBridge, ground_cap)."""
    return sensor_below_body + (fit_radius - 0.5 * ground_resolution) / math.tan(math.radians(blind_half_angle_deg))


def last_ground_stale(age_s, distance_m, max_age_s, max_distance_m):
    """SKID_DRONE_GROUND_CAP_STALE: the ground last measured under the body says nothing about the ground under a
    goal: it was measured more than max_age_s ago, or more than max_distance_m (horizontally) from the goal."""
    return age_s is None or distance_m is None or age_s > max_age_s or distance_m > max_distance_m


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class AerialBridge:
    # SKID_DRONE_NEARBY_GROUND, as the backend says it in its status: its height ranges count (goal_heights), and a height
    # outside the range keeps no planner from starting, because the backend then climbs or descends by itself.
    nearby_ground = False

    def __init__(self):
        gp = rospy.get_param
        self.robot = gp('~robot')
        self.frame = gp('~map_frame', self.robot + '/map')
        self.hop = float(gp('~hop_m', 3.0))
        self.min_hop = float(gp('~min_hop_m', 0.6))
        self.path_step = max(0.02, float(gp('~path_step_m', 0.1)))
        self.search_points = int(round(7.5 / self.path_step))
        self.start_delay = float(gp('~start_delay_s', 5.0))
        # RSSI pre-fusion needs a small spatial baseline before the viewpoint
        # cue can be identified. Ground bridges already have this bootstrap;
        # aerial mode used to hover forever and therefore never produced a
        # usable gradient. This is one excitation hop only, not exploration.
        self.start_forward = max(0.0, float(gp('~start_forward_m', 0.0)))
        self.start_forward_timeout = float(gp('~start_forward_timeout_s', 30.0))
        self.stall_s = float(gp('~stall_s', 30.0))
        self.retry_s = float(gp('~planner_retry_s', 5.0))
        self.end_wait = float(gp('~end_wait_s', 4.0))
        self.reject_restart = float(gp('~reject_restart_s', 6.0))
        self.goal_settle = float(gp('~goal_settle_s', 2.0))
        self.arrive = float(gp('~arrive_m', 0.35))
        self.min_agl = float(gp('~min_agl', 0.8))
        self.max_agl = float(gp('~max_agl', 5.0))
        self.agl_margin = float(gp('~agl_margin_m', 0.3))
        # goal_height_floor: a goal is kept agl_margin_m above the lower end of the height band, also where the
        # backend has not measured the ground under it: there the ground last measured under the body (within
        # unknown_ground_range_m) stands in, with unknown_ground_margin_m more. Without it a goal the planner
        # puts low over unmeasured ground can end below the band once the ground is measured, and the backend
        # refuses every start from a body below the band.
        self.height_floor = bool(gp('~goal_height_floor', False))
        self.unknown_ground_range = float(gp('~unknown_ground_range_m', 6.0))
        self.unknown_ground_margin = float(gp('~unknown_ground_margin_m', 0.3))
        self.last_ground = None     # x, y of the body and the ground height measured under it
        self.below_band = False
        self.wait_for_start = bool(gp('~wait_for_start', True))
        self.log_period = float(gp('~log_period_s', 1.0))
        self.odom_period = 1.0 / float(gp('~odometry_rate_hz', 20.0))
        rate = float(gp('~waypoint_rate_hz', 5.0))
        # flight_mode hop (as before): goals hop_m apart, the next one after the arrival at the present one.
        # continuous: the goal is the end of the straight stretch of the path ahead (no path point leaves the
        # chord to it by more than chord_tolerance_m, the backend's body radius), and the stretch after it is
        # handed to the backend in flight, before the braking for the present goal starts: at the braking
        # distance of the backend's cruise profile (0.75 v^2 / a) plus the way flown during its hand-over lead
        # and two periods of this node. All three numbers are the backend's own parameters.
        self.continuous = str(gp('~flight_mode', 'hop')) == 'continuous'
        backend = '/' + self.robot + '/aerial_navigation/'
        speed, acc = float(gp(backend + 'max_speed', 0.6)), float(gp(backend + 'max_acceleration', 0.5))
        lead = float(gp(backend + 'retarget_lead', 1.0))
        self.chord_tolerance = float(gp('~chord_tolerance_m', gp(backend + 'body_radius', 0.55)))
        # ground_cap (SKID_DRONE_GROUND_CAP=on; off = as before): goals no higher than the backend can still measure
        # the ground below, also over ground it has not measured.
        # The backend fits the ground under the body only from the lower Mid-360's own recent returns
        # (observed_map.cpp fitGround / fitTerrainGround: samples kept 3 s, ground_support_max_age, so a hovering
        # body has only its present scan; fit radius at most ground_bootstrap_radius 3.0 m; the body XY inside the
        # samples' hull). That sensor hangs inverted 0.20 m below the body and sees down to 52.2 deg below the
        # horizon (scan_mode/mid360.csv zenith 37.8..97.2 deg, drone.urdf.xacro roll pi): straight below it is a
        # blind cone of 37.8 deg half angle, a blind ground disk of radius (AGL - 0.20) tan(37.8 deg). The fit has
        # samples only while that disk leaves a ring inside the fit radius; with a ring of half a ground cell
        # (ground_resolution / 2 = 0.3 m) the highest body AGL with measurable ground is
        #     0.20 + (3.0 - 0.3) / tan(37.8 deg) = 3.68 m,
        # and at about 4.07 m (no ring at all) the ground is unknown whenever the body hovers. The backend's band
        # (max_agl 5.0) reaches above that: a goal at 4.1-4.7 m AGL loses the ground on arrival, after which the
        # bridge had no ground to cap the next goal with and the backend allows +5 m per goal over unknown ground.
        # So with ground_cap the band top is min(max_agl, measurable AGL), and over unknown ground the ground last
        # measured under the body stands in (as goal_height_floor does for the lower end).
        self.ground_cap = bool(gp('~ground_cap', False))
        res = float(gp(backend + 'ground_resolution', 0.6))
        fit_r = float(gp(backend + 'ground_bootstrap_radius', 3.0))
        below = float(gp(backend + 'sensor_to_body_z', 0.20))
        blind = float(gp('~lidar_blind_half_angle_deg', 37.8))
        self.measurable_agl = measurable_agl(below, fit_r, res, blind)
        self.cap_agl = min(self.max_agl, self.measurable_agl) if self.ground_cap else self.max_agl
        # ground_cap_stale (SKID_DRONE_GROUND_CAP_STALE=on; off = as before; acts only with ground_cap): over
        # unmeasured ground the cap stands on the ground last measured under the body, however old. In
        # A recorded run that ground (-2.79 m, measured at 423.6 s) held the body at the cap (-2.79 + 3.38 =
        # 0.59 m) for 68 s along a gap where the fit found no plane, while the planner's paths asked for more
        # (488.4 s: wanted 1.886, sent 0.584); at that height the body then crossed onto a raised terrace and
        # arrived 0.49 m above it, below the band. So a goal over unmeasured ground is not capped when the last
        # measured ground is stale for it: older than ground_cap_stale_age_s (5 s: the backend itself keeps ground
        # samples 3 s) or farther from the goal, horizontally, than ground_cap_stale_range_m (5 m). The planner's
        # height is sent as it is (the backend's own checks apply: observed free space, within 5 m of the body's
        # height over unknown ground), and goal_height_floor acts as it does without the cap. With a fresh ground
        # near the goal the cap is as before.
        self.ground_cap_stale = bool(gp('~ground_cap_stale', False))
        self.ground_cap_stale_age = float(gp('~ground_cap_stale_age_s', 5.0))
        self.ground_cap_stale_range = float(gp('~ground_cap_stale_range_m', 5.0))
        self.last_ground_at = None  # when last_ground was measured (rospy.Time)
        self.stale_logged = None
        self.start_blocked_logged = None
        self.retarget_dist = 0.75 * speed * speed / acc + speed * (lead + 2.0 / rate)
        self.retarget_wait = lead + 2.0 / rate   # after a hand-over was sent: no other one before it is decided
        self.retarget_at = None
        self.goal_index = None      # path index of the goal (on the path goal_path_seq)
        self.corners = (None, [], 0)   # path_seq, the indices of the bends of that path, its length
        # Reasons for which the backend stops a flight (or does not start one) that say nothing about the goal: a
        # late scan, the body's measured state while it brakes or after a gap in the odometry. In continuous mode
        # the goal after such a stop is the same straight stretch again: it is repeated, not taken as refused.
        self.interrupted = ('stale_mid360_scan', 'derivative_history_unavailable', 'tracking_error_replan',
                            'initial_measured_dynamics_outside_limits')
        self.resume_since = None
        log_dir = gp('~log_dir', '')

        self.lock = threading.Lock()
        self.pose = None            # body centre: x, y, z, yaw
        self.pose_stamp = None
        self.last_relay = None
        self.first_odom = None
        self.status = None          # newest AerialStatus
        self.airborne = False
        self.released = not self.wait_for_start
        self.started = False
        self.rssi_premerge_guard = bool(gp('~rssi_premerge_guard', False))
        self.rssi_guidance_active = False
        self.cbba_enabled = False
        self.rssi_nominal = None
        self.rssi_nominal_stamp = None
        self.premerge_paused = False
        self.bootstrap_done = self.start_forward <= 0.0
        self.bootstrap_origin = None
        self.bootstrap_goal = None
        self.bootstrap_deadline = None
        self.rssi_probe_sweep = max(0.0, float(gp('~rssi_probe_sweep_m', 0.0)))
        self.rssi_probe_timeout = float(gp('~rssi_probe_timeout_s', 20.0))
        self.rssi_probe = None
        self.next_call = None
        self.held_since = None
        self.hold_events = 0
        self.failed_at = None
        self.path = []              # PCI trajectory, interpolated: (x, y, z)
        self.cum = []               # 3D arc length at each point
        self.idx = 0
        self.path_seq = 0
        self.path_at = None
        self.planner_ok = None
        self.last_activity = None
        self.motion_ref = None
        self.last_log = None
        self.goal = None            # goal being flown: (x, y, z)
        self.goal_at = None
        self.goal_seq = 0
        self.goal_is_end = False
        self.goal_path_seq = 0      # the path the goal was taken from
        self.no_goal_since = None   # no flyable point on the path since then
        self.end_since = None       # at the end of the path since then
        self.event_lines = 0
        self.backend_held = False   # held from outside, see final_stop
        self.final_stop = False     # newest /<robot>/final_stop is not 0
        self.final_stop_since = None
        self.stop_when_held = bool(gp('~stop_planner_when_held', False))
        self.held_stopped = False   # PCI was stopped because the robot is held
        self.rf_hold = False        # newest /<robot>/rf_arrival_hold (the arrival judge holds)
        self.retreat = None         # (x, y, z, receipt time) of /<robot>/rf_arrival_retreat
        self.retreating = False
        self.retreat_refused = None
        # SKID_AERIAL_RETREAT_OWN_WAY (default off): a return point that is not flyable is replaced by the nearest
        # flyable point of the body's own flown way (retreat_own_way.py)
        self.own_way = OwnWay() if bool(gp('~retreat_own_way', False)) else None
        # the merge server's verification drive (SKID_MERGE_VERIFY=on with the Commerge++ server): None = not followed
        self.verification = None
        if bool(gp('~merge_verification', False)):
            sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
            from gbplanner_robot_bridge import VerificationDrive    # one rule for when a drive replaces the planner
            self.verification = VerificationDrive(float(gp('~merge_verification_fresh_s', 1.0)))
        self.verify_track = None    # the server's path of the present leg: (points (x, y, 0), arc length at each)
        self.verify_index = 0       # the point of it nearest to the body (never backwards)
        self.verify_goal_index = None   # the point of it the goal in flight is
        self.verify_joined = False  # the body has been within chord_tolerance_m of it
        self.verify_height = None   # the height of the body when the drive took it: the height of its goals
        self.verify_home = None     # the hover point of a drone that was held when the drive took it
        self.verify_home_goal = None    # the goal sent for the return to it
        self.verify_return = None   # the return to it is flown since then
        self.verify_idle = None     # the backend has not flown since then (blocked drive, return)
        self.verify_blocked = None  # (since when, why) no goal of the drive was flown
        self.verify_held = False    # the backend is held from outside during a drive
        self.verify_log = None
        self.verify_last = None     # body position of the last cycle of a drive
        self.verify_stats = {}
        self.stats = {'goals': 0, 'height_moved': 0, 'shortened': 0, 'no_flyable_point': 0, 'restarts': 0,
                      'handed_over_in_flight': 0, 'resumed': 0}

        self.log = None
        if log_dir:
            try:
                os.makedirs(log_dir, exist_ok=True)
                self.log = open(os.path.join(log_dir, '%s_gbplanner_waypoints.jsonl' % self.robot), 'a', buffering=1)
            except OSError as error:
                rospy.logerr('gbplanner aerial bridge: no waypoint log (%s)', error)

        ns = '/' + self.robot
        self.waypoint_pub = rospy.Publisher(ns + '/way_point_raw', PointStamped, queue_size=5)
        self.odom_pub = rospy.Publisher('gbplanner/odometry', Odometry, queue_size=5)
        self.auto_srv = rospy.ServiceProxy('planner_control_interface/std_srvs/automatic_planning', Trigger)
        self.stop_srv = rospy.ServiceProxy('planner_control_interface/std_srvs/stop', Trigger)
        self.state_srv = rospy.ServiceProxy(ns + '/aerial_navigation/query_state', QueryState)
        rospy.Subscriber(ns + '/aerial/body_odometry', Odometry, self.on_odom, queue_size=5, tcp_nodelay=True)
        rospy.Subscriber(ns + '/aerial/status', AerialStatus, self.on_aerial_status, queue_size=5)
        rospy.Subscriber(ns + '/aerial/events', String, self.on_aerial_event, queue_size=50)
        self.stuck, self.stuck_logged = False, None   # SKID_AERIAL_ESCAPE_BY_TIME: the flight layer finds no way out
        if rospy.get_param('~stuck_lines', False):
            rospy.Subscriber(ns + '/aerial/stuck', Bool, self.on_stuck, queue_size=5)
        rospy.Subscriber(ns + '/start_exploration', Bool, self.on_start, queue_size=5)
        rospy.Subscriber(ns + '/rssi_guidance_active', Bool, self.on_rssi_guidance_active, queue_size=1)
        rospy.Subscriber(ns + '/gradient_nominal_waypoint', PointStamped, self.on_rssi_nominal_waypoint, queue_size=2)
        rospy.Subscriber(ns + '/coop/cbba_enabled', Bool, self.on_cbba_enabled, queue_size=1)
        rospy.Subscriber(ns + '/final_stop', Int8, self.on_final_stop, queue_size=5)
        rospy.Subscriber('gbplanner/trajectory', MultiDOFJointTrajectory, self.on_trajectory, queue_size=5)
        rospy.Subscriber('gbplanner_status', Bool, self.on_status, queue_size=5)
        rospy.Subscriber(ns + '/rf_arrival_retreat', PointStamped, self.on_retreat, queue_size=1)
        rospy.Subscriber(ns + '/rf_arrival_hold', Bool, self.on_rf_hold, queue_size=2)
        # SKID_COOP_AGREED_REGION: restart the planner on a new coop assignment (coop_assign_restart.py)
        self.coop_restart = CoopAssignRestart() if rospy.get_param('~restart_on_coop_assign', False) else None
        if self.coop_restart is not None:
            rospy.Subscriber(ns + '/coop/assigned', String, self.on_coop_assigned, queue_size=5)
        # SKID_RSSI_RELEASE_FIX: GBPlanner asks for a restart at the whole-team release when its path under way was
        # forced by the RSSI stage (gbplanner/rssi_release_abort, patches/after_cute/rssi_release.patch)
        self.rssi_release_restart = (CoopAssignRestart() if rospy.get_param('~restart_on_rssi_release', False)
                                     else None)
        if self.rssi_release_restart is not None:
            rospy.Subscriber('gbplanner/rssi_release_abort', String, self.on_rssi_release_abort, queue_size=2)
        if self.verification is not None:
            self.feedback_pub = rospy.Publisher(ns + '/merge_verification/feedback', String, queue_size=5)
            rospy.Subscriber(ns + '/merge_verification/active', Bool, self.on_verification_active, queue_size=1)
            rospy.Subscriber(ns + '/merge_verification/goal', PointStamped, self.on_verification_goal, queue_size=5)
            rospy.Subscriber(ns + '/merge_verification/path', Path, self.on_verification_path, queue_size=1)
        self.event('bridge_started', aerial=True, hop_m=self.hop, min_agl=self.min_agl, max_agl=self.max_agl,
                   wait_for_start=self.wait_for_start, ground_cap=self.ground_cap,
                   measurable_agl=round(self.measurable_agl, 2), cap_agl=round(self.cap_agl, 2),
                   ground_cap_stale=self.ground_cap_stale,
                   start_forward_m=self.start_forward)
        if self.continuous:
            self.event('flight_mode', mode='continuous', chord_tolerance_m=self.chord_tolerance,
                       retarget_dist_m=round(self.retarget_dist, 3), backend_max_speed=speed,
                       backend_max_acceleration=acc, backend_retarget_lead_s=lead)
        rospy.Timer(rospy.Duration(1.0 / rate), self.tick)

    # ---------------------------------------------------------------- inputs
    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        stamp = msg.header.stamp
        with self.lock:
            self.pose, self.pose_stamp = (p.x, p.y, p.z, yaw_of(q)), stamp
            if self.own_way is not None:
                self.own_way.add(self.pose)
            if self.first_odom is None:
                self.first_odom = stamp
            relay = self.last_relay is None or stamp < self.last_relay or \
                (stamp - self.last_relay).to_sec() >= self.odom_period
            if relay:
                self.last_relay = stamp
        if relay:
            self.odom_pub.publish(msg)

    def on_aerial_status(self, msg):
        self.status, self.nearby_ground = msg, msg.nearby_ground
        if msg.ground_known and math.isfinite(msg.ground_height) and not msg.over_top:   # the roof of a car is no ground
            self.last_ground = (msg.body_position.x, msg.body_position.y, msg.ground_height)
            self.last_ground_at = msg.header.stamp

    def on_aerial_event(self, msg):
        """The backend's refusals, for the log (the bridge itself decides from the status)."""
        try:
            row = json.loads(msg.data)
        except ValueError:
            return
        if row.get('event') in ('goal_rejected', 'replan_required') and self.event_lines < 2000:
            self.event_lines += 1
            self.event('backend_' + row['event'], reason=row.get('reason'), goal_id=row.get('goal_id'),
                       goal_seq=self.goal_seq)

    def on_stuck(self, msg):
        self.stuck, self.stuck_logged = bool(msg.data), None

    def on_final_stop(self, msg):
        self.final_stop = msg.data != 0
        if not self.final_stop:
            self.final_stop_since = None
        elif self.final_stop_since is None:
            self.final_stop_since = rospy.Time.now()

    def on_rf_hold(self, msg):
        self.rf_hold = bool(msg.data)

    def on_coop_assigned(self, msg):
        with self.lock:
            self.coop_restart.assigned(msg.data)

    def on_rssi_release_abort(self, msg):
        with self.lock:
            self.rssi_release_restart.assigned(msg.data)   # the JSON line carries its stamp: every request is new

    def on_retreat(self, msg):
        if all(math.isfinite(v) for v in (msg.point.x, msg.point.y, msg.point.z)):
            self.retreat = (msg.point.x, msg.point.y, msg.point.z, rospy.Time.now())

    def on_verification_active(self, msg):
        with self.lock:
            self.verification.set_active(msg.data)

    def on_verification_goal(self, msg):
        p = msg.point
        if msg.header.frame_id.lstrip('/') == self.frame.lstrip('/') and all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            with self.lock:
                self.verification.set_goal(p.x, p.y, p.z, rospy.get_time())

    def densify(self, pts):
        """Points path_step_m apart on the polyline pts, and the arc length at each."""
        dense = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            steps = max(1, int(math.ceil(math.dist(a, b) / self.path_step)))
            dense.extend(tuple(a[k] + (b[k] - a[k]) * i / steps for k in range(3)) for i in range(1, steps + 1))
        cum = [0.0]
        for a, b in zip(dense[:-1], dense[1:]):
            cum.append(cum[-1] + math.dist(a, b))
        return dense, cum

    def on_verification_path(self, msg):
        """The server's path of the present leg (the way to the stretch and the stretch on the other robot's
        track, or the way back). Only x and y are used: the heights are those of the robots that drove it."""
        pts = []
        for pose in msg.poses:
            p = pose.pose.position
            if all(math.isfinite(v) for v in (p.x, p.y)) and (not pts or math.dist(pts[-1], (p.x, p.y, 0.0)) > 0.01):
                pts.append((p.x, p.y, 0.0))
        if msg.header.frame_id.lstrip('/') != self.frame.lstrip('/') or len(pts) < 2:
            return
        dense, cum = self.densify(pts)
        with self.lock:
            self.verify_track = (dense, cum)
            self.verify_index, self.verify_goal_index, self.verify_joined = 0, None, False
        self.event('merge_verification_path', points=len(pts), length_m=round(cum[-1], 2),
                   first=[round(v, 2) for v in pts[0][:2]], last=[round(v, 2) for v in pts[-1][:2]])

    def on_start(self, msg):
        if msg.data:
            self.held_since = None
        elif self.held_since is None:
            self.held_since = rospy.Time.now()
        if msg.data and not self.released:
            self.released = True
            self.event('released_by_controller')

    def on_status(self, msg):
        if self.planner_ok != msg.data:
            self.event('planner_status', ok=bool(msg.data))
        self.planner_ok = bool(msg.data)
        self.failed_at = None if msg.data else rospy.Time.now()

    def on_rssi_guidance_active(self, msg):
        self.rssi_guidance_active = bool(msg.data)

    def on_rssi_nominal_waypoint(self, msg):
        self.rssi_nominal = msg
        self.rssi_nominal_stamp = rospy.Time.now()

    def on_cbba_enabled(self, msg):
        self.cbba_enabled = bool(msg.data)

    def on_trajectory(self, msg):
        pts = []
        for point in msg.points:
            if not point.transforms:
                continue
            t = point.transforms[0].translation
            if all(math.isfinite(v) for v in (t.x, t.y, t.z)):
                pts.append((t.x, t.y, t.z))
        if not pts:
            return
        dense = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            steps = max(1, int(math.ceil(math.dist(a, b) / self.path_step)))
            dense.extend(tuple(a[k] + (b[k] - a[k]) * i / steps for k in range(3)) for i in range(1, steps + 1))
        vertices, pts = len(pts), dense
        cum = [0.0]
        for a, b in zip(pts[:-1], pts[1:]):
            cum.append(cum[-1] + math.dist(a, b))
        now = rospy.Time.now()
        if cum[-1] < 0.05:
            # PCI's hold at the present position (sent on its stop service): nothing to follow.
            with self.lock:
                self.path, self.cum, self.idx = [], [], 0
            self.event('hold_path', at=[round(v, 2) for v in pts[0]])
            return
        with self.lock:
            self.path, self.cum, self.idx = pts, cum, 0
            self.path_seq += 1
            self.path_at = now
            self.last_activity = now
            self.failed_at = None
            self.no_goal_since = self.end_since = None
            seq = self.path_seq
        self.event('path', path_seq=seq, points=len(pts), vertices=vertices, length_m=round(cum[-1], 2),
                   first=[round(v, 2) for v in pts[0]], last=[round(v, 2) for v in pts[-1]],
                   z_min=round(min(p[2] for p in pts), 2), z_max=round(max(p[2] for p in pts), 2))

    # ---------------------------------------------------------------- output
    def event(self, name, **fields):
        if self.log is None:
            return
        row = {'event': name, 'robot': self.robot, 'sim_s': round(rospy.get_time(), 3)}
        row.update(fields)
        try:
            self.log.write(json.dumps(row) + '\n')
        except (OSError, ValueError):
            pass

    def call(self, proxy, name):
        try:
            proxy.wait_for_service(timeout=0.5)
            result = proxy()
            self.event('service', service=name, success=bool(result.success), message=result.message)
            return bool(result.success)
        except (rospy.ROSException, rospy.ServiceException) as error:
            self.event('service', service=name, success=False, message=str(error))
            return False

    def start_planner(self, now):
        """Request automatic planning; retried every 5 s until PCI accepts it."""
        if self.next_call is not None and now < self.next_call:
            return
        self.next_call = now + rospy.Duration(5.0)
        if self.call(self.auto_srv, 'automatic_planning'):
            self.started = True
            self.last_activity = now
            rospy.loginfo('%s: GBPlanner (aerial) automatic planning started', self.robot)

    def restart_planner(self, why):
        """Stop PCI and ask for automatic planning again 1 s after the stop call has returned (ground bridge)."""
        self.stats['restarts'] += 1
        self.event('planner_restart', why=why, path_seq=self.path_seq, stats=dict(self.stats))
        self.call(self.stop_srv, 'stop')
        with self.lock:
            self.path, self.cum, self.idx = [], [], 0
        self.goal = None
        self.no_goal_since = self.end_since = None
        self.started, self.next_call = False, rospy.Time.now() + rospy.Duration(1.0)

    def ready_to_fly(self, now):
        """Airborne and ready: fresh backend status, its map ready and the body in observed free space."""
        status = self.status
        if status is None or (now - status.header.stamp).to_sec() > 2.0:
            return False
        if not status.map_ready or not (status.body_state == FREE or self.only_height_wrong(status)):
            return False
        if not self.airborne:
            self.airborne = True
            self.event('airborne_ready', state=status.state, ground_known=bool(status.ground_known),
                       agl=round(status.agl, 2) if status.ground_known and math.isfinite(status.agl) else None,
                       body=[round(status.body_position.x, 2), round(status.body_position.y, 2),
                             round(status.body_position.z, 2)])
        return True

    def only_height_wrong(self, status):
        """The body volume is free and only its height is outside the backend's range (SKID_DRONE_NEARBY_GROUND=on)."""
        return self.nearby_ground and status.body_state == AGL_INVALID and status.body_volume_state == FREE

    def goal_heights(self, c, k, answer, now):
        """SKID_DRONE_NEARBY_GROUND: the heights to try for a goal at candidate c (number k of the backend's answer), the best
        one first, each with whether the space below it must be observed free.

        The backend gives the range of body heights at each place: min_agl .. max_agl above the nearby ground, and min_agl
        above a top that stands on it. A goal keeps agl_margin_m to both ends (over a surface nobody has measured
        unknown_ground_margin_m more to the lower one), and ground_cap counts from the nearby ground too, so that the drone comes
        down again behind an object. Where that place is not free, the exception of ground_cap_stale lifts the cap up
        to max_agl, no farther. An object that is seen from the side only has no measured top, so such a goal needs
        min_agl observed free below it; if the planner's height has not, the highest one is tried."""
        margin, heights = self.agl_margin, []
        if answer.range_known[k]:
            lowest, highest = answer.lowest_body_height[k], answer.highest_body_height[k]
            low, high = lowest + margin, highest - margin
            if not answer.surface_measured[k]:
                low += self.unknown_ground_margin
            if low > high:                      # a high top leaves less than the margins: the middle of what is left
                low = high = 0.5 * (lowest + highest)
            if lowest <= highest:               # else no height is allowed over this top
                cap = max(low, min(high, answer.range_ground[k] + self.cap_agl - margin))
                heights.append((min(max(c[2], low), cap), False))
                if cap < high and self.cap_stale(c, now):
                    heights += [(z, True) for z in (min(max(c[2], low), high), high) if z > cap + 0.02]
        else:
            # No ground is known within 6 m of it: the ground last measured under the body stands in, as without the switch.
            low, high, ground = -math.inf, math.inf, self.last_ground
            if ground is not None:
                capped = self.ground_cap and not self.cap_stale(c, now)
                near = math.hypot(c[0] - ground[0], c[1] - ground[1]) <= self.unknown_ground_range
                if self.height_floor and (capped or near):
                    low = ground[2] + self.min_agl + margin + self.unknown_ground_margin
                if capped:
                    high = max(low, ground[2] + self.cap_agl - margin)
            heights.append((min(max(c[2], low), high), False))
        if answer.height_exception:             # outside the range, and neither a climb nor a descent is free: out at this height
            heights.append((answer.current_body_height, False))
        return heights

    def flyable_in_range(self, candidates, answer, now):
        """flyable() with SKID_DRONE_NEARBY_GROUND=on: the first candidate, at the first of its goal_heights(), that is free."""
        places = [(k, z, below) for k, c in enumerate(candidates) for z, below in self.goal_heights(c, k, answer, now)]
        tried = []
        if places:
            try:
                there = self.state_srv(header=rospy.Header(frame_id=self.frame, stamp=now), snapshot_id=answer.snapshot_id,
                                       positions=[Point(candidates[k][0], candidates[k][1], z) for k, z, _ in places])
            except (rospy.ROSException, rospy.ServiceException) as error:
                self.event('query_state_failed', message=str(error))
                return None, 'query_failed'
            if not there.snapshot_valid or len(there.state) != len(places):
                return None, 'no_snapshot'
            for (k, z, below), state, free_below in zip(places, there.state, there.free_below):
                if state == FREE and (free_below or not below):
                    c = candidates[k]
                    moved = abs(z - c[2]) > 0.02 or answer.state[k] != FREE
                    why = 'free_over_object' if below else 'free_after_height_move' if moved else 'free'
                    return ((c[0], c[1], z) if moved else c, k, moved), why
                tried.append('%d:%.2f:%s' % (k, z, 'not_free_below' if state == FREE else int(state)))
        return None, 'states=' + ','.join(str(int(s)) for s in answer.state) + ';tried=' + ','.join(tried)

    @staticmethod
    def without_heights(why):
        """The reason of flyable() without the heights that were tried. They move with the drone; a record that is written when its reason
        changes would be written at every small movement."""
        return re.sub(r';tried=[^;]*', '', why)

    def flyable(self, candidates):
        """The first candidate (farthest first) whose body volume the backend has observed free inside its height
        band; a candidate outside the band over measured ground is first moved into it. None: no such point."""
        request_points = [Point(*c) for c in candidates]
        try:
            self.state_srv.wait_for_service(timeout=0.5)
            answer = self.state_srv(header=rospy.Header(frame_id=self.frame, stamp=rospy.Time.now()),
                                    snapshot_id=0, positions=request_points)
        except (rospy.ROSException, rospy.ServiceException) as error:
            self.event('query_state_failed', message=str(error))
            return None, 'query_failed'
        if not answer.snapshot_valid or len(answer.state) != len(candidates):
            return None, 'no_snapshot'
        now = rospy.Time.now()
        if self.nearby_ground:
            return self.flyable_in_range(candidates, answer, now)
        moved, raised, unmeasured, capped = {}, set(), set(), set()
        for i, c in enumerate(candidates):
            known = answer.ground_known[i] and math.isfinite(answer.ground_height[i])
            if answer.state[i] == AGL_INVALID and known:
                low = answer.ground_height[i] + self.min_agl + self.agl_margin
                high = answer.ground_height[i] + self.cap_agl - self.agl_margin
                z = min(max(c[2], low), high)
                if abs(z - c[2]) > 0.02:
                    moved[i] = (c[0], c[1], z)
            elif self.ground_cap and not (not known and self.cap_stale(c, now)) and (
                    answer.state[i] == FREE or (answer.state[i] == AGL_INVALID and not known)):
                # band top = measurable AGL over measured ground; over unmeasured ground the ground last measured
                # under the body stands in (no +5 m per goal over unknown ground; a goal the backend refuses as
                # more than 5 m above the body over unknown ground is brought down the same way)
                ground = answer.ground_height[i] if known else (self.last_ground[2] if self.last_ground else None)
                if ground is not None:
                    low = ground + self.min_agl + self.agl_margin if (known or self.height_floor) else -math.inf
                    if not known and self.height_floor:
                        low += self.unknown_ground_margin
                    high = ground + self.cap_agl - self.agl_margin
                    z = min(max(c[2], low), max(low, high))
                    if abs(z - c[2]) > 0.02:
                        moved[i] = (c[0], c[1], z)
                        (capped if z < c[2] else raised).add(i)
                        if not known:
                            unmeasured.add(i)
            elif self.height_floor and answer.state[i] == FREE:
                low, ground = None, self.last_ground
                if answer.ground_known[i] and math.isfinite(answer.ground_height[i]):
                    low = answer.ground_height[i] + self.min_agl + self.agl_margin
                elif ground is not None and math.hypot(c[0] - ground[0], c[1] - ground[1]) <= self.unknown_ground_range:
                    low = ground[2] + self.min_agl + self.agl_margin + self.unknown_ground_margin
                    unmeasured.add(i)
                if low is not None and c[2] < low - 0.02:
                    moved[i] = (c[0], c[1], low)
                    raised.add(i)
        moved_state = {}
        if moved:
            order = sorted(moved)
            try:
                answer2 = self.state_srv(header=rospy.Header(frame_id=self.frame, stamp=rospy.Time.now()),
                                         snapshot_id=answer.snapshot_id, positions=[Point(*moved[i]) for i in order])
            except (rospy.ROSException, rospy.ServiceException) as error:
                self.event('query_state_failed', message=str(error))
                return None, 'query_failed'
            if answer2.snapshot_valid and len(answer2.state) == len(order):
                moved_state = {i: answer2.state[k] for k, i in enumerate(order)}
        for i, c in enumerate(candidates):          # farthest first
            if i in capped:
                if moved_state.get(i) == FREE:
                    return (moved[i], i, True), 'free_below_height_cap'
                continue            # above the measurable band and no free place below it: not this one
            if i in raised:
                if moved_state.get(i) == FREE:
                    return (moved[i], i, True), 'free_above_height_floor'
                if i in unmeasured:
                    continue        # low over ground nobody has measured, and no free place above it: not this one
            if answer.state[i] == FREE:
                return (c, i, False), 'free'
            if moved_state.get(i) == FREE:
                return (moved[i], i, True), 'free_after_height_move'
        return None, 'states=' + ','.join(str(int(s)) for s in answer.state)

    def cap_stale(self, goal, now):
        """ground_cap_stale: the ground last measured under the body is too old or too far from this goal to cap it
        (logged, at most once per 2 s, when the cap would have lowered the goal)."""
        if not self.ground_cap_stale or self.last_ground is None:
            return False
        age = (now - self.last_ground_at).to_sec() if self.last_ground_at is not None else None
        distance = math.hypot(goal[0] - self.last_ground[0], goal[1] - self.last_ground[1])
        if not last_ground_stale(age, distance, self.ground_cap_stale_age, self.ground_cap_stale_range):
            return False
        top = self.last_ground[2] + self.cap_agl - self.agl_margin
        if goal[2] > top + 0.02 and (self.stale_logged is None or (now - self.stale_logged).to_sec() >= 2.0):
            self.stale_logged = now
            self.event('ground_cap_stale', goal=[round(v, 3) for v in goal], cap_top=round(top, 3),
                       last_ground=round(self.last_ground[2], 3),
                       last_ground_age_s=round(age, 1) if age is not None else None,
                       last_ground_distance_m=round(distance, 2))
        return True

    def note_start_blocked(self, now):
        """The planner is not started while the backend's body state is not FREE (ready_to_fly). After a planner
        restart that holds for as long as the state does (a body at rest below the height band: every start refused,
        A recorded run from 530.8 s), and nothing else is logged meanwhile: one line per 10 s."""
        status = self.status
        if status is None or (now - status.header.stamp).to_sec() > 2.0 or not status.map_ready:
            return
        if status.body_state == FREE:
            return
        if self.start_blocked_logged is not None and (now - self.start_blocked_logged).to_sec() < 10.0:
            return
        self.start_blocked_logged = now
        self.log_start_blocked(status)

    def note_stuck(self, now):
        """While the drone is stuck its start is refused all the time: a line at once and every 5 s, whatever the planner does."""
        if self.stuck_logged is None or (now - self.stuck_logged).to_sec() >= 5.0:
            self.stuck_logged = now
            if self.status is not None:
                self.log_start_blocked(self.status, stuck=True)

    def log_start_blocked(self, status, **more):
        known = bool(status.ground_known) and math.isfinite(status.agl)
        self.event('start_blocked_body_state', body_state=int(status.body_state), backend=status.state,
                   backend_reason=status.reason, ground_known=bool(status.ground_known),
                   agl=round(status.agl, 3) if known else None, min_agl=self.min_agl,
                   body=[round(status.body_position.x, 2), round(status.body_position.y, 2),
                         round(status.body_position.z, 2)], **more)

    def straight_end(self, seq, path, base):
        """flight_mode continuous: index of the last path point up to which the path is straight seen from
        path[base]: no bend between leaves the chord by more than chord_tolerance_m."""
        if self.corners[0] != seq or len(path) != self.corners[2]:
            bends = []
            for i in range(1, len(path) - 1):
                a, b, c = path[i - 1], path[i], path[i + 1]
                u, v = [b[k] - a[k] for k in range(3)], [c[k] - b[k] for k in range(3)]
                nu, nv = math.sqrt(sum(x * x for x in u)), math.sqrt(sum(x * x for x in v))
                if nu > 1e-9 and nv > 1e-9 and sum(x * y for x, y in zip(u, v)) / (nu * nv) < 1.0 - 1e-6:
                    bends.append(i)
            self.corners = (seq, bends, len(path))
        bends = [i for i in self.corners[1] if i > base]
        a, end = path[base], base
        for j in range(base + 1, len(path)):
            b = path[j]
            ab = [b[k] - a[k] for k in range(3)]
            n2 = sum(x * x for x in ab)
            for i in bends:
                if i >= j:
                    break
                ap = [path[i][k] - a[k] for k in range(3)]
                t = min(1.0, max(0.0, sum(x * y for x, y in zip(ap, ab)) / n2)) if n2 > 1e-12 else 0.0
                if math.sqrt(sum((ap[k] - t * ab[k]) ** 2 for k in range(3))) > self.chord_tolerance:
                    return end
            end = j
        return end

    def next_stretch(self, now, pose, seq, path, cum, status):
        """flight_mode continuous, while the backend flies: the goal after the present one is sent before the
        braking for the present one starts, or at once when a new path has come. The backend takes it in flight
        (its retargetGoal) or keeps its trajectory, which ends at rest at the present goal."""
        flown = (status.requested_goal.x, status.requested_goal.y, status.requested_goal.z)
        if math.dist(flown, self.goal) > 0.2:
            # The backend still flies to the goal before this one: the hand-over is being planned, or it was
            # refused. The goal is repeated; after the arrival at the old goal it is taken as a goal from rest.
            self.goal_at = now
            return
        if self.retarget_at is not None and now >= self.retarget_at and \
                (now - self.retarget_at).to_sec() < self.retarget_wait:
            return
        if seq != self.goal_path_seq:
            base = min(range(min(len(path), self.search_points)), key=lambda i: math.dist(path[i], pose[:3]))
            why = 'new_path'
        elif self.goal_index is not None and self.goal_index < len(path) - 1 and \
                math.dist(self.goal, pose[:3]) <= self.retarget_dist:
            base, why = self.goal_index, 'next_stretch'
        else:
            return
        remaining = cum[-1] - cum[base]
        if remaining < self.arrive:
            return
        hop = max(cum[self.straight_end(seq, path, base)] - cum[base], min(self.min_hop, remaining))
        candidates, indices = [], []
        while hop >= min(self.min_hop, remaining) - 1e-6 and len(candidates) < 4:
            goal_index = len(path) - 1
            for i in range(base, len(path)):
                if cum[i] - cum[base] >= hop:
                    goal_index = i
                    break
            if goal_index not in indices:
                indices.append(goal_index)
                candidates.append(path[goal_index])
            hop *= 0.5
        self.retarget_at = now
        choice, why_not = self.flyable(candidates)
        if choice is None:
            self.event('no_next_stretch', why=why_not, reason=why, path_seq=seq, pose=[round(v, 3) for v in pose])
            return
        goal, rank, moved = choice
        if seq != self.goal_path_seq:
            with self.lock:
                if seq == self.path_seq:
                    self.idx = base
        if math.dist(goal, self.goal) < 0.2:
            # The new path has the flown goal as the end of its first stretch: nothing to hand over.
            self.goal_path_seq, self.goal_index = seq, indices[rank]
            self.goal_is_end = indices[rank] == len(path) - 1
            return
        self.goal, self.goal_at = goal, now
        self.goal_seq += 1
        self.goal_index = indices[rank]
        self.goal_is_end = indices[rank] == len(path) - 1
        self.goal_path_seq = seq
        self.stats['goals'] += 1
        self.stats['handed_over_in_flight'] += 1
        self.stats['height_moved'] += int(moved)
        self.stats['shortened'] += int(rank > 0)
        self.event('goal', goal_seq=self.goal_seq, wp=[round(v, 3) for v in goal], pose=[round(v, 3) for v in pose],
                   path_seq=seq, path_idx=base, in_flight=why, to_flown_goal_m=round(math.dist(flown, pose[:3]), 2),
                   hop_m=round(math.dist(goal, pose[:3]), 2), is_end=self.goal_is_end, height_moved=bool(moved),
                   shortened=rank)

    def publish_goal(self, now, goal):
        out = PointStamped()
        out.header.stamp, out.header.frame_id = now, self.frame
        out.point.x, out.point.y, out.point.z = goal
        self.waypoint_pub.publish(out)

    def tick(self, _event):
        try:
            self.step()
        except Exception as error:   # a timer thread that raises would end the waypoints silently
            rospy.logerr_throttle(5.0, 'gbplanner aerial bridge: %s' % error)

    def step(self):
        now = rospy.Time.now()
        if self.stuck:
            self.note_stuck(now)
        with self.lock:
            pose, stamp, first = self.pose, self.pose_stamp, self.first_odom
            path, cum, idx, seq = self.path, self.cum, self.idx, self.path_seq
        if pose is None or now < stamp or (now - stamp).to_sec() > 1.0:
            return   # no fresh body odometry: publish nothing, the backend holds the hover
        if not self.started:
            if self.released and (now - first).to_sec() >= self.start_delay and self.ready_to_fly(now):
                # Give the fixed RF anchor one short pose/RSSI baseline before
                # starting GBPlanner. Pre-fusion remains rendezvous-only; the
                # normal planner is not started during this excitation hop.
                if not self.bootstrap_done:
                    if self.bootstrap_origin is None:
                        self.bootstrap_origin = pose
                        yaw = pose[3]
                        self.bootstrap_goal = (pose[0] + self.start_forward * math.cos(yaw),
                                               pose[1] + self.start_forward * math.sin(yaw), pose[2])
                        self.bootstrap_deadline = now + rospy.Duration(self.start_forward_timeout)
                        self.event('rssi_bootstrap_start', target=[round(v, 3) for v in self.bootstrap_goal],
                                   pose=[round(v, 3) for v in pose])
                    moved = math.dist(pose[:3], self.bootstrap_origin[:3])
                    timed_out = self.bootstrap_deadline is not None and now > self.bootstrap_deadline
                    if moved >= max(0.5, self.start_forward - 0.3) or timed_out:
                        self.bootstrap_done = True
                        self.event('rssi_bootstrap_done', moved_m=round(moved, 2), timed_out=bool(timed_out))
                        self.bootstrap_goal = None
                    else:
                        choice, why = self.flyable([self.bootstrap_goal])
                        if choice is not None:
                            self.publish_goal(now, choice[0])
                        else:
                            self.event('rssi_bootstrap_wait', why=why)
                    return
                if self.rssi_probe is not False and self.rssi_probe_sweep > 0.0 and not self.cbba_enabled:
                    if self.rssi_probe is None:
                        ox, oy, oz, yaw = pose
                        targets = []
                        for k in range(4):
                            angle = yaw + k * (math.pi / 2.0)
                            targets.append((ox + self.rssi_probe_sweep * math.cos(angle),
                                            oy + self.rssi_probe_sweep * math.sin(angle), oz))
                        self.rssi_probe = ((ox, oy, oz), targets, 0,
                                           now + rospy.Duration(self.rssi_probe_timeout))
                        self.event('rssi_probe_sweep_start', radius_m=round(self.rssi_probe_sweep, 2),
                                   origin=[round(v, 3) for v in (ox, oy, oz)])
                    origin, targets, index, deadline = self.rssi_probe
                    target = targets[index]
                    reached = math.dist(pose[:3], target) <= max(0.35, self.rssi_probe_sweep * 0.25)
                    if reached or now > deadline:
                        timed_out = bool(now > deadline)
                        index += 1
                        if index >= len(targets):
                            self.rssi_probe = False
                            self.event('rssi_probe_sweep_done', samples=len(targets), timed_out=timed_out)
                            return
                        deadline = now + rospy.Duration(self.rssi_probe_timeout)
                        self.rssi_probe = (origin, targets, index, deadline)
                        self.event('rssi_probe_sample', index=index, timed_out=timed_out,
                                   target=[round(v, 3) for v in targets[index]])
                        target = targets[index]
                    choice, why = self.flyable([target])
                    if choice is not None:
                        self.publish_goal(now, choice[0])
                    else:
                        self.event('rssi_probe_wait', why=why)
                    return
                # Keep native GBPlanner active during RSSI gathering.  Its
                # local viewpoint choices feed the RSSI gradient estimator;
                # only CBBA is gated until accepted fusion.
                self.start_planner(now)
            elif self.released and (now - first).to_sec() >= self.start_delay and not self.stuck:
                self.note_start_blocked(now)
            return
        if self.coop_restart is not None:
            retreat = self.retreat
            with self.lock:
                blocked = self.rf_hold or (self.verification is not None and self.verification.active) or (
                    retreat is not None and (now - retreat[3]).to_sec() <= 1.0)
                due = self.coop_restart.due(now.to_sec(), blocked)
            if due:
                self.event('coop_assigned_restart', key=self.coop_restart.last_key)
                if self.rssi_release_restart is not None:
                    self.rssi_release_restart.pending = False   # this restart serves the release too
                self.restart_planner('coop_assigned')
                return
        if self.rssi_release_restart is not None:
            retreat = self.retreat
            with self.lock:
                blocked = self.rf_hold or (self.verification is not None and self.verification.active) or (
                    retreat is not None and (now - retreat[3]).to_sec() <= 1.0)
                due = self.rssi_release_restart.due(now.to_sec(), blocked)
            if due:
                self.event('rssi_release_restart', request=self.rssi_release_restart.last_key)
                if self.coop_restart is not None:
                    self.coop_restart.pending = False
                self.restart_planner('rssi_release')
                return
        if self.height_floor and self.status is not None:
            # A record of the one state the bridge cannot leave: at rest below the height band, where the backend
            # refuses every start (its own way out is reserved to TARE's "no observed route" hover).
            below = self.status.body_state == AGL_INVALID and self.status.state != 'FLYING'
            if below and not self.below_band:
                agl = self.status.agl
                self.event('body_below_height_band', pose=[round(v, 3) for v in pose], min_agl=self.min_agl,
                           agl=round(agl, 3) if self.status.ground_known and math.isfinite(agl) else None)
            self.below_band = below
        # Active merge verification: the merge server sends this drone along another robot's track. As the hold
        # below, with the server's path in the place of the hover: PCI is stopped. final_stop is not touched.
        if self.verification is not None and self.follow_verification(now, pose):
            return
        held_since = self.held_since
        if self.stop_when_held:
            # Held: the backend hovers on final_stop, or the controller has ended the robot's task. Single cycles
            # are ignored (start_exploration drops for one cycle when a pose arrives late).
            stop_since = self.final_stop_since
            rf_hold = self.rf_hold
            held = rf_hold or (stop_since is not None and (now - stop_since).to_sec() > 2.0) or \
                (held_since is not None and (now - held_since).to_sec() > 2.0)
            if held and not self.held_stopped:
                # Hold = hover: no path may wait behind it. PCI is stopped and its path dropped.
                self.held_stopped = True
                self.call(self.stop_srv, 'stop')
                with self.lock:
                    self.path, self.cum, self.idx = [], [], 0
                self.goal = None
                self.event('planner_stopped_on_hold', pose=[round(v, 3) for v in pose],
                           final_stop=bool(self.final_stop), controller_hold=held_since is not None,
                           rf_arrival_hold=rf_hold)
            if self.held_stopped:
                if stop_since is None and held_since is None and not rf_hold:
                    # Released again (the signal fell below the hold level): plan again from here.
                    self.held_stopped, self.started = False, False
                    self.next_call = now + rospy.Duration(1.0)
                    self.event('planner_restart_after_hold', pose=[round(v, 3) for v in pose])
                self.last_activity, self.failed_at = now, None
                self.no_goal_since = self.end_since = None
                return
        retreat = self.retreat
        if retreat is not None and (now - retreat[3]).to_sec() <= 1.0 and not self.final_stop:
            self.fly_retreat(now, pose, retreat[:3])
            return
        if self.retreating:
            self.retreating = False
            self.goal = None
            self.event('rf_arrival_retreat_done', pose=[round(v, 3) for v in pose])
        if held_since is not None and (now - held_since).to_sec() > 2.0:
            if self.last_activity is not None and (now - self.last_activity).to_sec() > 1.0 and self.hold_events < 20:
                self.hold_events += 1
                self.event('held_by_controller', since_s=round(held_since.to_sec(), 1))
            self.last_activity, self.failed_at = now, None
            self.no_goal_since = self.end_since = None
        failed_at = self.failed_at
        if failed_at is not None and (now - failed_at).to_sec() > self.retry_s:
            self.event('planner_retry', after_s=round((now - failed_at).to_sec(), 1), path_seq=seq)
            self.failed_at, self.last_activity = None, now
            self.restart_planner('planner_failed')
            return
        if self.motion_ref is None or math.dist(pose[:3], self.motion_ref[:3]) > 0.3:
            self.motion_ref = pose
            self.last_activity = now
        if self.last_activity is not None and (now - self.last_activity).to_sec() > self.stall_s:
            self.event('stalled', idle_s=round((now - self.last_activity).to_sec(), 1), path_seq=seq,
                       backend=self.status.state if self.status else None,
                       backend_reason=self.status.reason if self.status else None)
            self.last_activity = now
            self.restart_planner('stalled')
            return
        if not path:
            return
        status = self.status
        if self.final_stop:
            # Held from outside (/<robot>/final_stop not 0: the stop arbitration, an RF arrival): the backend
            # hovers and takes no goal. Nothing is sent and nothing counts as a failure of the path until it is
            # released. (The backend's status keeps "HOLD external_stop_hover" after a release until its next
            # flight, so the topic itself is read.)
            if not self.backend_held:
                self.backend_held = True
                self.event('held_by_backend', pose=[round(v, 3) for v in pose], path_seq=seq)
            self.last_activity = now
            self.no_goal_since = self.end_since = None
            self.goal = None
            return
        if self.backend_held:
            self.backend_held = False
            self.event('released_by_backend', path_seq=seq)
        flying = status is not None and status.state == 'FLYING' and (now - status.header.stamp).to_sec() < 2.0
        if self.goal is not None and (flying or (now - self.goal_at).to_sec() < self.goal_settle):
            # The backend flies to one goal and ignores other waypoints meanwhile; the same goal is repeated
            # (TARE does the same) so that a goal that arrived while the backend was held is taken up.
            if self.continuous and flying:
                self.resume_since = None
                self.next_stretch(now, pose, seq, path, cum, status)
            self.publish_goal(now, self.goal)
            self.log_waypoint(now, pose, seq, idx, path, cum, flying)
            return
        # Not flying: the nearest path point at or after the last one (never backwards), in 3D.
        best, best_d = idx, float('inf')
        for i in range(idx, min(len(path), idx + self.search_points)):
            d = math.dist(path[i], pose[:3])
            if d < best_d:
                best, best_d = i, d
        with self.lock:
            if seq == self.path_seq:
                self.idx = best
        remaining = cum[-1] - cum[best]
        at_end = remaining < self.arrive or (self.goal_is_end and self.goal_path_seq == seq and
                                             self.goal is not None and math.dist(self.goal, pose[:3]) < self.arrive)
        if at_end:
            # PCI asks for the next path when the body is within path_end_dist_thr of the end of this one. If the
            # goal was moved in height it may not see that: give the path back after end_wait_s.
            if self.end_since is None:
                self.end_since = now
                self.event('path_end', path_seq=seq, pose=[round(v, 3) for v in pose],
                           end=[round(v, 3) for v in path[-1]])
            elif (now - self.end_since).to_sec() > self.end_wait:
                self.restart_planner('no_new_path_at_end')
            return
        # Candidates: hop_m ahead on the path, then nearer points; never nearer than min_hop_m.
        candidates, indices = [], []
        hop = remaining if remaining <= 1.5 * self.hop else self.hop   # no short last hop
        if self.continuous:
            # the straight stretch ahead instead of hop_m
            hop = max(cum[self.straight_end(seq, path, best)] - cum[best], min(self.min_hop, remaining))
        while hop >= min(self.min_hop, remaining) - 1e-6:
            goal_index = len(path) - 1
            for i in range(best, len(path)):
                if cum[i] - cum[best] >= hop:
                    goal_index = i
                    break
            if goal_index not in indices:
                indices.append(goal_index)
                candidates.append(path[goal_index])
            hop *= 0.5
            if len(candidates) >= 4:
                break
        choice, why = self.flyable(candidates)
        if choice is None:
            if self.no_goal_since is None:
                self.no_goal_since = now
                self.stats['no_flyable_point'] += 1
                self.event('no_flyable_point', why=why, path_seq=seq, pose=[round(v, 3) for v in pose],
                           candidates=[[round(v, 2) for v in c] for c in candidates])
            elif (now - self.no_goal_since).to_sec() > self.reject_restart:
                self.restart_planner('no_flyable_point')
            return
        self.no_goal_since = None
        goal, rank, moved = choice
        if self.goal is not None and self.goal_path_seq == seq and math.dist(goal, self.goal) < 0.2 and \
                math.dist(goal, pose[:3]) > self.arrive:
            if self.continuous and status is not None and status.reason in self.interrupted:
                # The backend stopped for a reason that is not the goal: the same goal again. If it is not flown
                # for reject_restart_s the path is given back to the planner as below.
                if self.resume_since is None:
                    self.resume_since = now
                    self.stats['resumed'] += 1
                    self.event('goal_resumed', goal=[round(v, 3) for v in goal], backend_reason=status.reason,
                               path_seq=seq, pose=[round(v, 3) for v in pose])
                if (now - self.resume_since).to_sec() <= self.reject_restart:
                    self.goal_at = now
                    self.publish_goal(now, self.goal)
                    self.log_waypoint(now, pose, seq, idx, path, cum, flying)
                    return
                self.resume_since = None
            # The same goal again although the backend is not flying to it: it refused the route or the trajectory.
            if self.no_goal_since is None:
                self.no_goal_since = now
            self.event('goal_not_flown', goal=[round(v, 3) for v in goal], backend=status.state if status else None,
                       backend_reason=status.reason if status else None, path_seq=seq)
            if rank + 1 < len(candidates):
                retry, why = self.flyable(candidates[rank + 1:])
                if retry is not None:
                    goal, moved = retry[0], retry[2]
                    rank += 1 + retry[1]
                else:
                    self.restart_planner('goal_not_flown')
                    return
            else:
                self.restart_planner('goal_not_flown')
                return
        self.goal, self.goal_at = goal, now
        self.goal_seq += 1
        self.goal_is_end = indices[rank] == len(path) - 1
        self.goal_index = indices[rank]
        self.goal_path_seq = seq
        self.stats['goals'] += 1
        self.stats['height_moved'] += int(moved)
        self.stats['shortened'] += int(rank > 0)
        self.publish_goal(now, goal)
        self.event('goal', goal_seq=self.goal_seq, wp=[round(v, 3) for v in goal], pose=[round(v, 3) for v in pose],
                   path_seq=seq, path_idx=best, off_path_m=round(best_d, 2), hop_m=round(math.dist(goal, pose[:3]), 2),
                   remaining_m=round(remaining, 2), height_moved=bool(moved), candidate=rank, is_end=self.goal_is_end,
                   path_z=round(path[indices[rank]][2], 3))

    def fly_retreat(self, now, pose, target):
        """RSSI arrival: the return to the arrival point replaces the planner's path, as TARE's own waypoint does.
        The point is where the body was when the hold level was first reached (rssi_planner_inlet reads the body
        odometry for a drone), so it has been flown through; it is still asked of the backend like any goal, and
        if its height is no longer inside the band over the ground the backend has measured since, it is moved."""
        status = self.status
        flying = status is not None and status.state == 'FLYING' and (now - status.header.stamp).to_sec() < 2.0
        if not self.retreating:
            self.retreating = True
            self.retreat_refused = None
            self.event('rf_arrival_retreat', target=[round(v, 3) for v in target], pose=[round(v, 3) for v in pose],
                       flying=bool(flying), distance_m=round(math.dist(target, pose[:3]), 2))
            if not flying:
                self.goal = None
        self.last_activity, self.failed_at = now, None
        self.no_goal_since = self.end_since = None
        if self.goal is not None and (flying or (now - self.goal_at).to_sec() < self.goal_settle) and \
                not (self.continuous and flying and self.goal_path_seq != -1):
            # The hop in flight is finished first (the backend takes a goal only between flights), then the
            # return goal is repeated until the backend has taken it. flight_mode continuous: the return goal is
            # sent during the flight along the path too; the backend turns to it in flight or, if it finds no
            # trajectory for that, finishes its flight first.
            self.publish_goal(now, self.goal)
            return
        choice, why = self.flyable([tuple(target), (target[0], target[1], pose[2])])
        own = False
        if choice is None and self.own_way is not None and why.startswith('states='):
            with self.lock:
                nearer = self.own_way.towards(target, pose)
            if nearer:
                choice, why_own = self.flyable(nearer)
                own, why = choice is not None, why if choice is not None else why + ';own_way ' + why_own
            else:
                why += ';own_way no_nearer_point'
        if choice is None:
            if self.retreat_refused != self.without_heights(why):
                self.retreat_refused = self.without_heights(why)
                self.event('rf_arrival_retreat_not_flyable', why=why, target=[round(v, 3) for v in target],
                           pose=[round(v, 3) for v in pose])
            return
        goal, rank, moved = choice
        again = self.goal is not None and math.dist(goal, self.goal) < 0.2
        self.goal, self.goal_at = goal, now
        self.publish_goal(now, goal)
        if again:
            return   # the same goal (reached, or the backend has not taken it yet): repeated without a new record
        self.goal_seq += 1
        self.goal_is_end, self.goal_path_seq = False, -1
        self.event('rf_arrival_retreat_goal', goal_seq=self.goal_seq, wp=[round(v, 3) for v in goal],
                   pose=[round(v, 3) for v in pose], height_moved=bool(moved), at_present_height=not own and rank == 1,
                   **({'own_way': True, 'to_target_m': round(math.dist(goal, target), 2)} if own else {}))

    # ---------------------------------------------------------------- merge verification
    def follow_verification(self, now, pose):
        """True while the merge server's verification drive (or the return to the hover point after it) replaces
        the planner and the hold. The return to the RSSI arrival point comes first, as in the ground bridge."""
        retreat = self.retreat
        if retreat is not None and (now - retreat[3]).to_sec() <= 1.0 and not self.final_stop:
            return False
        with self.lock:
            goal, what = self.verification.step(now.to_sec())
            track = self.verify_track
        status = self.status
        flying = status is not None and status.state == 'FLYING' and (now - status.header.stamp).to_sec() < 2.0
        if what == 'start':
            standing = bool(self.held_stopped and not flying)
            if self.verify_return is None:      # (taken again on the way back: the hover point is the same)
                self.verify_home = tuple(pose[:3]) if standing else None
            self.verify_height = pose[2]
            self.verify_return = self.verify_home_goal = self.verify_blocked = self.verify_log = None
            self.verify_goal_index, self.verify_held, self.verify_last = None, False, None
            self.verify_stats = {'goals': 0, 'in_flight': 0, 'height_moved': 0, 'shortened': 0, 'flown_m': 0.0,
                                 'off_path_max_m': 0.0}
            self.event('merge_verification', goal=[round(v, 3) for v in goal], pose=[round(v, 3) for v in pose],
                       held_at_anchor=bool(self.rf_hold), drives=self.verification.count, flying=bool(flying),
                       hover_point=[round(v, 3) for v in self.verify_home] if self.verify_home else None,
                       flight_height=round(pose[2], 3), path=track is not None, agl=self.agl_of(status))
            if not self.held_stopped:
                self.call(self.stop_srv, 'stop')     # no path may wait behind the drive
                self.event('planner_stopped_on_hold', pose=[round(v, 3) for v in pose], source='merge_verification')
            with self.lock:
                self.path, self.cum, self.idx = [], [], 0
            if not flying:
                self.goal = None
        if goal is not None:
            self.last_activity, self.failed_at = now, None
            self.no_goal_since = self.end_since = None
            if self.verify_last is not None:
                self.verify_stats['flown_m'] += math.dist(self.verify_last, pose[:2])
            self.verify_last = tuple(pose[:2])
            self.fly_track(now, pose, goal, track, status, flying)
            return True
        if what == 'end':
            home = self.verify_home
            stats = dict(self.verify_stats, flown_m=round(self.verify_stats['flown_m'], 1))
            self.event('merge_verification_done', pose=[round(v, 3) for v in pose], held_at_anchor=bool(self.rf_hold),
                       hover_point=[round(v, 3) for v in home] if home else None,
                       from_hover_point_m=round(math.dist(pose[:3], home), 2) if home else None, **stats)
            self.verify_return, self.verify_idle = (now, now) if home is not None else (None, None)
            self.verify_goal_index = self.verify_blocked = None
            if not flying:
                self.goal = None
            if not self.held_stopped:
                # taken while it explored: plan again from here (a held drone is with the hold again, below)
                self.started, self.next_call = False, now + rospy.Duration(1.0)
        if self.verify_return is None:
            return False
        # Back to the hover point: one goal, asked of the backend like any other. Given up when the backend is held
        # from outside or has not flown for reject_restart_s; the hold then is where the drone is.
        home, sent = self.verify_home, self.verify_home_goal
        if flying:
            self.verify_idle = now
        there = math.dist(pose[:3], sent or home) < self.arrive
        if there or self.final_stop or (now - self.verify_idle).to_sec() > self.reject_restart:
            self.event('merge_verification_returned', pose=[round(v, 3) for v in pose], reached=bool(there),
                       from_hover_point_m=round(math.dist(pose[:3], home), 2),
                       after_s=round((now - self.verify_return).to_sec(), 1))
            self.verify_return = self.verify_home = self.verify_home_goal = None
            if not flying:
                self.goal = None
            return False
        self.last_activity, self.failed_at = now, None
        if sent is None and not (self.goal is not None and flying and not self.continuous):
            # hop: the flight to the last goal of the drive is finished first
            choice, _why = self.flyable([home])
            if choice is not None:
                self.goal, self.goal_at = choice[0], now
                self.goal_seq += 1
                self.goal_is_end, self.goal_path_seq, self.goal_index = False, -1, None
                self.verify_home_goal = choice[0]
                self.event('merge_verification_return_goal', goal_seq=self.goal_seq,
                           wp=[round(v, 3) for v in choice[0]], pose=[round(v, 3) for v in pose],
                           in_flight=bool(flying), height_moved=bool(choice[2]))
        if self.goal is not None:
            self.publish_goal(now, self.goal)
        return True

    @staticmethod
    def agl_of(status):
        known = status is not None and status.ground_known and math.isfinite(status.agl)
        return round(status.agl, 2) if known else None

    def verification_blocked(self, now, pose, goal, why):
        """No goal of the drive is flown: after reject_restart_s (the time after which a planner's path is given
        back) the server is told, once per goal, and ends the drive."""
        if self.verify_blocked is None or self.verify_blocked[1] != self.without_heights(why):
            if self.verify_blocked is None:
                self.verify_idle = now
            self.verify_blocked = (now, self.without_heights(why))
            self.event('merge_verification_goal_not_flown', why=why, pose=[round(v, 3) for v in pose],
                       server_goal=[round(v, 3) for v in goal[:2]])
        if (now - self.verify_idle).to_sec() > self.reject_restart and self.verification.unreachable(goal):
            self.feedback_pub.publish(String(data='unreachable'))
            self.event('merge_verification_unreachable', goal=[round(v, 3) for v in goal], reason=why,
                       pose=[round(v, 3) for v in pose])

    def fly_track(self, now, pose, goal, track, status, flying):
        """One cycle of a verification drive. The goal is a point of the server's path, not beyond the server's
        goal, at the drive's flight height; without a path it is a point towards the server's goal."""
        if self.final_stop:
            # Held from outside: the backend hovers and takes no goal. Nothing is sent and nothing is reported (the
            # server ends a drive without progress itself).
            if not self.verify_held:
                self.verify_held = True
                self.event('merge_verification_held_by_backend', pose=[round(v, 3) for v in pose])
            self.goal = self.verify_goal_index = self.verify_blocked = None
            return
        self.verify_held = False
        here, there, off = (pose[0], pose[1], 0.0), (goal[0], goal[1], 0.0), None
        if track is None:
            (pts, cum), near = self.densify([here, there]), 0
        else:
            pts, cum = track
            first = self.verify_index
            near = min(range(first, min(len(pts), first + self.search_points)), key=lambda i: math.dist(pts[i], here))
            self.verify_index = near
            # how far the body is from the path (near is never moved backwards, the distance is to any point)
            off = min(math.dist(pts[i], here) for i in range(max(0, near - self.search_points), near + 1))
            self.verify_joined = self.verify_joined or off <= self.chord_tolerance
            if self.verify_joined:
                self.verify_stats['off_path_max_m'] = round(max(self.verify_stats['off_path_max_m'], off), 2)
        # the server's goal on the path (it is a point of it, not more than its look-ahead from the body)
        limit = min(range(near, min(len(pts), near + self.search_points)), key=lambda i: math.dist(pts[i], there))
        if self.verify_log is None or (now - self.verify_log).to_sec() >= self.log_period:
            self.verify_log = now
            self.event('waypoint', source='merge_verification', pose=[round(v, 3) for v in pose], flying=bool(flying),
                       wp=[round(v, 3) for v in self.goal] if self.goal else None,
                       off_path_m=round(off, 2) if track is not None else None,
                       server_goal=[round(v, 3) for v in goal[:2]], to_server_goal_m=round(cum[limit] - cum[near], 2),
                       agl=self.agl_of(status))
        if flying:
            self.verify_idle, self.verify_blocked = now, None
        index = None    # the goal in flight on the path, when the stretch after it may be handed over
        if self.goal is not None and (flying or (now - self.goal_at).to_sec() < self.goal_settle):
            # hop: one goal per flight. continuous: the next goal is handed over before the braking for the goal in
            # flight starts, as on a planner's path; a goal in flight that is not of this path (the planner's, or
            # of the leg before) is replaced at once.
            index = self.verify_goal_index
            flown = (status.requested_goal.x, status.requested_goal.y, status.requested_goal.z) if flying else None
            undecided = self.retarget_at is not None and 0.0 <= (now - self.retarget_at).to_sec() < self.retarget_wait
            if not (self.continuous and flying) or math.dist(flown, self.goal) > 0.2 or undecided or \
                    (index is not None and (index >= limit or math.dist(self.goal, pose[:3]) > self.retarget_dist)):
                self.publish_goal(now, self.goal)
                return
            index = near if index is None else max(index, near)
        if cum[limit] - cum[near] < self.arrive:
            if self.goal is not None:
                self.publish_goal(now, self.goal)   # at the server's goal, which moves on as the server sees the body
            return
        last = limit
        if not self.continuous:
            last = next((i for i in range(near, limit + 1) if cum[i] - cum[near] >= self.hop), limit)
        end = self.chord_end(pts, here, near, last)
        indices = [end]
        for part in (0.5, 0.25):
            i = next(i for i in range(near, end + 1) if cum[i] - cum[near] >= part * (cum[end] - cum[near]))
            if i not in indices:
                indices.append(i)
        if index is None:
            # from rest: no flight shorter than min_hop_m, unless the server's goal is nearer
            least = min(self.min_hop, math.dist(pts[limit], here)) - 1e-6
            indices = [i for i in indices if math.dist(pts[i], here) >= least] or indices[:1]
        else:
            # in flight: only a goal farther along the path than the one in flight. Where the path turns there too
            # sharply for that, the flight ends at its goal and the next one starts from rest.
            indices = [i for i in indices if cum[i] - cum[index] >= min(self.min_hop, cum[limit] - cum[index]) - 1e-6]
            if not indices:
                self.publish_goal(now, self.goal)
                return
            self.retarget_at = now
        choice, why = self.flyable([(pts[i][0], pts[i][1], self.verify_height) for i in indices])
        again = choice is not None and self.goal is not None and math.dist(choice[0], self.goal) < 0.2
        if again and (flying or math.dist(choice[0], pose[:3]) < self.arrive):
            self.verify_goal_index = indices[choice[1]] if track is not None else None
            self.publish_goal(now, self.goal)
            return
        if index is not None and choice is None:
            self.publish_goal(now, self.goal)       # nothing to hand over: the flight goes on to its goal
            return
        if choice is None or again:
            # No point of the stretch observed free inside the height band, or the goal was not flown: the
            # backend refused it, or stopped the flight (a late scan, see self.interrupted). Sent again meanwhile.
            self.verification_blocked(now, pose, goal, why if choice is None else
                                      'goal_not_flown:' + (status.reason if status is not None else ''))
            if again:
                self.goal_at = now
                self.publish_goal(now, self.goal)
            return
        target, rank, moved = choice
        self.goal, self.goal_at = target, now
        self.goal_seq += 1
        self.goal_is_end, self.goal_path_seq, self.goal_index = False, -1, None
        self.verify_goal_index = indices[rank] if track is not None else None
        counts = (('goals', 1), ('in_flight', int(flying)), ('height_moved', int(moved)), ('shortened', int(rank > 0)))
        for key, count in counts:
            self.verify_stats[key] += count
        self.publish_goal(now, target)
        self.event('merge_verification_goal', goal_seq=self.goal_seq, wp=[round(v, 3) for v in target],
                   pose=[round(v, 3) for v in pose], in_flight=bool(flying), on_path=track is not None,
                   flight_m=round(math.dist(target[:2], pose[:2]), 2), height_moved=bool(moved), shortened=rank,
                   to_server_goal_m=round(cum[limit] - cum[indices[rank]], 2))

    def chord_end(self, pts, here, first, last):
        """The farthest point of pts[first..last] to which a straight flight from ``here`` stays on the path: no point
        of the path from pts[first] to it is farther than chord_tolerance_m from that straight line."""
        end = min(first + 1, last)
        for j in range(first + 2, last + 1):
            ab = (pts[j][0] - here[0], pts[j][1] - here[1])
            n2 = ab[0] * ab[0] + ab[1] * ab[1]
            for i in range(first, j):
                ap = (pts[i][0] - here[0], pts[i][1] - here[1])
                t = min(1.0, max(0.0, (ap[0] * ab[0] + ap[1] * ab[1]) / n2)) if n2 > 1e-12 else 0.0
                if math.hypot(ap[0] - t * ab[0], ap[1] - t * ab[1]) > self.chord_tolerance:
                    return end
            end = j
        return end

    def log_waypoint(self, now, pose, seq, idx, path, cum, flying):
        if self.last_log is not None and (now - self.last_log).to_sec() < self.log_period:
            return
        self.last_log = now
        status = self.status
        self.event('waypoint', wp=[round(v, 3) for v in self.goal], pose=[round(v, 3) for v in pose], path_seq=seq,
                   path_idx=idx, path_points=len(path), remaining_m=round(cum[-1] - cum[min(idx, len(cum) - 1)], 2),
                   planner_ok=self.planner_ok, flying=bool(flying),
                   agl=round(status.agl, 2) if status and status.ground_known and math.isfinite(status.agl) else None)


if __name__ == '__main__':
    rospy.init_node('gbplanner_aerial_bridge')
    AerialBridge()
    rospy.spin()
