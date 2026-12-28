#!/usr/bin/env python3
"""One ground robot's GBPlanner 3 / CUTE adapter (SKID_PLANNER=gbplanner|cute).

GBPlanner 3 plans a path and its planner_control_interface (PCI) expects a trajectory tracker
to drive it. Here the AEDE local planner drives, as it does for TARE and HEHA, so this node

  - gives gbplanner_node and PCI the robot's odometry at the body centre
    (/<robot>/state_estimation is the LiDAR pose; the body is sensor_offset_x behind it),
  - gives voxblox (inside gbplanner_node) the LiDAR pose of every scan on its "transform"
    topic, from /<robot>/state_estimation_at_scan (same stamp as /<robot>/sensor_scan),
  - starts exploration: the Trigger service the GBPlanner UI's "Start Planner" button calls
    (planner_control_interface/std_srvs/automatic_planning), once the fleet controller has
    released the robot on /<robot>/start_exploration,
  - with start_forward_m > 0 first sends the robot that far straight ahead: the planner accepts an edge only
    where the whole robot box is known to be free, and a forward-only LiDAR (Livox Avia, 70 deg) has seen
    neither the sides of the robot nor the first metre ahead of it at its full width, so no edge leaves the
    start position; some metres ahead the robot stands inside what it saw from the start,
  - follows PCI's trajectory (the planner's vertices, interpolated here) with a look-ahead point and
    publishes it, one point at a time, where TARE publishes its waypoint
    (/<robot>/way_point_raw_frame_raw),
  - asks PCI to stop and plan again when neither a new path nor any motion was seen for
    stall_s (PCI waits for ever on a waypoint the local planner cannot reach),
  - asks for automatic planning again planner_retry_s after a planning call failed without a
    new path: when the planner answers "local exploration exhausted" or "stuck" with an empty
    path, PCI leaves automatic mode and waits for the operator's Start button,
  - with RSSI guidance (SKID_RSSI_GBPLANNER=true; the guidance itself is inside the planner) publishes the
    arrival point as the waypoint while rssi_planner_inlet asks for the return to it
    (/<robot>/rf_arrival_retreat), and with stop_planner_when_held stops PCI once the controller holds the
    robot at the anchor and starts it again if the controller releases the robot,
  - with hold_on_rf_arrival (set in the fleet, where the controller does not act on /<robot>/rf_arrival_hold
    because TARE holds by itself there) holds the robot on that signal as TARE does: its own position is the
    waypoint and PCI is stopped, until the judge releases the hold. /<robot>/final_stop stays the controller's,
  - with ~art_navigation (SKID_NAV=art, ART Planner plans the way to the waypoint in the local planner's
    place): publishes the end of PCI's trajectory instead of the look-ahead point, and when the ART adapter
    reports that end UNREACHABLE (/<robot>/planner_adapter/status) asks PCI to stop and plan again at once;
    reports the place the adapter closed because the robot did not get on there to the planner as an
    untraversable area (gbplanner/untraversable_polygon), so that the next path does not lead over it again;
    when the planner has no path way_back_no_path_s after such a request (or one after stall_s), or the robot
    has not left the place after way_back_after_s, sends it way_back_m back along the way it came and asks
    again from there (class WayBack),
  - without ART navigation, with ~way_back_robots all (SKID_GB_WAY_BACK=all, the default): the same way back
    after a stall restart (way_back_applies); 'art': only with ART navigation, as before,
  - with ~merge_verification (SKID_MERGE_VERIFY=on with the Commerge++ merge server; interface:
    skid_keyframe/README.md, "Active verification") follows the merge server's verification drive: while
    /<robot>/merge_verification/active is true and its goals arrive (/<robot>/merge_verification/goal, the
    robot's own map frame), the goal is the waypoint and PCI is stopped, as in the hold at the anchor; a robot
    that was held at the anchor is held again where the drive ends, any other plans again. With ART navigation
    a goal ART cannot reach is reported on /<robot>/merge_verification/feedback ("unreachable"). The drive is
    the server's (class VerificationDrive only decides when it replaces the planner),
  - writes <log_dir>/<robot>_gbplanner_waypoints.jsonl.

Everything is in the robot's own frame <robot>/map. Waypoints carry the literal frame "map"
like TARE's; the frame contract relay relabels them.
"""
import json
import math
import os
import threading

import rospy
from geometry_msgs.msg import Point32, PointStamped, PolygonStamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import MultiDOFJointTrajectory
from skid_exploration.coop_assign_restart import CoopAssignRestart
from skid_exploration.robot_bridge_logic import (  # noqa: F401  (the tests reach some of them through this node)
    art_unreachable, art_waypoint_index, GOAL_REFUSALS, GoalCommit, refusal_loop, refused_goal_rectangle,
    stuck_numbers, TrapWatch, untraversable_rectangle, VerificationDrive, walked_inside, way_back_applies,
    WayBack, yaw_of)


class Bridge:
    def __init__(self):
        gp = rospy.get_param
        self.robot = gp('~robot')
        self.offset_x = float(gp('~sensor_offset_x', 0.0))
        self.lookahead = float(gp('~lookahead_m', 2.0))
        self.path_step = max(0.02, float(gp('~path_step_m', 0.1)))
        self.search_points = int(round(7.5 / self.path_step))   # the nearest point is searched 7.5 m ahead
        self.start_delay = float(gp('~start_delay_s', 5.0))
        # SKID_ART_GOAL_FIX: report a goal ART refused also while the ART adapter holds a place closed after a stuck
        # event (refused_goal_rectangle; default false = the behaviour before)
        self.refused_while_closed = bool(gp('~report_refused_while_closed', False))
        # SKID_ANYMAL_NAV_FIX (default false = the behaviour before; ANYmal C with ART only): GoalCommit (F1)
        self.nav_fix = bool(gp('~anymal_nav_fix', False))
        self.moved_at = None        # nav_fix (F6): the last motion of 0.3 m (or a hold)
        self.commit = GoalCommit(float(gp('~commit_speed_mps', 0.232)), float(gp('~commit_turn_rate', 0.299)),
                                 float(gp('~commit_extra_s', 10.0)), float(gp('~commit_reach_m', 0.35)),
                                 float(gp('~commit_same_m', 0.3))) if self.nav_fix else None
        self.start_forward = max(0.0, float(gp('~start_forward_m', 0.0)))
        self.start_forward_timeout = float(gp('~start_forward_timeout_s', 30.0))
        # Before the first fusion, collect spatial RSSI samples without choosing a
        # world-frame meeting point.  The four targets are defined from the robot's
        # initial pose and are only a bounded local excitation for the RSSI inlet.
        self.rssi_probe_sweep = max(0.0, float(gp('~rssi_probe_sweep_m', 0.0)))
        self.rssi_probe_timeout = float(gp('~rssi_probe_timeout_s', 20.0))
        self.stall_s = float(gp('~stall_s', 40.0))
        self.retry_s = float(gp('~planner_retry_s', 5.0))
        self.art = bool(gp('~art_navigation', False))   # set by gbplanner.launch with SKID_NAV=art only
        self.art_retry_s = float(gp('~art_unreachable_retry_s', 10.0))   # at most one such restart in this time
        self.art_status = None      # newest status of the ART adapter: (dict, time of receipt)
        self.art_restart = None     # time of the last restart for an unreachable path end
        # way_back_robots (SKID_GB_WAY_BACK): 'all' (default) = every ground robot this bridge drives, with ART
        # navigation or without it; 'art' = ART navigation only (the behaviour before). way_back_m 0: never (the
        # robot waits where it stands)
        self.way_back_robots = str(gp('~way_back_robots', 'all'))
        if self.way_back_robots not in ('all', 'art'):
            raise ValueError('way_back_robots must be all or art, not %r' % self.way_back_robots)
        self.way_back = WayBack(float(gp('~way_back_m', 3.0)) if way_back_applies(self.art, self.way_back_robots)
                                else 0.0,
                                float(gp('~way_back_after_s', 30.0)), float(gp('~way_back_timeout_s', 60.0)),
                                float(gp('~way_back_no_path_s', 10.0)),
                                no_repeat=bool(gp('~way_back_no_repeat', True)), short_track=self.nav_fix)
        self.walked = []            # (x, y) every 0.5 m, the last 200 m: ground the robot has walked on
        # ART navigation only: places the adapter closed are reported to the planner (false: not, as before).
        # untraversable_clear_m: half the diagonal of the planner's robot box (RobotParams size + size_extension,
        # 1.5 m square for the ANYmal C: 1.06 m) and a margin.
        self.report = self.art and bool(gp('~untraversable_report', True))
        self.report_clear = float(gp('~untraversable_clear_m', 1.1))
        self.map_frame = gp('~map_frame', self.robot + '/map')
        self.reported = set()       # numbers of the adapter's closed places already reported
        # ART navigation only: a waypoint ART refuses is reported to the planner as an untraversable area, the
        # square of refused_goal_half_m around it (false: not, as before; the planner is only asked again and may
        # send the next path to the same place). 0.35 m: the distance within which the adapter and this bridge
        # take two waypoints for the same goal (art_unreachable).
        self.report_refused = self.art and bool(gp('~refused_goal_report', True))
        self.refused_half = float(gp('~refused_goal_half_m', 0.35))
        # ART navigation only: trapped_failures stuck events or failed ways back within trapped_radius_m (default:
        # way_back_m, the distance this bridge takes for "away from the place") and the robot is held and
        # announced on /<robot>/exploration_trapped (latched). 0: never, as before. trapped_retry_s: one more
        # attempt after this time (default 120 s, the adapter's block_s: its closed places have expired).
        # trapped_refusals (default false, as up to main 6666dcc): true = waypoints ART refused one after the
        # other, with the robot within trapped_progress_m of where the last one was refused, count as failures too.
        self.trap = TrapWatch(int(gp('~trapped_failures', 3)) if self.art else 0,
                              float(gp('~trapped_radius_m', max(self.way_back.back_m, 1.0))),
                              float(gp('~trapped_retry_s', 120.0)),
                              refusals=bool(gp('~trapped_refusals', False)),
                              progress_m=float(gp('~trapped_progress_m', 1.0)))
        self.trap_seen = set()      # numbers of the adapter's stuck events already counted
        self.trap_point = None      # where the robot is held while trapped
        self.failed_at = None    # time of the last failed planning call with no path since
        self.held_since = None   # start_exploration is false since then (the controller holds the robot)
        self.hold_events = 0
        self.stop_when_held = bool(gp('~stop_planner_when_held', False))
        self.held_stopped = False   # PCI was stopped because the controller holds the robot
        self.retreat = None         # (x, y, z, receipt time) of /<robot>/rf_arrival_retreat
        self.retreating = False
        self.hold_on_arrival = bool(gp('~hold_on_rf_arrival', False))
        self.arrival_hold = False   # /<robot>/rf_arrival_hold
        self.hold_point = None      # where the robot is held while it is true
        # the merge server's verification drive (SKID_MERGE_VERIFY=on): None = not followed
        self.verification = VerificationDrive(float(gp('~merge_verification_fresh_s', 1.0))) \
            if bool(gp('~merge_verification', False)) else None
        self.verification_log = None
        self.wait_for_start = bool(gp('~wait_for_start', True))
        self.log_period = float(gp('~log_period_s', 1.0))
        self.odom_period = 1.0 / float(gp('~odometry_rate_hz', 20.0))
        rate = float(gp('~waypoint_rate_hz', 5.0))
        log_dir = gp('~log_dir', '')

        self.lock = threading.Lock()
        self.pose = None            # body centre: x, y, z, yaw
        self.pose_stamp = None
        self.last_relay = None
        self.first_odom = None
        self.released = not self.wait_for_start
        self.started = False
        # Before the first fusion, GBPlanner must not start (or continue) a
        # stale frontier path while the RSSI cue is unavailable.  The inlet's
        # latched contract is the authority for this guard; after CBBA is
        # enabled the guard is permanently bypassed.
        self.rssi_premerge_guard = bool(gp('~rssi_premerge_guard', False))
        self.rssi_guidance_active = False
        self.cbba_enabled = False
        self.rssi_nominal = None
        self.rssi_nominal_stamp = None
        self.premerge_paused = False
        self.advance = None         # start_forward_m: (start x, y, target, deadline); False when done
        self.rssi_probe = None      # (origin, targets, index, deadline), False when done
        self.next_call = None
        self.path = []              # PCI trajectory: (x, y, z)
        self.cum = []               # arc length at each point
        self.idx = 0
        self.path_seq = 0
        self.planner_ok = None
        self.last_activity = None   # newest of: new path, motion, start/retrigger
        self.motion_ref = None
        self.last_log = None
        self.target = None

        self.log = None
        if log_dir:
            try:
                os.makedirs(log_dir, exist_ok=True)
                self.log = open(os.path.join(log_dir, '%s_gbplanner_waypoints.jsonl' % self.robot), 'a', buffering=1)
            except OSError as error:
                rospy.logerr('gbplanner bridge: no waypoint log (%s)', error)

        ns = '/' + self.robot
        self.waypoint_pub = rospy.Publisher(ns + '/way_point_raw_frame_raw', PointStamped, queue_size=5)
        self.odom_pub = rospy.Publisher('gbplanner/odometry', Odometry, queue_size=5)
        self.transform_pub = rospy.Publisher('gbplanner/sensor_transform', TransformStamped, queue_size=50)
        self.auto_srv = rospy.ServiceProxy('planner_control_interface/std_srvs/automatic_planning', Trigger)
        self.stop_srv = rospy.ServiceProxy('planner_control_interface/std_srvs/stop', Trigger)
        rospy.Subscriber(ns + '/state_estimation', Odometry, self.on_odom, queue_size=5, tcp_nodelay=True)
        rospy.Subscriber(ns + '/state_estimation_at_scan', Odometry, self.on_scan_pose, queue_size=50)
        rospy.Subscriber(ns + '/start_exploration', Bool, self.on_start, queue_size=5)
        rospy.Subscriber(ns + '/rssi_guidance_active', Bool, self.on_rssi_guidance_active, queue_size=1)
        rospy.Subscriber(ns + '/gradient_nominal_waypoint', PointStamped, self.on_rssi_nominal_waypoint, queue_size=2)
        rospy.Subscriber(ns + '/coop/cbba_enabled', Bool, self.on_cbba_enabled, queue_size=1)
        rospy.Subscriber('gbplanner/trajectory', MultiDOFJointTrajectory, self.on_trajectory, queue_size=5)
        rospy.Subscriber('gbplanner_status', Bool, self.on_status, queue_size=5)
        self.area_pub = rospy.Publisher('gbplanner/untraversable_polygon', PolygonStamped, queue_size=10) \
            if self.report or self.report_refused else None
        self.trapped_pub = None
        if self.trap.failures > 0:
            self.trapped_pub = rospy.Publisher(ns + '/exploration_trapped', Bool, queue_size=1, latch=True)
            self.trapped_pub.publish(Bool(data=False))
        if self.art:
            rospy.Subscriber(ns + '/planner_adapter/status', String, self.on_art_status, queue_size=5)
        rospy.Subscriber(ns + '/rf_arrival_retreat', PointStamped, self.on_retreat, queue_size=1)
        if self.hold_on_arrival:
            rospy.Subscriber(ns + '/rf_arrival_hold', Bool, self.on_arrival_hold, queue_size=1)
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
        self.feedback_pub = None
        if self.verification is not None:
            self.feedback_pub = rospy.Publisher(ns + '/merge_verification/feedback', String, queue_size=5)
            rospy.Subscriber(ns + '/merge_verification/active', Bool, self.on_verification_active, queue_size=1)
            rospy.Subscriber(ns + '/merge_verification/goal', PointStamped, self.on_verification_goal, queue_size=5)
        self.event('bridge_started', lookahead_m=self.lookahead, sensor_offset_x=self.offset_x,
                   wait_for_start=self.wait_for_start)
        rospy.Timer(rospy.Duration(1.0 / rate), self.tick)

    # ---------------------------------------------------------------- inputs
    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        yaw = yaw_of(q)
        x, y = p.x - self.offset_x * math.cos(yaw), p.y - self.offset_x * math.sin(yaw)
        stamp = msg.header.stamp
        with self.lock:
            self.pose, self.pose_stamp = (x, y, p.z, yaw), stamp
            if self.first_odom is None:
                self.first_odom = stamp
            relay = self.last_relay is None or stamp < self.last_relay or \
                (stamp - self.last_relay).to_sec() >= self.odom_period
            if relay:
                self.last_relay = stamp
        if relay:
            out = Odometry()
            out.header, out.child_frame_id = msg.header, msg.child_frame_id
            out.pose, out.twist = msg.pose, msg.twist
            out.pose.pose.position.x, out.pose.pose.position.y = x, y
            self.odom_pub.publish(out)

    def on_scan_pose(self, msg):
        out = TransformStamped()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        p = msg.pose.pose.position
        out.transform.translation.x, out.transform.translation.y, out.transform.translation.z = p.x, p.y, p.z
        out.transform.rotation = msg.pose.pose.orientation
        self.transform_pub.publish(out)

    def on_start(self, msg):
        if msg.data:
            self.held_since = None
        elif self.held_since is None:
            self.held_since = rospy.Time.now()
        if msg.data and not self.released:
            self.released = True
            self.event('released_by_controller')

    def on_coop_assigned(self, msg):
        with self.lock:
            self.coop_restart.assigned(msg.data)

    def on_rssi_release_abort(self, msg):
        with self.lock:
            self.rssi_release_restart.assigned(msg.data)   # the JSON line carries its stamp: every request is new

    def on_retreat(self, msg):
        self.retreat = (msg.point.x, msg.point.y, msg.point.z, rospy.Time.now())

    def on_arrival_hold(self, msg):
        self.arrival_hold = bool(msg.data)

    def on_verification_active(self, msg):
        with self.lock:
            self.verification.set_active(msg.data)

    def on_verification_goal(self, msg):
        p = msg.point
        if all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            with self.lock:
                self.verification.set_goal(p.x, p.y, p.z, rospy.get_time())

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

    def on_art_status(self, msg):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        self.art_status = (status, rospy.Time.now())

    def report_untraversable(self, now, pose):
        """Each place the ART adapter closed because the robot did not get on there (its status, field blocks:
        x, y, radius, number, kind 'stuck') goes to the planner once, as the rectangle around its discs, unless
        the robot has walked on ground inside it. A pose closed for its cross slope (kind 'slope') is not
        reported: it is closed for one heading, the planner may cross the place another way. True if a place
        was reported: the path the robot was on leads over it, the caller asks for another."""
        status, asked = self.art_status, False
        if not self.report or status is None or not isinstance(status[0], dict):
            return False
        places, stalls = {}, set()
        try:
            for row in status[0].get('blocks') or []:
                x, y, radius, number = row[:4]
                if len(row) >= 5 and row[4] != 'stuck':
                    continue
                places.setdefault(int(number), []).append((float(x), float(y), float(radius)))
                stalls.add(int(number))
        except (TypeError, ValueError):
            return False
        for number in sorted(set(places) - self.reported):
            self.reported.add(number)
            corners = untraversable_rectangle(places[number], pose, self.report_clear)
            if corners is None:
                continue
            if walked_inside(corners, self.walked):
                # the robot stalled on the way back over ground it has walked on: that is not untraversable
                self.event('untraversable_not_reported', block=number, pose=[round(v, 3) for v in pose],
                           corners=[[round(x, 2), round(y, 2)] for x, y in corners])
                continue
            out = PolygonStamped()
            out.header.stamp, out.header.frame_id = now, self.map_frame
            out.polygon.points = [Point32(x=x, y=y, z=pose[2]) for x, y in corners]
            self.area_pub.publish(out)
            self.event('untraversable', block=number, stall=number in stalls, pose=[round(v, 3) for v in pose],
                       corners=[[round(x, 2), round(y, 2)] for x, y in corners])
            asked = asked or number in stalls
        return asked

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
        # PCI sends the planner's vertices (interpolate_traj: false, up to 2 m apart): fill in points every
        # path_step_m so that the nearest point and the look-ahead point move smoothly.
        dense = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            steps = max(1, int(math.ceil(math.dist(a, b) / self.path_step)))
            dense.extend(tuple(a[k] + (b[k] - a[k]) * i / steps for k in range(3)) for i in range(1, steps + 1))
        vertices, pts = len(pts), dense
        cum = [0.0]
        for a, b in zip(pts[:-1], pts[1:]):
            cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        with self.lock:
            self.path, self.cum, self.idx = pts, cum, 0
            self.path_seq += 1
            self.last_activity = rospy.Time.now()
            self.failed_at = None
            seq = self.path_seq
            self.way_back.path_arrived(cum[-1])
        self.event('path', path_seq=seq, points=len(pts), vertices=vertices, length_m=round(cum[-1], 2),
                   first=[round(v, 2) for v in pts[0]], last=[round(v, 2) for v in pts[-1]])

    # ---------------------------------------------------------------- output
    def report_refused_goal(self, now, pose, status, goal):
        """The waypoint ART refused goes to the planner as an untraversable area (refused_goal_rectangle), unless
        the robot has walked on ground inside it. Separate from report_untraversable: that one reports where the
        robot did not get on, this one where ART finds no way to."""
        if not self.report_refused:
            return
        corners, why = refused_goal_rectangle(status, goal, pose, self.refused_half, self.report_clear,
                                              getattr(self, 'refused_while_closed', False))
        if corners is not None and walked_inside(corners, self.walked):
            corners, why = None, 'walked'
        if corners is None:
            self.event('refused_goal_not_reported', wp=[round(v, 3) for v in goal[:2]], why=why,
                       reason=status.get('reason') if isinstance(status, dict) else None)
            return
        out = PolygonStamped()
        out.header.stamp, out.header.frame_id = now, self.map_frame
        out.polygon.points = [Point32(x=x, y=y, z=pose[2]) for x, y in corners]
        self.area_pub.publish(out)
        self.event('refused_goal_reported', wp=[round(v, 3) for v in goal[:2]], reason=status.get('reason'),
                   pose=[round(v, 3) for v in pose], corners=[[round(x, 2), round(y, 2)] for x, y in corners])

    def trap_step(self, now, pose):
        """Counts the adapter's new stuck events, asks the trap watch, and holds the robot while it says so. True
        while the robot is held: the caller sends nothing else."""
        status = self.art_status
        if status is not None:
            for number in sorted(stuck_numbers(status[0]) - self.trap_seen):
                self.trap_seen.add(number)
                self.trap.failure(pose, 'stuck')
        what = self.trap.step(now.to_sec(), pose)
        if what in ('trapped', 'hold'):
            self.trap_point = (pose[0] + self.offset_x * math.cos(pose[3]),
                               pose[1] + self.offset_x * math.sin(pose[3]), pose[2])
            self.call(self.stop_srv, 'stop')
            with self.lock:
                self.path, self.cum, self.idx = [], [], 0
            self.way_back.clear()
            if what == 'trapped':
                self.trapped_pub.publish(Bool(data=True))
                rospy.logwarn('gbplanner bridge: %s is trapped at (%.1f, %.1f): %s', self.robot, pose[0], pose[1],
                              ', '.join(self.trap.kinds[-self.trap.failures:]))
            self.event('trapped' if what == 'trapped' else 'trapped_hold', pose=[round(v, 3) for v in pose],
                       place=[round(v, 3) for v in self.trap.place], failures=list(self.trap.kinds[-10:]),
                       times=self.trap.count, retry_s=self.trap.retry_s)
        elif what in ('retry', 'left'):
            held, self.trap_point = self.trap_point is not None, None
            if what == 'left':
                self.trapped_pub.publish(Bool(data=False))
            self.event('trapped_' + what, pose=[round(v, 3) for v in pose])
            if held:                         # the planner was stopped: plan again
                self.started, self.next_call, self.last_activity = False, now + rospy.Duration(1.0), now
                return True
        if self.trap.holding and self.trap_point is not None:
            out = PointStamped()
            out.header.stamp, out.header.frame_id = now, 'map'
            out.point.x, out.point.y, out.point.z = self.trap_point
            self.waypoint_pub.publish(out)
            self.last_activity, self.failed_at = now, None
            return True
        return False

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
            rospy.loginfo('%s: GBPlanner automatic planning started', self.robot)

    def advancing(self, now, pose):
        """Run optional local RSSI excitation before the first planning request.

        This deliberately has no fixed meeting point or rendezvous target: the
        sweep is relative to the robot's own initial pose and only exists to give
        the RSSI estimator measurements from several nearby positions.
        """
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
                    return False
                deadline = now + rospy.Duration(self.rssi_probe_timeout)
                self.rssi_probe = (origin, targets, index, deadline)
                self.event('rssi_probe_sample', index=index, timed_out=timed_out,
                           target=[round(v, 3) for v in targets[index]])
                target = targets[index]
            out = PointStamped()
            out.header.stamp, out.header.frame_id = now, 'map'
            out.point.x, out.point.y, out.point.z = target
            self.waypoint_pub.publish(out)
            return True
        if self.rssi_probe is None and self.rssi_probe_sweep <= 0.0:
            self.rssi_probe = False
        if self.advance is False or self.start_forward <= 0.0:
            return False
        if self.advance is None:
            target = (pose[0] + self.start_forward * math.cos(pose[3]),
                      pose[1] + self.start_forward * math.sin(pose[3]), pose[2])
            self.advance = (pose[0], pose[1], target, now + rospy.Duration(self.start_forward_timeout))
            self.event('start_forward', target=[round(v, 3) for v in target], pose=[round(v, 3) for v in pose])
        x0, y0, target, deadline = self.advance
        moved = math.hypot(pose[0] - x0, pose[1] - y0)
        if moved >= self.start_forward - 0.3 or now > deadline:
            self.advance = False
            self.event('start_forward_done', moved_m=round(moved, 2), timed_out=bool(now > deadline))
            return False
        out = PointStamped()
        out.header.stamp, out.header.frame_id = now, 'map'
        out.point.x, out.point.y, out.point.z = target
        self.waypoint_pub.publish(out)
        return True

    def restart_planner(self):
        """Stop PCI and ask for automatic planning again 1 s after the stop call has returned. The stop call
        blocks until PCI's planning thread is idle (seconds on a loaded machine) and PCI refuses a request
        that arrives in the same instant ("PCIManager is in error state"), which cost one 5 s retry period."""
        self.call(self.stop_srv, 'stop')
        self.started, self.next_call = False, rospy.Time.now() + rospy.Duration(1.0)
        if getattr(self, 'commit', None) is not None:
            self.commit.clear()

    def tick(self, _event):
        try:
            self.step()
        except Exception as error:   # a timer thread that raises would end the waypoints silently
            rospy.logerr_throttle(5.0, 'gbplanner bridge: %s' % error)

    def step(self):
        now = rospy.Time.now()
        with self.lock:
            pose, stamp, first = self.pose, self.pose_stamp, self.first_odom
            path, cum, idx, seq = self.path, self.cum, self.idx, self.path_seq
        if pose is None or now < stamp or (now - stamp).to_sec() > 1.0:
            return   # no fresh odometry: publish nothing, the waypoint guards hold the robot
        if not self.started:
            if self.released and (now - first).to_sec() >= self.start_delay and not self.advancing(now, pose):
                # RSSI rendezvous still needs the native GBPlanner to run: its
                # selected local viewpoints produce the gradient history used
                # by the RSSI controller.  CBBA remains disabled pre-fusion in
                # coop_node; do not replace this planner with a nominal-point
                # hold, which stalls the Run13 gathering phase.
                self.start_planner(now)
            return
        if self.rssi_premerge_guard and not self.cbba_enabled and not self.rssi_guidance_active:
            if not self.premerge_paused:
                self.premerge_paused = True
                self.call(self.stop_srv, 'stop')
                with self.lock:
                    self.path, self.cum, self.idx = [], [], 0
                self.started = False
                self.next_call = now + rospy.Duration(1.0)
                self.event('premerge_rssi_pause', reason='cue_unavailable')
            out = PointStamped()
            out.header.stamp, out.header.frame_id = now, 'map'
            out.point.x, out.point.y, out.point.z = pose[:3]
            self.waypoint_pub.publish(out)
            return
        if self.premerge_paused:
            self.premerge_paused = False
            self.event('premerge_rssi_resume', cbba_enabled=bool(self.cbba_enabled))
        if self.coop_restart is not None:
            retreat = self.retreat
            with self.lock:
                blocked = self.arrival_hold or (self.verification is not None and self.verification.active) or (
                    retreat is not None and (now - retreat[3]).to_sec() <= 1.0)
                due = self.coop_restart.due(now.to_sec(), blocked)
            if due:
                self.event('coop_assigned_restart', key=self.coop_restart.last_key)
                if self.rssi_release_restart is not None:
                    self.rssi_release_restart.pending = False   # this restart serves the release too
                self.restart_planner()
                return
        if self.rssi_release_restart is not None:
            retreat = self.retreat
            with self.lock:
                blocked = self.arrival_hold or (self.verification is not None and self.verification.active) or (
                    retreat is not None and (now - retreat[3]).to_sec() <= 1.0)
                due = self.rssi_release_restart.due(now.to_sec(), blocked)
            if due:
                self.event('rssi_release_restart', request=self.rssi_release_restart.last_key)
                if self.coop_restart is not None:
                    self.coop_restart.pending = False
                self.restart_planner()
                return
        # RSSI arrival: the return to the arrival point replaces the planner's path, as TARE's own waypoint does.
        retreat = self.retreat
        if retreat is not None and (now - retreat[3]).to_sec() <= 1.0:
            if not self.retreating:
                self.retreating = True
                self.event('rf_arrival_retreat', target=[round(v, 3) for v in retreat[:3]],
                           pose=[round(v, 3) for v in pose])
            out = PointStamped()
            out.header.stamp, out.header.frame_id = now, 'map'
            out.point.x, out.point.y, out.point.z = retreat[:3]
            self.waypoint_pub.publish(out)
            self.last_activity, self.failed_at = now, None
            return
        if self.retreating:
            self.retreating = False
            self.way_back.clear()    # the stay at the arrival point is not a place it did not leave
            self.event('rf_arrival_retreat_done', pose=[round(v, 3) for v in pose])
        # Active merge verification: the merge server drives this robot along another robot's track. Same shape as
        # the hold below, with the server's goal in the place of the robot's own position: PCI is stopped, the goal
        # is the waypoint. Nothing is published on final_stop (it stays the controller's). When the drive ends, a
        # robot the judge still holds is held where it now stands (the hold point is taken again below); any other
        # robot plans again (the release lines below start PCI).
        goal = what = None
        if self.verification is not None:
            with self.lock:
                goal, what = self.verification.step(now.to_sec())
        if what == 'start':
            self.event('merge_verification', goal=[round(v, 3) for v in goal], pose=[round(v, 3) for v in pose],
                       held_at_anchor=bool(self.arrival_hold), drives=self.verification.count)
            self.verification_log = None
            if not self.held_stopped:
                self.held_stopped = True
                self.call(self.stop_srv, 'stop')
                self.event('planner_stopped_on_hold', source='merge_verification')
        if goal is not None:
            out = PointStamped()
            out.header.stamp, out.header.frame_id = now, 'map'
            out.point.x, out.point.y, out.point.z = goal
            self.waypoint_pub.publish(out)
            self.last_activity, self.failed_at = now, None
            art_status = self.art_status
            if self.art and art_status is not None and 0.0 <= (now - art_status[1]).to_sec() <= 2.0 and \
                    art_unreachable(art_status[0], goal) and self.verification.unreachable(goal):
                self.feedback_pub.publish(String(data='unreachable'))
                self.event('merge_verification_unreachable', goal=[round(v, 3) for v in goal],
                           reason=art_status[0].get('reason'))
            if self.verification_log is None or (now - self.verification_log).to_sec() >= self.log_period:
                self.verification_log = now
                self.event('waypoint', wp=[round(v, 3) for v in goal], pose=[round(v, 3) for v in pose],
                           source='merge_verification')
            return
        if what == 'end':
            self.hold_point = None       # held again where the drive ended, if the judge still holds the robot
            self.way_back.clear()
            self.event('merge_verification_done', pose=[round(v, 3) for v in pose],
                       held_at_anchor=bool(self.arrival_hold))
        # RSSI arrival hold where the controller leaves it to the planner (fleet): hold as TARE does, with the
        # robot's own position (the LiDAR pose TARE uses) as the waypoint, and stop PCI. Nothing is published on
        # final_stop. When the judge releases (signal fell, or the pre-merge phase ended) PCI is started again
        # by the lines below.
        if self.arrival_hold:
            if self.hold_point is None:
                self.hold_point = (pose[0] + self.offset_x * math.cos(pose[3]),
                                   pose[1] + self.offset_x * math.sin(pose[3]), pose[2])
                self.event('rf_arrival_hold', point=[round(v, 3) for v in self.hold_point])
                if not self.held_stopped:
                    self.held_stopped = True
                    self.call(self.stop_srv, 'stop')
                    self.event('planner_stopped_on_hold', source='rf_arrival_hold')
            out = PointStamped()
            out.header.stamp, out.header.frame_id = now, 'map'
            out.point.x, out.point.y, out.point.z = self.hold_point
            self.waypoint_pub.publish(out)
            self.last_activity, self.failed_at = now, None
            return
        if self.hold_point is not None:
            self.hold_point = None
            self.way_back.clear()
            self.event('rf_arrival_hold_released', pose=[round(v, 3) for v in pose])
        held_since = self.held_since
        if self.held_stopped and held_since is None:
            # Released again (the signal fell below the hold level): plan again.
            self.held_stopped, self.started, self.next_call = False, False, now + rospy.Duration(1.0)
            self.event('planner_restart_after_hold')
            return
        if self.stop_when_held and not self.held_stopped and held_since is not None and \
                (now - held_since).to_sec() > 2.0:
            self.held_stopped = True
            self.call(self.stop_srv, 'stop')
            self.event('planner_stopped_on_hold', since_s=round(held_since.to_sec(), 1))
        if self.held_stopped:
            return   # the path of the stopped planner is not followed
        if held_since is not None and (now - held_since).to_sec() > 2.0:
            # The controller holds the robot (task ended or stop): nothing to restart. Shorter gaps are ignored:
            # start_exploration also drops for single cycles when a pose arrives late.
            if self.last_activity is not None and (now - self.last_activity).to_sec() > 1.0 and self.hold_events < 20:
                self.hold_events += 1
                self.event('held_by_controller', since_s=round(held_since.to_sec(), 1))
            self.last_activity, self.failed_at = now, None
        failed_at = self.failed_at
        if failed_at is not None and (now - failed_at).to_sec() > self.retry_s:
            self.event('planner_retry', after_s=round((now - failed_at).to_sec(), 1), path_seq=seq)
            self.failed_at, self.last_activity = None, now
            self.restart_planner()
            return
        # Motion counts as activity for the stall watchdog.
        if self.motion_ref is None or math.hypot(pose[0] - self.motion_ref[0], pose[1] - self.motion_ref[1]) > 0.3:
            self.motion_ref = pose
            self.last_activity = self.moved_at = now
        if self.nav_fix:
            if held_since is not None or self.moved_at is None:
                self.moved_at = now
            elif refusal_loop(now.to_sec(), self.moved_at.to_sec(),
                              None if self.art_restart is None else self.art_restart.to_sec(), self.stall_s) and \
                    self.way_back.target is None:
                self.event('refusal_loop', idle_s=round((now - self.moved_at).to_sec(), 1),
                           pose=[round(v, 3) for v in pose])
                self.moved_at = now
                self.way_back.force(now.to_sec(), pose)
        if self.last_activity is not None and (now - self.last_activity).to_sec() > self.stall_s:
            self.event('stalled', idle_s=round((now - self.last_activity).to_sec(), 1), path_seq=seq)
            self.last_activity = now
            self.way_back.asked_again(now.to_sec(), pose)
            self.restart_planner()
            return
        if not self.walked or math.hypot(pose[0] - self.walked[-1][0], pose[1] - self.walked[-1][1]) >= 0.5:
            self.walked.append((pose[0], pose[1]))
            del self.walked[:-400]
        asked = self.report_untraversable(now, pose)
        if self.trap.failures > 0 and held_since is None and self.trap_step(now, pose):
            return   # trapped: held where it stands (or an attempt begins with the next cycle)
        if asked:
            # the path being followed leads over the place: dropped, another one is asked for at once
            with self.lock:
                if seq == self.path_seq:
                    self.path, self.cum, self.idx = [], [], 0
            self.art_restart = self.last_activity = now
            self.way_back.asked_again(now.to_sec(), pose)
            self.restart_planner()
            return
        back = what = None
        if held_since is None:           # not while the controller holds the robot
            with self.lock:
                self.way_back.record(pose)
                back, what = self.way_back.step(now.to_sec(), pose)
        if what is not None:
            self.event('way_back_' + what, pose=[round(v, 3) for v in pose], way_backs=self.way_back.count,
                       no_path=bool(self.way_back.for_path),
                       target=None if back is None else [round(v, 3) for v in back])
            if what in ('reached', 'timeout'):
                if what == 'timeout':
                    self.trap.failure(pose, 'way_back_timeout')
                self.last_activity = now
                self.restart_planner()
                return
        if back is not None:
            # the way back: a waypoint like any other; ART (or the AEDE local planner) plans to it over the ground
            # the robot came on
            out = PointStamped()
            out.header.stamp, out.header.frame_id = now, 'map'
            out.point.x, out.point.y, out.point.z = back[0], back[1], pose[2]
            self.waypoint_pub.publish(out)
            return
        if not path:
            return
        # Nearest path point at or after the last one (never backwards), then the look-ahead.
        best, best_d = idx, float('inf')
        for i in range(idx, min(len(path), idx + self.search_points)):
            d = math.hypot(path[i][0] - pose[0], path[i][1] - pose[1])
            if d < best_d:
                best, best_d = i, d
        goal = len(path) - 1
        for i in range(best, len(path)):
            if cum[i] - cum[best] >= self.lookahead:
                goal = i
                break
        with self.lock:
            if seq == self.path_seq:
                self.idx = best
        goal = art_waypoint_index(len(path), goal, self.art)
        art_status = self.art_status
        commit = getattr(self, 'commit', None)
        sent = commit.goal if self.art and commit is not None and commit.goal is not None else path[goal]
        if self.art and art_status is not None and 0.0 <= (now - art_status[1]).to_sec() <= 2.0 and \
                art_unreachable(art_status[0], sent) and \
                (self.art_restart is None or now < self.art_restart or
                 (now - self.art_restart).to_sec() >= self.art_retry_s):
            # ART has no path to the end of this path: the planner is asked for another one now, not after
            # stall_s. The path is dropped: its end is not sent again while PCI plans.
            self.event('art_unreachable', wp=[round(v, 3) for v in sent], pose=[round(v, 3) for v in pose],
                       path_seq=seq, reason=art_status[0].get('reason'), no_path_s=art_status[0].get('no_path_s'),
                       remaining_m=round(cum[-1] - cum[best], 2))
            with self.lock:
                if seq == self.path_seq:
                    self.path, self.cum, self.idx = [], [], 0
            self.report_refused_goal(now, pose, art_status[0], sent)
            self.trap.failure(pose, 'refused')
            self.art_restart = self.last_activity = now
            self.way_back.asked_again(now.to_sec(), pose)
            self.restart_planner()
            return
        target = path[goal]
        if self.art and commit is not None:
            fresh = art_status[0] if art_status is not None and 0.0 <= (now - art_status[1]).to_sec() <= 2.0 else None
            target, what = commit.step(now.to_sec(), pose, target, cum[-1] - cum[best], fresh)
            if what is not None:
                self.event('goal_kept_' + what[0], pose=[round(v, 3) for v in pose], path_seq=seq, **what[1])
        out = PointStamped()
        out.header.stamp, out.header.frame_id = now, 'map'
        out.point.x, out.point.y, out.point.z = target
        self.waypoint_pub.publish(out)
        if self.last_log is None or (now - self.last_log).to_sec() >= self.log_period or target != self.target:
            self.last_log, self.target = now, target
            self.event('waypoint', wp=[round(v, 3) for v in target], pose=[round(v, 3) for v in pose],
                       path_seq=seq, path_idx=best, path_points=len(path), off_path_m=round(best_d, 2),
                       remaining_m=round(cum[-1] - cum[best], 2), planner_ok=self.planner_ok)


if __name__ == '__main__':
    rospy.init_node('gbplanner_robot_bridge')
    Bridge()
    rospy.spin()
