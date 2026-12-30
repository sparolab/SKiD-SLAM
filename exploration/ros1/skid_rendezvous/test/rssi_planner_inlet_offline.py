#!/usr/bin/env python3
"""Offline test of rssi_planner_inlet_node: no simulator, a private roscore.

  python3 -B rssi_planner_inlet_offline.py        (workspace sourced; exit code 0 = passed)

Feeds the node the messages of rssi_gradient_exploration (cue, arrival samples) and an odometry, and checks
the cue forwarded to the planner, the withdrawal of an unusable or foreign cue, and the arrival sequence of
TARE's judge: touch phase, return to the arrival point (/robot1/rf_arrival_retreat), hold.
The same node has planner_level (SKID_RSSI_ADAPTIVE): the level it sends to the planner, whether the hold level was reached
once, and the planner's report of a global step in the log. The fleet node has not, and must not offer the topic.

Fleet case (independent_rssi false, robot2): there the controller does not act on /<robot>/rf_arrival_hold, so
gbplanner_robot_bridge.py (hold_on_rf_arrival) must hold the robot on it. The node and the bridge run together
against a stand-in for PCI's two Trigger services: the bridge follows a path, publishes the arrival point during
the return, its own position during the hold with PCI stopped, nobody publishes /robot2/final_stop, and the end
of the pre-merge phase releases the hold, starts PCI again and ends the relay of the anchor estimate to the planner.

Team case (guide_until_team_joined, robot3): after robot3's join the guidance goes on until robot1 has joined, as
the latched /robot3/rssi_post_join_guidance shows (true at the join, false when robot1 joins).

Whole-team case (whole_team_rendezvous, robot4 of robot4..6): partial join -> guidance goes on -> at the hold level
0.6 m from a joined teammate it first drives to 2.5 m from it (rf_arrival_retreat) -> holds -> released by max_wait
-> no return on a strong signal or a late join; the whole_team_* events in the log.
"""
import json
import os
import subprocess
import sys
import tempfile
import threading
import time

PORT = int(os.environ.get('RSSI_INLET_TEST_PORT', '11655'))
os.environ['ROS_MASTER_URI'] = 'http://localhost:%d' % PORT
os.environ['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='rssi_inlet_roslog.')

import rospy  # noqa: E402
from geometry_msgs.msg import PointStamped, Vector3Stamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
from std_srvs.srv import Trigger, TriggerResponse  # noqa: E402
from geometry_msgs.msg import Transform  # noqa: E402
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint  # noqa: E402

log_dir = tempfile.mkdtemp(prefix='rssi_inlet_log.')
log_file = log_dir + '/robot1_rssi_inlet.jsonl'
core = subprocess.Popen(['roscore', '-p', str(PORT)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
time.sleep(3.0)
# The thresholds are strings, as robot.launch and gbplanner.launch set them (empty = phase disabled).
rospy.set_param('/rssi_planner_inlet', {'robot': 'robot1', 'independent_rssi': True, 'rf_arrival_hold_dbm': '-40',
                                        'rf_arrival_touch_dbm': '-34', 'rf_arrival_touch_timeout_s': 1000.0,
                                        'planner_level': True, 'log_dir': log_dir})
node = subprocess.Popen(['rosrun', 'skid_rendezvous', 'rssi_planner_inlet_node', '__name:=rssi_planner_inlet'])
fleet = []
failures = []
got = {'cue': None, 'hold': None, 'retreat': None}
try:
    rospy.init_node('rssi_planner_inlet_offline', anonymous=True)
    rospy.Subscriber('/robot1/gbplanner/rssi_cue', Vector3Stamped, lambda m: got.__setitem__('cue', m))
    rospy.Subscriber('/robot1/rf_arrival_hold', Bool, lambda m: got.__setitem__('hold', m.data))
    rospy.Subscriber('/robot1/rf_arrival_retreat', PointStamped, lambda m: got.__setitem__('retreat', m))
    cue_pub = rospy.Publisher('/robot1/rssi_viewpoint_cue', String, queue_size=5)
    got['level'] = None
    rospy.Subscriber('/robot1/gbplanner/rssi_level', Vector3Stamped, lambda m: got.__setitem__('level', m))
    status_pub = rospy.Publisher('/robot1/gbplanner/rssi_status', String, queue_size=5)
    sample_pub = rospy.Publisher('/robot1/rf_arrival_sample', String, queue_size=50)
    odom_pub = rospy.Publisher('/robot1/state_estimation', Odometry, queue_size=5)
    origin = rospy.get_time() - 5.0
    deadline = time.time() + 30.0
    while time.time() < deadline and not (cue_pub.get_num_connections() and sample_pub.get_num_connections()
                                          and odom_pub.get_num_connections() and status_pub.get_num_connections()):
        time.sleep(0.1)
    time.sleep(1.0)

    def check(name, condition, wait_s=5.0):
        end = time.time() + wait_s   # a loaded machine delivers late: the condition may take a moment
        ok = condition()
        while not ok and time.time() < end:
            time.sleep(0.1)
            ok = condition()
        print(('ok   ' if ok else 'FAIL ') + name)
        if not ok:
            failures.append(name)

    def odom(x, y):
        m = Odometry()
        m.header.stamp, m.header.frame_id = rospy.Time.now(), 'robot1/map'
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.orientation.w = x, y, 1.0
        odom_pub.publish(m)

    def cue(usable=True, vector=(0.0, 2.0), source='anchor_1', frame='robot1/map', confidence=0.6, progress=1.5):
        now = rospy.get_time()
        cue_pub.publish(String(json.dumps({
            'schema': 'rssi_viewpoint_cue_v1', 'frame_id': frame, 'origin_epoch': 7, 'origin_source_stamp_s': origin,
            'stamp_s': now - 0.01, 'usable': usable, 'vector_xy': list(vector), 'source_stamp_s': now - 0.2,
            'own_pose_source_stamp_s': now - 0.2, 'rf_source_mode': 'fixed_anchor', 'rf_source_id': source,
            'signal_confidence': confidence, 'progress_reference_m': progress, 'lambda_rf': 0.5, 'validity_s': 10.0})))
        return now - 0.2

    def samples(level, x, y, seconds=1.0):
        end = time.time() + seconds
        while time.time() < end:
            now = rospy.get_time()
            odom(x, y)
            sample_pub.publish(String(json.dumps({
                'schema': 'rf_arrival_sample_v1', 'frame_id': 'robot1/map', 'origin_epoch': 7,
                'origin_source_stamp_s': origin, 'source_stamp_s': now - 0.01, 'rssi_dbm': level,
                'rf_source_mode': 'fixed_anchor', 'rf_source_id': 'anchor_1'})))
            time.sleep(0.1)

    odom(0.0, 0.0)
    stamp = cue()

    def cue_is(x, y, z=None, at=None):
        c = got['cue']
        return (c is not None and abs(c.vector.x - x) < 1e-9 and abs(c.vector.y - y) < 1e-9
                and (z is None or abs(c.vector.z - z) < 1e-9) and c.header.frame_id == 'robot1/map'
                and (at is None or abs(c.header.stamp.to_sec() - at) < 1e-3))

    check('usable cue forwarded: direction x confidence, progress reference, RF stamp',
          lambda: cue_is(0.0, 0.6, 1.5, stamp))
    cue(usable=False)
    check('unusable cue: the last usable one is kept for cue_hold_s (2 s), then withdrawn', lambda: cue_is(0.0, 0.0))
    cue(vector=(1.0, 0.0))
    check('cue forwarded again', lambda: cue_is(0.6, 0.0))
    cue(vector=(0.0, 1.0), source='anchor_2')
    check('cue of another RF source withdraws the direction', lambda: cue_is(0.0, 0.0))
    cue(vector=(1.0, 0.0))
    check('cue forwarded again', lambda: cue_is(0.6, 0.0))
    cue(vector=(0.0, 1.0), frame='robot2/map')
    check('cue in another frame withdraws the direction', lambda: cue_is(0.0, 0.0))

    def level_is(dbm, reached):
        m = got['level']
        return (m is not None and (m.vector.x, m.vector.y, m.vector.z) == (dbm, -40.0, float(reached))
                and m.header.frame_id == 'robot1/map' and abs(rospy.get_time() - m.header.stamp.to_sec()) < 20.0)

    check('planner level: nothing sent before the first sample', lambda: got['level'] is None, wait_s=0.0)
    samples(-55.0, 0.0, 0.0)
    check('below the arrival level: no hold, no retreat', lambda: got['hold'] is False and got['retreat'] is None)
    check('planner level: the level, the hold level, not reached yet', lambda: level_is(-55.0, False))
    samples(-39.0, 10.0, 0.0)     # arrival level at (10, 0): touch phase, the planner keeps planning
    check('planner level: the hold level is reached', lambda: level_is(-39.0, True))
    check('arrival level reached: touch phase, still no hold',
          lambda: got['hold'] is False and got['retreat'] is None and 'TOUCH start' in open(log_file).read())
    samples(-33.0, 12.0, 0.0)     # touch level at (12, 0): return to (10, 0)
    check('touched: return to the arrival point is requested',
          lambda: got['hold'] is False and got['retreat'] is not None
          and abs(got['retreat'].point.x - 10.0) < 0.05 and abs(got['retreat'].point.y) < 0.05)
    samples(-36.0, 10.3, 0.0)     # back within 0.8 m of the arrival point
    check('at the arrival point: hold', lambda: got['hold'] is True)
    stamp_before = got['retreat'].header.stamp
    time.sleep(1.0)
    check('the retreat request has ended', lambda: got['retreat'].header.stamp == stamp_before, wait_s=0.0)
    lines = [json.loads(line) for line in open(log_file)]
    transitions = [e['transition'] for e in lines if e.get('event') == 'rf_arrival_transition']
    check('log holds the judge transitions (%d)' % len(transitions),
          lambda: any('TOUCH start' in t for t in transitions) and any('RETREAT (touched' in t for t in transitions)
          and any('HOLD at retreat point' in t for t in transitions), wait_s=0.0)
    samples(-50.0, 10.3, 0.0)
    check('planner level: once reached it stays reached when the level falls', lambda: level_is(-50.0, True))
    status_pub.publish(String(json.dumps({'schema': 'gbplanner_rssi_global_v1', 'state': 'repeating', 'forced': True, 'chosen': 7})))
    status_pub.publish(String(json.dumps({'schema': 'something_else', 'chosen': 8})))
    check('planner global: the report of a global step is in the log, with the place and the level',
          lambda: [(e['step']['chosen'], round(e['pose'][0], 1), e['rssi_dbm']) for e in map(json.loads, open(log_file))
                   if e.get('event') == 'planner_global'] == [(7, 10.3, -50.0)])

    # ------------------------------------------------------------------ fleet case: the bridge holds the robot
    fleet_log = tempfile.mkdtemp(prefix='rssi_inlet_fleet_log.')
    calls = {'auto': 0, 'stop': 0}
    seen = {'hold': None, 'waypoint': None}

    def trigger(name):
        def handle(_request):
            calls[name] += 1
            return TriggerResponse(success=True, message='')
        return handle
    rospy.Service('/robot2/planner_control_interface/std_srvs/automatic_planning', Trigger, trigger('auto'))
    rospy.Service('/robot2/planner_control_interface/std_srvs/stop', Trigger, trigger('stop'))
    rospy.set_param('/rssi_planner_inlet_fleet', {
        'robot': 'robot2', 'independent_rssi': False, 'rf_arrival_hold_dbm': '-40', 'rf_arrival_touch_dbm': '-34',
        'rf_arrival_touch_timeout_s': 1000.0, 'target_enabled': True, 'log_dir': fleet_log})
    rospy.set_param('/robot2/gbplanner_robot_bridge', {
        'robot': 'robot2', 'wait_for_start': True, 'start_delay_s': 0.5, 'stop_planner_when_held': True,
        'hold_on_rf_arrival': True, 'log_dir': fleet_log})
    fleet.append(subprocess.Popen(['rosrun', 'skid_rendezvous', 'rssi_planner_inlet_node',
                                   '__name:=rssi_planner_inlet_fleet']))
    fleet.append(subprocess.Popen(['rosrun', 'skid_exploration', 'gbplanner_robot_bridge.py',
                                   '__ns:=/robot2', '__name:=gbplanner_robot_bridge']))
    rospy.Subscriber('/robot2/rf_arrival_hold', Bool, lambda m: seen.__setitem__('hold', m.data))
    seen['guidance'] = None
    rospy.Subscriber('/robot2/rssi_post_join_guidance', Bool, lambda m: seen.__setitem__('guidance', m.data))
    rospy.Subscriber('/robot2/way_point_raw_frame_raw', PointStamped, lambda m: seen.__setitem__('waypoint', m))
    odom2 = rospy.Publisher('/robot2/state_estimation', Odometry, queue_size=5)
    sample2 = rospy.Publisher('/robot2/rf_arrival_sample', String, queue_size=50)
    start2 = rospy.Publisher('/robot2/start_exploration', Bool, queue_size=1, latch=True)
    premerge2 = rospy.Publisher('/robot2/gradient_only_premerge_active', Bool, queue_size=1, latch=True)
    path2 = rospy.Publisher('/robot2/gbplanner/trajectory', MultiDOFJointTrajectory, queue_size=1)
    estimate2 = rospy.Publisher('/robot2/rssi_anchor_estimate', String, queue_size=2)
    seen['target'] = None
    rospy.Subscriber('/robot2/gbplanner/rssi_target', PointStamped, lambda m: seen.__setitem__('target', m))

    def estimate(x):
        estimate2.publish(String(json.dumps({
            'schema': 'rssi_anchor_estimate_v1', 'frame_id': 'robot2/map', 'usable': True,
            'stamp_s': rospy.get_time() - 0.01, 'rf_source_mode': 'fixed_anchor', 'rf_source_id': 'anchor_1',
            'xy': [x, 0.0], 'radius_m': 2.0, 'samples': 40, 'baseline_m': 25.0, 'rms_db': 0.1, 'p0_dbm': -28.0})))
    at = {'x': 0.0, 'run': True}
    origin2 = rospy.get_time() - 5.0

    def drive():   # the robot's odometry, 10 Hz, as long as the case runs
        while at['run'] and not rospy.is_shutdown():
            m = Odometry()
            m.header.stamp, m.header.frame_id = rospy.Time.now(), 'robot2/map'
            m.pose.pose.position.x, m.pose.pose.orientation.w = at['x'], 1.0
            odom2.publish(m)
            time.sleep(0.1)
    threading.Thread(target=drive, daemon=True).start()

    def samples2(level, x, seconds=1.0):
        at['x'] = x
        end = time.time() + seconds
        while time.time() < end:
            sample2.publish(String(json.dumps({
                'schema': 'rf_arrival_sample_v1', 'frame_id': 'robot2/map', 'origin_epoch': 7,
                'origin_source_stamp_s': origin2, 'source_stamp_s': rospy.get_time() - 0.01, 'rssi_dbm': level,
                'rf_source_mode': 'fixed_anchor', 'rf_source_id': 'anchor_1'})))
            time.sleep(0.1)

    def path(x0, x1):
        message = MultiDOFJointTrajectory()
        for x in (x0, x1):
            point = MultiDOFJointTrajectoryPoint()
            transform = Transform()
            transform.translation.x, transform.rotation.w = x, 1.0
            point.transforms.append(transform)
            message.points.append(point)
        path2.publish(message)

    def waypoint_is(x, tolerance=0.06):
        w = seen['waypoint']
        return w is not None and (rospy.Time.now() - w.header.stamp).to_sec() < 1.0 and abs(w.point.x - x) < tolerance

    deadline = time.time() + 30.0
    while time.time() < deadline and not (sample2.get_num_connections() and path2.get_num_connections()
                                          and odom2.get_num_connections() >= 2 and start2.get_num_connections()
                                          and estimate2.get_num_connections()):
        time.sleep(0.1)
    estimate(20.0)
    check('fleet: pre-merge, the anchor estimate is relayed to the planner',
          lambda: seen['target'] is not None and abs(seen['target'].point.x - 20.0) < 1e-6
          and abs(seen['target'].point.z - 2.0) < 1e-6)
    start2.publish(Bool(True))
    check('fleet: released by the controller, the bridge starts PCI', lambda: calls['auto'] == 1, wait_s=15.0)
    path(0.0, 10.0)
    check('fleet: the bridge follows the planner path', lambda: waypoint_is(2.0))
    samples2(-55.0, 0.0)
    check('fleet: below the arrival level no hold', lambda: seen['hold'] is False and calls['stop'] == 0)
    check('fleet: without planner_level the topic does not exist',
          lambda: '/robot2/gbplanner/rssi_level' not in [name for name, _ in rospy.get_published_topics()], wait_s=0.0)
    samples2(-39.0, 5.0)
    samples2(-33.0, 7.0)
    check('fleet: touched, the arrival point is the waypoint', lambda: waypoint_is(5.0))
    samples2(-36.0, 5.3)
    check('fleet: hold published by the judge', lambda: seen['hold'] is True)
    check('fleet: the bridge holds: own position is the waypoint, PCI stopped',
          lambda: waypoint_is(5.3) and calls['stop'] == 1 and calls['auto'] == 1)
    check('fleet: nobody but the controller owns final_stop (no publisher here)',
          lambda: '/robot2/final_stop' not in [name for name, _ in rospy.get_published_topics()], wait_s=0.0)
    path(5.3, 15.0)
    time.sleep(1.0)
    check('fleet: a path arriving during the hold is not followed', lambda: waypoint_is(5.3), wait_s=0.0)
    premerge2.publish(Bool(False))   # the verified joint map ends the pre-merge phase, as for TARE
    check('fleet: end of the pre-merge phase releases the hold', lambda: seen['hold'] is False)
    check('fleet: and says there is no guidance after it (rssi_post_join_guidance false)',
          lambda: seen['guidance'] is False)
    estimate(30.0)
    time.sleep(1.0)
    check('fleet: after the pre-merge phase the anchor estimate is not relayed any more',
          lambda: abs(seen['target'].point.x - 20.0) < 1e-6, wait_s=0.0)
    check('fleet: the bridge starts PCI again', lambda: calls['auto'] == 2, wait_s=15.0)
    path(5.3, 15.0)
    check('fleet: and follows its path again', lambda: waypoint_is(7.3))
    at['run'] = False

    # ------------------------------------------------------------------ team case: guidance after the join
    # guide_until_team_joined: the guidance goes on after robot3's join while robot1 is not joined, and
    # /robot3/rssi_post_join_guidance (heha_robot_bridge.py, SKID_HEHA_GUIDE_UNTIL_TEAM_JOINED) says so.
    team_log = tempfile.mkdtemp(prefix='rssi_inlet_team_log.')
    seen['guidance3'] = None
    rospy.set_param('/rssi_planner_inlet_team', {
        'robot': 'robot3', 'independent_rssi': False, 'rf_arrival_hold_dbm': '-40', 'rf_arrival_touch_dbm': '-34',
        'guide_until_team_joined': True, 'team': 'robot1,robot3', 'log_dir': team_log})
    fleet.append(subprocess.Popen(['rosrun', 'skid_rendezvous', 'rssi_planner_inlet_node',
                                   '__name:=rssi_planner_inlet_team']))
    rospy.Subscriber('/robot3/rssi_post_join_guidance', Bool, lambda m: seen.__setitem__('guidance3', m.data))
    joined3 = rospy.Publisher('/robot3/coop/joined', Bool, queue_size=1, latch=True)
    joined1 = rospy.Publisher('/robot1/coop/joined', Bool, queue_size=1, latch=True)
    deadline = time.time() + 30.0
    while time.time() < deadline and not (joined3.get_num_connections() and joined1.get_num_connections()):
        time.sleep(0.1)
    time.sleep(1.0)
    check('team: nothing on rssi_post_join_guidance before the join', lambda: seen['guidance3'] is None, wait_s=0.0)
    joined3.publish(Bool(True))
    check('team: joined while robot1 is not: the guidance goes on', lambda: seen['guidance3'] is True)
    joined1.publish(Bool(True))
    check('team: robot1 joined: the guidance ends', lambda: seen['guidance3'] is False)
    def events():
        return [json.loads(line) for line in open(team_log + '/robot3_rssi_inlet.jsonl') if line.strip()]
    check('team: log has joined_team (guidance_continues) and post_join_guidance_ended (team_joined)',
          lambda: any(e.get('event') == 'joined_team' and e.get('guidance_continues') is True for e in events())
          and any(e.get('event') == 'post_join_guidance_ended' and e.get('why') == 'team_joined' for e in events()))

    # ------------------------------------------------------------------ whole-team case (whole_team_rendezvous)
    # robot4 of a team robot4,robot5,robot6: joined with robot5 only, it keeps the guidance, keeps its distance from
    # robot5 (shared pose 0.6 m away) at the hold level, holds, is released by max_wait (4 s here) and stays released.
    wt_log = tempfile.mkdtemp(prefix='rssi_inlet_whole_team_log.')
    wt = {'guidance': None, 'hold': None, 'retreat': None}
    rospy.set_param('/rssi_planner_inlet_whole_team', {
        'robot': 'robot4', 'independent_rssi': False, 'rf_arrival_hold_dbm': '-40', 'rf_arrival_touch_dbm': '-34',
        'guide_until_team_joined': True, 'team': 'robot4,robot5,robot6', 'whole_team_rendezvous': True,
        'whole_team_max_wait_s': 4.0, 'whole_team_spacing_m': 2.0, 'log_dir': wt_log})
    fleet.append(subprocess.Popen(['rosrun', 'skid_rendezvous', 'rssi_planner_inlet_node',
                                   '__name:=rssi_planner_inlet_whole_team']))
    rospy.Subscriber('/robot4/rssi_post_join_guidance', Bool, lambda m: wt.__setitem__('guidance', m.data))
    rospy.Subscriber('/robot4/rf_arrival_hold', Bool, lambda m: wt.__setitem__('hold', m.data))
    rospy.Subscriber('/robot4/rf_arrival_retreat', PointStamped, lambda m: wt.__setitem__('retreat', m))
    joined4 = rospy.Publisher('/robot4/coop/joined', Bool, queue_size=1, latch=True)
    joined5 = rospy.Publisher('/robot5/coop/joined', Bool, queue_size=1, latch=True)
    joined6 = rospy.Publisher('/robot6/coop/joined', Bool, queue_size=1, latch=True)
    odom4 = rospy.Publisher('/robot4/state_estimation', Odometry, queue_size=5)
    sample4 = rospy.Publisher('/robot4/rf_arrival_sample', String, queue_size=50)
    mate4 = rospy.Publisher('/robot4/gbplanner/coop/mate', Odometry, queue_size=5)
    deadline = time.time() + 30.0
    while time.time() < deadline and not (joined4.get_num_connections() and joined6.get_num_connections() and
                                          sample4.get_num_connections() and mate4.get_num_connections()):
        time.sleep(0.1)
    time.sleep(1.0)

    def samples4(level, x, y, seconds=1.0, mate=None):
        end = time.time() + seconds
        while time.time() < end:
            now = rospy.get_time()
            m = Odometry()
            m.header.stamp, m.header.frame_id = rospy.Time.now(), 'robot4/map'
            m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.orientation.w = x, y, 1.0
            odom4.publish(m)
            if mate is not None:
                o = Odometry()
                o.header.stamp, o.header.frame_id, o.child_frame_id = rospy.Time.now(), 'robot4/map', 'robot5/map'
                o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.orientation.w = mate[0], mate[1], 1.0
                mate4.publish(o)
            sample4.publish(String(json.dumps({
                'schema': 'rf_arrival_sample_v1', 'frame_id': 'robot4/map', 'origin_epoch': 7,
                'origin_source_stamp_s': origin, 'source_stamp_s': now - 0.01, 'rssi_dbm': level,
                'rf_source_mode': 'fixed_anchor', 'rf_source_id': 'anchor_1'})))
            time.sleep(0.1)

    def wt_events():
        return [json.loads(line) for line in open(wt_log + '/robot4_rssi_inlet.jsonl') if line.strip()]
    samples4(-45.0, 0.0, 0.0)
    joined5.publish(Bool(True))
    joined4.publish(Bool(True))
    check('whole team: joined with robot5 only: the guidance goes on', lambda: wt['guidance'] is True)
    samples4(-45.0, 0.0, 0.0, mate=(0.6, 0.0))
    check('whole team: below the hold level: no hold', lambda: wt['hold'] is False and wt['retreat'] is None)
    samples4(-39.0, 0.0, 0.0, mate=(0.6, 0.0))
    check('whole team: hold level reached 0.6 m from robot5: drive to 2.5 m from it first',
          lambda: wt['hold'] is False and wt['retreat'] is not None and abs(wt['retreat'].point.x + 1.9) < 0.05
          and abs(wt['retreat'].point.y) < 0.05)
    samples4(-39.0, -1.8, 0.0, mate=(0.6, 0.0))
    check('whole team: 2.4 m from robot5: hold', lambda: wt['hold'] is True and wt['guidance'] is True)
    held_at = time.time()
    samples4(-39.0, -1.8, 0.0, seconds=2.0)
    check('whole team: still held before max_wait', lambda: wt['hold'] is True, wait_s=0.0)
    check('whole team: released by max_wait (4 s)', lambda: wt['hold'] is False and wt['guidance'] is False,
          wait_s=8.0)
    check('whole team: the release came after about max_wait', lambda: time.time() - held_at > 3.0, wait_s=0.0)
    joined6.publish(Bool(True))
    samples4(-30.0, -1.8, 0.0, seconds=1.5)
    check('whole team: no return after the timeout (strong signal, late join)',
          lambda: wt['hold'] is False and wt['guidance'] is False, wait_s=0.0)
    check('whole team: log has arrival, spacing, hold_start and release (max_wait)',
          lambda: [e['event'] for e in wt_events() if e['event'].startswith('whole_team_')] ==
          ['whole_team_arrival', 'whole_team_spacing', 'whole_team_hold_start', 'whole_team_release'] and
          [e.get('cause') for e in wt_events() if e['event'] == 'whole_team_release'] == ['max_wait'])
finally:
    if failures or sys.exc_info()[0] is not None:
        os.system('tail -n 6 %s/robot1_rssi_inlet.jsonl' % log_dir)
    node.terminate()
    for process in fleet:
        process.terminate()
    for process in fleet:
        process.wait()
    core.terminate()
    node.wait()
    core.wait()
print('PASSED' if not failures else 'FAILED: %d' % len(failures))
sys.exit(1 if failures else 0)
