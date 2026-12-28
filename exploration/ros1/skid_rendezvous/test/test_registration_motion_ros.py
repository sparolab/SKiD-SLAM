#!/usr/bin/env python3
"""Exercise asynchronous three-robot registration with real ROS callbacks.

All poses, descriptors and results are synthetic. No Gazebo or robot controller
is started, and this test makes no claim about registration/navigation accuracy.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import xmlrpc.client


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--ros-port', type=int, default=15386)
    parser.add_argument('--verify-map-updates', action='store_true',
                        help='also test approved map revisions in cooperative preparation mode')
    parser.add_argument('--verify-gradient-retirement', action='store_true',
                        help='test the opt-in one-way gradient retirement and stop boundary')
    parser.add_argument('--verify-observation-rotation', action='store_true',
                        help='check that the cooperative observation lease permits yaw only')
    args = parser.parse_args()
    if args.verify_observation_rotation:
        args.verify_gradient_retirement = True
    if args.verify_gradient_retirement:
        args.verify_map_updates = True
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', args.ros_port))
    env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:%d' % args.ros_port,
               ROS_HOSTNAME='127.0.0.1', ROS_LOG_DIR=str(out/'ros_logs'))
    env.pop('ROS_IP', None)
    os.environ.pop('ROS_IP', None)
    os.environ.update(env)
    children, streams, events, statuses = [], [], [], []
    summary = dict(passed=False, fixture='synthetic_ROS_real_CPP_three_robots_no_Gazebo')

    def spawn(command, name):
        stream = (out/(name+'.log')).open('x')
        streams.append(stream)
        child = subprocess.Popen(command, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        children.append(child)
        return child

    try:
        spawn(['roscore', '-p', str(args.ros_port)], 'master')
        master = xmlrpc.client.ServerProxy(env['ROS_MASTER_URI'])
        for _ in range(100):
            try:
                if master.getPid('/registration_motion_test')[0] == 1:
                    break
            except OSError:
                pass
            time.sleep(.05)
        else:
            raise RuntimeError('owned master failed to start')
        master.setParam('/registration_motion_test', '/use_sim_time', True)
        import rospy
        from geometry_msgs.msg import PointStamped, Transform
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Bool, Header, Int8, String
        from skid_msgs.msg import (PoseReferenceStatus, CommergeDescriptor,
            CommergeScanRequest, CommergeRegistrationResult, CommergeMapMergeState,
            CommergeMapDisplaySnapshot)
        from skid_rf_sim.msg import SionnaLinkObservation
        rospy.init_node('registration_motion_test', disable_signals=True)
        robots = ('robot1', 'robot2', 'robot3')
        # roscpp private command-line remaps do not parse YAML arrays.
        rospy.set_param('/rssi_gradient_exploration/robot_ids', list(robots))
        if args.verify_observation_rotation:
            rospy.set_param('/robot2/pathFollower/observationEnabled', True)
        stops, traces, goals, cues = {}, [], {r: [] for r in robots}, {r: [] for r in robots}

        def stop(message, robot):
            stops[robot] = message.data
            traces.append((robot, message.data))

        locks = []
        subscriptions = [
            rospy.Subscriber('/rssi_gradient/events', String, lambda m: events.append(json.loads(m.data)), queue_size=2000),
            rospy.Subscriber('/rssi_gradient/status', String, lambda m: statuses.append(json.loads(m.data)), queue_size=100),
            rospy.Subscriber('/fleet/map_merge/registration_locked', Bool, lambda m: locks.append(m.data), queue_size=10)]
        pubs = {}
        for robot in robots:
            subscriptions += [
                rospy.Subscriber('/'+robot+'/final_stop', Int8, lambda m, r=robot: stop(m, r), queue_size=100),
                rospy.Subscriber('/'+robot+'/gradient_nominal_waypoint', PointStamped,
                                 lambda m, r=robot: goals[r].append(m), queue_size=100)]
            if args.verify_gradient_retirement:
                subscriptions.append(rospy.Subscriber('/'+robot+'/rssi_viewpoint_cue', String,
                    lambda msg, r=robot: cues[r].append(json.loads(msg.data)), queue_size=100))
            for topic, typ in [('pose_reference_status', PoseReferenceStatus), ('state_estimation', Odometry),
                               ('way_point_raw', PointStamped), ('gradient_base_stop', Int8),
                               ('energy_return_active', Bool),
                               ('commerge_transport/adapter/descriptors_out', CommergeDescriptor)]:
                pubs[robot, topic] = rospy.Publisher('/'+robot+'/'+topic, typ, queue_size=30, latch=True)
        clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
        rf = rospy.Publisher('/sionna_observation/links', SionnaLinkObservation, queue_size=50)
        requests = rospy.Publisher('/fleet/commerge_transport/server/scan_requests', CommergeScanRequest, queue_size=20)
        results = rospy.Publisher('/fleet/commerge_transport/server/registration_results', CommergeRegistrationResult, queue_size=20)
        relations = rospy.Publisher('/fleet/map_merge/state', CommergeMapMergeState, queue_size=10)
        snapshots = rospy.Publisher('/fleet/map_merge/display_snapshot', CommergeMapDisplaySnapshot, queue_size=10)
        retired = []
        retirement = rospy.Publisher('/fleet/mtare/retire_gradient', Bool, queue_size=1)
        motion_authorization = {r: rospy.Publisher('/'+r+'/mtare/motion_authorized', Bool, queue_size=1)
                                for r in robots} if args.verify_gradient_retirement else {}
        observation_authorization = rospy.Publisher('/robot2/mtare/observation_authorized', Bool, queue_size=1) \
            if args.verify_observation_rotation else None
        if args.verify_gradient_retirement:
            subscriptions.append(rospy.Subscriber('/fleet/mtare/gradient_retired', Bool,
                                 lambda msg: retired.append(msg.data), queue_size=10))
        root = (Path(os.environ['SKID_CATKIN_WS']) if os.environ.get('SKID_CATKIN_WS')
                else Path(__file__).resolve().parents[4])  # SKID_CATKIN_WS: the catkin workspace with devel/
        command = [str(root/'devel/lib/skid_rendezvous/rssi_gradient_exploration_node'),
                   '__name:=rssi_gradient_exploration', '_enabled:=true', '_official_commerge_enabled:=true',
                   '_gradient_only_premerge:=true', '_gradient_estimator:=grid',
                   '_raw_gradient_guidance:=true',
                   '_gradient_guidance_enabled:=false', '_active_observation_enabled:=false',
                   '_rssi_viewpoint_cue_enabled:=true', '_rssi_viewpoint_guidance_enabled:=false',
                   '_rf_source_mode:=fixed_anchor', '_rf_source_id:=anchor_1',
                   '_stop_on_first_merged_map:=false', '_log_dir:='+str(out/'node')]
        if args.verify_map_updates:
            command.append('_skid_wait_for_cooperative_plan:=true')
        node = spawn(command, 'node')
        recorder_statuses = []
        if args.verify_map_updates:
            subscriptions.append(rospy.Subscriber('/cooperative_observation_recorder/status', String,
                lambda msg: recorder_statuses.append(json.loads(msg.data)), queue_size=100))
            spawn(['rosrun', 'skid_tare', 'cooperative_observation_recorder.py',
                   '_publish_period_s:=0.2'], 'recorder')
        t = 10.
        base = {r: 0 for r in robots}
        missing_base, missing_pose = set(), set()

        def step(count=1):
            nonlocal t
            for _ in range(count):
                t = round(t+.1, 6)
                stamp = rospy.Time.from_sec(t)
                clock.publish(Clock(clock=stamp))
                time.sleep(.015)
                for robot in robots:
                    header = Header(stamp=stamp, frame_id=robot+'/map')
                    if robot not in missing_base:
                        pubs[robot, 'gradient_base_stop'].publish(Int8(base[robot]))
                    pubs[robot, 'pose_reference_status'].publish(PoseReferenceStatus(
                        header=header, robot_id=robot, pose_reference_mode='local_origin',
                        local_map_frame=robot+'/map', origin_initialized=True,
                        origin_epoch=1, origin_source_stamp=rospy.Time.from_sec(1.)))
                    if robot not in missing_pose:
                        odom = Odometry(header=header)
                        odom.pose.pose.orientation.w = 1.
                        pubs[robot, 'state_estimation'].publish(odom)
                    goal = PointStamped(header=header)
                    goal.point.x = 2.
                    pubs[robot, 'way_point_raw'].publish(goal)
                time.sleep(.02)
                for robot in robots:
                    rf.publish(SionnaLinkObservation(source_stamp=rospy.Time.from_sec(t-.1),
                        run_id=1, snapshot_id=int(round(t*10)), tx_id='anchor_1', tx_source_type='fixed_anchor',
                        rx_id=robot, simulated_rx_power_dbm=-50., path_count=1, status='VALID'))
                time.sleep(.06)
                assert node.poll() is None, (out/'node.log').read_text()

        def navigating():
            assert stops == {r: 0 for r in robots}, stops
            assert statuses and not statuses[-1]['terminal'], statuses[-1:]
            assert all(goals[r] and abs(goals[r][-1].point.x-2.) < 1e-6 for r in robots)

        step(20)
        for _ in range(30):
            if stops == {r: 0 for r in robots} and all(goals.values()):
                break
            step()
        navigating()
        assert set(statuses[-1]['robots']) == set(robots), statuses[-1]
        if args.verify_gradient_retirement:
            retirement.publish(Bool(True))
            step(8)
            navigating()
            assert retired and not retired[-1], 'unverified map retired gradient control'
        trace_start = len(traces)
        goal_start = {r:len(goals[r]) for r in robots}
        descriptors = {}
        for robot in robots:
            for key, scans in ((1, 1), (2, 10)):
                d = CommergeDescriptor(header=Header(stamp=rospy.Time.from_sec(5.+key), frame_id=robot+'/map'),
                    robot_id=robot, pose_reference_mode='local_origin', origin_epoch=1,
                    origin_source_stamp=rospy.Time.from_sec(1.), keyframe_id=key,
                    source_stamp=rospy.Time.from_sec(5.+key), local_map_frame=robot+'/map', sensor_frame=robot+'/velodyne',
                    descriptor_backend='solid_official_v2', point_count=100, cached_scan_bytes=1600,
                    submap_scan_count=scans, solid_range=[1.]*40, solid_angle=[1.]*60)
                d.local_sensor_pose.orientation.w = 1.
                descriptors[robot, key] = d
                pubs[robot, 'commerge_transport/adapter/descriptors_out'].publish(d)
                time.sleep(.03)

        def request(number, a, b, key=1):
            q = CommergeScanRequest(header=Header(stamp=rospy.Time.from_sec(t), frame_id=a+'/map'),
                                   request_id=number, descriptor_similarity=.95, sequence_confirmations=0)
            for side, robot in (('target', a), ('source', b)):
                d = descriptors[robot, key]
                for field, value in dict(robot_id=robot, pose_reference_mode='local_origin', origin_epoch=1,
                        origin_source_stamp=d.origin_source_stamp, keyframe_id=key, source_stamp=d.source_stamp,
                        map_frame=robot+'/map', sensor_frame=robot+'/velodyne').items():
                    setattr(q, side+'_'+field, value)
            requests.publish(q)
            time.sleep(.1)
            step(12)
            navigating()
            return q

        def result(q, accepted):
            r = CommergeRegistrationResult()
            for field in q.__slots__:
                if hasattr(r, field):
                    setattr(r, field, copy.deepcopy(getattr(q, field)))
            r.header.stamp = rospy.Time.from_sec(t)
            r.accepted = accepted
            r.terminal_stage = 'GEOMETRY'
            r.geometry_solver_called = r.target_scan_received = r.source_scan_received = True
            r.target_point_count = r.source_point_count = 100
            r.coarse_inliers, r.fitness, r.reverse_fitness = 13, .8, .24
            r.transform_semantics = 'p_target_map = T_target_map_source_map * p_source_map'
            r.transform_source_map_to_target_map.rotation.w = 1.
            results.publish(r)
            time.sleep(.1)
            step(12)
            navigating()

        # Livox keyframes can contain multiple scans; the current official
        # admission contract accepts counts 1..64. Reject this synthetic
        # registration result so a later request for the same pair can proceed.
        q90 = request(90, 'robot1', 'robot3', key=2)
        assert any(e['event']=='native_request' and e['request_id']==90 and e['policy_admitted'] for e in events)
        result(q90, False)
        summary['accumulated_livox_request_preserves_motion'] = True
        q = request(1, 'robot1', 'robot2')
        assert statuses[-1]['native_policy_mode'] == 'WAIT_RESULT'
        result(q, False)
        q = request(2, 'robot1', 'robot2')
        result(q, True)
        q = request(3, 'robot1', 'robot3')
        result(q, True)
        assert statuses[-1]['native_policy_mode'] == 'WAIT_MAP'
        assert statuses[-1]['acceptances'] == 2 and not statuses[-1]['verified_joint_map']
        assert not any(locks), 'registration locked before the complete map was verified'
        step(120)
        navigating()
        assert statuses[-1]['map_wait_timeout_reported']
        assert sum(e['event']=='registration_approved_map_unconfirmed' for e in events) == 1
        assert all(value == 0 for _, value in traces[trace_start:]), traces[trace_start:]
        assert all(len(goals[r]) > goal_start[r] and all(abs(m.point.x-2.) < 1e-6
                   for m in goals[r][goal_start[r]:]) for r in robots)
        summary['registration_waits_preserve_waypoints_and_have_no_stop_pulses'] = True
        summary['map_timeout_is_diagnostic_and_does_not_claim_merge'] = True
        if args.verify_map_updates:
            # Both accepted transforms above are identity. A common translation
            # preserves that approved chain; a change for one robot does not.
            def snapshot(number, translation, bad_robot=None):
                header = Header(stamp=rospy.Time.from_sec(t), frame_id='fleet/map')
                state = CommergeMapMergeState(header=header, anchor_robot='robot1',
                    aligned_robots=list(robots), pose_reference_modes=['local_origin'] * 3,
                    origin_epochs=[1] * 3, origin_source_stamps=[rospy.Time.from_sec(1)] * 3,
                    local_map_frames=[r+'/map' for r in robots], accepted_alignment_count=2,
                    all_configured_robots_aligned=True)
                for robot in robots:
                    tr = Transform()
                    tr.translation.x = translation + (1 if robot == bad_robot else 0)
                    tr.rotation.w = 1
                    state.transforms_common_from_local.append(tr)
                relations.publish(state)
                output = CommergeMapDisplaySnapshot(header=header, ros_run_id=rospy.get_param('/run_id'),
                    snapshot_id=number, state=state,
                    cloud=point_cloud2.create_cloud_xyz32(header, [(0, 0, 0)]),
                    contributing_robot_ids=list(robots))
                snapshots.publish(output)
                step(8)

            snapshot(1, 0)
            assert any(e['event']=='actual_joint_map' and e['snapshot_id']==1 for e in events), events[-15:]
            assert locks and locks[-1], 'verified map did not lock further registration'
            for _ in range(20):
                if statuses[-1]['awaiting_cooperative_plan'] and statuses[-1]['gradient_only_premerge_active']:
                    break
                step()
            assert statuses[-1]['awaiting_cooperative_plan'] and statuses[-1]['gradient_only_premerge_active']
            snapshot(2, 4)
            assert any(e['event']=='actual_joint_map_update_verified' and e['snapshot_id']==2 for e in events), events[-15:]
            assert recorder_statuses and recorder_statuses[-1]['verified_snapshot']==2, recorder_statuses[-3:]
            snapshot(3, 4, 'robot3')
            assert not any(e['event']=='actual_joint_map_update_verified' and e['snapshot_id']==3 for e in events)
            assert recorder_statuses[-1]['error']=='transform_or_origin_changed_needs_new_verification'
            snapshot(4, 5)
            assert any(e['event']=='actual_joint_map_update_verified' and e['snapshot_id']==4 for e in events)
            assert recorder_statuses[-1]['verified_snapshot']==4 and recorder_statuses[-1]['error'] is None
            navigating()
            summary['approved_snapshot_revisions_revalidated_against_fleet_edges'] = True
            if args.verify_gradient_retirement:
                assert any(e['event']=='direction_estimate' for e in events), 'pre-retirement gradient did not run'
                assert all(goals[robot] for robot in robots), 'no pre-retirement local planner waypoint'
                retirement.publish(Bool(True))
                for _ in range(40):
                    step()
                    if retired and retired[-1]: break
                assert retired and retired[-1], 'gradient retirement ACK missing'
                step(5)  # Drain any pre-ACK ROS messages before measuring later emissions.
                assert all(cues[robot] and not cues[robot][-1]['usable'] and
                           cues[robot][-1]['reason'] == 'cooperative_gradient_retired' for robot in robots)
                previous_goals = {robot: len(goals[robot]) for robot in robots}
                previous_estimates = sum(e['event'] in ('direction_estimate', 'prior_radio_map_direction') for e in events)
                step(20)
                retirement.publish(Bool(False))
                step(10)
                assert stops == {robot: 2 for robot in robots}, stops
                assert {robot: len(goals[robot]) for robot in robots} == previous_goals
                assert sum(e['event'] in ('direction_estimate', 'prior_radio_map_direction') for e in events) == previous_estimates
                assert statuses[-1]['gradient_retired'] and not statuses[-1]['gradient_only_premerge_active']
                if args.verify_observation_rotation:
                    for _ in range(12):
                        observation_authorization.publish(Bool(True)); step()
                    assert stops == dict(robot1=2, robot2=1, robot3=2), stops
                    # Observation takes precedence over even a racing old
                    # drive lease. Operator/battery stop still takes priority.
                    for _ in range(12):
                        observation_authorization.publish(Bool(True))
                        motion_authorization['robot2'].publish(Bool(True)); step()
                    assert stops['robot2'] == 1, stops
                    base['robot2'] = 2
                    for _ in range(12):
                        observation_authorization.publish(Bool(True)); step()
                    assert stops['robot2'] == 2, stops
                    base['robot2'] = 0
                    for _ in range(12):
                        observation_authorization.publish(Bool(True)); step()
                    assert stops['robot2'] == 1, stops
                    step(12)
                    assert stops['robot2'] == 2, 'expired observation lease did not stop'
                    observation_authorization.publish(Bool(False)); step(3)
                # A fresh owner heartbeat can release the stop without ever
                # reopening gradient; loss of the heartbeat stops again.
                for _ in range(12):
                    for publisher in motion_authorization.values(): publisher.publish(Bool(True))
                    step()
                assert stops == {robot: 0 for robot in robots}, stops
                assert {robot: len(goals[robot]) for robot in robots} == previous_goals
                assert sum(e['event'] in ('direction_estimate', 'prior_radio_map_direction') for e in events) == previous_estimates
                step(12)
                assert stops == {robot: 2 for robot in robots}, 'lost authorization did not stop the fleet'
                os.killpg(node.pid, signal.SIGINT)
                node.wait(timeout=8)
                retirement_acks_before_restart = len(retired)
                restart_command = [arg if not arg.startswith('_log_dir:=') else '_log_dir:='+str(out/'node_restart')
                                   for arg in command]
                restart_command.append('_skid_gradient_retire_on_start:=true')
                node = spawn(restart_command, 'node_restart')
                for _ in range(40):
                    step()
                    if len(retired) > retirement_acks_before_restart and retired[-1]: break
                assert len(retired) > retirement_acks_before_restart and retired[-1], 'restart did not retain retirement'
                step(15)
                assert stops == {robot: 2 for robot in robots}
                assert {robot: len(goals[robot]) for robot in robots} == previous_goals
                assert sum(e['event'] in ('direction_estimate', 'prior_radio_map_direction') for e in events) == previous_estimates
                summary.update(passed=True, gradient_retired_sticky_and_no_new_estimates=True,
                               stop_held=True, authorization_timeout_stops=True,
                               observation_rotation_tested=args.verify_observation_rotation,
                               persisted_restart_hold=True, last_status=statuses[-1])
                return
        base['robot2'] = 2
        step(12)
        assert stops == dict(robot1=0, robot2=2, robot3=0), stops
        base['robot2'] = 0
        step(12)
        navigating()
        missing_base.add('robot2')
        step(25)
        assert stops == dict(robot1=0, robot2=2, robot3=0), stops
        missing_base.clear()
        step(12)
        navigating()
        missing_pose.add('robot3')
        step(12)
        assert stops == dict(robot1=0, robot2=0, robot3=2), stops
        missing_pose.clear()
        step(12)
        navigating()
        pubs['robot2', 'energy_return_active'].publish(Bool(True))
        step(12)
        assert statuses[-1]['terminal'] and statuses[-1]['reason'] == 'energy_return_preempted'
        assert stops == {r: 2 for r in robots}
        summary.update(passed=True, upstream_stop_and_staleness_preserved=True,
                       pose_staleness_preserved=True, energy_stop_preserved=True, last_status=statuses[-1])
    except BaseException as error:
        summary['error'] = str(error)
        raise
    finally:
        for child in reversed(children):
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
                    try:
                        child.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        os.killpg(child.pid, signal.SIGKILL)
                        child.wait(timeout=2)
        for stream in streams:
            stream.close()
        (out/'events.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in events))
        (out/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
