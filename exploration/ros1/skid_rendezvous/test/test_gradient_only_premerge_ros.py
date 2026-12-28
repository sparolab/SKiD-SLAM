#!/usr/bin/env python3
"""Synthetic ROS events through the real C++ two-phase controller, no Gazebo.

This validates phase/stop/waypoint wiring, not radio or navigation performance.
The local planner's gradient-only selection itself is covered by its separate C++ tests.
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
    parser.add_argument('--ros-port', type=int, default=14385)
    parser.add_argument('--run-until-merged', action='store_true',
                        help='Check unbudgeted premerge and terminal verified-map completion')
    parser.add_argument('--no-travel-prerequisite', action='store_true',
                        help='Use distinct newer LiDAR observations at zero displacement and the native 0m request gate')
    parser.add_argument('--fixed-anchor', action='store_true',
                        help='Test fixed_anchor/anchor_1 phase wiring with explicitly synthetic RF, not RF accuracy')
    parser.add_argument('--wait-cooperative', action='store_true',
                        help='Keep gradient exploration after verified map while cooperative planning is unready')
    args = parser.parse_args()
    if args.wait_cooperative and args.run_until_merged:
        parser.error('--wait-cooperative cannot be combined with --run-until-merged')
    out = args.output_dir.resolve()
    if out.exists():
        raise RuntimeError('refusing existing output directory')
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', args.ros_port))
    out.mkdir(parents=True)
    env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:%d' % args.ros_port,
               ROS_HOSTNAME='127.0.0.1', ROS_LOG_DIR=str(out / 'ros_logs'))
    env.pop('ROS_IP', None)
    os.environ.update(env)
    children, streams, events = [], [], []
    summary = dict(passed=False, fixture='synthetic_ROS_real_CPP_no_Gazebo_no_navigation_claim')

    def spawn(command, name):
        stream = (out / (name + '.log')).open('x')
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
                if master.getPid('/gradient_only_phase_test')[0] == 1:
                    break
            except OSError:
                pass
            time.sleep(.05)
        else:
            raise RuntimeError('owned master failed to start')
        master.setParam('/gradient_only_phase_test', '/use_sim_time', True)
        import rospy
        from geometry_msgs.msg import PointStamped, Transform
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Bool, Header, Int8, String
        from skid_msgs.msg import PoseReferenceStatus
        from skid_rf_sim.msg import SionnaLinkObservation
        from skid_msgs.msg import (CommergeDescriptor, CommergeScanRequest,
            CommergeRegistrationResult, CommergeMapMergeState, CommergeMapDisplaySnapshot)
        rospy.init_node('gradient_only_phase_test', disable_signals=True)
        flags, stops, nominal, statuses, stop_trace = {}, {}, {'robot1': [], 'robot2': []}, [], []
        def stop_callback(message, robot):
            stops[robot]=message.data
            stop_trace.append(dict(robot_id=robot, stamp_s=rospy.Time.now().to_sec(), value=message.data))
        subscriptions = [
            rospy.Subscriber('/rssi_gradient/events', String,
                             lambda m: events.append(json.loads(m.data)), queue_size=2000),
            rospy.Subscriber('/rssi_gradient/status', String,
                             lambda m: statuses.append(json.loads(m.data)), queue_size=100)]
        pubs = {}
        for robot in nominal:
            subscriptions += [
                rospy.Subscriber('/' + robot + '/gradient_only_premerge_active', Bool,
                                 lambda m, r=robot: flags.__setitem__(r, m.data)),
                rospy.Subscriber('/' + robot + '/final_stop', Int8,
                                 lambda m, r=robot: stop_callback(m, r)),
                rospy.Subscriber('/' + robot + '/gradient_nominal_waypoint', PointStamped,
                                 lambda m, r=robot: nominal[r].append(m), queue_size=100)]
            for topic, typ in [('pose_reference_status', PoseReferenceStatus), ('state_estimation', Odometry),
                               ('way_point_raw', PointStamped), ('gradient_base_stop', Int8),
                               ('commerge_transport/adapter/descriptors_out', CommergeDescriptor)]:
                pubs[robot, topic] = rospy.Publisher('/' + robot + '/' + topic, typ, queue_size=20, latch=True)
        clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
        native = rospy.Publisher('/fleet/commerge_transport/server/native_sequence_state', String, queue_size=10)
        request_pub = rospy.Publisher('/fleet/commerge_transport/server/scan_requests', CommergeScanRequest, queue_size=10)
        result_pub = rospy.Publisher('/fleet/commerge_transport/server/registration_results', CommergeRegistrationResult, queue_size=10)
        relation_pub = rospy.Publisher('/fleet/map_merge/state', CommergeMapMergeState, queue_size=10)
        map_pub = rospy.Publisher('/fleet/map_merge/display_snapshot', CommergeMapDisplaySnapshot, queue_size=10)
        rf_pub = (rospy.Publisher('/sionna_observation/links', SionnaLinkObservation, queue_size=20)
                  if args.fixed_anchor else None)
        root = (Path(os.environ['SKID_CATKIN_WS']) if os.environ.get('SKID_CATKIN_WS')
                else Path(__file__).resolve().parents[4])  # SKID_CATKIN_WS: the catkin workspace with devel/
        command = [str(root / 'devel/lib/skid_rendezvous/rssi_gradient_exploration_node'),
                   '__name:=rssi_gradient_exploration', '_enabled:=true', '_gradient_estimator:=grid',
                   '_raw_gradient_guidance:=true', '_moving_peer_cue_enabled:=true',
                   '_gradient_guidance_enabled:=false', '_rssi_viewpoint_cue_enabled:=true',
                   '_rssi_viewpoint_guidance_enabled:=false', '_gradient_only_premerge:=true',
                   '_stop_on_first_merged_map:=false', '_active_observation_enabled:=true',
                   '_task_time_limit_s:=8', '_task_distance_limit_m:=16', '_log_dir:=' + str(out / 'node')]
        if args.fixed_anchor:
            command.remove('_moving_peer_cue_enabled:=true')
            command.remove('_active_observation_enabled:=true')
            command += ['_rf_source_mode:=fixed_anchor', '_rf_source_id:=anchor_1',
                        '_moving_peer_cue_enabled:=false', '_active_observation_enabled:=false']
            summary['RF_fixture'] = 'Synthetic constant -50 dBm; phase/source wiring only, not measured Sionna'
        if args.run_until_merged:
            command.remove('_stop_on_first_merged_map:=false')
            command += ['_run_until_merged:=true', '_stop_on_first_merged_map:=true']
        if args.wait_cooperative:
            command += ['_skid_wait_for_cooperative_plan:=true']
        node = spawn(command, 'node')
        summary['node_command'] = command
        time.sleep(.8)
        t = 10.
        positions = ({'robot1': (0., 0.), 'robot2': (0., 0.)} if args.no_travel_prerequisite
                     else {'robot1': (4., 0.), 'robot2': (3.2, 0.)})
        minimum_travel = 0. if args.no_travel_prerequisite else 3.
        summary['native_minimum_sequence_travel_m'] = minimum_travel
        summary['matched_observation_displacements_m'] = {r:xy[0] for r,xy in positions.items()}
        upstream_stop = {'robot1': 0, 'robot2': 0}

        def step(count=1):
            nonlocal t
            for _ in range(count):
                t = round(t + .1, 6)
                stamp = rospy.Time.from_sec(t)
                clock.publish(Clock(clock=stamp))
                time.sleep(.01)
                for robot, xy in positions.items():
                    header = Header(stamp=stamp, frame_id=robot + '/map')
                    pubs[robot, 'gradient_base_stop'].publish(Int8(upstream_stop[robot]))
                    pubs[robot, 'pose_reference_status'].publish(PoseReferenceStatus(
                        header=header, robot_id=robot, pose_reference_mode='local_origin',
                        local_map_frame=robot+'/map', origin_initialized=True, origin_epoch=1,
                        origin_source_stamp=rospy.Time.from_sec(1.)))
                    odom = Odometry(header=header)
                    odom.pose.pose.position.x, odom.pose.pose.position.y = xy
                    odom.pose.pose.orientation.w = 1.
                    pubs[robot, 'state_estimation'].publish(odom)
                    goal = PointStamped(header=header)
                    goal.point.x, goal.point.y = xy[0]+2., xy[1]
                    pubs[robot, 'way_point_raw'].publish(goal)
                if rf_pub is not None:
                    # Allow odometry callbacks to populate the timestamped pose
                    # history. The source time stays one step behind receipt.
                    time.sleep(.02)
                    for robot in positions:
                        rf_pub.publish(SionnaLinkObservation(
                            source_stamp=rospy.Time.from_sec(t-.1), run_id=1,
                            snapshot_id=int(round(t*10)), tx_id='anchor_1',
                            tx_source_type='fixed_anchor', rx_id=robot,
                            simulated_rx_power_dbm=-50., path_count=1, status='VALID'))
                time.sleep(.055)
                if node.poll() is not None:
                    raise RuntimeError('C++ node exited: ' + (out/'node.log').read_text())

        def flags_equal(value):
            assert flags == {'robot1': value, 'robot2': value}, flags

        step(12)
        # TCPROS connections can complete after the first simulated second.
        # Wait for fresh poses/waypoints on both robots before testing motion.
        for _ in range(30):
            if stops == {'robot1': 0, 'robot2': 0} and all(nominal.values()):
                break
            step()
        flags_equal(True)
        assert stops == {'robot1': 0, 'robot2': 0}, stops
        assert all(nominal.values()), 'premerge normal waypoint chain not forwarded'
        if args.fixed_anchor:
            assert statuses[-1]['rf_source_contract_ready'], statuses[-1]
            assert statuses[-1]['rf_source_id'] == 'anchor_1', statuses[-1]
            summary['both_fixed_anchor_receiver_contracts_ready'] = True
        source_s = t
        desc = {}

        def observation(d):
            return dict(robot_id=d.robot_id, map_frame=d.local_map_frame, sensor_frame=d.sensor_frame,
                        pose_reference_mode='local_origin', origin_epoch=1, origin_source_stamp_s=1.,
                        scan_id=d.keyframe_id, stamp_s=d.source_stamp.to_sec(),
                        local_x=d.local_sensor_pose.position.x, local_y=0., local_yaw=0., backend='solid')

        for robot, xy in positions.items():
            for scan, stamp_s, x in [(1, 2., 0.), (8, source_s, xy[0])]:
                d = CommergeDescriptor(robot_id=robot, local_map_frame=robot+'/map', sensor_frame=robot+'/velodyne',
                    pose_reference_mode='local_origin', origin_epoch=1, origin_source_stamp=rospy.Time.from_sec(1.),
                    keyframe_id=scan, source_stamp=rospy.Time.from_sec(stamp_s), descriptor_backend='solid',
                    point_count=100, cached_scan_bytes=1600, submap_scan_count=10, solid_range=[1.], solid_angle=[1.])
                d.header = Header(stamp=d.source_stamp, frame_id=robot+'/map')
                d.local_sensor_pose.position.x=x; d.local_sensor_pose.orientation.w=1.
                desc[robot, scan] = d
                pubs[robot, 'commerge_transport/adapter/descriptors_out'].publish(d)
                time.sleep(.05)
        track = dict(robot_a='robot1', robot_b='robot2', confirmations=5, similarity=.7, track_generation=1,
                     hypotheses=[dict(x=0., y=0., yaw=0.)], gates=dict(similarity_pass=True, confirmation_count_pass=True))
        for side, robot in [('a', 'robot1'), ('b', 'robot2')]:
            track['anchor_'+side] = observation(desc[robot, 1]);track['matched_'+side] = observation(desc[robot, 8])
            track['travel_'+side+'_m'] = positions[robot][0];track['gates']['travel_'+side+'_pass'] = True
        evidence = dict(schema='native_sequence_state_v1', authority='patched_online_matcher_first_anchor',
                        publish_stamp_s=t, state_input_stamp_s=t, sequence=1, instance=1, tracks=[track],
                        config=dict(minimum_sequence_travel_m=minimum_travel, similarity_threshold=.65, confirmation_count=3,
                                    sequence_translation_tolerance_m=3., sequence_rotation_tolerance_rad=.35))
        native.publish(String(json.dumps(evidence)));time.sleep(.1);step(3)
        flags_equal(True)
        assert any(e['event']=='common_observation_entered' for e in events), events[-5:]
        assert stops == {'robot1': 0, 'robot2': 0}, 'common candidate stopped gradient-only local planner'
        assert not any(e['event']=='goal_issued' for e in events), 'old observation override emitted'
        summary['common_candidate_preserves_gradient_phase_and_both_local_planner'] = True
        if args.run_until_merged:
            # Real controller callbacks, deliberately simulated time and motion.
            # This is not an actual navigation or RF result.
            t += 200.;positions['robot1']=(30.,0.);positions['robot2']=(30.,0.)
            before={r:len(v) for r,v in nominal.items()};step(12)
            flags_equal(True)
            assert stops=={'robot1':0,'robot2':0}, stops
            assert not statuses[-1]['terminal'] and not statuses[-1]['observation_budget_active']
            assert all(statuses[-1]['robots'][r]['task_travel_m']>16 for r in nominal)
            assert all(len(nominal[r])>before[r] for r in nominal)
            summary['premerge_time_and_distance_budget_crossing_keeps_local_planner'] = True
            upstream_stop['robot2']=2;step(12)
            assert stops=={'robot1':0,'robot2':2}, stops
            upstream_stop['robot2']=0;step(12)
            assert stops=={'robot1':0,'robot2':0}, stops
            summary['premerge_upstream_safety_preserved'] = True
        request = CommergeScanRequest(header=Header(stamp=rospy.Time.from_sec(t), frame_id='robot1/map'),
                                      request_id=1, descriptor_similarity=.7, sequence_confirmations=5)
        for side, robot in [('target', 'robot1'), ('source', 'robot2')]:
            for key, value in dict(robot_id=robot, pose_reference_mode='local_origin', origin_epoch=1,
                                   origin_source_stamp=rospy.Time.from_sec(1.), keyframe_id=8,
                                   source_stamp=rospy.Time.from_sec(source_s), map_frame=robot+'/map',
                                   sensor_frame=robot+'/velodyne').items():
                setattr(request, side+'_'+key, value)
        # A current-origin request with a missing descriptor stays deferred.
        # It must not interrupt either robot, including a transient callback stop.
        deferred = copy.deepcopy(request)
        deferred.request_id = 99
        deferred.target_keyframe_id = 999
        trace_begin = len(stop_trace)
        before = {r:len(v) for r,v in nominal.items()}
        request_pub.publish(deferred);time.sleep(.1);step(3)
        assert any(e['event']=='native_request' and e['request_id']==99 and
                   not e['policy_admitted'] for e in events), events[-5:]
        assert stops == {'robot1': 0, 'robot2': 0}, stops
        assert all(e['value']==0 for e in stop_trace[trace_begin:]), stop_trace[trace_begin:]
        for robot in nominal:
            assert len(nominal[robot]) > before[robot]
            assert all(abs(m.point.x-positions[robot][0]-2.) < 1e-6
                       for m in nominal[robot][before[robot]:]), robot
        summary['deferred_admission_preserves_local_planner_waypoints_without_stop_pulse'] = True
        request_pub.publish(request);time.sleep(.1);step(3)
        flags_equal(True)
        assert stops == {'robot1': 0, 'robot2': 0}, 'pending real request interrupted navigation'
        assert any(e['event']=='native_request' and e['policy_admitted'] for e in events), events[-5:]
        summary['admitted_request_keeps_navigation'] = True
        approved = CommergeRegistrationResult()
        for name in request.__slots__:
            if hasattr(approved, name):setattr(approved, name, copy.deepcopy(getattr(request, name)))
        approved.header.stamp=rospy.Time.from_sec(t)
        approved.accepted=True;approved.terminal_stage='GEOMETRY';approved.geometry_solver_called=True
        approved.target_scan_received=True;approved.source_scan_received=True
        approved.target_point_count=100;approved.source_point_count=100
        approved.coarse_inliers=13;approved.fitness=.8;approved.reverse_fitness=.24
        approved.transform_semantics='p_target_map = T_target_map_source_map * p_source_map'
        approved.transform_source_map_to_target_map.rotation.w=1.
        approved.transform_source_map_to_target_map.translation.x=5.
        result_pub.publish(approved);time.sleep(.1);step(3)
        flags_equal(True)
        assert stops == {'robot1': 0, 'robot2': 0}, 'approval interrupted navigation'
        summary['approval_alone_does_not_switch_phase'] = True
        if args.run_until_merged:
            # Advance continuously so a clock jump does not independently trip
            # the stale-pose safety guard while checking for request stop pulses.
            step(212);flags_equal(True)
            assert not statuses[-1]['terminal'], statuses[-1]
            assert stops=={'robot1':0,'robot2':0}, stops
            summary['approval_wait_beyond_ten_seconds_not_terminal'] = True
        identity=Transform();identity.rotation.w=1.
        relation=CommergeMapMergeState(header=Header(stamp=rospy.Time.from_sec(t), frame_id='fleet/map'),
            aligned_robots=['robot1','robot2'], pose_reference_modes=['local_origin','local_origin'],
            origin_epochs=[1,1], origin_source_stamps=[rospy.Time.from_sec(1.)]*2,
            local_map_frames=['robot1/map','robot2/map'], accepted_alignment_count=1,
            transforms_common_from_local=[identity,copy.deepcopy(approved.transform_source_map_to_target_map)])
        bad=copy.deepcopy(relation);bad.transforms_common_from_local[1].translation.x=6.
        relation_pub.publish(bad);time.sleep(.1);step(2);flags_equal(True)
        bad=copy.deepcopy(relation);bad.header.stamp=request.header.stamp
        relation_pub.publish(bad);time.sleep(.1);step(2);flags_equal(True)
        relation_pub.publish(relation);time.sleep(.1);step(2);flags_equal(True)
        assert stops == {'robot1': 0, 'robot2': 0}
        summary['invalid_or_stale_relation_and_relation_alone_do_not_switch'] = True
        header=Header(stamp=rospy.Time.from_sec(t), frame_id='fleet/map')
        snapshot=CommergeMapDisplaySnapshot(header=header, ros_run_id=rospy.get_param('/run_id'),
            snapshot_id=1, state=relation, contributing_robot_ids=['robot1'],
            cloud=point_cloud2.create_cloud_xyz32(header, [(0.,0.,0.),(1.,1.,0.)]))
        map_pub.publish(snapshot);time.sleep(.1);step(2);flags_equal(True)
        assert stops == {'robot1': 0, 'robot2': 0}
        assert all(e['value']==0 for e in stop_trace[trace_begin:]), stop_trace[trace_begin:]
        for robot in nominal:
            assert all(abs(m.point.x-positions[robot][0]-2.) < 1e-6
                       for m in nominal[robot][before[robot]:]), robot
        summary['result_relation_and_map_waits_keep_navigation_without_stop_pulse'] = True
        snapshot.contributing_robot_ids=['robot1','robot2']
        map_pub.publish(snapshot);time.sleep(.1);step(12);flags_equal(args.wait_cooperative)
        if args.wait_cooperative:
            assert stops == {'robot1': 0, 'robot2': 0}, stops
            assert statuses[-1]['verified_joint_map'] and statuses[-1]['awaiting_cooperative_plan'], statuses[-1]
            assert statuses[-1]['phase'] == 'MERGED_COOPERATIVE_PREPARING_GRADIENT', statuses[-1]
            assert statuses[-1]['gradient_only_premerge_active'], statuses[-1]
            assert any(e['event'] == 'actual_joint_map' for e in events)
            assert not any(e['event'] == 'exploration_phase_transition' for e in events)
            before_wait = {robot: len(values) for robot, values in nominal.items()}
            step(20);flags_equal(True)
            assert all(len(nominal[robot]) > before_wait[robot] for robot in nominal), nominal
            summary.update(passed=True, verified_map_keeps_gradient_until_real_cooperative_plan=True,
                           last_status=statuses[-1], stop_trace=stop_trace)
            print(json.dumps(summary, indent=2))
            return
        if args.run_until_merged:
            assert stops=={'robot1':2,'robot2':2}, stops
            assert statuses[-1]['terminal'] and statuses[-1]['verified_joint_map'], statuses[-1]
            assert statuses[-1]['reason']=='native_merged_correctness_requires_posthoc_GT'
            assert sum(e['event']=='run_completed' for e in events)==1
            assert not any(e['event']=='goal_issued' for e in events)
            summary.update(passed=True, verified_map_is_only_planned_completion=True,
                           last_status=statuses[-1], stop_trace=stop_trace)
            print(json.dumps(summary,indent=2))
            return
        assert stops == {'robot1': 0, 'robot2': 0}, stops
        assert statuses[-1]['phase']=='POST_MERGE_LOCAL' and not statuses[-1]['terminal'], statuses[-1]
        assert not statuses[-1]['observation_budget_active']
        summary['verified_actual_joint_map_switches_to_nonterminal_local_planner'] = True
        late=copy.deepcopy(request);late.request_id=2;late.header.stamp=rospy.Time.from_sec(t)
        request_pub.publish(late);time.sleep(.1);step(3);flags_equal(False)
        assert stops=={'robot1':0,'robot2':0}, 'late new request rearmed postmerge stop'
        assert not any(e['event']=='native_request' and e['request_id']==2 for e in events)
        summary['late_new_request_cannot_rearm_postmerge_wait'] = True
        # A much later clock and travelled distance exceed both fulfilled old
        # observation budgets. Keep own poses fresh: only those budgets vanish.
        t += 20.;positions['robot1']=(30.,0.);positions['robot2']=(30.,0.)
        before={r:len(v) for r,v in nominal.items()};step(12);flags_equal(False)
        assert not statuses[-1]['terminal'] and stops=={'robot1':0,'robot2':0}, statuses[-1]
        assert all(len(nominal[r])>before[r] for r in nominal)
        summary['fulfilled_time_and_distance_budgets_do_not_stop_postmerge_local_planner'] = True
        upstream_stop['robot2']=2
        for _ in range(12):
            step()
            if stops=={'robot1':0,'robot2':2}:break
        assert stops=={'robot1':0,'robot2':2}, ('postmerge upstream safety not observed',stops,stop_trace[-10:])
        summary['postmerge_upstream_safety_preserved'] = True
        transitions=[e for e in events if e['event']=='exploration_phase_transition']
        assert len(transitions)==1 and not transitions[0]['GT_correctness_claimed']
        assert not any(e['event'] in ('goal_issued','run_completed') for e in events)
        for index, conflicting in enumerate(('_rssi_viewpoint_guidance_enabled:=true',
                                              '_gradient_guidance_enabled:=true',
                                              '_stop_on_first_merged_map:=true')):
            key=conflicting.split(':=')[0]
            invalid_command=[arg for arg in command if not arg.startswith(key+':=') and
                             not arg.startswith('__name:=') and not arg.startswith('_log_dir:=')]
            invalid_command += [conflicting, '__name:=invalid_phase_contract_'+str(index),
                                '_log_dir:='+str(out/('invalid_node_'+str(index)))]
            invalid_node=spawn(invalid_command, 'invalid_contract_'+str(index))
            assert invalid_node.wait(timeout=3)!=0, 'conflicting mode accepted: '+conflicting
        summary['conflicting_legacy_guidance_or_terminal_mode_rejected_at_startup'] = True
        summary.update(passed=True, last_status=statuses[-1], transitions=transitions,
                       nominal_counts={r:len(v) for r,v in nominal.items()}, stop_trace=stop_trace)
    except BaseException as error:
        summary['error']=str(error)
        if 'stop_trace' in locals():summary['stop_trace']=stop_trace
        raise
    finally:
        for child in reversed(children):
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid,signal.SIGTERM)
                    try:child.wait(timeout=2)
                    except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=2)
        for stream in streams:stream.close()
        (out/'events.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in events))
        (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__ == '__main__':
    main()
