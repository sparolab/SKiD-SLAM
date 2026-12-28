#!/usr/bin/env python3
"""Replay RF and receiver poses through the C++ ROS node on an isolated master."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import xmlrpc.client


def observation_gradients(records):
    gradients = {}
    for r in records:
        if r.get("update_trigger") != "accepted_directed_RF":
            continue
        key = (r["rx_id"], int(round(r["latest_RF_attempt_source_s"] * 1e9)))
        assert key not in gradients, key
        cue = r["rssi_viewpoint_cue"]
        fields = ("frame_id", "origin_epoch", "usable", "raw_source", "source_stamp_s", "used_rf_ids", "vector_xy")
        value = {field: cue.get(field) for field in fields}
        value["native_raw_xy"] = r["diagnostics"]["raw_gradient_cue"].get("vector_xy")
        value["retained_rf_ids"] = [m["rf_id"] for m in r["history"]]
        gradients[key] = value
    return gradients


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--ros-port', type=int, default=14381)
    parser.add_argument('--baseline', action='store_true')
    parser.add_argument('--fixed-anchor', action='store_true',
                        help='exercise explicitly typed anchor_1 with receiver-only pose contexts')
    parser.add_argument('--invalid-source-type', action='store_true',
                        help='negative fixed-source contract test before experiment readiness')
    parser.add_argument('--rf-fixture', type=Path,
                        help='replay actual Sionna worker links and receiver-local own_poses without changing RF values/timestamps')
    parser.add_argument('--robot-count', type=int, choices=(2,3), default=2)
    parser.add_argument('--independent', action='store_true', help='replay the same inputs in the independent mission')
    parser.add_argument('--compare-reference', type=Path, help='compare every admitted observation to an original-mode replay directory')
    args = parser.parse_args()
    if args.independent and not args.rf_fixture:
        parser.error('--independent requires --rf-fixture')
    if args.compare_reference and not args.independent:
        parser.error('--compare-reference requires --independent')
    if args.invalid_source_type and not args.fixed_anchor:
        parser.error('--invalid-source-type requires --fixed-anchor')
    if args.rf_fixture and (not args.fixed_anchor or args.invalid_source_type):
        parser.error('--rf-fixture requires --fixed-anchor and excludes --invalid-source-type')
    actual_fixture = json.loads(args.rf_fixture.read_text()) if args.rf_fixture else None
    robots = tuple('scout'+str(i) for i in range(1,args.robot_count+1))
    if args.robot_count==3 and not actual_fixture:
        parser.error('Three-Scout fixture requires actual --fixed-anchor --rf-fixture records')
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
    children, streams, events, received = [], [], [], []
    summary = dict(passed=False, baseline=args.baseline, fixed_anchor=args.fixed_anchor,
                   fixture='synthetic_ROS_input_real_CPP_bridge_no_Gazebo_no_physical_motion')
    if actual_fixture:
        summary.update(fixture=actual_fixture.get('description', 'recorded_RF_and_receiver_local_pose_replay_real_CPP'),
                       actual_RF_fixture=str(args.rf_fixture.resolve()), RF_values_or_source_timestamps_changed=False)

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
                if master.getPid('/rssi_viewpoint_cue_test')[0] == 1:
                    break
            except OSError:
                pass
            time.sleep(.05)
        else:
            raise RuntimeError('owned master failed to start')
        master.setParam('/rssi_viewpoint_cue_test', '/use_sim_time', True)
        import rospy
        from geometry_msgs.msg import PointStamped, PoseStamped
        from nav_msgs.msg import Odometry, Path as RosPath
        from rosgraph_msgs.msg import Clock
        from sensor_msgs import point_cloud2
        from sensor_msgs.msg import PointCloud2, PointField
        from std_msgs.msg import Header, Int8, String
        from skid_msgs.msg import PoseReferenceStatus
        from skid_rf_sim.msg import SionnaLinkObservation
        def source_time(value):
            # ROS stores integer nanoseconds. Avoid from_sec's float truncation
            # introducing a spurious 1 ns difference in exact replay checks.
            if actual_fixture:
                ns = int(round(value * 1_000_000_000))
                return rospy.Time(ns // 1_000_000_000, ns % 1_000_000_000)
            return rospy.Time.from_sec(value)
        rospy.init_node('rssi_viewpoint_cue_test', disable_signals=True)
        latest, nominal, stops, pubs = {}, {r:[] for r in robots}, {r:[] for r in robots}, {}
        subscribers = [rospy.Subscriber('/rssi_gradient/events', String,
                        lambda m: events.append(json.loads(m.data)), queue_size=2000)]

        def cue_callback(message, robot):
            value = json.loads(message.data)
            latest[robot] = value
            received.append(dict(robot_id=robot, payload=value))

        for robot in nominal:
            subscribers += [
                rospy.Subscriber('/' + robot + '/rssi_viewpoint_cue', String,
                                 lambda m, r=robot: cue_callback(m, r), queue_size=1000),
                rospy.Subscriber('/' + robot + '/gradient_nominal_waypoint', PointStamped,
                                 lambda m, r=robot: nominal[r].append(m), queue_size=1000),
                rospy.Subscriber('/' + robot + '/final_stop', Int8,
                                 lambda m, r=robot: stops[r].append(m.data), queue_size=1000)]
            for topic, typ in [('pose_reference_status', PoseReferenceStatus), ('state_estimation', Odometry),
                               ('way_point_raw', PointStamped), ('gradient_base_stop', Int8),
                               ('sensor_coverage_planner/local_path', RosPath), ('terrain_map', PointCloud2)]:
                pubs[robot, topic] = rospy.Publisher('/' + robot + '/' + topic, typ, queue_size=20, latch=True)
        clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
        rf = rospy.Publisher('/sionna_observation/links', SionnaLinkObservation, queue_size=50)
        root = (Path(os.environ['SKID_CATKIN_WS']) if os.environ.get('SKID_CATKIN_WS')
                else Path(__file__).resolve().parents[4])  # SKID_CATKIN_WS: the catkin workspace with devel/
        command = [str(root / 'devel/lib/skid_rendezvous/rssi_gradient_exploration_node'),
                   '__name:=rssi_gradient_exploration', '_enabled:=true', '_gradient_estimator:=grid',
                   '_raw_gradient_guidance:=true', '_moving_peer_cue_enabled:=' + str(not args.fixed_anchor).lower(),
                   # Deliberately conflicting launch input proves the invariant.
                   '_gradient_guidance_enabled:=' + str(not bool(actual_fixture)).lower(),
                   '_rssi_viewpoint_cue_enabled:=true',
                   '_rssi_viewpoint_guidance_enabled:=' + str(not args.baseline and not actual_fixture).lower(),
                   '_active_observation_enabled:=false', '_log_dir:=' + str(out / 'node')]
        if args.fixed_anchor:
            command += ['_rf_source_mode:=fixed_anchor', '_rf_source_id:=anchor_1']
        if actual_fixture:
            command += ['_gradient_only_premerge:=' + str(not args.independent).lower(),
                        '_independent_rssi:=' + str(args.independent).lower(), '_stop_on_first_merged_map:=false']
        if args.robot_count==3:
            rospy.set_param('/rssi_gradient_exploration/robot_ids',list(robots))
            command += ['_official_commerge_enabled:=' + str(not args.independent).lower()]
        node = spawn(command, 'node')
        summary['node_command'] = command
        time.sleep(1.)
        t = min(p['source_stamp_s'] for p in actual_fixture['own_poses']) - 2.1 if actual_fixture else 10.
        snapshot = 0
        epoch = {r:1 for r in robots}
        positions = {r:(0.,0.) for r in robots}
        fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(('x', 'y', 'z', 'intensity'))]

        def step(xy=None, omit_pose=(), at_time=None, own_positions=None):
            nonlocal t
            t = round(t + .1, 6) if at_time is None else at_time
            if own_positions is not None:
                positions.update(own_positions)
            if xy is not None:
                positions['robot1'] = xy
                positions['robot2'] = (.5*xy[0], .5*xy[1])
            stamp = source_time(t)
            clock.publish(Clock(clock=stamp))
            time.sleep(.006)
            for robot, point in positions.items():
                header = Header(stamp=stamp, frame_id=robot + '/map')
                pubs[robot, 'gradient_base_stop'].publish(Int8(0))
                pubs[robot, 'pose_reference_status'].publish(PoseReferenceStatus(
                    header=header, robot_id=robot, pose_reference_mode='local_origin',
                    local_map_frame=robot+'/map', origin_initialized=True, origin_epoch=epoch[robot],
                    origin_source_stamp=rospy.Time.from_sec(1.)))
                if robot not in omit_pose:
                    odom = Odometry(header=header)
                    odom.pose.pose.position.x, odom.pose.pose.position.y = point
                    odom.pose.pose.orientation.w = 1.
                    pubs[robot, 'state_estimation'].publish(odom)
                goal = PointStamped(header=header)
                goal.point.x, goal.point.y = point[0]+2., point[1]
                pubs[robot, 'way_point_raw'].publish(goal)
                route = RosPath(header=header)
                for distance in (-2.5, -2., -1.5, -1., -.5, 0., .5, 1., 1.5, 2., 2.5):
                    pose = PoseStamped(header=header)
                    pose.pose.position.x, pose.pose.position.y = point[0]+distance, point[1]
                    pose.pose.orientation.w = 1.
                    route.poses.append(pose)
                pubs[robot, 'sensor_coverage_planner/local_path'].publish(route)
                cloud = [(point[0]+i*.2, point[1]+j*.2, 0., 0.)
                         for i in range(-17,18) for j in range(-6,7)]
                pubs[robot, 'terrain_map'].publish(point_cloud2.create_cloud(header, fields, cloud))
            time.sleep(.035)
            if node.poll() is not None:
                raise RuntimeError('C++ node exited: ' + (out/'node.log').read_text())

        def radio(status='VALID', source_type=None):
            nonlocal snapshot
            snapshot += 1
            links = [('anchor_1', 'robot1'), ('anchor_1', 'robot2')] if args.fixed_anchor else \
                    [('robot2', 'robot1'), ('robot1', 'robot2')]
            for tx, rx in links:
                x, y = positions['robot1']
                rf.publish(SionnaLinkObservation(source_stamp=rospy.Time.from_sec(t), run_id=1,
                    snapshot_id=snapshot, tx_id=tx, rx_id=rx,
                    tx_source_type=(source_type if source_type is not None else
                                    'fixed_anchor' if args.fixed_anchor else ''),
                    simulated_rx_power_dbm=-60.-4.*x+2.*y,
                    path_count=1 if status == 'VALID' else 0, status=status))
            if args.fixed_anchor:
                # A shared RF stream still carries robot-to-robot links. These
                # extreme unrelated values must never enter anchor history.
                for tx, rx in [('robot2', 'robot1'), ('robot1', 'robot2')]:
                    rf.publish(SionnaLinkObservation(source_stamp=rospy.Time.from_sec(t), run_id=1,
                        snapshot_id=snapshot, tx_id=tx, rx_id=rx, tx_source_type='moving_peer',
                        simulated_rx_power_dbm=1000.+snapshot, path_count=1, status='VALID'))
            time.sleep(.09)

        for _ in range(20):
            step()
        assert set(latest) == set(nominal), 'cue channels missing'
        assert all(not c['usable'] for c in latest.values()), 'no RF must not create cue'
        if args.fixed_anchor:
            assert not any(c['rf_source_contract_ready'] for c in latest.values())
            assert all(0 not in values for values in stops.values()), 'fixed source released before contract readiness'
        else:
            assert all(nominal.values()), 'normal local planner forwarding must work without RF'
            assert all(0 in values for values in stops.values()), 'unchanged base-stop forwarding missing'
        if args.invalid_source_type:
            radio(source_type='moving_peer')
            for _ in range(12):
                step()
            assert all(c['rf_source_contract_failed'] and not c['rf_source_contract_ready'] and
                       not c['usable'] for c in latest.values()), latest
            radio()  # A later valid record cannot erase the failed input contract.
            for _ in range(12):
                step()
            assert all(not c['usable'] and c['rf_source_contract_failed'] for c in latest.values()), latest
            assert all(0 not in values for values in stops.values())
            durable = [json.loads(line) for line in (out/'node/cpp_controller.jsonl').read_text().splitlines()]
            assert not any(e['event'] == 'startup_local_pose_readiness' for e in durable)
            assert not any(e['event'] == 'actual_directed_RF' for e in durable)
            summary.update(passed=True, wrong_source_type_fails_before_readiness=True,
                           sticky_contract_failure_verified=True)
            return 0
        no_rf_counts = {r: len(v) for r, v in nominal.items()}
        if actual_fixture:
            # Infrastructure world/model poses and transmitter coordinates are
            # intentionally absent from this consumer-facing replay fixture.
            grouped = {}
            for pose in actual_fixture['own_poses']:
                grouped.setdefault(pose['source_stamp_s'], {})[pose['robot_id']] = (pose['x'], pose['y'])
            links = {}
            for link in actual_fixture['links']:
                links.setdefault(link['source_stamp_s'], []).append(link)
            replayed = []
            for stamp, own_positions in sorted(grouped.items()):
                step(at_time=stamp, own_positions=own_positions)
                for link in links.get(stamp, []):
                    assert link['source_stamp_s'] == stamp
                    message = SionnaLinkObservation()
                    for field, value in link.items():
                        if field == 'source_stamp_s':
                            message.source_stamp = source_time(value)
                        elif hasattr(message, field):
                            # Match the real sensor node's JSON null -> ROS NaN
                            # representation. Preserve NO_PATH; never invent RSSI.
                            if value is None and field in ('simulated_rx_power_dbm', 'path_gain_db', 'path_gain_linear'):
                                value = float('nan')
                            setattr(message, field, value)
                    rf.publish(message)
                    replayed.append(link)
                time.sleep(.09)
            for _ in range(3):
                step()
            assert all(c['usable'] for c in latest.values()), latest
            assert all(c['rf_source_contract_ready'] and c['rf_source_id'] == 'anchor_1' and
                       c['tx_source_type'] == 'fixed_anchor' and c['peer_pose_source_stamp_s'] is None and
                       c['peer_frame_id'] is None for c in latest.values()), latest
            final_sources = {r: c['source_stamp_s'] for r, c in latest.items()}
            expected_sources = {r: max(v['source_stamp_s'] for v in replayed
                                       if v['tx_id'] == 'anchor_1' and v['rx_id'] == r and v['status'] == 'VALID')
                                for r in latest}
            # Python and roscpp can round the same integer ROS nanoseconds
            # to adjacent float64 seconds. Compare message time in its own units.
            def nanoseconds(seconds):
                return int(round(seconds * 1_000_000_000))
            assert all(nanoseconds(final_sources[r]) == nanoseconds(expected_sources[r]) for r in robots)
            durable = [json.loads(line) for line in (out/'node/cpp_controller.jsonl').read_text().splitlines()]
            admitted = [e for e in durable if e['event'] == 'actual_directed_RF' and e.get('history_admitted')]
            assert len(admitted) == sum(v['tx_id'] == 'anchor_1' and v['status'] == 'VALID' for v in replayed)
            original_by_key = {(v['snapshot_id'], v['tx_id'], v['rx_id']): v for v in replayed}
            for event in admitted:
                original = original_by_key[event['snapshot_id'], event['tx_id'], event['rx_id']]
                assert event['rssi_dbm'] == original['simulated_rx_power_dbm']
                assert nanoseconds(event['source_stamp_s']) == nanoseconds(original['source_stamp_s'])
                assert event['tx_source_type'] == 'fixed_anchor'
                assert event['admitted_measurement_pose']['peer_xy'] is None
                assert event['admitted_measurement_pose']['peer_frame'] is None
                actual_own = event['admitted_measurement_pose']['own_xy']
                assert actual_own == list(grouped[original['source_stamp_s']][event['rx_id']])
            assert any(e['event'] == 'RF_source_ignored' for e in durable), 'mixed stream not exercised'
            assert not any(e['event'] == 'goal_issued' and e.get('mode') == 'GRADIENT' for e in durable)
            # Fresh receiver odometry cannot refresh the actual last RF stamp.
            while t <= max(final_sources.values()) + 10.4:
                step()
            assert all(not c['usable'] for c in latest.values()), latest
            usable = [row for row in received if row['payload'].get('usable')]
            assert {row['robot_id'] for row in usable} == set(robots)
            if args.compare_reference:
                reference = json.loads((args.compare_reference/'summary.json').read_text())
                assert reference['passed'] and reference['gradient_only_premerge_mode']
                with (args.compare_reference/'node/cpp_controller.jsonl').open() as f:
                    expected = observation_gradients(json.loads(line) for line in f)
                actual = observation_gradients(durable)
                assert actual.keys() == expected.keys() and len(actual) == len(admitted)
                for key, value in actual.items():
                    assert value == expected[key], (key, value, expected[key])
                summary['gradient_parity'] = dict(compared_records=len(actual),
                    source_counts=dict(Counter(v["raw_source"] or "unavailable" for v in actual.values())),
                    identical_fields=list(next(iter(actual.values()))), max_abs_vector_difference=0.0,
                    per_receiver=dict(Counter(rx for rx, _ in actual)))
            summary.update(passed=True, actual_RF_records_replayed=len(replayed),
                           receivers=list(robots),
                           usable_cues_by_receiver={r:sum(v['robot_id']==r for v in usable) for r in robots},
                           no_path_records_replayed=sum(v['status'] == 'NO_PATH' for v in replayed),
                           no_path_null_encoded_as_ROS_nan_not_numeric_RSSI=True,
                           actual_anchor_RF_records_admitted=len(admitted),
                           receiver_pose_association_exact=True, no_anchor_coordinates_or_peer_pose=True,
                           gradient_only_premerge_mode=not args.independent, independent_rssi=args.independent,
                           moving_peer_RF_excluded_from_anchor_history=True,
                           actual_last_valid_RF_source_s=final_sources,
                           own_odometry_does_not_refresh_RF_time=True, cue_count=len(received),
                           actual_CPP_producer_payloads=str(out/'published_cues.jsonl'))
            return 0
        locations = [(-1.,-1.), (0.,-1.), (1.,-1.), (1.,0.), (1.,1.),
                     (0.,1.), (-1.,1.), (-1.,0.), (0.,0.)]
        for xy in locations:
            for _ in range(5):
                step(xy)
            radio()
        for _ in range(3):
            step()
        assert all(c['usable'] for c in latest.values()), latest
        originals = {r: dict(c) for r, c in latest.items()}
        sources = {r: c['source_stamp_s'] for r, c in originals.items()}
        assert all(c['raw_source'] == 'grid_sum' for c in originals.values())
        assert originals['robot1']['frame_id'] == 'robot1/map'
        assert originals['robot2']['frame_id'] == 'robot2/map'
        assert all(isinstance(c['origin_epoch'], int) for c in originals.values())
        if args.fixed_anchor:
            assert all(c['rf_source_mode'] == 'fixed_anchor' and c['rf_source_id'] == 'anchor_1' and
                       c['tx_source_type'] == 'fixed_anchor' and c['rf_source_contract_ready'] for c in originals.values())
            assert all(c['peer_id'] is None and c['peer_pose_source_stamp_s'] is None and
                       c['peer_frame_id'] is None for c in originals.values()), originals
            assert all(0 in values for values in stops.values()), 'source readiness did not release startup hold'
        radio('NO_PATH')
        assert all(c['usable'] and not c['current_rf_valid'] for c in latest.values()), latest
        start_hold = len(received)
        while t <= max(sources.values()) + 10.4:
            step()
        held = received[start_hold:]
        for row in held:
            c, robot = row['payload'], row['robot_id']
            if not c.get('usable'):
                continue
            assert c['cached_direction_reused']
            assert c['current_rf_status'] == 'NO_PATH'
            assert c['source_stamp_s'] == sources[robot], 'odometry refreshed RF source time'
            assert c['vector_xy'] == originals[robot]['vector_xy'], 'NO_PATH changed held vector'
            assert c['used_rf_ids'] == originals[robot]['used_rf_ids'], 'fake RF history introduced'
            assert abs(c['effective_lambda'] - .5*(1.-c['source_age_s']/10.)) < 1.e-10
        assert any(c['payload'].get('usable') and c['payload'].get('source_age_s', 0) > 9. for c in held)
        assert all(not c['usable'] and c['effective_lambda'] == 0. for c in latest.values()), latest
        assert all(len(v) > no_rf_counts[r] for r, v in nominal.items())
        summary['NO_PATH_hold_decay_expiry_verified'] = True
        summary['actual_last_valid_RF_source_s'] = sources

        # Reacquire actual RF, then stop ONLY the peer pose stream. Both
        # directions must fail closed; resuming poses alone cannot revive them.
        radio()
        for _ in range(3):
            step()
        assert all(c['usable'] for c in latest.values()), latest
        for _ in range(12):
            step(omit_pose=('robot2',))
        if args.fixed_anchor:
            assert latest['robot1']['usable'] and not latest['robot2']['usable'], latest
        else:
            assert all(not c['usable'] for c in latest.values()), latest
        for _ in range(4):
            step()
        if args.fixed_anchor:
            assert latest['robot1']['usable'] and not latest['robot2']['usable'], latest
        else:
            assert all(not c['usable'] for c in latest.values()), 'pose continuity reset revived old RF'
        summary['receiver_only_freshness' if args.fixed_anchor else 'stale_peer_and_pose_continuity_guards_verified'] = True

        # New valid measurements in the new context can recover a direction;
        # an origin reset then invalidates both directed caches immediately.
        for xy in locations:
            for _ in range(5):
                step(xy)
            radio()
        for _ in range(3):
            step()
        assert all(c['usable'] for c in latest.values()), latest
        epoch['robot1'] += 1
        for _ in range(4):
            step()
        # The history API isolates receiver contexts. The existing experiment
        # controller separately ends the whole run on any origin epoch reset;
        # preserve that operational safety policy in both source modes.
        assert all(not c['usable'] for c in latest.values()), latest
        summary['origin_reset_invalidates_both_caches_verified'] = True
        durable = [json.loads(line) for line in (out/'node/cpp_controller.jsonl').read_text().splitlines()]
        started = next(e for e in durable if e['event'] == 'controller_started')
        assert started['external_gradient_guidance_requested'] is True
        assert started['gradient_guidance_enabled'] is False
        assert started['external_gradient_waypoint_override_enabled'] is False
        assert started['rssi_viewpoint_cue_enabled'] is True
        assert started['rssi_viewpoint_guidance_enabled'] is (not args.baseline)
        if args.fixed_anchor:
            admitted = [e for e in durable if e['event'] == 'actual_directed_RF' and e.get('history_admitted')]
            assert admitted and all(e['tx_id'] == 'anchor_1' and e['tx_source_type'] == 'fixed_anchor' for e in admitted)
            assert all(e['admitted_measurement_pose']['peer_xy'] is None and
                       e['admitted_measurement_pose']['peer_frame'] is None for e in admitted)
            assert any(e['event'] == 'RF_source_ignored' for e in durable)
            summary['moving_peer_RF_excluded_from_anchor_history'] = True
        assert not [e for e in durable if e['event'] == 'goal_issued' and e.get('mode') == 'GRADIENT']
        assert any(e['event'] == 'guidance_candidate_scored' and e.get('changed_selection') for e in durable), \
            'fixture did not exercise an external Raw score change'
        forwarded = [e for e in durable if e['event'] == 'local_planner_waypoint_forwarded']
        assert {e['robot_id'] for e in forwarded} == {'robot1', 'robot2'}
        summary.update(passed=True, cue_count=len(received), final_waypoints_forwarded=len(forwarded),
                       no_external_gradient_goals_verified=True, existing_raw_ranking_change_exercised=True,
                       actual_CPP_producer_payloads=str(out/'published_cues.jsonl'))
    except Exception as exc:
        summary['error'] = str(exc)
        raise
    finally:
        for child in reversed(children):
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
        for child in reversed(children):
            try:
                child.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(timeout=5.)
        for stream in streams:
            stream.close()
        (out/'summary.json').write_text(json.dumps(summary, indent=2, sort_keys=True)+'\n')
        with (out/'published_cues.jsonl').open('w') as stream:
            for row in received:
                stream.write(json.dumps(row, sort_keys=True)+'\n')
        print(json.dumps(summary, indent=2, sort_keys=True))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
