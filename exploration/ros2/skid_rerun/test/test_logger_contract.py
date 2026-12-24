"""The ROS 2 logger's subscriptions and message-to-entity conversion, without ROS and without rerun-sdk.

rclpy, the message modules and rerun are faked; the real skid_rerun modules (frames, grids, markers, team, models)
run. Messages are plain namespaces with the ROS 2 field names (builtin_interfaces/Time: sec, nanosec).
"""
import importlib.util
import json
import math
import os
from pathlib import Path
import shutil
import struct
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest import mock

PACKAGE = Path(__file__).resolve().parents[1]
ROS1_PACKAGE = Path(os.environ.get('SKID_RERUN_ROS1_DIR', str(
    PACKAGE.parents[1] / 'envs/common/ros1/skid_rerun')))
try:
    import skid_rerun  # noqa: F401  (installed from the ROS 1 directory)
except ImportError:
    sys.path.insert(0, str(ROS1_PACKAGE / 'python'))

import numpy as np  # noqa: E402

MESSAGES = {name: type(name, (), {}) for name in (
    'CommergeMapMergeState', 'CommergeMapUpdate', 'Odometry', 'Path', 'PointCloud2', 'Bool', 'String',
    'TFMessage', 'MarkerArray', 'GridMap')}
RR = mock.MagicMock(name='rerun')


def load_module():
    m = MESSAGES
    fake = {
        'rclpy': NS(ok=lambda context=None: True, init=None),
        'rclpy.executors': NS(ExternalShutdownException=RuntimeError, SingleThreadedExecutor=object),
        'rclpy.node': NS(Node=object),
        'rclpy.qos': NS(QoSProfile=lambda **kw: NS(**kw),
                        DurabilityPolicy=NS(TRANSIENT_LOCAL='transient_local', VOLATILE='volatile'),
                        ReliabilityPolicy=NS(RELIABLE='reliable', BEST_EFFORT='best_effort')),
        'skid_msgs.msg': NS(CommergeMapMergeState=m['CommergeMapMergeState'],
                            CommergeMapUpdate=m['CommergeMapUpdate']),
        'nav_msgs.msg': NS(Odometry=m['Odometry'], Path=m['Path']),
        'sensor_msgs.msg': NS(PointCloud2=m['PointCloud2']),
        'std_msgs.msg': NS(Bool=m['Bool'], String=m['String']),
        'tf2_msgs.msg': NS(TFMessage=m['TFMessage']),
        'visualization_msgs.msg': NS(MarkerArray=m['MarkerArray']),
        'grid_map_msgs.msg': NS(GridMap=m['GridMap']),
        'rerun': RR,
        'rerun.blueprint': RR.blueprint,
    }
    spec = importlib.util.spec_from_file_location('skid_rerun_logger_contract_test',
                                                  PACKAGE / 'scripts/skid_rerun_logger.py')
    module = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, fake):
        for name in [n for n in sys.modules if n == 'skid_rerun.layout']:
            del sys.modules[name]  # its import of rerun.blueprint must see the fake
        spec.loader.exec_module(module)
    return module


MODULE = load_module()

URDF = '''<robot name="box"><link name="base_link"><visual><geometry><box size="0.8 0.5 0.4"/></geometry></visual></link>
<link name="wheel"><visual><geometry><cylinder radius="0.15" length="0.1"/></geometry></visual></link>
<joint name="w" type="continuous"><parent link="base_link"/><child link="wheel"/><origin xyz="0.3 0.3 -0.1" rpy="1.57 0 0"/></joint>
</robot>'''


class FakeNode:
    def __init__(self, overrides):
        self.params = dict(overrides)
        self.subscriptions = []
        self.destroyed = []
        self.now_ns = 0
        self.logger = mock.Mock()
        self.context = None

    def has_parameter(self, name):
        return name in self.params

    def declare_parameter(self, name, value):
        self.params[name] = value

    def get_parameter(self, name):
        return NS(value=self.params[name])

    def create_subscription(self, msg_type, topic, callback, qos):
        sub = NS(msg_type=msg_type, topic=topic, callback=callback, qos=qos)
        self.subscriptions.append(sub)
        return sub

    def destroy_subscription(self, sub):
        self.destroyed.append(sub)

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=self.now_ns))

    def get_logger(self):
        return self.logger


def time_msg(seconds):
    sec = int(math.floor(seconds))
    return NS(sec=sec, nanosec=int(round((seconds - sec) * 1e9)))


def point(x, y, z):
    return NS(x=x, y=y, z=z)


def quat(x=0.0, y=0.0, z=0.0, w=1.0):
    return NS(x=x, y=y, z=z, w=w)


def cloud(frame, pts):
    return NS(header=NS(frame_id=frame), height=1, width=len(pts), point_step=12,
              fields=[NS(name=n, offset=4 * i, datatype=7) for i, n in enumerate('xyz')],
              data=b''.join(struct.pack('<fff', *p) for p in pts))


def logged():
    """Entity paths of rr.log calls, in order."""
    return [c.args[0] for c in RR.log.call_args_list]


class LoggerTest(unittest.TestCase):
    def setUp(self):
        RR.reset_mock()
        self.dir = tempfile.mkdtemp(prefix='skid_rerun_contract_')
        self.addCleanup(shutil.rmtree, self.dir)

    def make(self, **overrides):
        params = {'robots': ['robot1', 'robot2', 'robot3'], 'recording': os.path.join(self.dir, 'x.rrd'),
                  'mesh_cache': os.path.join(self.dir, 'cache'), 'run_dir': ''}
        params.update(overrides)
        params = {name: value for name, value in params.items() if value is not None}  # None: not set
        node = FakeNode(params)
        logger = MODULE.Logger(node)
        return node, logger

    def topics(self, node):
        return {s.topic: s for s in node.subscriptions}


class SubscriptionTests(LoggerTest):
    def test_topics_types_and_qos_follow_ros1(self):
        node, _ = self.make(**{'platforms.robot3': 'drone', 'traversability.robot1': 'cute',
                               'traversability.robot2': 'art', 'traversability.robot3': 'occupancy'})
        m = MESSAGES
        topics = self.topics(node)
        # (type, ROS 1 queue_size = depth, latched in ROS 1)
        expected = {
            '/robot1/state_estimation': (m['Odometry'], 20, False),
            '/robot1/gbplanner/planned_path': (m['Path'], 1, False),
            '/robot1/coop/joined': (m['Bool'], 2, True),
            '/robot1/gradient_only_premerge_active': (m['Bool'], 2, True),
            '/robot1/rf_arrival_hold': (m['Bool'], 2, True),
            '/robot1/rf_arrival_sample': (m['String'], 20, False),
            '/robot1/gbplanner/travel_map': (m['GridMap'], 1, False),
            '/robot2/art_planner/map': (m['GridMap'], 1, False),
            '/robot3/aerial/occupied_cloud': (m['PointCloud2'], 1, False),
            '/robot3/aerial/ground_cloud': (m['PointCloud2'], 1, False),
            '/robot3/aerial/planned_path': (m['Path'], 1, False),
            '/robot1/skid/map_updates': (m['CommergeMapUpdate'], 30, False),
            '/robot1/skid/map_merge/state': (m['CommergeMapMergeState'], 5, True),
            '/robot1/vis/planning_graph': (m['MarkerArray'], 1, False),
            '/robot2/vis/planning_projected_graph': (m['MarkerArray'], 1, False),
            '/robot1/robot_description': (m['String'], 1, True),
            '/tf': (m['TFMessage'], 200, False),
            '/tf_static': (m['TFMessage'], 50, True),
        }
        for topic, (msg_type, depth, latched) in expected.items():
            self.assertIn(topic, topics)
            sub = topics[topic]
            self.assertIs(sub.msg_type, msg_type, topic)
            self.assertEqual(sub.qos.depth, depth, topic)
            self.assertEqual(sub.qos.durability, 'transient_local' if latched else 'volatile', topic)
            self.assertEqual(sub.qos.reliability, 'reliable', topic)
        poses = topics['/skid/model_poses']
        self.assertIs(poses.msg_type, m['TFMessage'])
        self.assertEqual((poses.qos.depth, poses.qos.reliability), (1, 'best_effort'))
        # the robot3 drone has no GBPlanner travel map; robot1 (not a drone) no aerial path
        self.assertNotIn('/robot3/gbplanner/travel_map', topics)
        self.assertNotIn('/robot1/aerial/planned_path', topics)
        # per robot: 8 topics, the planner markers, robot_description; then the traversability inputs (cute 1,
        # art 1, occupancy 2), the drone's path, /tf, /tf_static and the model poses
        per_robot = 8 + len(MODULE.markers.PLANNER_TOPICS) + 1
        self.assertEqual(len(node.subscriptions), 3 * per_robot + 4 + 1 + 3)

    def test_parameter_names_are_the_ros1_private_names(self):
        node, logger = self.make()
        for name in ('robots', 'run_dir', 'map_voxel_m', 'map_period_s', 'traversability_period_s',
                     'link_period_s', 'pose_period_s', 'merge_animation_s', 'scene_mesh', 'scene_pose',
                     'chase.ground', 'chase.drone', 'scene_mesh_cell_m', 'mesh_cache', 'team_estimate', 'layout',
                     'map_update_topic', 'merge_state_topic', 'planner_ns', 'planner_period_s',
                     'planner_max_segments', 'map_chase', 'platforms.robot1', 'traversability.robot3', 'stop_s',
                     'recording', 'connect', 'model_poses_topic', 'model_poses_type'):
            self.assertIn(name, node.params)
        self.assertEqual(logger.chase, {'ground': [5.0, 3.5, 2.0], 'drone': [7.0, 5.0, 2.0]})
        self.assertEqual(logger.run_id, 'skid')

    def test_custom_topic_patterns(self):
        node, _ = self.make(map_update_topic='/fleet/updates', planner_ns='/%s/gb/')
        topics = self.topics(node)
        self.assertIn('/fleet/updates', topics)
        self.assertIn('/robot2/gb/vis/planning_graph', topics)

    def test_model_poses_type(self):
        with self.assertRaises(ValueError):
            self.make(model_poses_type='nav_msgs/msg/Odometry')
        with mock.patch.dict(sys.modules, {'gazebo_msgs.msg': None}):
            with self.assertRaises(ValueError):
                self.make(model_poses_type='gazebo_msgs/msg/ModelStates')
        model_states = type('ModelStates', (), {})
        with mock.patch.dict(sys.modules, {'gazebo_msgs': NS(), 'gazebo_msgs.msg': NS(ModelStates=model_states)}):
            node, _ = self.make(model_poses_type='gazebo_msgs/msg/ModelStates')
        self.assertIs(self.topics(node)['/gazebo/model_states'].msg_type, model_states)

    def test_team_estimate_must_be_a_robot(self):
        with self.assertRaises(ValueError):
            self.make(team_estimate='robot9')

    def test_nothing_to_log_to(self):
        with self.assertRaises(RuntimeError):
            self.make(recording='', connect='')

    def test_recording_layout(self):
        self.make(run_dir=os.path.join(self.dir, 'anchor_run_000001'), recording=None)
        RR.init.assert_called_once_with('skid', recording_id='anchor_run_000001', spawn=False)
        RR.FileSink.assert_called_once_with(os.path.join(self.dir, 'anchor_run_000001', 'skid.rrd'))
        paths = logged()
        for path in ('/server', '/world', '/plots/rssi/hold', '/robot1_map', '/robot1_map/chase',
                     '/robot3_map/frame_axes', '/world/robot2/local/chase', '/plots/speed/robot1',
                     '/plots/distance/robot3', '/plots/rtf', '/events', '/status', '/plots/events/merge_accepted'):
            self.assertIn(path, paths)
        RR.set_time.assert_called_with('sim', duration=0.0)


class CallbackTests(LoggerTest):
    def callback(self, node, topic):
        return self.topics(node)[topic].callback

    def test_stamp_is_sec_plus_nanosec(self):
        self.assertEqual(MODULE.stamp(NS(sec=3, nanosec=500000000)), 3.5)

    def test_flags_become_events_on_change(self):
        node, logger = self.make()
        hold = self.callback(node, '/robot2/rf_arrival_hold')
        node.now_ns = 4_000_000_000
        hold(NS(data=False))  # the latched start value: no event
        hold(NS(data=True))
        hold(NS(data=True))
        node.now_ns = 6_500_000_000
        hold(NS(data=False))
        joined = self.callback(node, '/robot1/coop/joined')
        joined(NS(data=True))
        joined(NS(data=False))  # joined_team has no off event
        self.assertEqual(logger.events, [(4.0, 'hold_on', 'robot2', 'robot2 hold_on'),
                                         (6.5, 'hold_off', 'robot2', 'robot2 hold_off'),
                                         (6.5, 'joined_team', 'robot1', 'robot1 joined_team')])
        RR.reset_mock()
        logger._log_events_and_rssi()
        paths = logged()
        self.assertEqual(paths.count('/plots/events/hold_on'), 1)
        self.assertEqual(paths.count('/events'), 3)
        RR.TextLog.assert_any_call('[6.5 s] robot1 joined_team', level='INFO')

    def test_rssi_samples(self):
        node, logger = self.make()
        rssi = self.callback(node, '/robot3/rf_arrival_sample')
        node.now_ns = 2_000_000_000
        rssi(NS(data=json.dumps({'rssi_dbm': -55.5, 'source_stamp_s': 1.25})))
        rssi(NS(data=json.dumps({'rssi_dbm': -60.0})))
        rssi(NS(data=json.dumps({'rssi_dbm': float('nan')})))
        rssi(NS(data='not json'))
        rssi(NS(data=json.dumps({'other': 1})))
        self.assertEqual(logger.rssi, [(1.25, 'robot3', -55.5), (2.0, 'robot3', -60.0)])
        RR.reset_mock()
        logger._log_events_and_rssi()
        # 0.5 s per robot: the second sample (0.75 s later) is logged too
        self.assertEqual(logged().count('/plots/rssi/robot3'), 2)
        RR.Scalars.assert_any_call(-55.5)

    def test_merge_state_places_the_team_map(self):
        node, logger = self.make()
        state = self.callback(node, '/robot1/skid/map_merge/state')
        other = self.callback(node, '/robot2/skid/map_merge/state')
        transform = NS(translation=point(20.0, 5.0, 0.0), rotation=quat(z=math.sin(0.2), w=math.cos(0.2)))
        identity = NS(translation=point(0.0, 0.0, 0.0), rotation=quat())
        other(NS(anchor_robot='robot1', aligned_robots=[], transforms_common_from_local=[],
                 rejected_alignment_count=0, all_configured_robots_aligned=False))  # wrong anchor: ignored
        self.assertEqual(logger.merge_states, [])
        node.logger.warning.assert_called_once()
        state(NS(anchor_robot='robot1', aligned_robots=['robot1', 'robot2', 'robot3'],
                 transforms_common_from_local=[identity, transform],  # robot3 has no pose: dropped
                 rejected_alignment_count=0, all_configured_robots_aligned=False))
        RR.reset_mock()
        logger._log_merge(8.0)
        kinds = [(kind, robot) for _, kind, robot, _ in logger.events]
        self.assertEqual(kinds, [('merge_accepted', 'robot1'), ('team_placement', 'robot2')])
        paths = logged()
        self.assertIn('/server/robot2', paths)
        # after the animation robot2 sits at its estimated pose
        pose = logger.team.pose('robot2', 8.0 + logger.animation + 0.1)
        np.testing.assert_allclose(pose[0], [20.0, 5.0, 0.0], atol=1e-9)

    def test_odometry_model_and_pose_entities(self):
        node, logger = self.make(robots=['robot1'])
        self.callback(node, '/robot1/robot_description')(NS(data=URDF))
        node.now_ns = 1_000_000_000
        logger._load_models()
        paths = logged()
        for path in ('/world/robot1/local/model/visual_0', '/world/robot1/local/model/wheel/visual_1',
                     '/server/robot1/body/model', '/robot1_map/body/model/wheel', '/server/robot1/body/label',
                     '/robot1_map/body/label'):
            self.assertIn(path, paths)
        odom = NS(header=NS(stamp=time_msg(1.0), frame_id='robot1/map'), child_frame_id='robot1/base_link',
                  pose=NS(pose=NS(position=point(1.0, 2.0, 0.0), orientation=quat())))
        self.callback(node, '/robot1/state_estimation')(odom)
        RR.reset_mock()
        logger.step(1.0)
        paths = logged()
        for path in ('/server/robot1/body', '/robot1_map/body', '/world/robot1/local/model', '/robot1_map/chase',
                     '/world/robot1/local/chase', '/server/robot1/trail', '/robot1_map/trajectory',
                     '/world/robot1/local/trail', '/world/robot1/local/model/wheel'):
            self.assertIn(path, paths)
        RR.set_time.assert_any_call('sim', duration=1.0)

    def test_model_poses_place_the_chase_views_once(self):
        node, logger = self.make(robots=['robot1'])
        poses = self.topics(node)['/skid/model_poses']
        self.callback(node, '/robot1/robot_description')(NS(data=URDF))
        logger._load_models()
        world = NS(transforms=[
            NS(child_frame_id='other_model', transform=NS(translation=point(9.0, 9.0, 9.0), rotation=quat())),
            NS(child_frame_id='robot1', transform=NS(translation=point(11.0, 2.0, 0.5), rotation=quat()))])
        for k in range(10):
            node.now_ns = (k + 1) * 100_000_000
            odom = NS(header=NS(stamp=time_msg((k + 1) * 0.1)), child_frame_id='robot1/base_link',
                      pose=NS(pose=NS(position=point(1.0, 0.0, 0.0), orientation=quat())))
            self.callback(node, '/robot1/state_estimation')(odom)
            poses.callback(world)
        view = logger.views['robot1']
        np.testing.assert_allclose(view.world_from_local[0], [10.0, 2.0, 0.5])
        self.assertEqual(node.destroyed, [])
        poses.callback(world)  # every robot placed: unsubscribed
        self.assertEqual(node.destroyed, [poses])
        poses.callback(world)  # a message still queued is ignored
        self.assertEqual(node.destroyed, [poses])

    def test_tf_keeps_only_the_robot_tree(self):
        node, logger = self.make()
        tf = self.callback(node, '/tf')

        def edge(parent, child):
            return NS(header=NS(frame_id=parent), child_frame_id=child,
                      transform=NS(translation=point(1.0, 0.0, 0.0), rotation=quat()))
        tf(NS(transforms=[edge('robot1/base_link', 'robot1/lidar'), edge('world', 'robot1/base_link'),
                          edge('robot2/base', 'robot1/x')]))
        self.assertIn(('robot1/base_link', 'robot1/lidar'), logger.views['robot1'].tf.edges)
        self.assertEqual(len(logger.views['robot1'].tf.edges), 1)
        self.assertEqual(len(logger.views['robot2'].tf.edges), 0)

    def test_map_updates_become_voxel_batches(self):
        node, logger = self.make()
        updates = self.callback(node, '/robot1/skid/map_updates')
        pts = [(0.1, 0.1, 0.1), (0.2, 0.2, 0.2), (1.0, 0.1, 0.1)]
        updates(NS(robot_id='robot1', cloud=cloud('robot1/map', pts)))
        updates(NS(robot_id='robot2', cloud=cloud('robot1/map', pts)))  # another robot's: ignored
        updates(NS(robot_id='robot1', cloud=cloud('robot1/odom', pts)))  # not the map frame: ignored
        RR.reset_mock()
        logger._log_robot(logger.views['robot1'], 3.0)
        self.assertIn('/server/robot1/map/0', logged())
        self.assertIn('/robot1_map/map/0', logged())
        fresh = RR.Points3D.call_args_list[0].args[0]
        self.assertEqual(len(fresh), 2)  # two 0.4 m voxels
        self.assertEqual(logger.views['robot1'].map_chunks, 1)
        # the same points again: no new voxel, no new batch
        updates(NS(robot_id='', cloud=cloud('robot1/map', pts)))
        RR.reset_mock()
        logger._log_robot(logger.views['robot1'], 6.0)
        self.assertNotIn('/server/robot1/map/1', logged())

    def test_planned_path_and_goal(self):
        node, logger = self.make()
        path = NS(header=NS(frame_id='robot2/map'), poses=[
            NS(pose=NS(position=point(float(k), 0.0, 0.0))) for k in range(4)])
        self.callback(node, '/robot2/gbplanner/planned_path')(path)
        RR.reset_mock()
        logger._log_robot(logger.views['robot2'], 1.0)
        self.assertEqual(logged(), ['/world/robot2/local/planned_path', '/robot2_map/planner/planned_path',
                                    '/robot2_map/planner/goal'])
        np.testing.assert_allclose(RR.Points3D.call_args.args[0], [[3.0, 0.0, 0.0]])

    def test_planner_markers_and_clearing(self):
        node, logger = self.make()
        graph = self.callback(node, '/robot1/vis/planning_global_graph')

        def marker(ns, typ, pts, action=0, frame='robot1/map'):
            return NS(header=NS(frame_id=frame), ns=ns, type=typ, action=action, points=[point(*p) for p in pts],
                      pose=NS(position=point(0, 0, 0), orientation=quat()), color=NS(r=1.0, g=0.0, b=0.0, a=1.0),
                      colors=[], scale=NS(x=0.2, y=0.2, z=0.2), text='')
        graph(NS(markers=[marker('edges', 5, [(0, 0, 0), (1, 0, 0)]),
                          marker('frontier', 7, [(3, 0, 0)]),
                          marker('edges', 5, [(0, 0, 0), (9, 9, 9)], frame='robot2/map')]))
        RR.reset_mock()
        logger._log_robot(logger.views['robot1'], 1.0)
        self.assertEqual(sorted(logged()), ['/robot1_map/frontiers/global_graph/vertices',
                                            '/robot1_map/planner/global_graph/edges/edges'])
        graph(NS(markers=[marker('', 0, [], action=3)]))  # DELETEALL
        RR.reset_mock()
        logger._log_robot(logger.views['robot1'], 2.5)
        self.assertEqual(sorted(logged()), ['/robot1_map/frontiers/global_graph/vertices',
                                            '/robot1_map/planner/global_graph/edges/edges'])
        RR.Clear.assert_called_with(recursive=False)

    def test_grid_map_traversability(self):
        node, logger = self.make(**{'traversability.robot1': 'cute'})
        rows, cols = 2, 3
        travel = [0.1, 0.35, 0.9, float('nan'), 0.2, 0.2]
        elevation = [0.0] * 6

        def layer(values):
            return NS(data=values, layout=NS(dim=[NS(size=cols), NS(size=rows)]))
        grid = NS(header=NS(frame_id='robot1/map'),
                  info=NS(resolution=0.5, length_x=1.0, length_y=1.5, pose=NS(position=point(0.0, 0.0, 0.0))),
                  layers=['elevation', 'traversability'], data=[layer(elevation), layer(travel)],
                  outer_start_index=0, inner_start_index=0)
        self.callback(node, '/robot1/gbplanner/travel_map')(grid)
        RR.reset_mock()
        logger._log_robot(logger.views['robot1'], 1.0)
        self.assertEqual(logged(), ['/world/robot1/local/traversability'])
        call = RR.Points3D.call_args
        self.assertEqual(len(call.args[0]), 5)  # the NaN cell is unknown
        self.assertEqual(call.kwargs['radii'], [0.5 * 0.55])
        # another frame: nothing
        grid.header.frame_id = 'robot1/odom'
        self.callback(node, '/robot1/gbplanner/travel_map')(grid)
        RR.reset_mock()
        logger._log_robot(logger.views['robot1'], 3.0)
        self.assertEqual(logged(), [])

    def test_occupancy_clouds(self):
        node, logger = self.make(**{'platforms.robot3': 'drone', 'traversability.robot3': 'occupancy'})
        self.callback(node, '/robot3/aerial/occupied_cloud')(cloud('robot3/map', [(0, 0, 0), (0.1, 0, 0)]))
        RR.reset_mock()
        logger._log_robot(logger.views['robot3'], 1.0)
        self.assertEqual(logged(), ['/world/robot3/local/occupancy'])

    def test_end_marker_once(self):
        node, logger = self.make(stop_s=5.0)
        node.now_ns = 5_000_000_000
        RR.reset_mock()
        logger.step(5.0)
        logger._mark_end('shutdown')
        RR.TextLog.assert_called_with('RUN ENDED at sim 5.0 s (STOP=5 s reached)', level='WARN')
        self.assertEqual(RR.flush.call_count, 1)

    def test_end_marker_before_stop(self):
        node, logger = self.make()
        node.now_ns = 2_000_000_000
        logger._mark_end('shutdown')
        RR.TextLog.assert_called_with('RUN ENDED at sim 2.0 s (shut down before any STOP)', level='WARN')

    def test_inlet_log_and_scan_health(self):
        run_dir = os.path.join(self.dir, 'run')
        os.makedirs(os.path.join(run_dir, 'skid_merge'))
        with open(os.path.join(run_dir, 'robot2_rssi_inlet.jsonl'), 'w') as stream:
            stream.write(json.dumps({'event': 'post_join_guidance_ended', 'sim_s': 42.0}) + '\n')
            stream.write('{"event": "partial')  # not a whole line yet
        with open(os.path.join(run_dir, 'skid_merge', 'scan_health_robot1.json'), 'w') as stream:
            json.dump({'robot': 'robot1', 'alarm': True, 'owners': {'robot2': {'asked': 3}}}, stream)
        node, logger = self.make(run_dir=run_dir, recording=os.path.join(self.dir, 'x.rrd'))
        node.now_ns = 50_000_000_000
        RR.reset_mock()
        logger._tail_inlet_logs()
        logger._poll_scan_health()
        self.assertEqual(logger.events, [(42.0, 'post_join_guidance_ended', 'robot2',
                                          'robot2 post-join guidance ended')])
        self.assertEqual(logged(), ['/events', '/status'])

    def test_scan_health_text(self):
        text = MODULE.scan_health_text({'robot': 'robot1', 'owners': {'robot2': {
            'asked': 3, 'with_points': 1, 'unavailable': 1, 'timeouts': 1, 'points': 900}},
            'guided': {'robot1-robot2': {'with_points': 1, 'checks': 2}}})
        self.assertEqual(text, 'robot1 scan health: robot2 scans 3 asked 1 with points 1 unavailable 1 timeout '
                               '900 pts; guided robot1-robot2 1/2 with points')
        self.assertEqual(MODULE.scan_health_text({}), '? scan health: nothing asked')


if __name__ == '__main__':
    unittest.main()
