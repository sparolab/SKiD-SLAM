"""launch/rerun.launch.py gives the node the parameters of the ROS 1 rerun.launch (args and environment defaults).

The parameter functions are checked without ROS (launch is faked when it is not installed); the launch description
itself, with the real launch package.
"""
import importlib.util
import os
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest import mock

import yaml

LAUNCH_FILE = Path(__file__).resolve().parents[1] / 'launch' / 'rerun.launch.py'
try:
    import launch  # noqa: F401
    import launch_ros  # noqa: F401
    HAVE_LAUNCH = True
except ImportError:
    HAVE_LAUNCH = False


def load_module():
    spec = importlib.util.spec_from_file_location('skid_rerun_launch_under_test', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    fake = {} if HAVE_LAUNCH else {
        'launch': NS(LaunchDescription=list),
        'launch.actions': NS(DeclareLaunchArgument=object, OpaqueFunction=object),
        'launch.substitutions': NS(LaunchConfiguration=object),
        'launch_ros': NS(),
        'launch_ros.actions': NS(Node=object),
    }
    with mock.patch.dict(sys.modules, fake):
        spec.loader.exec_module(module)
    return module


MODULE = load_module()


class ParameterTests(unittest.TestCase):
    def test_defaults(self):
        params = MODULE.logger_parameters('garage', '3', '/runs/anchor_run_000001', '', [0.0, 0.0, 0.0], {})
        self.assertEqual(params, {
            'robots': ['robot1', 'robot2', 'robot3'],
            'run_dir': '/runs/anchor_run_000001',
            'recording': '/runs/anchor_run_000001/skid.rrd',
            'connect': '',
            'stop_s': 0.0,
            'map_update_topic': '/%s/skid/map_updates',
            'team_estimate': 'robot1',
            'layout': 'columns',
            'mesh_cache': '/skidpp_outputs/rerun_cache',
            'scene_mesh': '',
            'scene_pose': [0.0, 0.0, 0.0],
            'chase.ground': [5.0, 3.5, 2.0],
            'chase.drone': [7.0, 5.0, 2.0],
            'platforms.robot1': 'scout', 'platforms.robot2': 'scout', 'platforms.robot3': 'scout',
            'traversability.robot1': 'none', 'traversability.robot2': 'none', 'traversability.robot3': 'none',
        })

    def test_no_log_dir_no_recording(self):
        params = MODULE.logger_parameters('garage', 2, '', '', [0, 0, 0], {})
        self.assertEqual((params['run_dir'], params['recording']), ('', ''))
        self.assertEqual(params['robots'], ['robot1', 'robot2'])
        self.assertEqual(params['scene_pose'], [0.0, 0.0, 0.0])

    def test_environment(self):
        env = {'SKID_RERUN_CONNECT': 'rerun+http://127.0.0.1:9876/proxy', 'STOP': '400',
               'SKID_RERUN_TEAM_ESTIMATE': 'robot2', 'SKID_RERUN_LAYOUT': 'tabs', 'SKID_RERUN_CACHE': '/cache',
               'SKID_R2_PLATFORM': 'anymal_c', 'SKID_R3_PLATFORM': 'drone', 'SKID_R4_PLATFORM': 'scout',
               'SKID_R1_PLANNER': 'cute', 'SKID_R2_NAV': 'art', 'SKID_R3_PLANNER': 'gbplanner'}
        params = MODULE.logger_parameters('campus', '4', '/r', '/m.dae', [0, 0, 1], env)
        self.assertEqual(params['robots'], ['robot1', 'robot2', 'robot3', 'robot4'])
        self.assertEqual(params['connect'], 'rerun+http://127.0.0.1:9876/proxy')
        self.assertEqual(params['stop_s'], 400.0)
        self.assertEqual((params['team_estimate'], params['layout'], params['mesh_cache']),
                         ('robot2', 'tabs', '/cache'))
        self.assertEqual([params['platforms.robot%d' % n] for n in (1, 2, 3, 4)],
                         ['scout', 'anymal_c', 'drone', 'scout'])
        self.assertEqual([params['traversability.robot%d' % n] for n in (1, 2, 3, 4)],
                         ['cute', 'art', 'occupancy', 'none'])

    def test_fleet_planner_and_nav_defaults(self):
        self.assertEqual(MODULE.traversability(2, {'SKID_PLANNER': 'cute'}), 'cute')
        self.assertEqual(MODULE.traversability(2, {'SKID_PLANNER': 'cute', 'SKID_R2_PLANNER': 'tare'}), 'none')
        self.assertEqual(MODULE.traversability(1, {'SKID_NAV': 'art'}), 'art')
        self.assertEqual(MODULE.traversability(3, {'SKID_R3_PLATFORM': 'drone'}), 'none')

    def test_robot4_needs_its_platform(self):
        with self.assertRaises(RuntimeError):
            MODULE.logger_parameters('garage', 4, '', '', [0, 0, 0], {})

    def test_nested_parameter_file(self):
        self.assertEqual(MODULE.nested({'a': 1, 'chase.ground': [1.0], 'chase.drone': [2.0]}),
                         {'a': 1, 'chase': {'ground': [1.0], 'drone': [2.0]}})

    def test_scene_defaults(self):
        share = {'vehicle_simulator': '/share/vehicle_simulator'}.get
        self.assertEqual(MODULE.default_scene_mesh('campus', {}, share),
                         '/share/vehicle_simulator/mesh/campus/meshes/campus.dae')
        self.assertEqual(MODULE.default_scene_mesh('garage', {}, share), '')
        self.assertEqual(MODULE.default_scene_mesh('tunnel', {}, lambda package: None), '')
        self.assertEqual(MODULE.default_scene_mesh('garage', {'SKID_RERUN_SCENE_MESH': '/x.glb'}, share), '/x.glb')
        self.assertEqual(MODULE.default_scene_pose('campus'), [0.0, 0.0, 1.0])
        self.assertEqual(MODULE.default_scene_pose('tunnel'), [-22.0, 92.5, 0.0])
        self.assertEqual(MODULE.default_scene_pose('indoor'), [0.0, 0.0, 0.0])


@unittest.skipUnless(HAVE_LAUNCH, 'the launch and launch_ros packages are not installed')
class LaunchDescriptionTests(unittest.TestCase):
    def test_arguments(self):
        description = MODULE.generate_launch_description()
        arguments = {a.name: a for a in description.get_launch_arguments()}
        self.assertEqual(sorted(arguments), ['log_dir', 'robot_count', 'scenario', 'scene_mesh', 'scene_pose'])
        self.assertIsNone(arguments['scenario'].default_value)

        def default(name):
            return ''.join(s.text for s in arguments[name].default_value)
        self.assertEqual([default(n) for n in ('robot_count', 'log_dir', 'scene_mesh', 'scene_pose')],
                         ['3', '', 'auto', 'auto'])

    def test_node_and_parameter_file(self):
        from launch import LaunchContext
        context = LaunchContext()
        context.launch_configurations.update({'scenario': 'tunnel', 'robot_count': '3', 'log_dir': '/r',
                                              'scene_mesh': '', 'scene_pose': 'auto'})
        node = mock.Mock()
        env = {'SKID_RERUN_PYTHON': '/venv/bin/python', 'SKID_R2_PLATFORM': 'anymal_c'}
        with mock.patch.object(MODULE, 'Node', node), mock.patch.dict(os.environ, env):
            MODULE._setup(context)
        kwargs = node.call_args.kwargs
        self.assertEqual((kwargs['package'], kwargs['executable'], kwargs['name'], kwargs['prefix']),
                         ('skid_rerun', 'skid_rerun_logger.py', 'skid_rerun_logger', '/venv/bin/python'))
        path = kwargs['parameters'][0]
        try:
            with open(path, encoding='utf-8') as stream:
                params = yaml.safe_load(stream)['/**']['ros__parameters']
        finally:
            os.unlink(path)
        self.assertEqual(params['scene_mesh'], '')
        self.assertEqual(params['scene_pose'], [-22.0, 92.5, 0.0])
        self.assertEqual(params['recording'], '/r/skid.rrd')
        self.assertEqual(params['platforms']['robot2'], 'anymal_c')
        self.assertEqual(params['chase'], {'ground': [5.0, 3.5, 2.0], 'drone': [7.0, 5.0, 2.0]})


if __name__ == '__main__':
    unittest.main()
