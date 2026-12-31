#!/usr/bin/env python3
"""mtare.launch and the lines of include/robot.launch that choose it, read without ROS (skid_exploration's
launch_eval.py: if / unless, $(arg), $(optenv) and $(eval) with roslaunch's own short list of builtins)."""
import os
import sys
import unittest

import yaml

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
COMMON = os.path.join(HERE, '..', '..', '..', 'ros1', 'skid_exploration')
sys.path.insert(0, os.path.join(COMMON, 'test'))
import launch_eval  # noqa: E402

MTARE = os.path.join(HERE, '..', 'launch', 'mtare.launch')
ROBOT = os.path.join(COMMON, 'launch', 'include', 'robot.launch')
TEAM = {'SKID_BASELINE_TEAM': 'mtare', 'SKID_BASELINE_TEAM_ROBOTS': 'robot1,robot2', 'SKID_BASELINE_TEAM_LINK': 'relay'}


def planner(robot, env, height=''):
    args = {'robot': robot, 'platform': 'scout', 'scenario': 'campus', 'log_dir': '/run', 'map_frame': robot + '/map',
            'start_topic': '/%s/start_exploration' % robot, 'viewpoint_height': height}
    out = launch_eval.elements(MTARE, args, env)
    params = {a['name']: a.get('value') for p, a in out if p.endswith(']') and '/param[' in p and 'tare_planner_node' in p}
    remaps = {a['from']: a['to'] for p, a in out if p.endswith('/remap')}
    nodes = [a['name'] for p, a in out if p.split('/')[-1].startswith('node[')]
    return params, remaps, nodes


class Launch(unittest.TestCase):
    def test_frame_with_and_without_a_fence(self):
        """With the scene fence the frame node reads the fence node's parameters and gets no start pose of its own; without
        one it gets this robot's start pose from the run's settings. In both it gets the scene and config/places.yaml."""
        args = {'robot': 'robot2', 'platform': 'anymal_c', 'log_dir': '/run', 'map_frame': 'robot2/map',
                'start_topic': '/robot2/start_exploration', 'viewpoint_height': ''}
        poses = {'SKID_R1_X': '6.0', 'SKID_R1_Y': '43.0', 'SKID_R1_YAW': '0.0',
                 'SKID_R2_X': '74.0', 'SKID_R2_Y': '-6.8', 'SKID_R2_YAW': '3.141592653589793'}

        def frame(scene, env):
            out = launch_eval.elements(MTARE, dict(args, scenario=scene), dict(TEAM, **env))
            params = {a['name']: a.get('value') for p, a in out if '/node[frame]/param[' in p}
            files = [os.path.basename(a['file']) for p, a in out if '/node[frame]/rosparam' in p and 'file' in a]
            return params, files
        params, files = frame('campus', dict(poses, SKID_SCENE_FENCE='on'))
        self.assertEqual(params.get('fence_parameters'), '/robot2/scene_fence')
        self.assertNotIn('start_pose', params)
        self.assertEqual((params.get('scene'), files), ('campus', ['places.yaml']))
        for scene in ('indoor', 'tunnel', 'mine'):
            params, files = frame(scene, poses)
            self.assertNotIn('fence_parameters', params)
            self.assertEqual((params.get('start_pose'), params.get('scene'), files), ('74.0,-6.8,3.141592653589793', scene, ['places.yaml']))
        # HERCULES city: SKID_SCENE_FENCE=on is the drone's; this robot has no fence node and gets its start pose
        params, _ = frame('hercules_city', dict(poses, SKID_SCENE_FENCE='on', SKID_SCENE_FENCE_ROBOTS='robot3'))
        self.assertNotIn('fence_parameters', params)
        self.assertEqual(params.get('start_pose'), '74.0,-6.8,3.141592653589793')
        self.assertEqual(frame('indoor', {})[0].get('start_pose'), ',,')     # not given: the frame node stops the run

    def test_the_places_fit_upstreams_grid(self):
        """config/places.yaml: each scene's extent lies inside the cell grid of upstream's file of that scene about the
        default middle 0, 0 (kGridWorldXNum x number_x x resolution_x / 5)."""
        import importlib.util
        spec = importlib.util.spec_from_file_location('mtare_frame', os.path.join(HERE, '..', 'scripts', 'mtare_frame.py'))
        frame = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(frame)
        places = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'places.yaml')))['places']
        self.assertEqual(sorted(places), ['hercules_city', 'hercules_town', 'indoor', 'mine', 'tunnel'])
        upstream = os.path.join(HERE, '..', 'thirdparty', 'mtare_planner', 'src', 'tare_planner', 'config')
        for scene, (x0, y0, x1, y1) in places.items():
            self.assertTrue(x0 < x1 and y0 < y1, scene)
            cells, cell_m = (121, 121), 6.0
            if os.path.isdir(upstream):     # the fetched source, where it is there: its own numbers
                cfg = yaml.safe_load(open(os.path.join(upstream, {'mine': 'tunnel', 'hercules_town': 'campus', 'hercules_city': 'campus'}.get(scene, scene) + '.yaml')))
                cells = (int(cfg['kGridWorldXNum']), int(cfg['kGridWorldYNum']))
                cell_m = int(cfg['viewpoint_manager/number_x']) * float(cfg['viewpoint_manager/resolution_x']) / 5.0
            self.assertTrue(frame.grid_holds([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], (0.0, 0.0), cells, cell_m), scene)

    def test_the_ground_under_the_start_points(self):
        """config/places.yaml, start_ground: only the mine has heights, and they are for the start poses of its profile."""
        d = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'places.yaml')))
        self.assertEqual(sorted(d['start_ground']), ['mine'])
        with open(os.path.join(HERE, '..', '..', '..', 'configs', 'mine.env')) as f:
            env = dict(line.strip().replace('?=', '=', 1).split('=', 1) for line in f if line.startswith('SKID_'))
        self.assertEqual(sorted(d['start_ground']['mine']), ['robot1', 'robot2'])
        for robot, (x, y, height) in d['start_ground']['mine'].items():
            name = robot.replace('robot', 'SKID_R')
            self.assertEqual((x, y), (float(env[name + '_X']), float(env[name + '_Y'])), robot)
            self.assertTrue(-1.61 < height < 15.31, robot)      # inside the mine's mesh

    def test_the_environment_file(self):
        """Upstream's file of the scene's name, or the one SKID_TARE_ENVIRONMENT names; coordination.yaml beside it."""
        args = {'robot': 'robot1', 'platform': 'scout', 'log_dir': '/run', 'map_frame': 'robot1/map',
                'start_topic': '/robot1/start_exploration', 'viewpoint_height': ''}
        for scene, env, want in (('campus', {}, 'campus'), ('tunnel', {}, 'tunnel'), ('mine', {'SKID_TARE_ENVIRONMENT': 'tunnel'}, 'tunnel')):
            out = launch_eval.elements(MTARE, dict(args, scenario=scene), dict(TEAM, **env))
            files = [os.path.basename(a['file']) for p, a in out if 'tare_planner_node' in p and p.endswith('/rosparam') and 'file' in a]
            self.assertEqual(sorted(files), sorted([want + '.yaml', 'coordination.yaml']), (scene, files))
            named = [a.get('value') for p, a in out if p.endswith('param[config_environment]')]
            self.assertEqual(named, [want], scene)              # what the start check compares

    def test_the_viewpoints_follow_the_ground(self):
        """SKID_TARE_TERRAIN_HEIGHT: no parameter leaves the file's kUseTerrainHeight; a value comes after the file."""
        self.assertNotIn('kUseTerrainHeight', planner('robot1', TEAM)[0])
        self.assertNotIn('kUseTerrainHeight', planner('robot1', dict(TEAM, SKID_TARE_TERRAIN_HEIGHT=''))[0])
        for value in ('true', 'false'):
            self.assertEqual(planner('robot2', dict(TEAM, SKID_TARE_TERRAIN_HEIGHT=value))[0].get('kUseTerrainHeight'), value)

    def test_relay(self):
        p, r, nodes = planner('robot2', TEAM)
        self.assertEqual((p['robot_id'], p['kRobotNum'], p['kTestID']), ('1', '2', '1002124'))
        self.assertEqual(r['/wheeled1/exploration_info'], '/robot2/skid/out/mtare_exploration_info')
        self.assertEqual(r['/wheeled1/position'], '/robot2/skid/out/mtare_position')
        self.assertEqual(r['/wheeled0/exploration_info'], '/robot2/skid/link/robot1/mtare_exploration_info')
        self.assertEqual(r['/wheeled0/position'], '/robot2/skid/link/robot1/mtare_position')
        self.assertNotIn('/wheeled2/position', r)
        self.assertEqual(nodes, ['frame', 'tare_planner_node', 'exploration_end'])   # no crop without the teammate mask

    def test_first_robot_reads_the_second(self):
        p, r, _ = planner('robot1', TEAM)
        self.assertEqual(p['robot_id'], '0')
        self.assertEqual(r['/wheeled0/position'], '/robot1/skid/out/mtare_position')
        self.assertEqual(r['/wheeled1/position'], '/robot1/skid/link/robot2/mtare_position')

    def test_ideal(self):
        p, r, _ = planner('robot1', dict(TEAM, SKID_BASELINE_TEAM_LINK='ideal', SKID_BASELINE_TEAM_RANGE_M='124'))
        self.assertEqual(p['kTestID'], '1002999')   # first digit 1: upstream's own method, as over the relay
        self.assertEqual(r['/wheeled1/exploration_info'], '/robot2/skid/out/mtare_exploration_info')

    def test_range_and_grid(self):
        p, _, _ = planner('robot1', dict(TEAM, SKID_BASELINE_TEAM_RANGE_M='80', SKID_BASELINE_TEAM_GRID_CENTER='10,-20.5,1'))
        self.assertEqual(p['kTestID'], '1002080')
        self.assertEqual((p['kGridWorldCenterX'], p['kGridWorldCenterY'], p['kGridWorldCenterZ']), ('10.0', '-20.5', '1.0'))

    def test_three_robots(self):
        p, r, _ = planner('robot3', dict(TEAM, SKID_BASELINE_TEAM_ROBOTS='robot1,robot2,robot3'))
        self.assertEqual((p['robot_id'], p['kRobotNum'], p['kTestID']), ('2', '3', '1003124'))
        self.assertEqual(r['/wheeled1/position'], '/robot3/skid/link/robot2/mtare_position')

    def test_names_stay_in_the_robot(self):
        p, r, _ = planner('robot1', TEAM)
        for name in ('sub_state_estimation_topic_', 'sub_registered_scan_topic_', 'sub_terrain_map_topic_',
                     'sub_terrain_map_ext_topic_', 'sub_viewpoint_boundary_topic_', 'pub_waypoint_topic_'):
            self.assertTrue(p[name].startswith('/robot1/mtare/'), name)
        self.assertEqual(p['sub_start_exploration_topic_'], '/robot1/start_exploration')
        self.assertEqual((r['/free_paths'], r['/map_clearing']), ('/robot1/free_paths', '/robot1/map_clearing'))
        self.assertEqual(r['~waypoint'], '/robot1/way_point_raw_frame_raw')
        self.assertEqual(r['~scan_in'], '/robot1/registered_scan_tare')

    def test_waypoint_frame_is_the_one_the_frame_relay_takes(self):
        sys.path.insert(0, os.path.join(HERE, '..', '..', 'skid_tare', 'test'))
        import relay_line
        args = {'robot': 'robot1', 'platform': 'scout', 'scenario': 'campus', 'log_dir': '/run', 'map_frame': 'robot1/map',
                'start_topic': '/s', 'viewpoint_height': ''}
        got = [a['value'] for p, a in launch_eval.elements(MTARE, args, TEAM) if '/node[frame]/param[waypoint_frame]' in p]
        self.assertEqual(got, [relay_line.expected_input_frame(open(ROBOT).read())])
        self.assertEqual(got, ['map'])

    def test_crop(self):
        _, r, nodes = planner('robot1', dict(TEAM, SKID_MASK_TEAMMATES='on', SKID_BASELINE_MASK_TEAMMATES='on'))
        self.assertEqual(nodes, ['tare_inputs', 'teammate_crop', 'frame', 'tare_planner_node', 'exploration_end'])
        self.assertEqual(r['~scan_in'], '/robot1/registered_scan_tare_crop')

    def test_frame_height(self):
        args = {'robot': 'robot2', 'platform': 'anymal_c', 'scenario': 'campus', 'log_dir': '/run', 'map_frame': 'robot2/map',
                'start_topic': '/s', 'viewpoint_height': '', 'sensor_above_origin': '0.45', 'sensor_above_ground': 'anymal_d'}
        got = {a['name']: a for p, a in launch_eval.elements(MTARE, args, TEAM) if '/node[frame]/param[sensor_above' in p}
        self.assertEqual(got['sensor_above_origin']['value'], '0.45')
        self.assertIn('/skid_hardware/config/anymal_d/geometry.yaml', got['sensor_above_ground']['command'])
        got = {a['name']: a for p, a in launch_eval.elements(MTARE, dict(args, sensor_above_ground='0.72249'), TEAM)
               if '/node[frame]/param[sensor_above' in p}
        self.assertEqual(got['sensor_above_ground'].get('value'), '0.72249')

    def test_viewpoint_height(self):
        p, _, _ = planner('robot2', TEAM)
        self.assertNotIn('kViewPointHeightFromTerrain', p)          # '' = upstream's file
        p, _, _ = planner('robot2', TEAM, '1.00')
        self.assertEqual(p['kViewPointHeightFromTerrain'], '1.00')
        out = launch_eval.elements(MTARE, {'robot': 'robot2', 'platform': 'anymal_c', 'scenario': 'campus', 'log_dir': '/run',
                                           'map_frame': 'robot2/map', 'start_topic': '/s', 'viewpoint_height': 'anymal_d'}, TEAM)
        got = [a for p, a in out if p.endswith('param[kViewPointHeightFromTerrain]')]
        self.assertEqual(len(got), 1)
        self.assertIn('/skid_hardware/config/anymal_d/geometry.yaml', got[0]['command'])   # the file, not a second number


class RobotLaunch(unittest.TestCase):
    """The two arguments of robot.launch that choose the baseline's launch file and its viewpoint height."""
    @staticmethod
    def value(name, platform, env, robot='robot2'):
        import xml.etree.ElementTree as ET
        root = ET.parse(ROBOT).getroot()
        text = [a.get('value') for a in root.findall('arg') if a.get('name') == name][0]
        e = launch_eval.Evaluator({}, env)
        e.args.update({'platform': platform, 'robot': robot, 'anymal_c_tbai_sensor_height': '1.00',
                       'anymal_d': str(platform == 'anymal_c' and env.get('SKID_R2_ROBOT') == 'anymal_d').lower()})
        return e.value(text)

    def test_height(self):
        tbai = {'SKID_ANYMAL_CONTROLLER': 'tbai'}
        self.assertEqual(self.value('tare_viewpoint_height', 'anymal_c', dict(tbai, SKID_R2_ROBOT='anymal_d')), 'anymal_d')
        self.assertEqual(self.value('tare_viewpoint_height', 'anymal_c', tbai), '1.0')
        self.assertEqual(self.value('tare_viewpoint_height', 'anymal_c', dict(tbai, SKID_R2_ROBOT='anymal_d', SKID_TARE_VIEWPOINT_HEIGHT='config')), '')
        self.assertEqual(self.value('tare_viewpoint_height', 'anymal_c', {'SKID_R2_ROBOT': 'anymal_d'}), '')   # under CHAMP: the file
        self.assertEqual(self.value('tare_viewpoint_height', 'scout', tbai, 'robot1'), '')

    def test_heights_of_the_shared_frame(self):
        """The include of mtare.launch: the LiDAR above the model origin and above the ground, per robot."""
        import xml.etree.ElementTree as ET
        include = [i for i in ET.parse(ROBOT).getroot().iter('include') if 'skid_mtare' in i.get('file', '')][0]
        text = {a.get('name'): a.get('value') for a in include.findall('arg')}
        self.assertEqual(text['sensor_above_origin'], '$(arg model_sensor_z)')

        def ground(platform, env, sensor_z):
            e = launch_eval.Evaluator({}, env)
            e.args.update({'platform': platform, 'model_sensor_z': sensor_z, 'anymal_c_tbai_sensor_height': '1.00',
                           'anymal_d': str(env.get('SKID_R2_ROBOT') == 'anymal_d').lower()})
            return e.value(text['sensor_above_ground'])
        self.assertAlmostEqual(float(ground('scout', {}, '0.4877')), 0.72249, places=5)
        self.assertEqual(ground('anymal_c', {'SKID_ANYMAL_CONTROLLER': 'tbai', 'SKID_R2_ROBOT': 'anymal_d'}, '0.45'), 'anymal_d')
        self.assertEqual(float(ground('anymal_c', {'SKID_ANYMAL_CONTROLLER': 'tbai'}, '0.45')), 1.0)
        self.assertEqual(ground('anymal_c', {}, '0.45'), '')      # under CHAMP: not known, mtare_frame.py stops the run
        self.assertEqual(ground('go1', {}, '0.12'), '')

    def test_anymal_c_height_is_arts(self):
        import re
        text = open(ROBOT).read()
        ours = re.search(r'<arg name="anymal_c_tbai_sensor_height" value="([0-9.]+)"/>', text).group(1)
        arts = re.search(r'<arg name="sensor_height_m" value="\$\(eval \'([0-9.]+)\' if arg\(\'platform\'\) == \'anymal_c\'', text).group(1)
        self.assertEqual(float(ours), float(arts))

    def test_baseline_only_by_the_robots_own_variable(self):
        self.assertEqual(self.value('baseline_tare', 'scout', {'SKID_R1_PLANNER': 'tare'}, 'robot1'), 'True')
        self.assertEqual(self.value('baseline_tare', 'scout', {}, 'robot1'), 'False')
        self.assertEqual(self.value('baseline_tare', 'drone', {'SKID_R3_PLANNER': 'tare'}, 'robot3'), 'False')


if __name__ == '__main__':
    unittest.main()
